#!/usr/bin/env python3
"""
qr_detector_node  —  QR (pyzbar) + ArUco (cv2.aruco) detector for ADDC 2026-27.

Subscribes:
  /drone/camera/image_raw   sensor_msgs/Image (best-effort)
  /drone/qr_reset           std_msgs/Empty    (allow a new code to be published)

Publishes:
  /drone/qr_payload     std_msgs/String  verified 2-digit code, published ONCE (latched)
  /drone/qr_raw         std_msgs/String  every raw QR string seen (for the GCS / humans)
  /drone/target_offset  geometry_msgs/PointStamped
                          x, y = target centre offset from image centre, normalised -1..1
                                 (x positive = right, y positive = down)
                          z    = 1.0 if target is a QR, 0.0 if ArUco
  /drone/debug_image    sensor_msgs/Image  annotated frame (watch it in the web GCS)

Pipeline per frame:
  1. pyzbar on the full frame                    -> decode digits
  2. if nothing: cv2.QRCodeDetector.detect()     -> LOCATE a QR too small to decode,
     then crop + upscale that region, pyzbar again
  3. cv2.aruco                                   -> locate cache marker (optional digits)
  Digits are published only after `verify_frames` identical decodes in a row.
"""
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, DurabilityPolicy, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import Image
from std_msgs.msg import String, Empty
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
from pyzbar.pyzbar import decode, ZBarSymbol


class QRDetector(Node):
    def __init__(self):
        super().__init__('qr_detector_node')
        d = self.declare_parameter
        self.image_topic = d('image_topic', '/drone/camera/image_raw').value
        self.verify_frames = int(d('verify_frames', 4).value)
        self.n_digits = int(d('expected_digits', 2).value)
        dict_name = d('aruco_dict', 'DICT_4X4_50').value
        self.aruco_gives_digits = bool(d('aruco_gives_digits', False).value)
        self.publish_debug = bool(d('publish_debug', True).value)
        self.min_period = 1.0 / float(d('max_rate_hz', 15.0).value)

        self.bridge = CvBridge()
        self.cv_qr = cv2.QRCodeDetector()

        # ArUco: support both the new (>=4.7) and old (Ubuntu 24.04 apt, 4.6) APIs
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
        if hasattr(cv2.aruco, 'ArucoDetector'):
            self.aruco_det = cv2.aruco.ArucoDetector(self.aruco_dict, cv2.aruco.DetectorParameters())
            self.aruco_params = None
        else:
            self.aruco_det = None
            self.aruco_params = cv2.aruco.DetectorParameters_create()

        self.history = deque(maxlen=max(1, self.verify_frames))
        self.done = False
        self.verified = None
        self.last_t = 0.0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub_payload = self.create_publisher(String, '/drone/qr_payload', latched)
        self.pub_raw = self.create_publisher(String, '/drone/qr_raw', 10)
        self.pub_offset = self.create_publisher(PointStamped, '/drone/target_offset', 10)
        # reliable QoS so web_video_server can subscribe
        self.pub_debug = self.create_publisher(Image, '/drone/debug_image', 2)

        self.create_subscription(Image, self.image_topic, self.on_image, qos_profile_sensor_data)
        self.create_subscription(Empty, '/drone/qr_reset', self.on_reset, 10)
        self.get_logger().info(f'QR/ArUco detector up, listening on {self.image_topic}')

    # ------------------------------------------------------------------ helpers
    def zbar(self, gray):
        out = []
        for r in decode(gray, symbols=[ZBarSymbol.QRCODE]):
            pts = np.array([[p.x, p.y] for p in r.polygon], dtype=np.float32)
            out.append((r.data.decode('utf-8', errors='ignore').strip(), pts))
        return out

    def zbar_roi(self, gray, pts):
        """Crop around a located-but-undecoded QR, upscale, try pyzbar again."""
        x0, y0 = pts.min(axis=0)
        x1, y1 = pts.max(axis=0)
        pad = 0.3 * max(x1 - x0, y1 - y0)
        x0 = int(max(0, x0 - pad)); y0 = int(max(0, y0 - pad))
        x1 = int(min(gray.shape[1], x1 + pad)); y1 = int(min(gray.shape[0], y1 + pad))
        roi = gray[y0:y1, x0:x1]
        if roi.size == 0:
            return []
        scale = max(1.0, 300.0 / max(roi.shape))
        roi = cv2.resize(roi, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
        offset = np.array([x0, y0], dtype=np.float32)
        return [(data, p / scale + offset) for data, p in self.zbar(roi)]

    def detect_aruco(self, gray):
        if self.aruco_det is not None:
            corners, ids, _ = self.aruco_det.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.aruco_dict,
                                                      parameters=self.aruco_params)
        return corners, ids

    def extract_digits(self, data):
        digits = ''.join(ch for ch in data if ch.isdigit())
        if len(digits) == self.n_digits:
            return digits
        self.get_logger().warn(f'QR payload "{data}" does not contain exactly '
                               f'{self.n_digits} digits', throttle_duration_sec=2.0)
        return None

    def feed(self, digits):
        """Multi-frame verification: N identical decodes in a row -> publish once."""
        if self.done or digits is None:
            return
        if self.history and self.history[-1] != digits:
            self.history.clear()
        self.history.append(digits)
        if len(self.history) >= self.verify_frames:
            self.done = True
            self.verified = digits
            self.pub_payload.publish(String(data=digits))
            self.get_logger().info(f'*** QR VERIFIED: {digits} ***')

    def on_reset(self, _msg):
        self.done = False
        self.verified = None
        self.history.clear()
        self.get_logger().info('QR state reset')

    # ------------------------------------------------------------------ main callback
    def on_image(self, msg):
        now = time.monotonic()
        if now - self.last_t < self.min_period:
            return
        self.last_t = now

        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        h, w = gray.shape
        target = None  # (cx, cy, kind)

        # 1) full-frame decode
        codes = self.zbar(gray)

        # 2) locate small QR, then crop+upscale decode
        if not codes:
            try:
                ok, pts = self.cv_qr.detect(gray)
            except cv2.error:
                ok, pts = False, None
            if ok and pts is not None:
                pts = pts.reshape(-1, 2).astype(np.float32)
                cx, cy = pts.mean(axis=0)
                target = (cx, cy, 1.0)
                cv2.polylines(frame, [pts.astype(np.int32)], True, (0, 255, 255), 2)
                codes = self.zbar_roi(gray, pts)

        for data, pts in codes[:1]:
            cx, cy = pts.mean(axis=0)
            target = (cx, cy, 1.0)
            cv2.polylines(frame, [pts.astype(np.int32)], True, (0, 255, 0), 3)
            cv2.putText(frame, data, (int(pts[0][0]), max(20, int(pts[0][1]) - 10)),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
            self.pub_raw.publish(String(data=data))
            self.feed(self.extract_digits(data))

        # 3) ArUco
        corners, ids = self.detect_aruco(gray)
        if ids is not None and len(ids):
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            if target is None:
                c = corners[0].reshape(-1, 2).mean(axis=0)
                target = (c[0], c[1], 0.0)
            if self.aruco_gives_digits:
                self.feed(f'{int(ids.flatten()[0]) % 100:02d}')

        if target is not None:
            p = PointStamped()
            p.header = msg.header
            p.point.x = float((target[0] - w / 2) / (w / 2))
            p.point.y = float((target[1] - h / 2) / (h / 2))
            p.point.z = float(target[2])
            self.pub_offset.publish(p)
            cv2.drawMarker(frame, (int(target[0]), int(target[1])), (0, 0, 255),
                           cv2.MARKER_CROSS, 40, 3)

        if self.publish_debug:
            cv2.drawMarker(frame, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 30, 1)
            label = f'QR: {self.verified}' if self.verified else 'QR: searching'
            cv2.putText(frame, label, (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.5, (0, 0, 255), 3)
            small = cv2.resize(frame, (640, int(640 * h / w)))
            out = self.bridge.cv2_to_imgmsg(small, encoding='bgr8')
            out.header = msg.header
            self.pub_debug.publish(out)


def main():
    rclpy.init()
    node = QRDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
