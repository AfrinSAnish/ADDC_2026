#!/usr/bin/env python3
"""
qr_detector_node  —  QR (pyzbar) + ArUco (cv2.aruco) detector for ADDC 2026-27.

Subscribes:
  /drone/camera/image_raw   sensor_msgs/Image (best-effort)
  /drone/qr_reset           std_msgs/Empty    (allow a new code to be published)
  /drone/status             std_msgs/String   JSON from mission_node (rel_alt -> expected sheet size)

Publishes:
  /drone/qr_payload     std_msgs/String  verified 2-digit code, published ONCE (latched)
  /drone/qr_raw         std_msgs/String  every raw QR string seen (for the GCS / humans)
  /drone/target_offset  geometry_msgs/PointStamped
                          x, y = target centre offset from image centre, normalised -1..1
                                 (x positive = right, y positive = down)
                          z    = target kind: 1.0 QR, 0.6 ArUco (cache), 0.3 white sheet
  /drone/pad_offset     geometry_msgs/PointStamped  landing-pad ArUco (id pad_aruco_id), same x/y;
                          z = marker width / image width
  /drone/debug_image    sensor_msgs/Image  annotated frame (watch it in the web GCS)

Pipeline per frame:
  1. pyzbar on the full frame                    -> decode digits
  2. if nothing: cv2.QRCodeDetector.detect()     -> LOCATE a QR too small to decode,
     then crop + upscale that region, pyzbar again
  3. cv2.aruco                                   -> cache marker (optional digits) / landing pad
  4. if still nothing: white A3 sheet locator     -> a bright rectangle of the expected size
     for the current altitude that contains printed (dark) content. Too small to decode at
     search height, so mission_node descends over it and scans; if no code appears there it
     marks the spot as a miss and resumes the search.
  Digits are published only after `verify_frames` identical decodes in a row.
"""
import json
import math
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
        self.pad_id = int(d('pad_aruco_id', 0).value)            # -1 = no landing-pad marker
        self.sheet_detect = bool(d('sheet_detect', True).value)
        self.sheet_short, self.sheet_long = sorted(float(v) for v in d('sheet_size_m', [0.297, 0.42]).value)
        self.hfov = math.radians(float(d('camera_hfov_deg', 48.5).value))
        self.alt = None                                            # m AGL, from /drone/status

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
        self.pub_pad = self.create_publisher(PointStamped, '/drone/pad_offset', 10)
        # reliable QoS so web_video_server can subscribe
        self.pub_debug = self.create_publisher(Image, '/drone/debug_image', 2)

        self.create_subscription(Image, self.image_topic, self.on_image, qos_profile_sensor_data)
        self.create_subscription(Empty, '/drone/qr_reset', self.on_reset, 10)
        self.create_subscription(String, '/drone/status', self.on_status, 10)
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

    def on_status(self, msg):
        try:
            self.alt = float(json.loads(msg.data).get('rel_alt'))
        except (ValueError, TypeError):
            pass

    def detect_sheet(self, frame, gray):
        """Find a white sheet (A3 or square) of the size expected at the current altitude that
        has printed content inside. Returns (cx, cy, box_pts) or None."""
        if not self.sheet_detect or self.alt is None or self.alt < 2.0:
            return None
        h, w = gray.shape
        ppm = w / (2.0 * self.alt * math.tan(self.hfov / 2.0))     # pixels per metre on the ground
        s_px, l_px = self.sheet_short * ppm, self.sheet_long * ppm
        if s_px < 12:
            return None
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        # white = clearly brighter than the ground AND colourless. A fixed threshold fails on
        # light ground (pale grass / concrete reads V~180), so it is relative to the median.
        v_thr = int(min(245, max(170, np.median(hsv[:, :, 2]) + 35)))
        mask = cv2.inRange(hsv, (0, 0, v_thr), (180, 45, 255))
        k = max(3, int(s_px * 0.15) | 1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (k, k)))
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best, best_score = None, 1e9
        for c in cnts:
            area = cv2.contourArea(c)
            if area < 0.4 * s_px * s_px:
                continue
            (cx, cy), (rw, rh), ang = cv2.minAreaRect(c)
            a, b = sorted((rw, rh))
            if not (0.6 * s_px <= a <= 1.5 * l_px and 0.6 * s_px <= b <= 1.5 * l_px):
                continue
            if b / max(a, 1.0) > 1.8 or area / max(rw * rh, 1.0) < 0.75:
                continue
            # printed content inside (QR / ArUco modules): a blank white object is rejected
            inner = np.zeros_like(gray)
            cv2.drawContours(inner, [c], -1, 255, -1)
            inner = cv2.erode(inner, np.ones((3, 3), np.uint8))
            vals = gray[inner > 0]
            if vals.size == 0:
                continue
            dark = float(np.mean(vals < 0.55 * np.percentile(vals, 95)))
            if not 0.10 <= dark <= 0.75:
                continue
            score = abs(a - s_px) / s_px + abs(b - l_px) / l_px
            if score < best_score:
                best_score = score
                best = (cx, cy, cv2.boxPoints(((cx, cy), (rw, rh), ang)))
        return best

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

        # 3) ArUco: landing pad goes to /drone/pad_offset, anything else is the cache
        corners, ids = self.detect_aruco(gray)
        if ids is not None and len(ids):
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            pad_done = False
            for cid, cc in zip(ids.flatten(), corners):
                pts = cc.reshape(-1, 2)
                c = pts.mean(axis=0)
                if int(cid) == self.pad_id:
                    if not pad_done:
                        pad_done = True
                        pm = PointStamped()
                        pm.header = msg.header
                        pm.point.x = float((c[0] - w / 2) / (w / 2))
                        pm.point.y = float((c[1] - h / 2) / (h / 2))
                        pm.point.z = float(np.linalg.norm(pts[0] - pts[1]) / w)
                        self.pub_pad.publish(pm)
                    continue
                if target is None:
                    target = (c[0], c[1], 0.6)
                if self.aruco_gives_digits:
                    self.feed(f'{int(cid) % 100:02d}')

        # 4) white sheet: locate a code that is still too small to see
        if target is None:
            sheet = self.detect_sheet(frame, gray)
            if sheet is not None:
                target = (sheet[0], sheet[1], 0.3)
                cv2.polylines(frame, [sheet[2].astype(np.int32)], True, (255, 128, 0), 3)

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
