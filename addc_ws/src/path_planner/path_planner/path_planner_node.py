#!/usr/bin/env python3
"""
path_planner_node  —  lawnmower coverage over the boundary polygon given by the organisers.

Boundary input (either):
  * parameter  `boundary`  : flat list [lat1, lon1, lat2, lon2, ...]  (from mission_params.yaml)
  * topic /drone/boundary  : std_msgs/Float64MultiArray, same flat layout (sent from the web GCS)
    -> a new boundary on the topic replaces the parameter and re-plans immediately.

Output:
  /drone/path_waypoints  geometry_msgs/PoseArray (TRANSIENT_LOCAL, so late subscribers get it)
      position.x = latitude (deg), position.y = longitude (deg), position.z = relative alt (m)

Algorithm:
  1. lat/lon -> local metres (equirectangular around the polygon centroid; fine for < 1 km)
  2. shrink the polygon by `boundary_margin_m` (stay inside the flight boundary, rule 3.3.4)
  3. rotate so the longest edge is horizontal -> fewest turns
  4. horizontal sweep lines `lane_spacing` apart, clipped to the polygon, boustrophedon order
  5. rotate back, metres -> lat/lon
Lane spacing (auto) = footprint_width * (1 - overlap),
footprint_width = 2 * search_alt * tan(hfov / 2).
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseArray, Pose
from std_msgs.msg import Float64MultiArray

R_EARTH = 6378137.0


def to_local(lat, lon, lat0, lon0):
    x = math.radians(lon - lon0) * R_EARTH * math.cos(math.radians(lat0))
    y = math.radians(lat - lat0) * R_EARTH
    return x, y


def to_global(x, y, lat0, lon0):
    lat = lat0 + math.degrees(y / R_EARTH)
    lon = lon0 + math.degrees(x / (R_EARTH * math.cos(math.radians(lat0))))
    return lat, lon


def polygon_area(pts):
    a = 0.0
    for i in range(len(pts)):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % len(pts)]
        a += x1 * y2 - x2 * y1
    return a / 2.0


def inset_polygon(pts, d):
    """Offset each edge inward by d and intersect neighbours (good for convex polygons)."""
    if d <= 0:
        return pts
    if polygon_area(pts) < 0:          # make counter-clockwise
        pts = pts[::-1]
    n = len(pts)
    lines = []
    for i in range(n):
        (x1, y1), (x2, y2) = pts[i], pts[(i + 1) % n]
        ex, ey = x2 - x1, y2 - y1
        L = math.hypot(ex, ey) or 1e-9
        nx, ny = -ey / L, ex / L          # inward normal for CCW polygon
        lines.append(((x1 + nx * d, y1 + ny * d), (ex, ey)))
    out = []
    for i in range(n):
        (p1, d1), (p2, d2) = lines[i - 1], lines[i]
        den = d1[0] * d2[1] - d1[1] * d2[0]
        if abs(den) < 1e-9:
            out.append(p2)
            continue
        t = ((p2[0] - p1[0]) * d2[1] - (p2[1] - p1[1]) * d2[0]) / den
        out.append((p1[0] + d1[0] * t, p1[1] + d1[1] * t))
    return out


def rotate(pts, ang):
    c, s = math.cos(ang), math.sin(ang)
    return [(x * c - y * s, x * s + y * c) for x, y in pts]


def lawnmower(pts, spacing):
    """Boustrophedon sweep of a polygon. Returns list of (x, y) in the polygon's frame."""
    # align longest edge with the x axis
    n = len(pts)
    best, ang = -1.0, 0.0
    for i in range(n):
        (x1, y1), (x2, y2) = pts[i], pts[(i + 1) % n]
        L = math.hypot(x2 - x1, y2 - y1)
        if L > best:
            best, ang = L, math.atan2(y2 - y1, x2 - x1)
    rp = rotate(pts, -ang)
    ymin = min(p[1] for p in rp)
    ymax = max(p[1] for p in rp)
    height = ymax - ymin
    # each lane covers +-spacing/2, so lanes sit at the centre of equal strips
    n_lanes = max(1, math.ceil(height / spacing))
    strip = height / n_lanes
    path = []
    for k in range(n_lanes):
        y = ymin + (k + 0.5) * strip
        xs = []
        for i in range(n):
            (x1, y1), (x2, y2) = rp[i], rp[(i + 1) % n]
            if (y1 <= y <= y2) or (y2 <= y <= y1):
                if abs(y2 - y1) < 1e-9:
                    xs += [x1, x2]
                else:
                    xs.append(x1 + (y - y1) * (x2 - x1) / (y2 - y1))
        if len(xs) < 2:
            continue
        a, b = min(xs), max(xs)
        lane = [(a, y), (b, y)]
        if len(path) // 2 % 2 == 1:
            lane.reverse()
        path += lane
    return rotate(path, ang)


class PathPlanner(Node):
    def __init__(self):
        super().__init__('path_planner_node')
        d = self.declare_parameter
        self.boundary = list(d('boundary', [0.0]).value)
        self.search_alt = float(d('search_alt', 7.0).value)
        self.hfov = math.radians(float(d('camera_hfov_deg', 80.0).value))
        self.overlap = float(d('overlap', 0.25).value)
        self.lane_spacing = float(d('lane_spacing', 0.0).value)   # 0 = auto from camera
        self.margin = float(d('boundary_margin_m', 3.0).value)
        self.max_seg = float(d('max_segment_m', 0.0).value)        # 0 = no subdivision
        self.speed = float(d('cruise_speed', 5.0).value)           # only for the time estimate

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(PoseArray, '/drone/path_waypoints', latched)
        self.create_subscription(Float64MultiArray, '/drone/boundary', self.on_boundary, 10)

        if len(self.boundary) >= 6:
            self.plan(self.boundary)
        else:
            self.get_logger().warn('No boundary parameter — waiting for /drone/boundary from the GCS')

    def on_boundary(self, msg):
        if len(msg.data) < 6 or len(msg.data) % 2:
            self.get_logger().error('Boundary needs >= 3 lat,lon pairs (flat list)')
            return
        self.get_logger().info('New boundary received from GCS')
        self.plan(list(msg.data))

    def plan(self, flat):
        corners = [(flat[i], flat[i + 1]) for i in range(0, len(flat), 2)]
        lat0 = sum(c[0] for c in corners) / len(corners)
        lon0 = sum(c[1] for c in corners) / len(corners)
        local = [to_local(la, lo, lat0, lon0) for la, lo in corners]
        inner = inset_polygon(local, self.margin)

        spacing = self.lane_spacing
        if spacing <= 0:
            footprint = 2.0 * self.search_alt * math.tan(self.hfov / 2.0)
            spacing = footprint * (1.0 - self.overlap)
        path = lawnmower(inner, spacing)

        # optional subdivision so the mission node gets regular checkpoints
        if self.max_seg > 0 and len(path) > 1:
            dense = [path[0]]
            for (x1, y1), (x2, y2) in zip(path, path[1:]):
                L = math.hypot(x2 - x1, y2 - y1)
                k = max(1, math.ceil(L / self.max_seg))
                dense += [(x1 + (x2 - x1) * j / k, y1 + (y2 - y1) * j / k) for j in range(1, k + 1)]
            path = dense

        msg = PoseArray()
        msg.header.frame_id = 'wgs84'
        msg.header.stamp = self.get_clock().now().to_msg()
        total = 0.0
        for i, (x, y) in enumerate(path):
            la, lo = to_global(x, y, lat0, lon0)
            p = Pose()
            p.position.x, p.position.y, p.position.z = la, lo, self.search_alt
            p.orientation.w = 1.0
            msg.poses.append(p)
            if i:
                total += math.hypot(x - path[i - 1][0], y - path[i - 1][1])
        self.pub.publish(msg)
        self.get_logger().info(
            f'Planned {len(path)} waypoints, lane spacing {spacing:.1f} m, '
            f'path length {total:.0f} m (~{total / max(self.speed, 0.1):.0f} s at {self.speed:.1f} m/s)')


def main():
    rclpy.init()
    node = PathPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
