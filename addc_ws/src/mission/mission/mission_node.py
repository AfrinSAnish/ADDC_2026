#!/usr/bin/env python3
"""
mission_node  —  ADDC 2026-27 autonomy state machine + the ONLY MAVLink client (MAVSDK, ArduPilot).

Flow:
  WAIT_READY -> WAIT_START -> TAKEOFF -> SEARCH (lawnmower) -> CENTER (over cache)
  -> SCAN (descend, wait for QR) -> RETURN (fly home) -> LAND (centre on the pad marker) -> DONE
  A sighting that turns out to have no code (e.g. a plain white sheet) is remembered as a
  miss; the drone climbs back and resumes the lawnmower where it left off.

ROS interface
  Subscribes:
    /drone/path_waypoints   geometry_msgs/PoseArray   (lat, lon, rel_alt) from path_planner
    /drone/target_offset    geometry_msgs/PointStamped from qr_detector (normalised image offset;
                            z = kind: 1.0 QR, 0.6 ArUco, 0.3 white sheet)
    /drone/pad_offset       geometry_msgs/PointStamped landing-pad marker (precision landing)
    /drone/qr_payload       std_msgs/String  verified 2 digits
    /drone/boundary         std_msgs/Float64MultiArray  boundary update from GCS (geofence check)
    /drone/mission_start    std_msgs/Empty   START button (Flight Marshal signal)
    /drone/mission_abort    std_msgs/Empty   ABORT -> immediate RTL
  Publishes:
    /drone/gps/fix          sensor_msgs/NavSatFix
    /drone/battery          sensor_msgs/BatteryState
    /drone/mission_state    std_msgs/String
    /drone/status           std_msgs/String (JSON — everything the web GCS needs)

Safety monitor (runs in parallel, any trigger -> RTL):
  mission time limit, low battery, outside boundary, lost position, GCS abort.
  If the pilot switches to a manual mode (STABILIZE/ALT_HOLD/LOITER/...), automation stops commanding.

Link loss: if mavsdk_server dies (all telemetry streams end) or the mission crashes, main()
starts a FRESH mavsdk_server, reconnects and sends RTL (unless the vehicle is on the ground or
the pilot already has control), then waits for the landing. See emergency_rtl().

Threads: rclpy spins in a background thread; MAVSDK runs on asyncio in the main thread.
"""
import asyncio
import json
import logging
import math
import threading
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseArray, PointStamped
from sensor_msgs.msg import NavSatFix, NavSatStatus, BatteryState
from std_msgs.msg import String, Empty, Float64MultiArray

from mavsdk import System
from mavsdk.action import ActionError
from mavsdk.telemetry import FlightMode
from mavsdk.geofence import Point, Polygon, FenceType, GeofenceData

R_EARTH = 6378137.0
# MAVSDK reports ArduPilot modes with PX4 names: STABILIZE->STABILIZED, ALT_HOLD->ALTCTL,
# POSHOLD->POSCTL, LOITER->HOLD. HOLD must be here or a pilot switching to LOITER is not
# detected and the node keeps sending GUIDED gotos.
MANUAL_MODES = {FlightMode.MANUAL, FlightMode.STABILIZED, FlightMode.ALTCTL,
                FlightMode.POSCTL, FlightMode.ACRO, FlightMode.RATTITUDE, FlightMode.HOLD}


# ---------------------------------------------------------------- geo helpers
def offset_m(lat0, lon0, lat1, lon1):
    """North, East metres from point 0 to point 1."""
    n = math.radians(lat1 - lat0) * R_EARTH
    e = math.radians(lon1 - lon0) * R_EARTH * math.cos(math.radians(lat0))
    return n, e


def dist_m(lat0, lon0, lat1, lon1):
    n, e = offset_m(lat0, lon0, lat1, lon1)
    return math.hypot(n, e)


def move(lat, lon, north, east):
    return (lat + math.degrees(north / R_EARTH),
            lon + math.degrees(east / (R_EARTH * math.cos(math.radians(lat)))))


def inside_polygon(lat, lon, poly, margin_m=0.0):
    """Ray casting in local metres; margin_m > 0 allows that much outside (tolerance)."""
    if len(poly) < 3:
        return True
    lat0, lon0 = poly[0]
    pts = [offset_m(lat0, lon0, a, b) for a, b in poly]   # (n, e)
    pn, pe = offset_m(lat0, lon0, lat, lon)
    inside = False
    j = len(pts) - 1
    for i in range(len(pts)):
        (ni, ei), (nj, ej) = pts[i], pts[j]
        if (ni > pn) != (nj > pn) and pe < (ej - ei) * (pn - ni) / (nj - ni + 1e-12) + ei:
            inside = not inside
        j = i
    if inside or margin_m <= 0:
        return inside
    # distance to nearest edge
    best = float('inf')
    for i in range(len(pts)):
        (n1, e1), (n2, e2) = pts[i], pts[(i + 1) % len(pts)]
        dn, de = n2 - n1, e2 - e1
        L2 = dn * dn + de * de or 1e-12
        t = max(0.0, min(1.0, ((pn - n1) * dn + (pe - e1) * de) / L2))
        best = min(best, math.hypot(pn - (n1 + t * dn), pe - (e1 + t * de)))
    return best <= margin_m


# ---------------------------------------------------------------- ROS side
class MissionNode(Node):
    def __init__(self):
        super().__init__('mission_node')
        d = self.declare_parameter
        self.p = {
            'system_address': d('system_address', 'udpin://0.0.0.0:14540').value,
            'boundary': list(d('boundary', [0.0]).value),
            'search_alt': float(d('search_alt', 7.0).value),
            'scan_alt': float(d('scan_alt', 2.5).value),
            'scan_alt_low': float(d('scan_alt_low', 1.8).value),
            'speed': float(d('cruise_speed', 5.0).value),
            'accept_radius': float(d('accept_radius_m', 1.5).value),
            'wp_timeout': float(d('wp_timeout_s', 30.0).value),
            'takeoff_timeout': float(d('takeoff_timeout_s', 25.0).value),
            'center_tol': float(d('center_tolerance', 0.12).value),
            'center_max_iter': int(d('center_max_iter', 6).value),
            'scan_timeout': float(d('scan_timeout_s', 15.0).value),
            'time_limit': float(d('mission_time_limit_s', 300.0).value),
            'rtl_reserve': float(d('rtl_reserve_s', 45.0).value),
            'low_batt': float(d('low_battery_pct', 25.0).value),
            'fence_margin': float(d('geofence_margin_m', 2.0).value),
            'hfov': math.radians(float(d('camera_hfov_deg', 80.0).value)),
            'aspect': float(d('image_aspect', 0.75).value),        # height / width
            'sighting_min': int(d('sighting_min_count', 3).value),
            'auto_start': bool(d('auto_start', False).value),
            'scan_give_up': float(d('scan_give_up_s', 6.0).value),
            'precision_land': bool(d('precision_land', True).value),
            'land_steps': [float(v) for v in d('land_steps', [4.0, 2.5]).value],
            'fence_boundary': list(d('fence_boundary', [0.0]).value),
        }
        b = self.p['boundary']
        self.boundary = [(b[i], b[i + 1]) for i in range(0, len(b) - 1, 2)] if len(b) >= 6 else []
        # geofence = the FLIGHT boundary (must contain the launch point). Defaults to the search
        # boundary; set fence_boundary separately if the launch zone is outside the search area.
        f = self.p['fence_boundary']
        self.fence_from_param = len(f) >= 6
        self.fence = ([(f[i], f[i + 1]) for i in range(0, len(f) - 1, 2)]
                      if self.fence_from_param else list(self.boundary))
        self.fence_dirty = True

        # shared state (written by ROS callbacks + MAVSDK tasks, read by mission loop)
        self.lock = threading.Lock()
        self.tel = {'lat': None, 'lon': None, 'abs_alt': None, 'rel_alt': 0.0, 'heading': 0.0,
                    'armed': False, 'in_air': False, 'mode': 'UNKNOWN', 'batt_pct': None,
                    'batt_v': None, 'gps_ok': False, 'home_ok': False, 'armable': False,
                    'last_pos_t': 0.0}
        self.waypoints = []
        self.qr = None
        self.sightings = deque(maxlen=8)    # (t, lat, lon, kind, err)
        self.pad_sightings = deque(maxlen=8)  # (t, lat, lon, err)
        self.start_evt = threading.Event()
        self.abort_evt = threading.Event()
        self.state = 'WAIT_READY'
        self.t_start = None
        self.wp_idx = 0
        self.note = ''

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(PoseArray, '/drone/path_waypoints', self.on_wps, latched)
        self.create_subscription(String, '/drone/qr_payload', self.on_qr, latched)
        self.create_subscription(PointStamped, '/drone/target_offset', self.on_offset, 10)
        self.create_subscription(PointStamped, '/drone/pad_offset', self.on_pad, 10)
        self.create_subscription(Float64MultiArray, '/drone/boundary', self.on_boundary, 10)
        self.create_subscription(Empty, '/drone/mission_start', lambda _: self.start_evt.set(), 10)
        self.create_subscription(Empty, '/drone/mission_abort', self.on_abort, 10)

        self.pub_fix = self.create_publisher(NavSatFix, '/drone/gps/fix', 10)
        self.pub_batt = self.create_publisher(BatteryState, '/drone/battery', 10)
        self.pub_state = self.create_publisher(String, '/drone/mission_state', latched)
        self.pub_status = self.create_publisher(String, '/drone/status', 10)
        self.pub_qr_reset = self.create_publisher(Empty, '/drone/qr_reset', 10)
        self.create_timer(0.5, self.publish_status)

    # ---------------- callbacks
    def on_wps(self, msg):
        with self.lock:
            self.waypoints = [(p.position.x, p.position.y) for p in msg.poses]
        self.get_logger().info(f'Received {len(msg.poses)} search waypoints')

    def on_qr(self, msg):
        if self.t_start is None:          # stale latched value from a previous run
            return
        with self.lock:
            if self.qr is None:
                self.qr = msg.data
                self.get_logger().info(f'QR digits received: {msg.data}')

    def on_boundary(self, msg):
        b = list(msg.data)
        if len(b) >= 6 and len(b) % 2 == 0:
            with self.lock:
                self.boundary = [(b[i], b[i + 1]) for i in range(0, len(b), 2)]
                if not self.fence_from_param:
                    self.fence = list(self.boundary)
                    self.fence_dirty = True

    def on_abort(self, _):
        if self.state in ('RETURN', 'LAND', 'DONE', 'EMERGENCY'):
            self.get_logger().warn(f'ABORT received — already {self.state}, nothing more to do')
        else:
            self.get_logger().warn('ABORT received from GCS')
        self.abort_evt.set()

    def offset_to_latlon(self, x, y):
        """Normalised image offset (x right, y down) -> lat/lon on the ground under the camera."""
        with self.lock:
            lat, lon, alt, hdg = self.tel['lat'], self.tel['lon'], self.tel['rel_alt'], self.tel['heading']
        if lat is None or alt < 0.8:
            return None
        half_w = alt * math.tan(self.p['hfov'] / 2.0)
        half_h = half_w * self.p['aspect']
        right = x * half_w                      # image right  = body right
        fwd = -y * half_h                       # image up     = body forward
        h = math.radians(hdg)
        north = fwd * math.cos(h) - right * math.sin(h)
        east = fwd * math.sin(h) + right * math.cos(h)
        return move(lat, lon, north, east)

    def on_offset(self, msg):
        ll = self.offset_to_latlon(msg.point.x, msg.point.y)
        if ll is None:
            return
        with self.lock:
            self.sightings.append((time.monotonic(), ll[0], ll[1], msg.point.z,
                                   math.hypot(msg.point.x, msg.point.y)))

    def on_pad(self, msg):
        ll = self.offset_to_latlon(msg.point.x, msg.point.y)
        if ll is None:
            return
        with self.lock:
            self.pad_sightings.append((time.monotonic(), ll[0], ll[1],
                                       math.hypot(msg.point.x, msg.point.y)))

    # ---------------- helpers used by the mission loop
    @staticmethod
    def kind_of(z):
        return 'qr' if z > 0.8 else ('aruco' if z > 0.45 else 'sheet')

    def target_estimate(self, max_age=2.0, min_count=1, exclude=(), exclude_r=4.0):
        """Average recent sightings of the best kind seen (QR > ArUco > sheet), ignoring places
        in `exclude` (already checked, no code there). Returns (lat, lon, err, kind) or None."""
        now = time.monotonic()
        with self.lock:
            recent = [s for s in self.sightings if now - s[0] < max_age
                      and all(dist_m(s[1], s[2], a, b) > exclude_r for a, b in exclude)]
        if len(recent) < min_count:
            return None
        for kind in ('qr', 'aruco', 'sheet'):
            use = [s for s in recent if self.kind_of(s[3]) == kind]
            if use:
                break
        lat = sum(s[1] for s in use) / len(use)
        lon = sum(s[2] for s in use) / len(use)
        return lat, lon, use[-1][4], kind

    def pad_estimate(self, max_age=1.0):
        now = time.monotonic()
        with self.lock:
            use = [s for s in self.pad_sightings if now - s[0] < max_age]
        if not use:
            return None
        return (sum(s[1] for s in use) / len(use), sum(s[2] for s in use) / len(use), use[-1][3])

    def set_state(self, s, note=''):
        self.state, self.note = s, note
        self.pub_state.publish(String(data=s))
        self.get_logger().info(f'STATE -> {s} {note}')

    def now(self):
        """Mission clock: ROS time. In the sim (use_sim_time) this is Gazebo time, so the
        5-minute limit means 5 simulated minutes even when the laptop runs the sim slower
        than real time. On the real drone it is wall-clock time."""
        return self.get_clock().now().nanoseconds * 1e-9

    def elapsed(self):
        return 0.0 if self.t_start is None else self.now() - self.t_start

    def publish_status(self):
        with self.lock:
            t = dict(self.tel)
            qr = self.qr
            n_wp = len(self.waypoints)
        el = self.elapsed()
        status = {
            'state': self.state, 'note': self.note, 'qr': qr,
            'mode': t['mode'], 'armed': t['armed'], 'in_air': t['in_air'],
            'lat': t['lat'], 'lon': t['lon'], 'rel_alt': round(t['rel_alt'], 2),
            'heading': round(t['heading'], 1), 'batt_pct': t['batt_pct'], 'batt_v': t['batt_v'],
            'gps_ok': t['gps_ok'], 'armable': t['armable'], 'elapsed': round(el, 1),
            'remaining': round(self.p['time_limit'] - el, 1) if self.t_start else None,
            'wp': self.wp_idx, 'n_wp': n_wp,
        }
        self.pub_status.publish(String(data=json.dumps(status)))
        if t['lat'] is not None:
            f = NavSatFix()
            f.header.stamp = self.get_clock().now().to_msg()
            f.header.frame_id = 'gps'
            f.status.status = NavSatStatus.STATUS_FIX if t['gps_ok'] else NavSatStatus.STATUS_NO_FIX
            f.latitude, f.longitude = t['lat'], t['lon']
            f.altitude = t['abs_alt'] or 0.0
            self.pub_fix.publish(f)
        if t['batt_v'] is not None:
            b = BatteryState()
            b.header.stamp = self.get_clock().now().to_msg()
            b.voltage = float(t['batt_v'])
            b.percentage = float(t['batt_pct'] or 0.0) / 100.0
            b.present = True
            self.pub_batt.publish(b)


# ---------------------------------------------------------------- MAVSDK side
class Mission:
    def __init__(self, node: MissionNode, port=50051):
        self.n = node
        self.p = node.p
        self.log = node.get_logger()
        self.drone = System(port=port)
        self.took_off = False           # takeoff command accepted -> treat as airborne
        self.seen_guided = False        # we have had control (GUIDED) at least once
        self.commanded_return = False   # WE started RTL/LAND (vs. an ArduPilot failsafe)
        self.autopilot_failsafe = None  # mode name if ArduPilot switched to RTL/LAND by itself
        self.home_amsl = None
        self.rtl_reason = None          # set by safety monitor
        self.manual = False
        self.streams = []               # telemetry tasks; if they end, mavsdk_server is gone
        self.home = None                # (lat, lon) where we armed = landing pad
        self.link_dead = False

    # ---------- telemetry streams
    async def _position(self):
        async for pos in self.drone.telemetry.position():
            with self.n.lock:
                self.n.tel.update(lat=pos.latitude_deg, lon=pos.longitude_deg,
                                  abs_alt=pos.absolute_altitude_m, rel_alt=pos.relative_altitude_m,
                                  last_pos_t=time.monotonic())

    async def _heading(self):
        async for h in self.drone.telemetry.heading():
            with self.n.lock:
                self.n.tel['heading'] = h.heading_deg

    async def _armed(self):
        async for a in self.drone.telemetry.armed():
            with self.n.lock:
                self.n.tel['armed'] = a

    async def _in_air(self):
        async for a in self.drone.telemetry.in_air():
            with self.n.lock:
                self.n.tel['in_air'] = a

    async def _mode(self):
        async for m in self.drone.telemetry.flight_mode():
            with self.n.lock:
                changed = self.n.tel['mode'] != m.name
                self.n.tel['mode'] = m.name
            if changed:
                self.log.info(f'Flight mode (as MAVSDK reports it): {m.name}')
            if m == FlightMode.OFFBOARD:             # ArduPilot GUIDED as MAVSDK reports it
                self.seen_guided = True
            # STABILIZE is just the default ground mode before we arm; only a switch to a manual
            # mode AFTER we had GUIDED is a pilot takeover
            # ArduPilot's own failsafe (battery / fence / GCS link) switched to RTL or LAND:
            # do NOT override it with our next goto — stop commanding and let it bring the drone home
            if (self.seen_guided and not self.commanded_return and self.autopilot_failsafe is None
                    and m in (FlightMode.RETURN_TO_LAUNCH, FlightMode.LAND)
                    and self.n.state in ('TAKEOFF', 'SEARCH', 'CENTER', 'SCAN')):
                self.autopilot_failsafe = m.name
                self.log.error(f'ArduPilot switched to {m.name} by itself (failsafe) — '
                               f'automation stops commanding')
            if self.seen_guided and self.n.state in ('TAKEOFF', 'SEARCH', 'CENTER', 'SCAN', 'RETURN', 'LAND') \
                    and m in MANUAL_MODES:
                self.manual = True

    async def _battery(self):
        async for b in self.drone.telemetry.battery():
            pct = b.remaining_percent
            # MAVSDK >= 2 reports 0..100. (Do NOT rescale values <= 1: that turned a real
            # 0.8 % into 80 % and hid a dead battery from the safety monitor.)
            if pct is None or math.isnan(pct) or pct < 0:    # unknown / no battery monitor
                pct = None
            with self.n.lock:
                self.n.tel['batt_pct'] = None if pct is None else round(pct, 1)
                self.n.tel['batt_v'] = round(b.voltage_v, 2)

    async def _health(self):
        async for h in self.drone.telemetry.health():
            with self.n.lock:
                self.n.tel['gps_ok'] = h.is_global_position_ok
                self.n.tel['home_ok'] = h.is_home_position_ok
                self.n.tel['armable'] = h.is_armable

    def tel(self):
        with self.n.lock:
            return dict(self.n.tel)

    # ---------- safety monitor
    async def safety_monitor(self):
        while True:
            await asyncio.sleep(0.5)
            if not self.link_dead and any(t.done() for t in self.streams):
                self.link_dead = True
                proc = getattr(self.drone, '_server_process', None)
                rc = proc.poll() if proc is not None else 'n/a'
                errs = [repr(t.exception()) for t in self.streams
                        if t.done() and not t.cancelled() and t.exception()][:1]
                self.log.error(f'SAFETY: MAVSDK telemetry streams ended (mavsdk_server exit code {rc}; '
                               f'{errs[0] if errs else "no exception"})')
            if self.n.state not in ('TAKEOFF', 'SEARCH', 'CENTER', 'SCAN'):
                continue
            t = self.tel()
            reason = None
            if self.n.abort_evt.is_set():
                reason = 'GCS abort'
            elif self.n.elapsed() > self.p['time_limit'] - self.p['rtl_reserve']:
                reason = f'time limit ({self.n.elapsed():.0f}s)'
            elif t['batt_pct'] is not None and t['batt_pct'] < self.p['low_batt']:
                reason = f'low battery {t["batt_pct"]}%'
            elif time.monotonic() - t['last_pos_t'] > 3.0:
                reason = 'position telemetry lost'
            elif not t['gps_ok'] and t['in_air']:
                reason = 'GPS / EKF position not OK'
            elif t['lat'] is not None:
                with self.n.lock:
                    poly = list(self.n.fence)
                if poly and not inside_polygon(t['lat'], t['lon'], poly, self.p['fence_margin']):
                    reason = 'outside boundary'
            if reason and self.rtl_reason is None:
                self.rtl_reason = reason
                self.log.error(f'SAFETY: {reason} -> RTL')

    def must_stop(self, ignore_rtl=False):
        """ignore_rtl=True is used while already returning/landing: only pilot or link loss stop it."""
        if ignore_rtl:
            return self.manual or self.link_dead
        return (self.rtl_reason is not None or self.manual or self.link_dead
                or self.autopilot_failsafe is not None)

    def check_link(self):
        if self.link_dead:
            raise RuntimeError('MAVSDK link lost')

    # ---------- primitive moves
    async def goto(self, lat, lon, rel_alt, accept=None, timeout=None, stop_on_sighting=False,
                   exclude=(), ignore_rtl=False):
        """Send a GUIDED goto and wait until reached.
        Returns 'reached'|'sighting'|'timeout'|'stop'|'rejected' (ArduPilot refused, e.g. fence)."""
        accept = accept or self.p['accept_radius']
        timeout = timeout or self.p['wp_timeout']
        try:
            await self.drone.action.goto_location(lat, lon, self.home_amsl + rel_alt, float('nan'))
        except ActionError as e:
            self.log.warn(f'ArduPilot rejected goto ({lat:.7f}, {lon:.7f}, {rel_alt:.1f} m): {e}')
            return 'rejected'
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.must_stop(ignore_rtl):
                return 'stop'
            if stop_on_sighting and self.n.target_estimate(1.0, self.p['sighting_min'], exclude):
                return 'sighting'
            if self.n.qr is not None and stop_on_sighting:
                return 'sighting'
            t = self.tel()
            if (dist_m(t['lat'], t['lon'], lat, lon) < accept
                    and abs(t['rel_alt'] - rel_alt) < max(0.5, 0.1 * rel_alt)):
                return 'reached'
            await asyncio.sleep(0.1)
        return 'timeout'

    async def hold_here(self, rel_alt):
        t = self.tel()
        await self.drone.action.goto_location(t['lat'], t['lon'], self.home_amsl + rel_alt, float('nan'))

    # ---------- phases
    async def connect(self):
        self.log.info(f'Connecting to {self.p["system_address"]} ...')
        await self.drone.connect(system_address=self.p['system_address'])

        async def connected():
            async for cs in self.drone.core.connection_state():
                if cs.is_connected:
                    return
        try:
            await asyncio.wait_for(connected(), 60.0)
        except asyncio.TimeoutError:
            raise RuntimeError('no vehicle heartbeat within 60 s (port busy / autopilot not running?)')
        self.log.info('Vehicle connected')
        self.streams = [asyncio.ensure_future(coro()) for coro in (
            self._position, self._heading, self._armed, self._in_air,
            self._mode, self._battery, self._health)]
        # mavsdk_server (3.17.2) creates its Action plugin lazily on the FIRST action call and can
        # abort() (SIGABRT in LazyPlugin<Action>::maybe_plugin) if that happens while the link is
        # flapping. Our first action call used to be set_takeoff_altitude at TAKEOFF -> crash at
        # takeoff. Touch the plugin now, on the ground, so it already exists when we fly.
        try:
            alt = await asyncio.wait_for(self.drone.action.get_takeoff_altitude(), 15.0)
            self.log.info(f'Action plugin ready (takeoff altitude currently {alt:.1f} m)')
        except Exception as e:                              # noqa: BLE001
            self.log.warn(f'Action plugin warm-up failed ({e!r}) — will retry on first use')
        asyncio.ensure_future(self.safety_monitor())
        asyncio.ensure_future(self.fence_sync())

    async def fence_sync(self):
        """Keep ArduPilot's own polygon fence equal to our flight boundary (backstop if this node dies)."""
        while True:
            await asyncio.sleep(1.0)
            if self.n.fence_dirty and self.home is not None and not self.link_dead:
                self.n.fence_dirty = False
                await self.upload_fence()

    async def upload_fence(self):
        with self.n.lock:
            poly = list(self.n.fence)
        if len(poly) < 3:
            return
        if not inside_polygon(self.home[0], self.home[1], poly):
            self.log.error('Launch point is OUTSIDE the fence polygon — NOT uploading it to ArduPilot '
                           '(it would refuse to arm). Set fence_boundary to the full flight boundary.')
            return
        self.log.info(f'Uploading geofence polygon ({len(poly)} corners) to ArduPilot ...')
        try:
            await asyncio.wait_for(self.drone.geofence.upload_geofence(GeofenceData(
                [Polygon([Point(a, b) for a, b in poly], FenceType.INCLUSION)], [])), 20.0)
            ft = await asyncio.wait_for(self.drone.param.get_param_int('FENCE_TYPE'), 10.0)
            if not ft & 4:                                   # bit 2 = polygon fence
                await asyncio.wait_for(self.drone.param.set_param_int('FENCE_TYPE', ft | 4), 10.0)
            self.log.info(f'Geofence polygon ({len(poly)} corners) uploaded to ArduPilot, '
                          f'FENCE_TYPE={ft | 4}')
        except Exception as e:                              # noqa: BLE001
            self.log.warn(f'Could not upload geofence to ArduPilot ({e!r}) — retrying')
            self.n.fence_dirty = True                        # fence_sync tries again in 1 s

    async def wait_ready(self):
        self.n.set_state('WAIT_READY', 'waiting for GPS + home + waypoints + pre-arm checks')
        last_note = ''
        while True:
            t = self.tel()
            with self.n.lock:
                have_wps = len(self.n.waypoints) > 0
            missing = [name for name, ok in (('GPS/EKF', t['gps_ok']), ('altitude', t['abs_alt'] is not None),
                                             ('waypoints', have_wps), ('pre-arm checks', t['armable'])) if not ok]
            if not missing:
                break
            note = 'waiting for ' + ', '.join(missing)
            if note != last_note:
                self.n.set_state('WAIT_READY', note)
                last_note = note
            self.check_link()
            await asyncio.sleep(0.5)
        t = self.tel()
        self.home_amsl = t['abs_alt'] - t['rel_alt']   # ground level at start-up = home
        self.home = (t['lat'], t['lon'])
        if self.p['speed'] > 0:                          # param writes on the ground, never mid-air
            await self.set_cruise_speed(self.p['speed'])
        self.log.info(f'Ready. Home AMSL = {self.home_amsl:.1f} m')

    async def wait_start(self):
        self.n.set_state('WAIT_START', 'press START on the GCS (or ros2 topic pub --once /drone/mission_start std_msgs/msg/Empty)')
        while not (self.p['auto_start'] or self.n.start_evt.is_set()):
            self.check_link()
            await asyncio.sleep(0.2)
        if self.n.t_start is not None:
            self.log.warn('Resuming after a ground restart — START already given, mission clock keeps running')
            return
        self.n.qr = None
        self.n.pub_qr_reset.publish(Empty())     # re-arm the QR detector for this run
        await asyncio.sleep(0.5)
        self.n.t_start = self.n.now()

    async def set_cruise_speed(self, mps):
        """Apply cruise_speed. ArduPilot 4.7+/master calls it WP_SPD (m/s); older firmware
        (e.g. stable 4.6 on the Pixhawk) calls it WPNAV_SPEED (cm/s). Try new, then old."""
        for name, value, unit in (('WP_SPD', mps, 'm/s'), ('WPNAV_SPEED', mps * 100.0, 'cm/s')):
            try:
                await self.drone.param.set_param_float(name, value)
                self.log.info(f'{name} set to {value:g} {unit}')
                return True
            except Exception:                           # noqa: BLE001  (param does not exist)
                continue
        self.log.error('could not set cruise speed: neither WP_SPD nor WPNAV_SPEED exists')
        return False

    async def takeoff(self):
        self.n.set_state('TAKEOFF')
        await self.drone.action.set_takeoff_altitude(self.p['search_alt'])
        # pre-arm checks can fail for a few seconds right after boot (e.g. 'Accels inconsistent'
        # while the IMUs settle) -> keep trying for ~15 s before giving up
        for attempt in range(10):
            try:
                await self.drone.action.arm()
                break
            except ActionError as e:
                self.log.warn(f'Arm failed ({e}), retry {attempt + 1}/10')
                self.check_link()
                await asyncio.sleep(1.5)
        else:
            raise RuntimeError('Could not arm — check pre-arm messages in MAVProxy')
        await self.drone.action.takeoff()
        self.took_off = True
        t0 = time.monotonic()
        while self.tel()['rel_alt'] < 0.9 * self.p['search_alt']:
            if self.must_stop():
                return False
            if time.monotonic() - t0 > self.p['takeoff_timeout']:
                self.log.warn('Takeoff slow — continuing anyway')
                break
            await asyncio.sleep(0.2)
        return True

    async def search(self, wps, start, misses):
        """Fly the lawnmower from waypoint index `start`. Returns (target, index): target is
        (lat, lon, err, kind) or None when the pattern finished / we must stop. Places in
        `misses` were already checked and are ignored."""
        for i in range(start, len(wps)):
            lat, lon = wps[i]
            with self.n.lock:
                fence = list(self.n.fence)
            if fence and not inside_polygon(lat, lon, fence):
                self.log.warn(f'Waypoint {i + 1} is outside the flight boundary — skipped '
                              f'(planner and mission boundaries differ? re-send the boundary)')
                continue
            self.n.wp_idx = i + 1
            self.n.set_state('SEARCH', f'waypoint {i + 1}/{len(wps)}')
            res = await self.goto(lat, lon, self.p['search_alt'], stop_on_sighting=True, exclude=misses)
            if res == 'stop':
                return None, i
            if res == 'sighting':
                est = self.n.target_estimate(1.5, 1, exclude=misses)
                if est or self.n.qr:
                    self.log.info(f'Target sighted during search ({est[3] if est else "QR decoded"})')
                    return est, i
            if res in ('timeout', 'rejected'):
                self.log.warn(f'Waypoint {i + 1} {res}, skipping')
        self.log.warn('Search pattern finished, target not found')
        return None, len(wps)

    async def center_over(self, est, alt):
        """Iteratively move above the target estimate until it is near image centre."""
        lat, lon = est[0], est[1]
        for k in range(self.p['center_max_iter']):
            if self.must_stop() or self.n.qr:
                return lat, lon
            self.n.set_state('CENTER', f'iter {k + 1} @ {alt:.1f} m')
            await self.goto(lat, lon, alt, accept=0.4, timeout=10.0)
            await asyncio.sleep(0.8)                  # let detections settle
            new = self.n.target_estimate(2.0, 1)
            if new is None:
                self.log.warn('Target lost while centering — holding at last estimate')
                continue
            lat, lon, err = new[0], new[1], new[2]
            if err < self.p['center_tol']:
                return lat, lon
        return lat, lon

    async def scan(self, est):
        """Descend over the target and wait for the code. Returns the digits, or None if nothing
        code-like (QR / ArUco) is seen there for scan_give_up_s -> caller marks it as a miss."""
        lat, lon = await self.center_over(est, self.p['search_alt'])
        # intermediate height: ~2x the ground in view of scan_alt, so a few metres of position
        # error from a far-off sighting cannot make us miss the real cache on the way down
        mid = (self.p['search_alt'] + self.p['scan_alt']) / 2.0
        if not self.n.qr and not self.must_stop() and mid - self.p['scan_alt'] > 1.0:
            self.n.set_state('SCAN', f'descending to {mid:.1f} m (re-acquire)')
            await self.goto(lat, lon, mid, accept=0.5, timeout=12.0)
            await asyncio.sleep(1.0)
            if self.n.target_estimate(2.0, 1) is None:
                await asyncio.sleep(self.p['scan_give_up'])
                if self.n.target_estimate(2.0, 1) is None and not self.n.qr:
                    self.log.warn(f'Nothing visible at {mid:.1f} m — not the cache')
                    return None
            lat, lon = await self.center_over((lat, lon), mid)
        for alt in (self.p['scan_alt'], self.p['scan_alt_low']):
            if self.n.qr or self.must_stop():
                break
            self.n.set_state('SCAN', f'descending to {alt:.1f} m')
            await self.goto(lat, lon, alt, accept=0.5, timeout=12.0)
            lat, lon = await self.center_over((lat, lon), alt)
            t0 = last_code = time.monotonic()
            while time.monotonic() - t0 < self.p['scan_timeout'] and not self.n.qr:
                if self.must_stop():
                    break
                new = self.n.target_estimate(1.0, 1)
                if new and new[3] != 'sheet':
                    last_code = time.monotonic()
                if time.monotonic() - last_code > self.p['scan_give_up']:
                    self.log.warn(f'No QR/ArUco visible for {self.p["scan_give_up"]:.0f} s at '
                                  f'{alt:.1f} m — not the cache')
                    return None
                if new and new[2] > self.p['center_tol'] * 2:   # drifted off -> re-centre
                    lat, lon = new[0], new[1]
                    await self.drone.action.goto_location(lat, lon, self.home_amsl + alt, float('nan'))
                await asyncio.sleep(0.3)
        return self.n.qr

    async def wait_landed(self):
        while True:
            t = self.tel()
            if not t['in_air'] and not t['armed']:
                return
            self.check_link()
            await asyncio.sleep(0.5)

    async def precision_land(self):
        """Fly home at approach height, centre over the pad marker step by step, then LAND.
        Falls back to a plain LAND at the GPS home if the pad is never seen."""
        hlat, hlon = self.home
        steps = list(self.p['land_steps'])
        approach = max(steps[0], self.p['search_alt'])
        if await self.goto(hlat, hlon, approach, accept=1.0, timeout=90.0, ignore_rtl=True) == 'stop':
            return
        lat, lon = hlat, hlon
        seen = False
        for alt in [approach] + steps:
            for k in range(5):
                if self.must_stop(ignore_rtl=True):
                    return
                self.n.set_state('LAND', f'centring on pad @ {alt:.1f} m (try {k + 1})')
                await self.goto(lat, lon, alt, accept=0.3, timeout=8.0, ignore_rtl=True)
                await asyncio.sleep(0.6)
                est = self.n.pad_estimate(1.0)
                if est is None:
                    continue
                seen = True
                lat, lon, err = est
                if err < self.p['center_tol']:
                    break
            if not seen:
                self.log.warn('Landing pad marker not seen — landing at GPS home')
                break
        if seen:
            self.log.info(f'Pad centred: {dist_m(hlat, hlon, lat, lon):.2f} m from GPS home — landing')
        self.n.set_state('LAND', 'final descent' + ('' if seen else ' (GPS only)'))
        await self.drone.action.land()

    async def return_home(self, why):
        self.commanded_return = True
        self.n.set_state('RETURN', why)
        try:
            if self.p['precision_land'] and self.home is not None:
                await self.precision_land()
            else:
                await self.drone.action.return_to_launch()
        except ActionError as e:
            self.log.error(f'Return/land command failed: {e} — sending RTL')
            try:
                await self.drone.action.return_to_launch()
            except ActionError:
                await self.drone.action.land()
        if self.manual:
            self.n.set_state('MANUAL', 'pilot took over during return — automation stopped')
            return
        await self.wait_landed()
        t = self.tel()
        off = dist_m(t['lat'], t['lon'], *self.home) if self.home else float('nan')
        self.n.set_state('DONE', f'landed {off:.2f} m from home. QR = {self.n.qr}  '
                                 f'time = {self.n.elapsed():.0f}s  battery = {t["batt_pct"]}% '
                                 f'{t["batt_v"]} V')

    async def run(self):
        await self.connect()
        await self.wait_ready()
        await self.wait_start()
        if not await self.takeoff():
            return await self.return_home(self.rtl_reason or 'takeoff aborted')
        with self.n.lock:
            wps = list(self.n.waypoints)
        t = self.tel()
        # start from whichever end of the pattern is closer
        if dist_m(t['lat'], t['lon'], *wps[-1]) < dist_m(t['lat'], t['lon'], *wps[0]):
            wps.reverse()
        misses, start, passes = [], 0, 0
        while self.n.qr is None and not self.must_stop():
            target, idx = await self.search(wps, start, misses)
            if self.n.qr or self.must_stop():
                break
            if target is None:
                passes += 1
                if passes >= 2:
                    break
                self.log.warn('Second search pass')
                with self.n.lock:
                    wps = list(self.n.waypoints)
                start = 0
                continue
            if await self.scan(target) or self.must_stop():
                break
            misses.append((target[0], target[1]))
            self.log.warn(f'No code at that {target[3]} sighting — resuming search at waypoint '
                          f'{idx + 1} ({len(misses)} spot(s) ignored)')
            await self.goto(*self._here(), self.p['search_alt'], accept=3.0, timeout=15.0)
            start = idx
        if self.manual:
            self.n.set_state('MANUAL', 'pilot took over — automation stopped')
            return
        if self.autopilot_failsafe:
            self.n.set_state('FAILSAFE', f'ArduPilot {self.autopilot_failsafe} (its own failsafe) — '
                                         f'not overriding. QR = {self.n.qr}')
            await self.wait_landed()
            t = self.tel()
            self.n.set_state('DONE', f'ArduPilot failsafe {self.autopilot_failsafe}, landed. '
                                     f'QR = {self.n.qr}  battery = {t["batt_pct"]}% {t["batt_v"]} V')
            return
        self.check_link()
        why = f'QR={self.n.qr}' if self.n.qr else (self.rtl_reason or 'QR not found')
        await self.return_home(why)

    def _here(self):
        t = self.tel()
        return t['lat'], t['lon']


def stop_server(drone, log=None):
    """Kill this System's embedded mavsdk_server and wait for it to exit, so its UDP port
    (14540) is free before a new server binds it ('bind error: Address in use' otherwise)."""
    proc = getattr(drone, '_server_process', None)
    try:
        if proc is not None and proc.poll() is None:
            proc.kill()
            proc.wait(timeout=5)
    except Exception as e:                       # noqa: BLE001
        if log:
            log.warn(f'could not stop old mavsdk_server cleanly: {e!r}')
    try:
        drone._stop_mavsdk_server()
    except Exception:                            # noqa: BLE001
        pass


async def _first(stream, timeout):
    async def get():
        async for x in stream:
            return x
    return await asyncio.wait_for(get(), timeout)


async def emergency_rtl(node, mission, reason):
    """Mission crashed or mavsdk_server died. Start a NEW mavsdk_server, reconnect, send RTL
    (unless on the ground or the pilot has control) and wait for the landing."""
    log = node.get_logger()
    if mission.manual:
        log.warn('pilot has control — not sending emergency RTL')
        return
    node.set_state('EMERGENCY', f'{reason} — reconnecting to send RTL')
    # quiet the old telemetry tasks (else they spam 'Task exception was never retrieved')
    for t in mission.streams:
        t.cancel()
    # the old server may still hold UDP 14540; stop it so the new one can bind
    stop_server(mission.drone, log)
    await asyncio.sleep(1.0)
    drone = System(port=50061)                   # fresh embedded mavsdk_server on its own gRPC port
    try:
        await drone.connect(system_address=node.p['system_address'])
    except Exception as e:                       # noqa: BLE001
        log.fatal(f'EMERGENCY: could not start mavsdk_server ({e!r}) — TAKE MANUAL CONTROL / RTL NOW')
        return
    for attempt in range(1, 6):
        try:
            async def connected():
                async for cs in drone.core.connection_state():
                    if cs.is_connected:
                        return
            await asyncio.wait_for(connected(), 15)
            if not await _first(drone.telemetry.in_air(), 15):
                node.set_state('DONE', f'{reason} — vehicle on the ground, nothing to do')
                return
            mode = await _first(drone.telemetry.flight_mode(), 15)
            if mode in MANUAL_MODES:
                node.set_state('MANUAL', f'{reason} — pilot has control ({mode.name}), no RTL sent')
                return
            await drone.action.return_to_launch()
            log.error('EMERGENCY: RTL sent, waiting for landing')
            node.set_state('EMERGENCY', f'{reason} — RTL sent, returning home')
            async for a in drone.telemetry.in_air():
                if not a:
                    break
            node.set_state('DONE', f'{reason} — emergency RTL, landed')
            return
        except Exception as e:                   # noqa: BLE001
            log.error(f'EMERGENCY RTL attempt {attempt}/5 failed: {e!r}')
            await asyncio.sleep(2.0)
    log.fatal('EMERGENCY: could not send RTL — TAKE MANUAL CONTROL / RTL FROM THE GCS NOW')


async def run_supervised(node, max_ground_restarts=3):
    log = node.get_logger()
    for attempt in range(max_ground_restarts + 1):
        mission = Mission(node, port=50051 + 2 * attempt)
        try:
            await mission.run()
            return
        except asyncio.CancelledError:
            raise
        except Exception as e:                   # noqa: BLE001
            t = mission.tel()
            on_ground = not mission.took_off and not t['in_air']
            if on_ground and attempt < max_ground_restarts and not mission.manual:
                log.error(f'Mission/link failed ON THE GROUND ({e!r}) — restarting the MAVSDK '
                          f'connection ({attempt + 1}/{max_ground_restarts})')
                node.set_state('RECONNECT', f'link failed on the ground — restart {attempt + 1}')
                for task in mission.streams:
                    task.cancel()
                stop_server(mission.drone, log)
                await asyncio.sleep(2.0)
                continue
            log.fatal(f'Mission crashed: {e!r}')
            await emergency_rtl(node, mission, f'mission crashed: {e}')
            return


def main():
    # show mavsdk_server's own log (MAVSDK pipes it into this Python logger)
    logging.basicConfig(level=logging.WARNING, format='[mavsdk_server] %(levelname)s %(message)s')
    # WARNING+: hides the 'heartbeats timed out' INFO spam a slow sim produces
    logging.getLogger('mavsdk_server').setLevel(logging.WARNING)
    rclpy.init()
    node = MissionNode()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        asyncio.run(run_supervised(node))
    except KeyboardInterrupt:
        pass
    finally:
        ex.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
