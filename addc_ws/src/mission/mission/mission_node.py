#!/usr/bin/env python3
"""
mission_node  —  ADDC 2026-27 autonomy state machine + the ONLY MAVLink client (MAVSDK, ArduPilot).

Flow:
  WAIT_READY -> WAIT_START -> TAKEOFF -> SEARCH (lawnmower) -> CENTER (over cache)
  -> SCAN (descend, wait for QR) -> RETURN (RTL, ArduPilot lands at home) -> DONE

ROS interface
  Subscribes:
    /drone/path_waypoints   geometry_msgs/PoseArray   (lat, lon, rel_alt) from path_planner
    /drone/target_offset    geometry_msgs/PointStamped from qr_detector (normalised image offset)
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
        }
        b = self.p['boundary']
        self.boundary = [(b[i], b[i + 1]) for i in range(0, len(b) - 1, 2)] if len(b) >= 6 else []

        # shared state (written by ROS callbacks + MAVSDK tasks, read by mission loop)
        self.lock = threading.Lock()
        self.tel = {'lat': None, 'lon': None, 'abs_alt': None, 'rel_alt': 0.0, 'heading': 0.0,
                    'armed': False, 'in_air': False, 'mode': 'UNKNOWN', 'batt_pct': None,
                    'batt_v': None, 'gps_ok': False, 'home_ok': False, 'last_pos_t': 0.0}
        self.waypoints = []
        self.qr = None
        self.sightings = deque(maxlen=8)    # (t, lat, lon, kind)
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

    def on_abort(self, _):
        self.get_logger().warn('ABORT received from GCS')
        self.abort_evt.set()

    def on_offset(self, msg):
        """Convert the image offset into a lat/lon estimate of the target using current pose."""
        with self.lock:
            lat, lon, alt, hdg = self.tel['lat'], self.tel['lon'], self.tel['rel_alt'], self.tel['heading']
        if lat is None or alt < 0.8:
            return
        half_w = alt * math.tan(self.p['hfov'] / 2.0)
        half_h = half_w * self.p['aspect']
        right = msg.point.x * half_w            # image right  = body right
        fwd = -msg.point.y * half_h             # image up     = body forward
        h = math.radians(hdg)
        north = fwd * math.cos(h) - right * math.sin(h)
        east = fwd * math.sin(h) + right * math.cos(h)
        tlat, tlon = move(lat, lon, north, east)
        with self.lock:
            self.sightings.append((time.monotonic(), tlat, tlon, msg.point.z,
                                   math.hypot(msg.point.x, msg.point.y)))

    # ---------------- helpers used by the mission loop
    def target_estimate(self, max_age=2.0, min_count=1):
        now = time.monotonic()
        with self.lock:
            recent = [s for s in self.sightings if now - s[0] < max_age]
        if len(recent) < min_count:
            return None
        # prefer QR sightings over ArUco
        qr = [s for s in recent if s[3] > 0.5]
        use = qr if qr else recent
        lat = sum(s[1] for s in use) / len(use)
        lon = sum(s[2] for s in use) / len(use)
        err = use[-1][4]
        return lat, lon, err

    def set_state(self, s, note=''):
        self.state, self.note = s, note
        self.pub_state.publish(String(data=s))
        self.get_logger().info(f'STATE -> {s} {note}')

    def elapsed(self):
        return 0.0 if self.t_start is None else time.monotonic() - self.t_start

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
            'gps_ok': t['gps_ok'], 'elapsed': round(el, 1),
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
    def __init__(self, node: MissionNode):
        self.n = node
        self.p = node.p
        self.log = node.get_logger()
        self.drone = System()
        self.home_amsl = None
        self.rtl_reason = None          # set by safety monitor
        self.manual = False
        self.streams = []               # telemetry tasks; if they end, mavsdk_server is gone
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
            if self.n.state in ('TAKEOFF', 'SEARCH', 'CENTER', 'SCAN') and m in MANUAL_MODES:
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

    def tel(self):
        with self.n.lock:
            return dict(self.n.tel)

    # ---------- safety monitor
    async def safety_monitor(self):
        while True:
            await asyncio.sleep(0.5)
            if not self.link_dead and any(t.done() for t in self.streams):
                self.link_dead = True
                self.log.error('SAFETY: MAVSDK telemetry streams ended (mavsdk_server died?)')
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
                    poly = list(self.n.boundary)
                if poly and not inside_polygon(t['lat'], t['lon'], poly, self.p['fence_margin']):
                    reason = 'outside boundary'
            if reason and self.rtl_reason is None:
                self.rtl_reason = reason
                self.log.error(f'SAFETY: {reason} -> RTL')

    def must_stop(self):
        return self.rtl_reason is not None or self.manual or self.link_dead

    def check_link(self):
        if self.link_dead:
            raise RuntimeError('MAVSDK link lost')

    # ---------- primitive moves
    async def goto(self, lat, lon, rel_alt, accept=None, timeout=None, stop_on_sighting=False):
        """Send a GUIDED goto and wait until reached. Returns 'reached'|'sighting'|'timeout'|'stop'."""
        accept = accept or self.p['accept_radius']
        timeout = timeout or self.p['wp_timeout']
        await self.drone.action.goto_location(lat, lon, self.home_amsl + rel_alt, float('nan'))
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.must_stop():
                return 'stop'
            if stop_on_sighting and self.n.target_estimate(1.0, self.p['sighting_min']):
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
        async for cs in self.drone.core.connection_state():
            if cs.is_connected:
                break
        self.log.info('Vehicle connected')
        self.streams = [asyncio.ensure_future(coro()) for coro in (
            self._position, self._heading, self._armed, self._in_air,
            self._mode, self._battery, self._health)]
        asyncio.ensure_future(self.safety_monitor())

    async def wait_ready(self):
        self.n.set_state('WAIT_READY', 'waiting for GPS + home + waypoints')
        while True:
            t = self.tel()
            with self.n.lock:
                have_wps = len(self.n.waypoints) > 0
            if t['gps_ok'] and t['abs_alt'] is not None and have_wps:
                break
            self.check_link()
            await asyncio.sleep(0.5)
        t = self.tel()
        self.home_amsl = t['abs_alt'] - t['rel_alt']   # ground level at start-up = home
        self.log.info(f'Ready. Home AMSL = {self.home_amsl:.1f} m')

    async def wait_start(self):
        self.n.set_state('WAIT_START', 'press START on the GCS (or ros2 topic pub --once /drone/mission_start std_msgs/msg/Empty)')
        while not (self.p['auto_start'] or self.n.start_evt.is_set()):
            self.check_link()
            await asyncio.sleep(0.2)
        self.n.qr = None
        self.n.pub_qr_reset.publish(Empty())     # re-arm the QR detector for this run
        await asyncio.sleep(0.5)
        self.n.t_start = time.monotonic()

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
        if self.p['speed'] > 0:
            await self.set_cruise_speed(self.p['speed'])
        for attempt in range(3):
            try:
                await self.drone.action.arm()
                break
            except ActionError as e:
                self.log.warn(f'Arm failed ({e}), retry {attempt + 1}/3')
                await asyncio.sleep(1.0)
        else:
            raise RuntimeError('Could not arm — check pre-arm messages in MAVProxy')
        await self.drone.action.takeoff()
        t0 = time.monotonic()
        while self.tel()['rel_alt'] < 0.9 * self.p['search_alt']:
            if self.must_stop():
                return False
            if time.monotonic() - t0 > self.p['takeoff_timeout']:
                self.log.warn('Takeoff slow — continuing anyway')
                break
            await asyncio.sleep(0.2)
        return True

    async def search(self):
        """Fly the lawnmower; return target (lat, lon) once seen, or None."""
        with self.n.lock:
            wps = list(self.n.waypoints)
        t = self.tel()
        # start from whichever end of the pattern is closer
        if dist_m(t['lat'], t['lon'], *wps[-1]) < dist_m(t['lat'], t['lon'], *wps[0]):
            wps.reverse()
        for i, (lat, lon) in enumerate(wps):
            self.n.wp_idx = i + 1
            self.n.set_state('SEARCH', f'waypoint {i + 1}/{len(wps)}')
            res = await self.goto(lat, lon, self.p['search_alt'], stop_on_sighting=True)
            if res == 'stop':
                return None
            if res == 'sighting':
                est = self.n.target_estimate(1.5, 1)
                if est or self.n.qr:
                    self.log.info('Target sighted during search')
                    return est
            if res == 'timeout':
                self.log.warn(f'Waypoint {i + 1} timed out, skipping')
        self.log.warn('Search pattern finished, target not found')
        return None

    async def center_over(self, est, alt):
        """Iteratively move above the target estimate until it is near image centre."""
        lat, lon = est[0], est[1]
        for k in range(self.p['center_max_iter']):
            if self.must_stop() or self.n.qr:
                return lat, lon
            self.n.set_state('CENTER', f'iter {k + 1} @ {alt:.1f} m')
            await self.goto(lat, lon, alt, accept=0.4, timeout=10.0)
            await asyncio.sleep(0.8)                  # let detections settle
            new = self.n.target_estimate(1.0, 1)
            if new is None:
                self.log.warn('Target lost while centering — holding at last estimate')
                continue
            lat, lon, err = new
            if err < self.p['center_tol']:
                return lat, lon
        return lat, lon

    async def scan(self, est):
        lat, lon = await self.center_over(est, self.p['search_alt'])
        for alt in (self.p['scan_alt'], self.p['scan_alt_low']):
            if self.n.qr or self.must_stop():
                break
            self.n.set_state('SCAN', f'descending to {alt:.1f} m')
            await self.goto(lat, lon, alt, accept=0.5, timeout=12.0)
            lat, lon = await self.center_over((lat, lon), alt)
            t0 = time.monotonic()
            while time.monotonic() - t0 < self.p['scan_timeout'] and not self.n.qr:
                if self.must_stop():
                    break
                new = self.n.target_estimate(1.0, 1)
                if new and new[2] > self.p['center_tol'] * 2:   # drifted off -> re-centre
                    lat, lon = new[0], new[1]
                    await self.drone.action.goto_location(lat, lon, self.home_amsl + alt, float('nan'))
                await asyncio.sleep(0.3)
        return self.n.qr

    async def return_home(self, why):
        self.n.set_state('RETURN', why)
        try:
            await self.drone.action.return_to_launch()
        except ActionError as e:
            self.log.error(f'RTL command failed: {e} — sending LAND')
            await self.drone.action.land()
        while True:
            t = self.tel()
            if not t['in_air'] and not t['armed']:
                break
            self.check_link()
            await asyncio.sleep(0.5)
        self.n.set_state('DONE', f'landed. QR = {self.n.qr}  time = {self.n.elapsed():.0f}s')

    async def run(self):
        await self.connect()
        await self.wait_ready()
        await self.wait_start()
        if not await self.takeoff():
            return await self.return_home(self.rtl_reason or 'takeoff aborted')
        target = await self.search()
        if target and not self.must_stop():
            await self.scan(target)
        elif self.n.qr is None and not self.must_stop():
            # last resort: second pass of the pattern
            self.log.warn('Second search pass')
            target = await self.search()
            if target and not self.must_stop():
                await self.scan(target)
        if self.manual:
            self.n.set_state('MANUAL', 'pilot took over — automation stopped')
            return
        self.check_link()
        why = f'QR={self.n.qr}' if self.n.qr else (self.rtl_reason or 'QR not found')
        await self.drone.action.goto_location(*self._here(), self.home_amsl + self.p['search_alt'],
                                              float('nan'))   # climb before RTL
        await asyncio.sleep(2.0)
        await self.return_home(why)

    def _here(self):
        t = self.tel()
        return t['lat'], t['lon']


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
    try:
        mission.drone._stop_mavsdk_server()
    except Exception:                            # noqa: BLE001
        pass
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
            if not await _first(drone.telemetry.in_air(), 5):
                node.set_state('DONE', f'{reason} — vehicle on the ground, nothing to do')
                return
            mode = await _first(drone.telemetry.flight_mode(), 5)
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


async def run_supervised(node):
    mission = Mission(node)
    try:
        await mission.run()
    except asyncio.CancelledError:
        raise
    except Exception as e:                       # noqa: BLE001
        node.get_logger().fatal(f'Mission crashed: {e!r}')
        await emergency_rtl(node, mission, f'mission crashed: {e}')


def main():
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
