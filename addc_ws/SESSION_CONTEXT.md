# ADDC 2026 sim — session context (2026-12-06)

Repo: `AfrinSAnish/ADDC_2026` (WSL: `~/ADDC_2026`), workspace `addc_ws/`.
All work is on branch **`fix/sim-safety-and-params`** (pushed; `main` untouched, no PR yet).
PR link: https://github.com/AfrinSAnish/ADDC_2026/pull/new/fix/sim-safety-and-params

Stack on the laptop (unchanged, no reinstalls needed): Ubuntu 24.04 (WSL2) · ROS 2 Jazzy ·
Gazebo Harmonic 8.15 · ArduPilot master (4.8.0-dev, Oct 2026) · MAVProxy 1.8.75 ·
MAVSDK-Python 3.17.2 · system OpenCV 4.6 (ROS nodes use it; the opencv 5.0 in `~/venv-ardupilot` is separate).

Competition: **SAE ISS ADDC 2026** (QR intelligence cache, 1 drone, 5 min). The NIDAR rulebook
was checked too but is a different competition.

---

## 1. Bugs found and fixed

| # | Problem | Fix |
|---|---|---|
| 1 | Pilot switching to **LOITER** not detected (MAVSDK reports it as `HOLD`) | `HOLD` added to manual modes; every mode change logged |
| 2 | Battery ≤1 % rescaled to ×100 (0.8 % read as 80 %) | rescale removed (MAVSDK ≥2 reports 0–100) |
| 3 | **Custom speed silently ignored** — ArduPilot master renamed `WPNAV_SPEED` (cm/s) → `WP_SPD` (m/s) | node tries `WP_SPD`, falls back to `WPNAV_SPEED` (old firmware); written on the ground before START |
| 4 | Most of `sim_params.parm` ignored (renamed params) | uses `WP_SPD*`, `WP_ACC`, `LAND_SPD_MS`, `RTL_ALT_M`, `RTL_ALT_FINAL_M`, `RTL_SPEED_MS` |
| 5 | `BATT_FS_LOW_ACT` could never fire | `BATT_LOW_VOLT 10.5` |
| 6 | `mission_time_limit_s` was 1500 | back to **300** (rulebook 5 min) |
| 7 | Planner time estimate hard-coded 5 m/s | uses `cruise_speed` |
| 8 | mavsdk_server death = mission_node dies, drone hovers | link-loss detection + **emergency RTL** via a fresh mavsdk_server |
| 9 | Gazebo with GUI starts **paused** (black camera, SITL "Accels inconsistent") | launch auto-unpauses after 12 s |
| 10 | GCS tab spinner never stops (endless MJPEG) | stream attached after page load |
| 11 | Mission timer used **wall clock** → slow sim hit "time limit" after ~1 sim-minute | mission clock = ROS time (`use_sim_time` in sim, wall time on real drone) |
| 12 | Sim had **no battery** (GCS "—") | `BATT_MONITOR 4`, `BATT_CAPACITY 3300`, `SIM_BATT_CAP_AH 3.3`; GCS shows voltage too |
| 13 | Fence re-upload after a boundary change silently lost | logged, 20 s timeout, retried |
| 14 | Waypoint outside new boundary → ArduPilot rejects goto → mission crashed | out-of-fence waypoints skipped; rejected goto = skip |
| 15 | **mavsdk_server SIGABRT at TAKEOFF** (~1 in 4 runs) | see section 4 |

## 2. Features added (rulebook gaps)

- **Sim drone = iris + our Logitech C270**: 1280×720, 48.5° HFOV (rendered at 15 Hz in sim),
  total mass 2.0 kg (ballast link). `camera_hfov_deg 48.5`, `image_aspect 0.5625`.
  Lanes now 4.7 m apart (16 waypoints, 302 m in the default box).
- **White-sheet locator** (qr_detector): if the code is too small to read, find a white A3/square
  sheet of the size expected at the current altitude with printed content; brightness threshold
  is relative to the ground. Drone descends to read it; **no code → spot marked as a miss,
  climb back, resume the lawnmower at the same waypoint.**
- **Staged descent**: 7 m → ~4.75 m (re-acquire, wider view) → 2.5 m → 1.8 m.
  Gives up only if nothing visible at the intermediate height. `scan_timeout_s 15`, `scan_give_up_s 6`.
- Target ranking: QR (z=1.0) > ArUco cache (0.6) > sheet (0.3). Cache may be QR **or** ArUco
  (`aruco_gives_digits: true` if digits are encoded in the ArUco ID).
- **Camera precision landing**: pad ArUco **id 0** (DICT_4X4_50, 0.6 m on 0.8 m white, on a
  2 m orange pad). Fly home at search height, centre at 7 / 4 / 2.5 m, then LAND; GPS landing
  if pad not seen. Generate: `tools/generate_markers.py --pad-id 0`.
- **Polygon geofence uploaded to ArduPilot** (backstop if mission_node dies), `FENCE_TYPE` polygon
  bit set. Refuses to upload if the launch point is outside the polygon → set `fence_boundary`
  to the full flight area if the launch zone is outside the search area.
- **New sim world** `qr_search_world_qr_only.sdf`: cache with only the QR (rulebook 4.4.1) +
  a decoy A3 checkerboard sheet. Launch arg `world:=`.
- Manual takeover also detected during RETURN/LAND; ABORT while returning is acknowledged.
- mavsdk_server log visible (WARNING+); battery printed in the final DONE line.

## 3. Test results (Gazebo + ArduPilot SITL, headless)

| Test | Result |
|---|---|
| Default world, 5 and 8 m/s | QR 48, RTL, landed; params read back from SITL |
| LOITER mid-search | state MANUAL within 1 s |
| SIGKILL mavsdk_server mid-search | detected 0.3 s, RTL 6 s later, landed |
| QR-only world + decoy | decoy → descend → miss → resume → QR 48 → pad landing 0.14 m |
| Default world, pad landing | 0.016 / 0.041 / 0.065 m from pad centre |
| Tilted pentagon boundary from GCS | re-plan 14 wps / 222 m, 5-corner fence; QR 48 in 112 s sim time; landed 0.07 m |
| Detector offline (rendered + synthetic C270 frames, 7 m & 10 m) | QR sheet + decoy found, blank sheet rejected |

The laptop runs the sim at **0.2–0.57× real time** (camera rendered in software). Expect
"heartbeats timed out" from MAVSDK in the sim — heartbeats come in sim time. Not a real-drone issue.

## 4. The takeoff crash (root cause)

Crash dumps (`C:\Users\afrin\AppData\Local\Temp\wsl-crashes\*mavsdk_server-6.dmp`) all show
**SIGABRT in `mavsdk::mavsdk_server::LazyPlugin<mavsdk::Action>::maybe_plugin()`** called from
`SetTakeoffAltitude`. mavsdk_server 3.17.2 creates the Action plugin lazily on the first action
call; when that happens while the link is flapping it aborts. Our first action call was at TAKEOFF.

Fix: (1) warm up the Action plugin right after connecting (`get_takeoff_altitude()`), on the
ground; (2) supervisor: a crash **on the ground** restarts the MAVSDK connection (fresh server on a
new port, up to 3×, START and mission clock kept); a crash **in the air** → emergency RTL.

Verification after the fix (5 SITL missions): **0 new mavsdk_server crash dumps** (was ~1 in 4).
Two more bugs surfaced and were fixed in that round:
- **START before ArduPilot could arm** ("GPS still configuring", "Accels inconsistent") → WAIT_READY
  now also waits for MAVSDK `is_armable`; the GCS state says what it is waiting for.
- **False "pilot took over" on the ground**: STABILIZE (default ground mode) was read as a manual
  takeover while arming → a manual mode only counts after we have had GUIDED once.

## 4b. ArduPilot failsafe hand-over (safety fix)

If ArduPilot switches to RTL/LAND by itself (battery, fence, GCS-link failsafe) during the mission,
mission_node now stops commanding (state **FAILSAFE**) instead of overriding it with its next goto.
Tested: SIM_BATT_VOLTAGE sagged to 10.2 V (< BATT_LOW_VOLT 10.5) → ArduPilot RTL → FAILSAFE →
landed 0.01 m from home.

Battery in the sim: monitor reads 12.6 V / 100 % but **cannot drain** — ArduPilot's JSON (Gazebo)
backend gets 0 A current from ardupilot_gazebo. Test battery failsafes by setting SIM_BATT_VOLTAGE.

## 4c. Final verification (latest code)

| Test | Result |
|---|---|
| Battery failsafe | ArduPilot RTL, node FAILSAFE, landed 0.01 m |
| QR-only + decoy, normal | armed first time, miss → resume → QR 48 in 91 s sim → landed 0.027 m |
| Soak run 1 (before the last two fixes) | QR 48 in 88 s, landed 0.09 m |

## 4c-2. Random "can't arm" runs — WSL clock jumping (fixed)

MAVProxy logged "Warning, time moved backwards" (pymavlink: host wall clock went backwards) and
ArduPilot re-initialised its EKF / lost GPS right after START → arm refused. Cause: two services
setting the WSL clock (WSL's host sync + Ubuntu's `systemd-timesyncd`). Fix applied on the laptop:
`sudo systemctl disable --now systemd-timesyncd` (undo: `sudo systemctl enable --now systemd-timesyncd`).
After the fix: 0 clock jumps, arming first try.

Ground-restart bug also fixed: the new mavsdk_server could not bind UDP 14540 because the old one
had not exited yet ("bind error: Address in use") and connect waited forever. Now the old process
is killed AND waited for, and connect times out after 60 s (supervisor retries).

Re-verified (stable clock): LOITER → MANUAL; mavsdk_server SIGKILL mid-search → emergency RTL,
landed 0.009 m; QR-only mission → QR 48 in 91 s, landed 0.03 m; 0 unexpected crash dumps.

## 4d. Why the sim runs slower than real time

Gazebo renders the camera on the **CPU** (`~/.gz/rendering/ogre2.log`: `Device Name: llvmpipe`),
although the WSL GPU device exists (`/dev/dxg`). Lockstep keeps results correct, only slower
(0.2–0.57×). Left as is by choice. Possible speed-up later: `GALLIUM_DRIVER=d3d12` so Mesa uses the
GPU (untested), or a lower sim camera resolution for logic-only tests.

## 5. How to run

```bash
# Terminal 1 (sim + GCS)   — world optional
~/addc_scripts/gui_sim.sh qr_search_world_qr_only.sdf
# Terminal 2 (SITL)
~/addc_scripts/gui_sitl.sh
# Browser: http://localhost:8000 → wait for WAIT_START → START MISSION
```
Headless test harness used in this session: `~/regress.sh full|boundary|loiter|kill world:=...`,
`~/show.sh <mode>`; logs in `~/addc_test_logs/`.

GCS buttons: **SEND BOUNDARY** re-plans + re-uploads the fence; **Reset QR detector** clears the
accepted digits so a new code can be accepted; **ABORT → RTL** returns home.

## 6. Before flying the real drone

- `system_address` → serial (e.g. `serial:///dev/ttyACM0:57600`); real camera node publishing
  `/drone/camera/image_raw`; check centring direction on the bench (`on_offset` sign).
- Check Pixhawk firmware version — stable 4.6 uses the OLD cm param names; set params in
  Mission Planner, don't load `sim_params.parm` onto the Pixhawk.
- Failsafes: `FS_GCS_ENABLE 1` + `MAV_GCS_SYSID 245` (stable 4.6: `SYSID_MYGCS`) so losing the
  companion link triggers RTL; RC failsafe `FS_THR_ENABLE`; battery capacity/voltages.
- Print the pad marker (ArUco id 0, 0.6 m); set `fence_boundary` if launch is outside the search area.
- Hardware rules: ≤2 kg, ≤1.2 m, 2.4 GHz radio, no metal props, prop guards.

## 6b. Laptop housekeeping done this session

- RAM: **16 GB** installed (1 × 16 GB DDR5-5600 SO-DIMM, 1 slot empty, max 64 GB; 14.8 GB usable,
  ~1.2 GB reserved by the AMD Radeon iGPU). Upgrade = add 1 × 16 GB DDR5-5600 SO-DIMM → 32 GB dual-channel.
- Freed on C:: Recycle Bin 9.1 GB, npm/pip/temp caches, old Android SDK bits 3.8 GB (NDK 29,
  build-tools 34, android-34, preview platforms, old sources, cmake 4.0.2), Python 3.13 (both installs; 3.14 kept).
- WSL: deleted `~/PX4-Autopilot` (re-clone if needed), PX4-only apt packages (ARM toolchain etc., 2.7 GB),
  PX4-only pip packages, apt + pip caches. WSL disk usage 22 GB → 13 GB; vhdx set sparse.
  Full compaction of `ext4.vhdx` still needs an admin `diskpart compact vdisk`.
- Not done (needs admin): NI Error Reporting startup entry, empty `C:\Program Files\GNU Octave` folder.

## 7. Open items

- Custom airframe SDF (`addc_sdf_fixed.zip`) not used: valid XML but no thrust plugins and 471
  links. Decision: keep iris physics + our camera/mass.
- Sheet locator & pad landing need real-camera testing (grass, sunlight).
- MAVSDK 4.x exists; not upgraded (3.17.2 works; 3.17.4 would be a safe patch bump).
