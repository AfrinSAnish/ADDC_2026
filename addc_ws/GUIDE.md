# ADDC 2026-27 Gazebo sim — step-by-step

Stack: Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic · ArduPilot SITL + ardupilot_gazebo · MAVSDK-Python.

## 0. Copy into your workspace (5 min)
```bash
cp -r ~/addc_ws ~/addc_ws_backup            # backup first!
unzip addc_ws.zip -d ~                       # overwrites src/* files with the same names
sudo apt install -y libzbar0 ros-jazzy-rosbridge-server ros-jazzy-web-video-server \
     ros-jazzy-ros-gz ros-jazzy-cv-bridge
pip install --break-system-packages mavsdk pyzbar
cd ~/addc_ws && python3 tools/generate_markers.py --digits 48 --aruco-id 7
colcon build --symlink-install && source install/setup.bash
```
`ARDUPILOT_GAZEBO_DIR` defaults to `~/ardupilot_gazebo` (models + build/ plugin). Export it if yours lives elsewhere.

## 1. Perception offline (5 min) — no sim needed
```bash
python3 tools/test_qr_image.py src/description/models/qr_cache/materials/textures/qr.png --simulate 0.42 2.5
python3 tools/test_qr_image.py --cam 0       # webcam + printed QR (q to quit)
```

## 2. Gazebo + SITL smoke test (15 min)
Terminal 1:
```bash
ros2 launch bringup sim_bringup.launch.py mission:=false
```
Terminal 2 (wait until the drone is visible in Gazebo):
```bash
~/addc_ws/tools/run_sitl.sh          # ARDUPILOT_DIR=~/ardupilot by default
```
Wait for "EKF3 IMU0 is using GPS" in MAVProxy. Terminal 3:
```bash
ros2 topic hz /drone/camera/image_raw          # ~20 Hz
python3 ~/addc_ws/tools/mavsdk_check.py        # CONNECTED + position
python3 ~/addc_ws/tools/mavsdk_check.py --fly  # arm, 3 m hop, land
```
Open http://localhost:8000 → camera stream + telemetry (telemetry fills in once mission_node runs).

## 3. Full mission (20 min)
Terminal 1: `ros2 launch bringup sim_bringup.launch.py` (Ctrl-C the previous one first; keep SITL running or restart it).
In the browser press **START MISSION** (or `ros2 topic pub --once /drone/mission_start std_msgs/msg/Empty`).

Expected: TAKEOFF 7 m → SEARCH lawnmower → target seen → CENTER → SCAN at 2.5 m → QR **48** shown big → climb → RETURN → lands on the orange pad → DONE. ~60–90 s in this arena.

## 4. Test the failure paths (20 min)
| Test | How | Expected |
|---|---|---|
| Different cache spot | edit `<pose>` of intelligence_cache in the world, rebuild | still found |
| No QR | move cache outside boundary | 2 passes, then RTL "QR not found" |
| Time limit | set `mission_time_limit_s: 60` | RTL at 15 s… (60-45) |
| Abort | press ABORT | RTL immediately |
| Pilot takeover | `mode loiter` in MAVProxy | state MANUAL, node stops commanding |
| Boundary from GCS | paste corners, SEND BOUNDARY | planner re-plans |

## 5. Tuning knobs (mission_params.yaml)
- `search_alt` / `scan_alt`: QR must be ≥ ~80 px to decode reliably on a real camera. px ≈ 1280·QR_m / (2·h·tan(HFOV/2)).
- `camera_hfov_deg` + `image_aspect` must match the model camera AND the real camera.
- `sighting_min_count`: raise if false detections break the search.
- `rtl_reserve_s`: time needed to fly home + land from the far corner.

## 6. Rulebook-faithful test (QR only, no ArUco helper)
```bash
ros2 launch bringup sim_bringup.launch.py world:=qr_search_world_qr_only.sdf
```
Cache carries ONLY the QR (rulebook 4.4.1) and a decoy A3 sheet lies on the 3rd search lane.
Expected: decoy spotted as `sheet` -> descend -> "No QR/ArUco visible ... not the cache" ->
"resuming search" -> real cache -> QR 48 -> RETURN -> LAND (centres on the pad ArUco id 0) -> DONE.

- **Sheet locator**: when the code is too small to read, the detector finds a white A3/square sheet
  of the size expected for the current altitude that has printed content, and the drone goes down
  to read it. Misses are remembered and skipped.
- **Precision landing**: put ArUco id 0 (DICT_4X4_50, `tools/generate_markers.py --pad-id 0`,
  print at 0.6 m) on the home pad. No marker seen -> plain GPS landing.
- **Geofence**: the boundary is also uploaded to ArduPilot as its polygon fence (backstop if
  mission_node dies). If the launch zone is OUTSIDE the search area, set `fence_boundary` to the
  full flight boundary or ArduPilot will refuse to arm (the node refuses to upload in that case).
- **Slow sim** (real_time_factor < 0.5): MAVSDK logs "heartbeats timed out" and can drop the link;
  this is a sim artifact (heartbeats arrive in sim time). Close other apps / use headless:=true.

## Troubleshooting
- **No image / black image**: Sensors plugin needs a GPU (ogre2). Try `export LIBGL_ALWAYS_SOFTWARE=1` on VMs.
- **`model://iris_with_ardupilot` not found**: GZ_SIM_RESOURCE_PATH must include `~/ardupilot_gazebo/models`.
- **SITL "waiting for connection"**: Gazebo must be running *first* and unpaused (launch uses `-r`).
- **MAVSDK never connects**: older MAVSDK uses `udp://:14540` instead of `udpin://0.0.0.0:14540` (param `system_address`). Don't let QGC/Mission Planner listen on 14540.
- **Arm fails**: read the PreArm message in the MAVProxy console. `mode guided` then retry.
- **Camera offsets steer the wrong way** (drone walks away from the cache while centring): your camera mount differs — flip the sign of `right` or `fwd` in `mission_node.on_offset`.
- **Cache appears on the wrong side of home**: Gazebo/ArduPilot axis mismatch — only affects where you place the cache, not the logic.
