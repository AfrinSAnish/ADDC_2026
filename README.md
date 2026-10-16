```markdown
# ADDC

## Detailed Node Breakdown & Communication Spec

### 1. Sensor Bridge Node (ros_gz_bridge)
* **Role:** System-level translation node connecting Gazebo's internal physics/rendering engine to the ROS 2 graph[cite: 1].
* **Receives Data From:** Gazebo simulation engine[cite: 1].
* **How it Receives:** Internal Gazebo Transport C++ API (`gz.msgs.Image`)[cite: 1].
* **Sends Data To:** QR Detection Node and Custom GCS Dashboard[cite: 1].
* **How it Sends (Publishes):**
  * **Topic:** `/drone/camera/image_raw`[cite: 1]
  * **Message Type:** `sensor_msgs/msg/Image`[cite: 1]
  * **Protocol:** ROS 2 DDS[cite: 1]

### 2. GPS & Telemetry Node (telemetry_node)
* **Role:** Flight controller telemetry & GPS bridge functionality now unified directly into the `mission_node` via MAVSDK to prevent port binding conflicts on UDP port 14540.
* **Receives Data From:** ArduPilot SITL (and later physical Pixhawk 6X) via MAVLink.
* **How it Receives:** MAVLink binary telemetry packets via UDP Port 14540 using the MAVSDK-Python asynchronous client library[cite: 1].
* **Sends Data From / To:** Custom GCS Dashboard and optional logging systems[cite: 1].
* **How it Sends (Publishes):**
  * **Topics:** `/drone/gps/fix` (`sensor_msgs/msg/NavSatFix`), `/drone/battery` (`sensor_msgs/msg/BatteryState`)[cite: 1]
  * **Protocol:** ROS 2 DDS[cite: 1]

### 3. QR Code Detection Node (qr_detector_node)
* **Role:** Continuously analyzes incoming video frames to locate, decode, and extract the target A3 QR code payload[cite: 1].
* **Receives Data From:** Sensor Bridge Node[cite: 1].
* **How it Receives:** Subscribes to the `/drone/camera/image_raw` ROS 2 topic via DDS[cite: 1].
* **Sends Data To:** Mission Node and Custom GCS Dashboard[cite: 1].
* **How it Sends (Publishes):**
  * **Topic:** `/drone/qr_payload`[cite: 1]
  * **Message Type:** `std_msgs/msg/String` (contains the decoded 2-digit number string)[cite: 1]
  * **Protocol:** ROS 2 DDS[cite: 1]

### 4. Path Planning Node (path_planner_node)
* **Role:** Calculates optimal search patterns (e.g., grid/lawnmower coverage) over the defined mission area[cite: 1].
* **Receives Data From:** Mission state parameters or bounding box constraints[cite: 1].
* **Sends Data To:** Mission Node[cite: 1].
* **How it Sends (Publishes):**
  * **Topic:** `/drone/path_waypoints`[cite: 1]
  * **Message Type:** Custom waypoint array or `geometry_msgs/msg/PoseArray`[cite: 1]
  * **Protocol:** ROS 2 DDS[cite: 1]

### 5. Mission Node & Autonomy State Machine (mission_node)
* **Role:** Unified autonomy state machine and MAVSDK client that manages the high-level mission lifecycle (Arming → Takeoff → Execute Search Waypoints → Wait for QR payload confirmation → Land) while concurrently pulling and publishing flight telemetry topics.
* **Receives Data From:** Path Planner (`/drone/path_waypoints`), QR Detection Node (`/drone/qr_payload`), and ArduPilot SITL[cite: 1].
* **Sends Data To:** ArduPilot SITL Flight Controller and Custom GCS Dashboard[cite: 1].
* **How it Sends (Controls):** Executes direct asynchronous method calls (`await drone.action.takeoff()`, `await drone.action.goto_location()`) and streams telemetry over UDP Port 14540 using MAVSDK, while publishing `/drone/gps/fix` and `/drone/battery` via ROS 2 DDS.

### 6. Custom GCS Dashboard (gcs_gui_node)
* **Role:** Graphical User Interface for real-time mission monitoring[cite: 1].
* **Receives Data From:** Bridge Node (camera feed), Mission/Telemetry Node (GPS/Battery via ROS 2 topics), and QR Detection Node (2-digit payload)[cite: 1].
* **How it Receives:** Subscribes to respective ROS 2 topics (`/drone/camera/image_raw`, `/drone/gps/fix`, `/drone/battery`, `/drone/qr_payload`) within a PyQt6 event loop thread[cite: 1].

---

## Expanded Repository File Structure

Here is the complete, expanded file structure mapping out every package, configuration file, and script for your simulation workspace:

```text
addc_ws/
├── src/
│   ├── description/             # Robot SDF, 3D meshes, and simulation worlds
│   │   ├── launch/
│   │   │   └── spawn_drone.launch.py
│   │   ├── models/
│   │   │   └── custom_drone/
│   │   │       ├── model.sdf
│   │   │       └── model.config
│   │   ├── worlds/
│   │   │   └── qr_search_world.sdf      # World containing the terrain & A3 QR target
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   │
│   ├── perception/              # Computer vision package
│   │   ├── perception/
│   │   │   ├── __init__.py
│   │   │   └── qr_detector_node.py    # Subscribes to camera topic, runs OpenCV + pyzbar
│   │   ├── resource/
│   │   ├── test/
│   │   ├── package.xml
│   │   └── setup.py
│   │
│   ├── path_planner/            # Search pattern generation package
│   │   ├── path_planner/
│   │   │   ├── __init__.py
│   │   │   └── path_planner_node.py   # Computes grid/lawnmower search coordinates
│   │   ├── package.xml
│   │   └── setup.py
│   │
│   ├── telemetry/               # Vestigial placeholder package (functionality unified into mission)
│   │   ├── telemetry/
│   │   │   └── __init__.py
│   │   ├── package.xml
│   │   └── setup.py
│   │
│   ├── mission/                 # Autonomy state machine & unified MAVSDK client/telemetry node
│   │   ├── mission/
│   │   │   ├── __init__.py
│   │   │   └── mission_node.py        # Orchestrates flight actions & publishes /gps/fix and /battery via MAVSDK
│   │   ├── package.xml
│   │   └── setup.py
│   │
│   ├── gcs/                     # Custom Ground Control Station GUI
│   │   ├── drone_gcs/
│   │   │   ├── __init__.py
│   │   │   └── gcs_app.py             # PyQt6 window rendering live video, telemetry, QR payload
│   │   ├── package.xml
│   │   └── setup.py
│   │
│   └── bringup/                 # Master workspace orchestration package
│       ├── config/
│       │   └── bridge_config.yaml     # Maps Gazebo transport topics to ROS 2 topics
│       ├── launch/
│       │   └── sim_bringup.launch.py  # Master script starting sim, bridge, and all nodes
│       ├── CMakeLists.txt
│       └── package.xml
│
├── .gitignore
└── README.md

```

---

## Explanation of Folder Types and File Roles

To understand how a ROS 2 workspace functions, every file type inside these folders plays a distinct structural role:

### A. Core Package Configuration Files

* **`package.xml` (XML):** Every ROS 2 package requires this file. It acts as the package's manifesto—declaring its name, version, author, and critically, its dependencies (e.g., telling ROS 2 that perception requires `sensor_msgs`, `opencv_python`, and `rclpy`).
* **`setup.py` / `CMakeLists.txt` (Build Scripts):**
* `setup.py` is used for Python packages (`perception`, `mission`, etc.). It tells ROS 2 how to install Python scripts so they can be executed globally from the terminal (`ros2 run ...`).
* `CMakeLists.txt` is used for C++ packages or system-level bridge packages (`description`, `bringup`) that compile C++ code or manage non-Python assets.



### B. description/ (Simulation Assets)

* **`models/custom_drone/model.sdf` (Simulation Definition Format):** An XML-based file defining the drone's physical properties (mass, inertia tensor, collision boxes, visual meshes) and embedded sensors (camera specs, IMU update rates).
* **`worlds/qr_search_world.sdf`:** Defines the physical simulation environment (sun lighting, ground plane, physics engine properties, and inserts your A3 QR code target on the ground).
* **`launch/spawn_drone.launch.py`:** A Python script that calls Gazebo commands to inject your drone model into the running world simulation.

### C. bringup/ (Master Orchestration)

* **`config/bridge_config.yaml`:** A configuration dictionary telling the `ros_gz_bridge` which specific topics to translate between Gazebo Transport and ROS 2 DDS (e.g., mapping the raw Gazebo camera stream to `/drone/camera/image_raw`).
* **`launch/sim_bringup.launch.py`:** The master conductor script. When executed, it simultaneously launches Gazebo, starts the bridge node, spins up perception, telemetry, path planning, and mission nodes in the correct order.

### D. Source Code Files (`*.py` in Perception, Telemetry, Mission, GCS, Path Planner)

* **`__init__.py`:** An empty Python file telling Python that the directory is a package module.
* **`*_node.py` (Executable Nodes):** The actual logic files. They contain ROS 2 Node classes that initialize publishers, subscribers, service clients, and asynchronous event loops (like MAVSDK's asyncio loops) to process data, detect QR codes, or command flight paths.

---

## Setting up Configuration Files

There are 2 ways to set the configuration files:

### Method 1: Automated Script (`generate_boilerplates.sh`)

A complete Bash script that automates the generation of all boilerplate configuration files (`package.xml`, `setup.py`, and `CMakeLists.txt`) across every package in your `addc_ws/src/` directory.

You can save this script as `generate_boilerplates.sh` in your workspace root (`~/addc_ws/`), make it executable, and run it:

```bash
chmod +x generate_boilerplates.sh
./generate_boilerplates.sh

```

Your workspace is now fully configured and ready for you to write your node scripts!

### Method 2: ROS 2 Commands

You can let ROS 2 generate them automatically using the `ros2 pkg create` command:

```bash
ros2 pkg create --build-type ament_python perception --dependencies rclpy sensor_msgs std_msgs

```

When you run that command, ROS 2 automatically generates the exact `package.xml` (Format 3) and `setup.py` files for you with all the correct boilerplate syntax pre-populated.

When you generate packages using the native ROS 2 `ros2 pkg create` command, the boilerplate is mostly ready to go, but you need to customize a few specific sections so your nodes can compile, install, and run correctly.

Here is exactly what you need to update:

1. **In `package.xml` (For Python packages):**
Open the generated `package.xml` in your package folder and check/update these fields:
* **Description & Maintainer:** Update the `<description>`, `<maintainer>`, and `<license>` tags to match your project details.
* **Missing Dependencies:** The `ros2 pkg create` command only adds the dependencies you pass in the terminal. If you later decide your node needs an extra library (like `cv_bridge` or `pyzbar` for perception), you must add it as a `<depend>` tag:
```xml
<depend>cv_bridge</depend>
<depend>geometry_msgs</depend>

```




2. **In `setup.py` (For Python packages):**
This is the most critical file to update because it tells ROS 2 how to find your executable code. Open `setup.py` and update:
* **Metadata:** Update maintainer, maintainer_email, description, and license.
* **`entry_points` (Mandatory):** By default, `ros2 pkg create` leaves the `console_scripts` section empty. You must fill this out so you can actually run your Python script using `ros2 run`.
For example, in your perception package (`src/perception/perception/setup.py`), you must add your script mapping under `entry_points`:
```python
entry_points={
    'console_scripts': [
        'qr_detector_node = perception.qr_detector_node:main',
    ],
},

```


*(Format: `'executable_name = package_folder.file_name:main_function'`)*


3. **In `CMakeLists.txt` (For description and bringup packages):**
Since `description` (holding your SDF models and worlds) and `bringup` (holding your launch files and bridge config YAML) are asset/C++ packages, you need to tell CMake to install those folders so ROS 2 can find them at runtime.
Open `CMakeLists.txt` in description or bringup and add an install rule right before `ament_package()`:
```cmake
# For the description package:
install(
  DIRECTORY launch models worlds
  DESTINATION share/${PROJECT_NAME}
)

# For the bringup package:
install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

```


*(Without this installation rule, running `ros2 launch bringup sim_bringup.launch.py` will fail because ROS 2 won't copy your launch files into the `install/` workspace).*

```

```
