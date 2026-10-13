# ADDC

Detailed Node Breakdown & Communication Spec

### 1. Sensor Bridge Node (`ros_gz_bridge`)
* **Role**: System-level translation node connecting Gazebo's internal physics/rendering engine to the ROS 2 graph.
* **Receives Data From:** Gazebo simulation engine.
* **How it Receives:** Internal Gazebo Transport C++ API (`gz.msgs.Image`).
* **Sends Data To:** QR Detection Node and Custom GCS Dashboard.
* **How it Sends (Publishes):** 
  * **Topic:** `/drone/camera/image_raw`
  * **Message Type:** `sensor_msgs/msg/Image`
  * **Protocol:** ROS 2 DDS

### 2. GPS & Telemetry Node (`telemetry_node`)
* **Role:** Pulls flight controller sensor data and bridges it into standard ROS 2 topics for monitoring and auxiliary nodes.
* **Receives Data From:** ArduPilot SITL (and later physical Pixhawk 6X).
* **How it Receives:** MAVLink binary telemetry packets via UDP Port `14540` using the MAVSDK-Python asynchronous client library.
* **Sends Data To:** Custom GCS Dashboard and optional logging systems.
* **How it Sends (Publishes):**
  * **Topics:** `/drone/gps/fix` (`sensor_msgs/msg/NavSatFix`), `/drone/battery` (`sensor_msgs/msg/BatteryState`)
  * **Protocol:** ROS 2 DDS

### 3. QR Code Detection Node (`qr_detector_node`)
* **Role:** Continuously analyzes incoming video frames to locate, decode, and extract the target A3 QR code payload.
* **Receives Data From:** Sensor Bridge Node.
* **How it Receives:** Subscribes to the `/drone/camera/image_raw` ROS 2 topic via DDS.
* **Sends Data To:** Mission Node and Custom GCS Dashboard.
* **How it Sends (Publishes):**
  * **Topic:** `/drone/qr_payload`
  * **Message Type:** `std_msgs/msg/String` (contains the decoded 2-digit number string)
  * **Protocol:** ROS 2 DDS

### 4. Path Planning Node (`path_planner_node`)
* **Role:** Calculates optimal search patterns (e.g., grid/lawnmower coverage) over the defined mission area.
* **Receives Data From:** Mission state parameters or bounding box constraints.
* **Sends Data To:** Mission Node.
* **How it Sends (Publishes):**
  * **Topic:** `/drone/path_waypoints`
  * **Message Type:** Custom waypoint array or `geometry_msgs/msg/PoseArray`
  * **Protocol:** ROS 2 DDS

### 5. Mission Node & Autonomy State Machine (`mission_node`)
* **Role:** Manages the high-level mission lifecycle (Arming $\rightarrow$ Takeoff $\rightarrow$ Execute Search Waypoints $\rightarrow$ Wait for QR payload confirmation $\rightarrow$ Land).
* **Receives Data From:** Path Planner (`/drone/path_waypoints`) and QR Detection Node (`/drone/qr_payload`).
* **Sends Data To:** ArduPilot SITL Flight Controller.
* **How it Sends (Controls):** Executes direct asynchronous method calls (`await drone.action.takeoff()`, `await drone.action.goto_location()`) sent via MAVLink over UDP Port `14540` using MAVSDK.

### 6. Custom GCS Dashboard (`gcs_gui_node`)
* **Role:** Graphical User Interface for real-time mission monitoring.
* **Receives Data From:** Bridge Node (camera feed), Telemetry Node (GPS/Battery), and QR Detection Node (2-digit payload).
* **How it Receives:** Subscribes to respective ROS 2 topics (`/drone/camera/image_raw`, `/drone/gps/fix`, `/drone/battery`, `/drone/qr_payload`) within a PyQt6 event loop thread.

---

### Expanded Repository File Structure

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
│   ├── telemetry/               # Flight controller telemetry & GPS bridge
│   │   ├── telemetry/
│   │   │   ├── __init__.py
│   │   │   └── telemetry_node.py      # Pulls MAVSDK telemetry, publishes /gps/fix & /battery
│   │   ├── package.xml
│   │   └── setup.py
│   │
│   ├── mission/                 # Autonomy state machine & MAVSDK client
│   │   ├── mission/
│   │   │   ├── __init__.py
│   │   │   └── mission_node.py        # Orchestrates takeoff, waypoints, landing via MAVSDK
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

### Explanation of Folder Types and File Roles

To understand how a ROS 2 workspace functions, every file type inside these folders plays a distinct structural role:

#### A. Core Package Configuration Files

* **`package.xml` (XML):** Every ROS 2 package requires this file. It acts as the package's manifesto—declaring its name, version, author, and critically, its **dependencies** (e.g., telling ROS 2 that `drone_perception` requires `sensor_msgs`, `opencv_python`, and `rclpy`).
* **`setup.py` / `CMakeLists.txt` (Build Scripts):**
* `setup.py` is used for **Python packages** (`drone_perception`, `drone_mission`, etc.). It tells ROS 2 how to install Python scripts so they can be executed globally from the terminal (`ros2 run ...`).
* `CMakeLists.txt` is used for **C++ packages** or system-level bridge packages (`drone_description`, `drone_bringup`) that compile C++ code or manage non-Python assets.



#### B. `description/` (Simulation Assets)

* **`models/custom_drone/model.sdf` (Simulation Definition Format):** An XML-based file defining the drone's physical properties (mass, inertia tensor, collision boxes, visual meshes) and embedded sensors (camera specs, IMU update rates).
* **`worlds/qr_search_world.sdf`:** Defines the physical simulation environment (sun lighting, ground plane, physics engine properties, and inserts your A3 QR code target on the ground).
* **`launch/spawn_drone.launch.py`:** A Python script that calls Gazebo commands to inject your drone model into the running world simulation.

#### C. `bringup/` (Master Orchestration)

* **`config/bridge_config.yaml`:** A configuration dictionary telling the `ros_gz_bridge` which specific topics to translate between Gazebo Transport and ROS 2 DDS (e.g., mapping the raw Gazebo camera stream to `/drone/camera/image_raw`).
* **`launch/sim_bringup.launch.py`:** The master conductor script. When executed, it simultaneously launches Gazebo, starts the bridge node, spins up perception, telemetry, path planning, and mission nodes in the correct order.

#### D. Source Code Files (`*.py` in Perception, Telemetry, Mission, GCS, Path Planner)

* **`__init__.py`:** An empty Python file telling Python that the directory is a package module.
* **`*_node.py` (Executable Nodes):** The actual logic files. They contain ROS 2 Node classes that initialize publishers, subscribers, service clients, and asynchronous event loops (like MAVSDK's `asyncio` loops) to process data, detect QR codes, or command flight paths.
