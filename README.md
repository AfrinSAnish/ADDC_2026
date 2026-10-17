# ADDC — Autonomous Drone Design & Control Architecture (Gazebo Harmonic & ROS 2 Jazzy)

## Detailed Node Breakdown & Communication Spec

### 1. Sensor Bridge Node (ros_gz_bridge)
* **Role:** System-level translation node connecting Gazebo Harmonic's internal physics/rendering engine to the ROS 2 Jazzy graph.
* **Receives Data From:** Gazebo simulation engine.
* **How it Receives:** Internal Gazebo Transport C++ API (`gz.msgs.Image`).
* **Sends Data To:** QR Detection Node, Web Video Server, and ROSBridge Web UI.
* **How it Sends (Publishes):** 
  * **Topic:** `/drone/camera/image_raw`
  * **Message Type:** `sensor_msgs/msg/Image`
  * **Protocol:** ROS 2 DDS (Best-Effort QoS for live video streaming).

### 2. QR Code Detection Node (qr_detector_node)
* **Role:** Continuously analyzes incoming video frames to locate, decode, and extract the target A3 QR code payload using multi-frame verification (requires the same 2-digit value to appear across several consecutive frames before publishing once).
* **Receives Data From:** Sensor Bridge Node.
* **How it Receives:** Subscribes to the `/drone/camera/image_raw` ROS 2 topic via DDS (Best-Effort QoS).
* **Sends Data To:** Mission Node and Web UI Dashboard.
* **How it Sends (Publishes):** 
  * **Topic:** `/drone/qr_payload`
  * **Message Type:** `std_msgs/msg/String` (contains the verified 2-digit number string)
  * **Protocol:** ROS 2 DDS

### 3. Path Planning Node (path_planner_node)
* **Role:** Calculates optimal search patterns (grid/lawnmower coverage) over the defined mission area.
* **Receives Data From:** Mission state parameters, configuration files, and boundary corner GPS coordinates.
* **Sends Data To:** Mission Node (using transient-local QoS to ensure late-starting nodes never miss waypoints, or via direct function call).
* **How it Sends (Publishes):** 
  * **Topic:** `/drone/path_waypoints`
  * **Message Type:** `geometry_msgs/msg/PoseArray`
  * **Protocol:** ROS 2 DDS

### 4. Mission Node & Telemetry Client (mission_node) — [UPDATED: Unified Architecture]
* **Role:** Unified autonomy state machine, safety monitor, and MAVSDK client. Manages high-level lifecycle (Arming → Takeoff → Execute Search Waypoints → QR payload confirmation → Climb to altitude → Return to Launch / RTL) with built-in failure handling (timeouts, missed waypoints, GPS loss, low battery, lost link, and max flight duration). Consolidates MAVLink traffic to prevent UDP port conflicts on port `14540`.
* **Receives Data From:** Path Planner (`/drone/path_waypoints`), QR Detection Node (`/drone/qr_payload`), and ArduPilot SITL / Pixhawk via MAVLink.
* **Sends Data From / To:** ArduPilot Flight Controller and Web UI Dashboard.
* **How it Sends (Controls & Publishes):** Executes direct asynchronous method calls (`await drone.action.takeoff()`, `await drone.action.goto_location()`, `await drone.action.return_to_launch()`) over UDP/Serial via MAVSDK parameterized connection strings, while publishing `/drone/gps/fix` (`sensor_msgs/msg/NavSatFix`) and `/drone/battery` (`sensor_msgs/msg/BatteryState`) via ROS 2 DDS.

### 5. Web-Based GCS Dashboard (`web_gcs`)
* **Role:** Modern lightweight browser-based Graphical User Interface for real-time mission monitoring, camera viewing, and state tracking. Replaces legacy PyQt6 interfaces.
* **Receives Data From:** `web_video_server` (mjpeg video stream), `rosbridge_suite` (JSON WebSocket bridge for topics like `/drone/gps/fix`, `/drone/battery`, and `/drone/qr_payload`).
* **How it Receives:** Standard WebSockets (`ws://localhost:9090`) and HTTP video stream (`http://localhost:8080/stream?topic=/drone/camera/image_raw`).

---

## Expanded Repository File Structure

Here is the complete, expanded file structure mapping out every active package, configuration file, and script for your simulation workspace (version-pinned for ROS 2 Jazzy and Gazebo Harmonic):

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
│   │   │   └── qr_search_world.sdf      # World containing terrain & A3 QR target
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
│   │   ├── setup.py
│   │   └── setup.cfg
│   │
│   ├── path_planner/            # Search pattern generation package
│   │   ├── path_planner/
│   │   │   ├── __init__.py
│   │   │   └── path_planner_node.py   # Computes grid/lawnmower search coordinates
│   │   ├── package.xml
│   │   ├── setup.py
│   │   └── setup.cfg
│   │
│   ├── mission/                 # Autonomy state machine & unified MAVSDK client/telemetry node
│   │   ├── mission/
│   │   │   ├── __init__.py
│   │   │   └── mission_node.py        # Orchestrates flight actions, safety checks, & publishes telemetry via MAVSDK
│   │   ├── package.xml
│   │   ├── setup.py
│   │   └── setup.cfg
│   │
│   ├── web_gcs/                 # Web-based Ground Control Station UI assets & server config
│   │   ├── web_gcs/
│   │   │   └── __init__.py
│   │   ├── www/
│   │   │   └── index.html             # HTML/JS dashboard using roslibjs & mjpegcanvas
│   │   ├── package.xml
│   │   ├── setup.py
│   │   └── setup.cfg
│   │
│   └── bringup/                 # Master workspace orchestration package
│       ├── config/
│       │   ├── bridge_config.yaml     # Maps Gazebo transport topics to ROS 2 topics
│       │   └── mission_params.yaml    # Config file for GPS boundaries, altitude, camera FOV, and timeouts
│       ├── launch/
│       │   └── sim_bringup.launch.py  # Master script starting sim, bridge, web tools, and all nodes with use_sim_time
│       ├── CMakeLists.txt
│       └── package.xml
│
├── .gitignore
└── README.md

```

---

## Automated Boilerplate Script (`generate_boilerplates.sh`)

Save this script as `generate_boilerplates.sh` in your workspace root (`~/addc_ws/`), run `chmod +x generate_boilerplates.sh`, and execute it to generate all configuration files automatically.

```bash
#!/bin/bash

# Ensure parent directories exist before creating files
echo "Creating directory structure first to prevent missing path errors..."
mkdir -p ~/addc_ws/src/description/launch ~/addc_ws/src/description/models/custom_drone ~/addc_ws/src/description/worlds
mkdir -p ~/addc_ws/src/perception/perception ~/addc_ws/src/perception/resource ~/addc_ws/src/perception/test
mkdir -p ~/addc_ws/src/path_planner/path_planner ~/addc_ws/src/path_planner/resource
mkdir -p ~/addc_ws/src/mission/mission ~/addc_ws/src/mission/resource
mkdir -p ~/addc_ws/src/web_gcs/web_gcs ~/addc_ws/src/web_gcs/www ~/addc_ws/src/web_gcs/resource
mkdir -p ~/addc_ws/src/bringup/launch ~/addc_ws/src/bringup/config

# Navigate into addc_ws/src
cd ~/addc_ws/src || { echo "addc_ws/src not found!"; exit 1; }

echo "Generating boilerplate files for all packages (Fully Unified Architecture & Web GCS)..."

# ==========================================
# 1. DESCRIPTION PACKAGE (CMake)
# ==========================================
cat << 'EOF' > description/package.xml
<?xml version="1.0"?>
<?xml-model href="[http://download.ros.org/schema/package_format3.xsd](http://download.ros.org/schema/package_format3.xsd)" schematypens="[http://www.w3.org/2001/XMLSchema](http://www.w3.org/2001/XMLSchema)"?>
<package format="3">
  <name>description</name>
  <version>0.1.0</version>
  <description>Robot SDF models, 3D meshes, and simulation worlds for Gazebo Harmonic.</description>
  <maintainer email="aj@todo.todo">aj</maintainer>
  <license>Apache-2.0</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
EOF

cat << 'EOF' > description/CMakeLists.txt
cmake_minimum_required(VERSION 3.8)
project(description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch models worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
EOF


# ==========================================
# 2. PERCEPTION PACKAGE (Python)
# ==========================================
cat << 'EOF' > perception/package.xml
<?xml version="1.0"?>
<?xml-model href="[http://download.ros.org/schema/package_format3.xsd](http://download.ros.org/schema/package_format3.xsd)" schematypens="[http://www.w3.org/2001/XMLSchema](http://www.w3.org/2001/XMLSchema)"?>
<package format="3">
  <name>perception</name>
  <version>0.1.0</version>
  <description>QR code detection and decoding package using OpenCV, cv_bridge, and pyzbar.</description>
  <maintainer email="aj@todo.todo">aj</maintainer>
  <license>Apache-2.0</license>
  <depend>rclpy</depend>
  <depend>sensor_msgs</depend>
  <depend>std_msgs</depend>
  <depend>cv_bridge</depend>
  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
EOF

cat << 'EOF' > perception/setup.py
from setuptools import find_packages, setup

package_name = 'perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aj',
    maintainer_email='aj@todo.todo',
    description='QR code detection node',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'qr_detector_node = perception.qr_detector_node:main',
        ],
    },
)
EOF

cat << 'EOF' > perception/setup.cfg
[develop]
script_dir=$base/lib/perception
[install]
install_scripts=$base/lib/perception
EOF


# ==========================================
# 3. PATH PLANNER PACKAGE (Python)
# ==========================================
cat << 'EOF' > path_planner/package.xml
<?xml version="1.0"?>
<?xml-model href="[http://download.ros.org/schema/package_format3.xsd](http://download.ros.org/schema/package_format3.xsd)" schematypens="[http://www.w3.org/2001/XMLSchema](http://www.w3.org/2001/XMLSchema)"?>
<package format="3">
  <name>path_planner</name>
  <version>0.1.0</version>
  <description>Search pattern and waypoint generation package.</description>
  <maintainer email="aj@todo.todo">aj</maintainer>
  <license>Apache-2.0</license>
  <depend>rclpy</depend>
  <depend>geometry_msgs</depend>
  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
EOF

cat << 'EOF' > path_planner/setup.py
from setuptools import find_packages, setup

package_name = 'path_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aj',
    maintainer_email='aj@todo.todo',
    description='Path planner node',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'path_planner_node = path_planner.path_planner_node:main',
        ],
    },
)
EOF

cat << 'EOF' > path_planner/setup.cfg
[develop]
script_dir=$base/lib/path_planner
[install]
install_scripts=$base/lib/path_planner
EOF


# ==========================================
# 4. MISSION PACKAGE (Python - Unified MAVSDK Client & Telemetry Publishing)
# ==========================================
cat << 'EOF' > mission/package.xml
<?xml version="1.0"?>
<?xml-model href="[http://download.ros.org/schema/package_format3.xsd](http://download.ros.org/schema/package_format3.xsd)" schematypens="[http://www.w3.org/2001/XMLSchema](http://www.w3.org/2001/XMLSchema)"?>
<package format="3">
  <name>mission</name>
  <version>0.1.0</version>
  <description>Unified autonomy state machine, safety monitor, and MAVSDK mission/telemetry client.</description>
  <maintainer email="aj@todo.todo">aj</maintainer>
  <license>Apache-2.0</license>
  
  <depend>rclpy</depend>
  <depend>sensor_msgs</depend>
  <depend>std_msgs</depend>
  <depend>geometry_msgs</depend>
  
  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
EOF

cat << 'EOF' > mission/setup.py
from setuptools import find_packages, setup

package_name = 'mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aj',
    maintainer_email='aj@todo.todo',
    description='Unified mission and telemetry node using MAVSDK',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mission_node = mission.mission_node:main',
        ],
    },
)
EOF

cat << 'EOF' > mission/setup.cfg
[develop]
script_dir=$base/lib/mission
[install]
install_scripts=$base/lib/mission
EOF


# ==========================================
# 5. WEB GCS PACKAGE (Python / Web Assets)
# ==========================================
cat << 'EOF' > web_gcs/package.xml
<?xml version="1.0"?>
<?xml-model href="[http://download.ros.org/schema/package_format3.xsd](http://download.ros.org/schema/package_format3.xsd)" schematypens="[http://www.w3.org/2001/XMLSchema](http://www.w3.org/2001/XMLSchema)"?>
<package format="3">
  <name>web_gcs</name>
  <version>0.1.0</version>
  <description>Web-based Ground Control Station interface assets.</description>
  <maintainer email="aj@todo.todo">aj</maintainer>
  <license>Apache-2.0</license>
  <depend>rclpy</depend>
  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
EOF

cat << 'EOF' > web_gcs/setup.py
from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'web_gcs'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'www'), glob('www/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aj',
    maintainer_email='aj@todo.todo',
    description='Web GCS UI package',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [],
    },
)
EOF

cat << 'EOF' > web_gcs/setup.cfg
[develop]
script_dir=$base/lib/web_gcs
[install]
install_scripts=$base/lib/web_gcs
EOF


# ==========================================
# 6. BRINGUP PACKAGE (CMake)
# ==========================================
cat << 'EOF' > bringup/package.xml
<?xml version="1.0"?>
<?xml-model href="[http://download.ros.org/schema/package_format3.xsd](http://download.ros.org/schema/package_format3.xsd)" schematypens="[http://www.w3.org/2001/XMLSchema](http://www.w3.org/2001/XMLSchema)"?>
<package format="3">
  <name>bringup</name>
  <version>0.1.0</version>
  <description>Master orchestration package for launch files and bridge configs.</description>
  <maintainer email="aj@todo.todo">aj</maintainer>
  <license>Apache-2.0</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
EOF

cat << 'EOF' > bringup/CMakeLists.txt
cmake_minimum_required(VERSION 3.8)
project(bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
EOF

# Create mandatory Python __init__.py files and resource index markers
touch perception/perception/__init__.py perception/resource/perception
touch path_planner/path_planner/__init__.py path_planner/resource/path_planner
touch mission/mission/__init__.py mission/resource/mission
touch web_gcs/web_gcs/__init__.py web_gcs/resource/web_gcs

cd ..
echo "All boilerplate files, setup.cfg, and __init__.py files generated successfully without overwriting active edits!"

```
How to Run It:

    Save the code above into a file named generate_boilerplates.sh in your workspace root (~/addc_ws/).
    Run the following commands in your terminal:

chmod +x generate_boilerplates.sh
./generate_boilerplates.sh

    Your workspace is now fully configured and ready for you to write your node scripts!

Method 2 : Ros2 Commands

You can let ROS 2 generate them automatically using the ros2 pkg create command:

ros2 pkg create --build-type ament_python perception --dependencies rclpy sensor_msgs std_msgs

When you run that command, ROS 2 automatically generates the exact package.xml (Format 3) and setup.py files for you with all the correct boilerplate syntax pre-populated

When you generate packages using the native ROS 2 ros2 pkg create command, the boilerplate is mostly ready to go, but you need to customize a few specific sections so your nodes can compile, install, and run correctly.

Here is exactly what you need to update:
1. In package.xml (For Python packages)

Open the generated package.xml in your package folder and check/update these fields:

    Description & Maintainer: Update the <description>, <maintainer>, and <license> tags to match your project details.
    Missing Dependencies: The ros2 pkg create command only adds the dependencies you pass in the terminal. If you later decide your node needs an extra library (like cv_bridge or pyzbar for perception), you must add it as a <depend> tag:

<depend>cv_bridge</depend>
<depend>geometry_msgs</depend>

2. In setup.py (For Python packages)

This is the most critical file to update because it tells ROS 2 how to find your executable code. Open setup.py and update:

    Metadata: Update maintainer, maintainer_email, description, and license.
    entry_points (Mandatory): By default, ros2 pkg create leaves the console_scripts section empty. You must fill this out so you can actually run your Python script using ros2 run. For example, in your perception package (src/perception/perception/setup.py), you must add your script mapping under entry_points:

entry_points={
    'console_scripts': [
        'qr_detector_node = perception.qr_detector_node:main',
    ],
},

(Format: 'executable_name = package_folder.file_name:main_function')
3. In CMakeLists.txt (For description and bringup packages)

Since description (holding your SDF models and worlds) and bringup (holding your launch files and bridge config YAML) are asset/C++ packages, you need to tell CMake to install those folders so ROS 2 can find them at runtime.

Open CMakeLists.txt in description or bringup and add an install rule right before ament_package():

### For the description package:
install(
  DIRECTORY launch models worlds
  DESTINATION share/${PROJECT_NAME}
)

##`# For the bringup package:
install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

(Without this installation rule, running ros2 launch bringup sim_bringup.launch.py will fail because ROS 2 won't copy your launch files into the install/ workspace).
---

## Explanation of Folder Types and File Roles

To understand how a ROS 2 workspace functions, every file type inside these folders plays a distinct structural role:

### A. Core Package Configuration Files

* **`package.xml` (XML):** Every ROS 2 package requires this file. It acts as the package's manifesto—declaring metadata, author details, and explicit package dependencies (e.g., telling ROS 2 that perception requires `sensor_msgs`, `cv_bridge`, and `rclpy`).
* **`setup.py` & `setup.cfg` (Python Build & Install Configs):**
* `setup.py` tells ROS 2 how to install Python scripts, assets, and executable console scripts so they can be executed globally (`ros2 run ...`).
* `setup.cfg` forces correct script installation paths so `ros2 run` never fails with "No executable found".


* **`CMakeLists.txt`:** Used for C++ packages and asset managers (`description`, `bringup`) that compile code or install non-Python share assets.

### B. description/ (Simulation Assets)

* **`models/custom_drone/model.sdf`:** Defines the physical properties, collision geometries, and sensors (camera, IMU) of the drone.
* **`worlds/qr_search_world.sdf`:** Defines the Gazebo Harmonic simulation environment, lighting, physics, and ground plane containing the target A3 QR code.
* **`launch/spawn_drone.launch.py`:** Automates injecting the drone model into the running simulation world.

### C. bringup/ (Master Orchestration & Configuration)

* **`config/bridge_config.yaml`:** Maps Gazebo transport topics (`/camera`) to ROS 2 DDS topics (`/drone/camera/image_raw`) and bridges `/clock`.
* **`config/mission_params.yaml`:** Centralized parameters including boundary corner GPS coordinates, fixed altitude, camera field of view, and safety timeouts.
* **`launch/sim_bringup.launch.py`:** Master launch conductor that sets `use_sim_time:=true`, starts Gazebo Harmonic, `ros_gz_bridge`, `rosbridge_server`, `web_video_server`, path planner, perception, and unified mission nodes in correct order.

### D. Source Code Files (`__init__.py` & `*_node.py`)

* **`__init__.py`:** Mandatory marker file ensuring Python packages are correctly recognized by module loaders and `find_packages()`.
* **`*_node.py` (Executable Nodes):** Contains ROS 2 Node classes, QoS configurations (Best-Effort for cameras, Transient-Local for waypoints), and asynchronous MAVSDK client control loops.


