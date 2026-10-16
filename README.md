ADDC

Detailed Node Breakdown & Communication Spec

1. Sensor Bridge Node (ros_gz_bridge)
Role: System-level translation node connecting Gazebo's internal physics/rendering engine to the ROS 2 graph.
Receives Data From: Gazebo simulation engine.
How it Receives: Internal Gazebo Transport C++ API (gz.msgs.Image).
Sends Data To: QR Detection Node and Custom GCS Dashboard.
How it Sends (Publishes): Topic: /drone/camera/image_raw
Message Type: sensor_msgs/msg/Image
Protocol: ROS 2 DDS
2. GPS & Telemetry Node (telemetry_node)
Role: Flight controller telemetry & GPS bridge functionality now unified directly into the `mission_node` via MAVSDK to prevent port binding conflicts on UDP port 14540.
Receives Data From: ArduPilot SITL (and later physical Pixhawk 6X) via MAVLink.
How it Receives: MAVLink binary telemetry packets via UDP Port 14540 using the MAVSDK-Python asynchronous client library.
Sends Data From / To: Custom GCS Dashboard and optional logging systems.
How it Sends (Publishes): Topics: /drone/gps/fix (sensor_msgs/msg/NavSatFix), /drone/battery (sensor_msgs/msg/BatteryState)
Protocol: ROS 2 DDS
3. QR Code Detection Node (qr_detector_node)
Role: Continuously analyzes incoming video frames to locate, decode, and extract the target A3 QR code payload.
Receives Data From: Sensor Bridge Node.
How it Receives: Subscribes to the /drone/camera/image_raw ROS 2 topic via DDS.
Sends Data To: Mission Node and Custom GCS Dashboard.
How it Sends (Publishes): Topic: /drone/qr_payload
Message Type: std_msgs/msg/String (contains the decoded 2-digit number string)
Protocol: ROS 2 DDS
4. Path Planning Node (path_planner_node)
Role: Calculates optimal search patterns (e.g., grid/lawnmower coverage) over the defined mission area.
Receives Data From: Mission state parameters or bounding box constraints.
Sends Data To: Mission Node.
How it Sends (Publishes): Topic: /drone/path_waypoints
Message Type: Custom waypoint array or geometry_msgs/msg/PoseArray
Protocol: ROS 2 DDS
5. Mission Node & Autonomy State Machine (mission_node)
Role: Unified autonomy state machine and MAVSDK client that manages the high-level mission lifecycle (Arming → Takeoff → Execute Search Waypoints → Wait for QR payload confirmation → Land) while concurrently pulling and publishing flight telemetry topics.
Receives Data From: Path Planner (/drone/path_waypoints), QR Detection Node (/drone/qr_payload), and ArduPilot SITL.
Sends Data To: ArduPilot SITL Flight Controller and Custom GCS Dashboard.
How it Sends (Controls): Executes direct asynchronous method calls (await drone.action.takeoff(), await drone.action.goto_location()) and streams telemetry over UDP Port 14540 using MAVSDK, while publishing `/drone/gps/fix` and `/drone/battery` via ROS 2 DDS.
6. Custom GCS Dashboard (gcs_gui_node)
Role: Graphical User Interface for real-time mission monitoring.
Receives Data From: Bridge Node (camera feed), Mission/Telemetry Node (GPS/Battery via ROS 2 topics), and QR Detection Node (2-digit payload).
How it Receives: Subscribes to respective ROS 2 topics (/drone/camera/image_raw, /drone/gps/fix, /drone/battery, /drone/qr_payload) within a PyQt6 event loop thread.

Expanded Repository File Structure
Here is the complete, expanded file structure mapping out every package, configuration file, and script for your simulation workspace:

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
│   │   │   ├── **init**.py
│   │   │   └── qr_detector_node.py    # Subscribes to camera topic, runs OpenCV + pyzbar
│   │   ├── resource/
│   │   ├── test/
│   │   ├── package.xml
│   │   └── setup.py
│   │
│   ├── path_planner/            # Search pattern generation package
│   │   ├── path_planner/
│   │   │   ├── **init**.py
│   │   │   └── path_planner_node.py   # Computes grid/lawnmower search coordinates
│   │   ├── package.xml
│   │   └── setup.py
│   │
│   ├── telemetry/               # Vestigial placeholder package (functionality unified into mission)
│   │   ├── telemetry/
│   │   │   └── **init**.py
│   │   ├── package.xml
│   │   └── setup.py
│   │
│   ├── mission/                 # Autonomy state machine & unified MAVSDK client/telemetry node
│   │   ├── mission/
│   │   │   ├── **init**.py
│   │   │   └── mission_node.py        # Orchestrates flight actions & publishes /gps/fix and /battery via MAVSDK
│   │   ├── package.xml
│   │   └── setup.py
│   │
│   ├── gcs/                     # Custom Ground Control Station GUI
│   │   ├── drone_gcs/
│   │   │   ├── **init**.py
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

Explanation of Folder Types and File Roles
To understand how a ROS 2 workspace functions, every file type inside these folders plays a distinct structural role:

A. Core Package Configuration Files

* package.xml (XML): Every ROS 2 package requires this file. It acts as the package's manifesto—declaring its name, version, author, and critically, its dependencies (e.g., telling ROS 2 that perception requires sensor_msgs, opencv_python, and rclpy).
* setup.py / CMakeLists.txt (Build Scripts):
* setup.py is used for Python packages (perception, mission, etc.). It tells ROS 2 how to install Python scripts so they can be executed globally from the terminal (ros2 run ...).
* CMakeLists.txt is used for C++ packages or system-level bridge packages (description, bringup) that compile C++ code or manage non-Python assets.



B. description/ (Simulation Assets)

* models/custom_drone/model.sdf (Simulation Definition Format): An XML-based file defining the drone's physical properties (mass, inertia tensor, collision boxes, visual meshes) and embedded sensors (camera specs, IMU update rates).
* worlds/qr_search_world.sdf: Defines the physical simulation environment (sun lighting, ground plane, physics engine properties, and inserts your A3 QR code target on the ground).
* launch/spawn_drone.launch.py: A Python script that calls Gazebo commands to inject your drone model into the running world simulation.

C. bringup/ (Master Orchestration)

* config/bridge_config.yaml: A configuration dictionary telling the ros_gz_bridge which specific topics to translate between Gazebo Transport and ROS 2 DDS (e.g., mapping the raw Gazebo camera stream to /drone/camera/image_raw).
* launch/sim_bringup.launch.py: The master conductor script. When executed, it simultaneously launches Gazebo, starts the bridge node, spins up perception, telemetry, path planning, and mission nodes in the correct order.

D. Source Code Files (*.py in Perception, Telemetry, Mission, GCS, Path Planner)

* **init**.py: An empty Python file telling Python that the directory is a package module.
* *_node.py (Executable Nodes): The actual logic files. They contain ROS 2 Node classes that initialize publishers, subscribers, service clients, and asynchronous event loops (like MAVSDK's asyncio loops) to process data, detect QR codes, or command flight paths.

Setting up configuration files
There are 2 ways to set the configuration files :
A complete Bash script that automates the generation of all boilerplate configuration files (package.xml, setup.py, and CMakeLists.txt) across every package in your addc_ws/src/ directory.
You can save this script as generate_boilerplates.sh in your workspace root (~/addc_ws/), make it executable, and run it:

The Automation Script (generate_boilerplates.sh)
#!/bin/bash

# Ensure we are inside addc_ws/src

cd ~/addc_ws/src || { echo "addc_ws/src not found!"; exit 1; }
echo "Generating boilerplate files for all packages..."

# ==========================================

# 1. DESCRIPTION PACKAGE (CMake)

# ==========================================

cat << 'EOF' > description/package.xml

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

# ==========================================

# 3. PATH PLANNER PACKAGE (Python)

# ==========================================

cat << 'EOF' > path_planner/package.xml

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

# Create missing resource marker directory for python packages

mkdir -p perception/resource path_planner/resource telemetry/resource mission/resource gcs/resource
touch perception/resource/perception path_planner/resource/path_planner telemetry/resource/telemetry mission/resource/mission gcs/resource/gcs

# ==========================================

# 4. MISSION PACKAGE (Python - Unified MAVSDK Client)

# ==========================================

cat << 'EOF' > mission/package.xml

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

# ==========================================

# 5. GCS PACKAGE (Python)

# ==========================================

cat << 'EOF' > gcs/package.xml

cat << 'EOF' > gcs/setup.py
from setuptools import find_packages, setup
package_name = 'gcs'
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
description='Custom GCS GUI application',
license='Apache-2.0',
tests_require=['pytest'],
entry_points={
'console_scripts': [
'gcs_app = drone_gcs.gcs_app:main',
],
},
)
EOF

# ==========================================

# 6. BRINGUP PACKAGE (CMake)

# ==========================================

cat << 'EOF' > bringup/package.xml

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

cd ..
echo "All boilerplate files generated successfully across all packages!"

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

* Description & Maintainer: Update the , , and  tags to match your project details.
* Missing Dependencies: The ros2 pkg create command only adds the dependencies you pass in the terminal. If you later decide your node needs an extra library (like cv_bridge or pyzbar for perception), you must add it as a  tag:
cv_bridge
geometry_msgs

2. In setup.py (For Python packages)
This is the most critical file to update because it tells ROS 2 how to find your executable code. Open setup.py and update:

* Metadata: Update maintainer, maintainer_email, description, and license.
* entry_points (Mandatory): By default, ros2 pkg create leaves the console_scripts section empty. You must fill this out so you can actually run your Python script using ros2 run.
For example, in your perception package (src/perception/perception/setup.py), you must add your script mapping under entry_points:
entry_points={
'console_scripts': [
'qr_detector_node = perception.qr_detector_node:main',
],
},
(Format: 'executable_name = package_folder.file_name:main_function')

3. In CMakeLists.txt (For description and bringup packages)
Since description (holding your SDF models and worlds) and bringup (holding your launch files and bridge config YAML) are asset/C++ packages, you need to tell CMake to install those folders so ROS 2 can find them at runtime.
Open CMakeLists.txt in description or bringup and add an install rule right before ament_package():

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
(Without this installation rule, running ros2 launch bringup sim_bringup.launch.py will fail because ROS 2 won't copy your launch files into the install/ workspace).
