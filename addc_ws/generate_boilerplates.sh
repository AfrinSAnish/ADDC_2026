#!/bin/bash

# Ensure we are inside addc_ws/src
cd ~/addc_ws/src || { echo "addc_ws/src not found!"; exit 1; }

echo "Generating boilerplate files for all packages..."

# ==========================================
# 1. DESCRIPTION PACKAGE (CMake)
# ==========================================
cat << 'EOF' > description/package.xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>description</name>
  <version>0.1.0</version>
  <description>Robot SDF models, 3D meshes, and simulation worlds.</description>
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
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>perception</name>
  <version>0.1.0</version>
  <description>QR code detection and decoding package using OpenCV and pyzbar.</description>
  <maintainer email="aj@todo.todo">aj</maintainer>
  <license>Apache-2.0</license>
  <depend>rclpy</depend>
  <depend>sensor_msgs</depend>
  <depend>std_msgs</depend>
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


# ==========================================
# 3. PATH PLANNER PACKAGE (Python)
# ==========================================
cat << 'EOF' > path_planner/package.xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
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

# Create missing resource marker directory for python packages
mkdir -p perception/resource path_planner/resource mission/resource gcs/resource
touch perception/resource/perception path_planner/resource/path_planner mission/resource/mission gcs/resource/gcs


# ==========================================
# 4. MISSION PACKAGE (Python - Unified MAVSDK Client)
# ==========================================
cat << 'EOF' > mission/package.xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>mission</name>
  <version>0.1.0</version>
  <description>Unified autonomy state machine and MAVSDK mission/telemetry client.</description>
  <maintainer email="aj@todo.todo">aj</maintainer>
  <license>Apache-2.0</license>
  
  <depend>rclpy</depend>
  <depend>sensor_msgs</depend>
  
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


# ==========================================
# 5. GCS PACKAGE (Python)
# ==========================================
cat << 'EOF' > gcs/package.xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>gcs</name>
  <version>0.1.0</version>
  <description>Custom PyQt6 Ground Control Station GUI.</description>
  <maintainer email="aj@todo.todo">aj</maintainer>
  <license>Apache-2.0</license>
  <depend>rclpy</depend>
  <depend>sensor_msgs</depend>
  <depend>std_msgs</depend>
  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
EOF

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
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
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

cd ..
echo "All boilerplate files generated successfully (unified mission/telemetry architecture setup)!"
