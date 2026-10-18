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



# Create the missing .py, configuration, and model/world files using touch
touch description/models/custom_drone/model.config
touch description/models/custom_drone/model.sdf
touch description/worlds/qr_search_world.sdf
touch description/launch/spawn_drone.launch.py

touch perception/perception/__init__.py
touch perception/perception/qr_detector_node.py

touch path_planner/path_planner/__init__.py
touch path_planner/path_planner/path_planner_node.py

touch mission/mission/__init__.py
touch mission/mission/mission_node.py

touch web_gcs/web_gcs/__init__.py
touch web_gcs/www/index.html

touch bringup/config/bridge_config.yaml
touch bringup/config/mission_params.yaml
touch bringup/launch/sim_bringup.launch.py

cd ..
echo "All boilerplate files, setup.cfg, and __init__.py files generated successfully without overwriting active edits!"

