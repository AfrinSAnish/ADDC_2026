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
* **Role:** Polls flight controller sensor data and bridges it into standard ROS 2 topics for monitoring and auxiliary nodes.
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
