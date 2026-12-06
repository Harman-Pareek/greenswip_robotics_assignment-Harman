# Greenswip Robotics Assignment

**ROS 2 Localization, Perception-to-Control, and Navigation Pipeline**

This repository contains my implementation of the Robotics Software and AI assignment for Greenswip / Revati Technologies. The project demonstrates three robotics software modules using ROS 2 (Humble) on Ubuntu 22.04.

---

## Project Structure

```text
greenswip_robotics/
├── config/
│   ├── ekf_buggy.yaml                  # Tuned EKF sensor fusion configuration (Module A)
│   └── nav2_params_snippet.yaml        # Ackermann RPP + Smac Hybrid-A* config (Module C)
├── launch/
│   ├── module_a_localization.launch.py # Launches mock_sensors, ekf_node, and RViz2
│   └── module_c_navigation.launch.py   # Launches mock_nav2_server and RViz2
├── module_a_localization/
│   ├── __init__.py
│   └── mock_sensors.py                 # Mock sensor publisher (odometry, IMU, TF)
├── module_b_perception/
│   ├── __init__.py
│   ├── vision_control_starter.py       # OpenCV HSV tracker, damping, override & 0.5s watchdog
│   └── sample_path.mp4                 # Input camera video stream
├── module_c_navigation/
│   ├── __init__.py
│   ├── mock_nav2_server.py             # Multi-threaded FollowWaypoints action server
│   └── nav2_commander_task.py          # BasicNavigator 3-waypoint mission + /pause_nav abort
├── Rviz/
│   ├── module_A.rviz                   # RViz2 layout for Module A
│   └── module_c.rviz                   # RViz2 layout for Module C
├── Results/                            # Runtime logs, rate measurements, and output CSVs
├── resource/
│   └── greenswip_robotics
├── test/
├── DEBUG_LOG.md                        # AI usage, runtime diagnostics & before/after metrics
├── LICENSE
├── package.xml
├── setup.cfg
└── setup.py
```

---

## Requirements & Build

* **OS & Middleware:** Ubuntu 22.04 + ROS 2 Humble
* **Dependencies:** Python 3, OpenCV (`python3-opencv`), RViz2, `robot_localization`, and Nav2 Simple Commander:
  ```bash
  sudo apt update && sudo apt install -y \
    python3-opencv \
    ros-humble-robot-localization \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-nav2-simple-commander
  ```

### Build Workspace
```bash
cd ~/greenswip_ws
colcon build --packages-select greenswip_robotics --symlink-install
source install/setup.bash
```

---

## Project Modules

### Module A – Localization
**Objective:** Implement a mock sensor pipeline, resolve TF tree and parameter issues in `ekf_buggy.yaml`, and fuse sensor data using the ROS 2 `robot_localization` EKF node.

* **Main Components:**
  * Mock sensor publisher (`mock_sensors.py`)
  * Extended Kalman Filter (`ekf_node`)
  * TF hierarchy resolution (`map -> odom -> base_footprint -> imu_link`)
  * RViz2 visualization
* **Files:**
  * `module_a_localization/mock_sensors.py`
  * `config/ekf_buggy.yaml`
  * `launch/module_a_localization.launch.py`
  * `Rviz/module_A.rviz`
* **Run:**
  ```bash
  ros2 launch greenswip_robotics module_a_localization.launch.py
  ```
* **Verify `/odometry/filtered` Publishing Rate:**
  ```bash
  ros2 topic hz /odometry/filtered
  ```

---

### Module B – Perception-to-Control
**Objective:** Process a video stream using OpenCV, detect the green target, and generate damped, safety-guarded `geometry_msgs/Twist` velocity commands.

* **Main Components:**
  * Video processing using OpenCV (`30 Hz` loop)
  * Green object detection in HSV color space (`[35, 60, 60]` to `[85, 255, 255]`)
  * Target centroid calculation (`cv2.moments`)
  * Angular and linear velocity generation with `15 px` center deadband, turn slowdown, and Z-axis proximity scaling
  * Velocity clamping within declared `max_linear_vel` and `max_angular_vel` limits
  * Immediate zero-velocity halt via `/manual_override` (`std_msgs/Bool`)
  * `0.5 s` frame-timeout safety watchdog and CSV telemetry logging (`cmd_vel_log.csv`)
* **Files:**
  * `module_b_perception/vision_control_starter.py`
  * `module_b_perception/sample_path.mp4`
* **Run:**
  ```bash
  ros2 run greenswip_robotics vision_control
  ```
* **Monitor Velocity Commands:**
  ```bash
  ros2 topic echo /cmd_vel
  ```
* **Manual Override – Stop & Resume:**
  ```bash
  # Immediate stop (0.0 linear and angular velocity)
  ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: true}"

  # Resume autonomous tracking
  ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: false}"
  ```
  *(Letting the 15-second video stream finish automatically triggers the `0.5 s` watchdog stop.)*

---

### Module C – Navigation
**Objective:** Configure Nav2 parameters for a `0.8 m × 0.6 m` Ackermann-steered vehicle (`1.2 m` minimum turning radius) and demonstrate waypoint execution with live `/pause_nav` task cancellation in RViz2.

* **Main Components:**
  * Mock Nav2 action server (`mock_nav2_server.py`) with `MultiThreadedExecutor` for non-blocking cancellation
  * Ackermann navigation parameter configuration (`RegulatedPurePursuitController` with `use_rotate_to_heading: false`, `SmacPlannerHybrid` with `allow_unknown: false`, and `0.8 m × 0.6 m` rectangular footprint)
  * Nav2 Simple Commander (`BasicNavigator`) 3-waypoint mission in the `map` frame
  * Live `/pause_nav` (`std_msgs/Bool`) interrupt monitoring and immediate goal cancellation
  * Simulated navigation pose, footprint polygon, and waypoint markers in RViz2
* **Files:**
  * `module_c_navigation/mock_nav2_server.py`
  * `module_c_navigation/nav2_commander_task.py`
  * `config/nav2_params_snippet.yaml`
  * `launch/module_c_navigation.launch.py`
  * `Rviz/module_c.rviz`
* **Run Server & RViz2:**
  ```bash
  ros2 launch greenswip_robotics module_c_navigation.launch.py
  ```
* **Run Waypoint Commander (in a second terminal):**
  ```bash
  ros2 run greenswip_robotics nav2_commander_task
  ```
* **Trigger Mid-Mission Abort:**
  ```bash
  ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: true}"
  ```

> **Note:** Module C uses a mock navigation server (`mock_nav2_server.py`) for the assignment demonstration. It should not be interpreted as a complete Nav2 deployment executing the configured planner and controller plugins.

---

## Engineering Assumptions

* **Monocular Z-Axis Proximity Scaling (Module B):** Because `sample_path.mp4` is an RGB video stream without depth measurements, target distance is estimated using normalized green pixel area (`moments['m00'] / (255 * width * height)`), smoothly scaling `linear.x` down to `0.0` as the target moves closer to the camera.
* **Ackermann Angular Rate Bound (Module C):** With `max_linear_vel = 0.5 m/s` and `minimum_turning_radius = 1.2 m`, maximum angular velocity is bounded to `v / R = 0.42 rad/s` and in-place rotation is disabled (`use_rotate_to_heading: false`).
* **Non-Blocking Action Cancellation (Module C):** `mock_nav2_server.py` uses `MultiThreadedExecutor` and `ReentrantCallbackGroup` so incoming `/pause_nav` cancellation requests preempt active waypoint execution loops immediately.

---

## License

MIT License. See the `LICENSE` file.

---

## Author

**Harman Pareek**  
B.Tech – 3 rd Year
National Institute of Technology (SVNIT), Surat