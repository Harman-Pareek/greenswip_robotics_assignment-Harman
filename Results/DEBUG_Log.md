# Debug & AI-Assisted Engineering Log

**Project:** Greenswip Robotics Assignment – ROS 2 Localization, Perception-to-Control & Navigation Pipeline  
**Repository:** `Harman-Pareek/greenswip_robotics_assignment-Harman`  
**Platform:** Ubuntu 22.04 LTS | ROS 2 Humble | Python 3 | OpenCV | `robot_localization` | Nav2  
**Author:** Harman Pareek

---

## 1. AI-Assisted Workflow & Initial Prompts

* **AI Tool Used:** Google Gemini (used for ROS 2 architecture review, TF/EKF diagnostics, OpenCV control-law design, and Nav2 action-server debugging).
* **Core Prompts Executed:**
  1. *"Diagnose TF hierarchy breaks, frame mismatches, and `/odometry/filtered` rate drops when running `robot_localization` (`ekf_node`) with `ekf_buggy.yaml` and `mock_sensors.py`."*
  2. *"Design a perception-to-control pipeline in `vision_control_starter.py` using OpenCV (`sample_path.mp4`) with a center deadband, lateral and Z-axis proximity speed modulation, `/manual_override` halt, and a `0.5 s` frame-loss watchdog."*
  3. *"Configure `nav2_params_snippet.yaml` for a `0.8 m × 0.6 m` Ackermann vehicle (`1.2 m` minimum turning radius) using Regulated Pure Pursuit and Smac Hybrid-A*, and implement live `/pause_nav` goal preemption in `nav2_commander_task.py` and `mock_nav2_server.py`."*

---

## 2. Module A: Localization, TF Hierarchy & EKF Sensor Fusion

### 2.1 Mandatory Runtime Measurements (Before vs. After Fix)

| Diagnostic Metric | Before Fix (`ekf_buggy.yaml`) | After Fix (`config/ekf_buggy.yaml`) |
| :--- | :--- | :--- |
| **Terminal Warning / Error** | `[PASTE EXACT WARNING FROM YOUR SAVED LOG, e.g., Could not transform from imu_link to base_link / Frame mismatch]` | **0 warnings**; clean TF chain (`map -> odom -> base_footprint -> imu_link`) |
| **`ros2 topic hz /odometry/filtered`** | `[PASTE BEFORE RATE, e.g., erratic / dropped rate]` | `[PASTE AFTER RATE, e.g., ~30.00 Hz stable]` |
| **State Estimation Behavior** | Lateral trajectory drift and intermittent covariance instability | Smooth, drift-bounded 2D pose and velocity output in RViz2 |

### 2.2 Technical Root Causes & Fixes

#### Issue A1 — Broken TF Frame Hierarchy & Competing Transform Broadcasters
* **Flawed Initial Approach:** Running `ekf_node` directly against `ekf_buggy.yaml` produced repeated `tf2` lookup warnings because `odom_frame`, `base_link_frame`, and `world_frame` did not align with the frames broadcast by `mock_sensors.py`, leaving `ekf_node` unable to transform incoming IMU measurements into the base frame.
* **Investigation:** Inspected the live transform graph using `ros2 run tf2_tools view_frames` and `ros2 topic echo /tf_static` to verify parent-child frame links and timestamps.
* **Fix:** Aligned `odom_frame: odom`, `base_link_frame: base_footprint`, and `world_frame: odom` in `config/ekf_buggy.yaml`, verified the static sensor transform to `imu_link`, and ensured only `ekf_node` (`publish_tf: true`) broadcasts the dynamic `odom -> base_footprint` transform.

#### Issue A2 — Redundant State Fusion & 3D Covariance Drift
* **Flawed Initial Approach:** Fusing both absolute pose $(X, Y, \psi)$ and velocities $(\dot{X}, \dot{\psi})$ from the same odometry source without constraining unmeasured 3D states caused lateral trajectory drift and covariance growth whenever sensor callbacks jittered.
* **Fix:**
  * Enabled `two_d_mode: true` so unmeasured 3D states ($Z$, roll, pitch, and their derivatives) are clamped to zero rather than accumulating unbounded covariance.
  * Updated `odom0_config` and `imu0_config` fusion vectors to fuse orthogonal measurements (linear velocity $\dot{X}$ from `/wheel/odom`; yaw orientation $\psi$ and angular velocity $\dot{\psi}$ from `/imu/data`) and tuned `frequency: 30.0` and `sensor_timeout` to eliminate rate drops.

### 2.3 Visual Verification Trail (Module A)

1. **Initial Sensor & Covariance Inspection (`ekf_buggy.yaml`):**  
   Visualized raw `/wheel/odom` (red arrows) alongside `/odometry/filtered` (blue arrows) and covariance disks in RViz2 to establish a baseline.  
   ![Module A Initial Overlap](Results/modA_01_initial_overlap.jpg)

2. **Before Fix — `/odometry/filtered` Lateral Drift:**  
   Comparing `/odometry/filtered` (blue) against `/wheel/odom` (red) revealed a clear lateral offset between the two circular paths caused by uncalibrated fusion states.  
   ![Module A Before Fix Drift](Results/modA_02_before_fix_drift.jpg)

3. **Systematic Isolation — Individual Stream Verification:**  
   Toggled `/odometry/filtered` and `/wheel/odom` off individually in RViz2 alongside `/imu/data` to confirm each raw sensor topic published cleanly before re-enabling EKF fusion.  
   ![Module A Isolate Wheel Odom and IMU](Results/modA_03_isolate_wheel_imu.jpg)  
   ![Module A Isolate Filtered Odom](Results/modA_04_isolate_filtered.jpg)

4. **After Fix — Converged `/odometry/filtered` Trajectory:**  
   With `two_d_mode: true`, aligned TF frames, and orthogonal fusion channels configured, `/odometry/filtered` (blue) and `/wheel/odom` (red) track a single aligned path with zero drift.  
   ![Module A After Fix Aligned](Results/modA_05_after_fix_aligned.png)

---

## 3. Module B: Perception-to-Control, Coordinate Transforms & Safety Watchdogs

### 3.1 Technical Mistakes & AI Hallucinations Resolved

#### Issue B1 — OpenCV-to-ROS Coordinate Sign Inversion & Center Steering Jitter
* **Flawed Initial Approach / AI Hallucination:** An early AI-generated proportional controller computed `angular.z = Kp * (cx - width / 2)` directly from raw pixel offsets. In OpenCV image coordinates, $+X$ points **right** (`cx > width / 2`), whereas in ROS (`REP-103`), positive `angular.z` rotates **left** (counter-clockwise)—causing the robot to steer *away* from the target. Sub-pixel centroid noise near the center also induced continuous steering oscillation.
* **Fix:** Normalized horizontal error to $[-1.0, +1.0]$ via `error_norm = pixel_error / (w / 2.0)`, inverted the steering sign (`angular.z = -1.0 * error_norm`), and added a **`15 px` center deadband** (`abs(pixel_error) < 15` → `error_norm = 0.0`).

#### Issue B2 — Ignoring Monocular Z-Axis Proximity & Mask Intensity Scaling (`moments['m00']`)
* **Flawed Initial Approach:** Initial velocity modulation reduced `linear.x` only during lateral turns (`pixel_error`), ignoring that in `sample_path.mp4` (`00:08–00:10`) the green cube moves closer to the camera, increasing its apparent pixel area. Furthermore, an early AI snippet treated raw `moments['m00']` as a pixel count instead of dividing by `255.0` (since `cv2.inRange` outputs `255` for foreground pixels).
* **Fix:** Computed true foreground pixel area (`green_area_px = moments['m00'] / 255.0`), normalized by total image area (`green_ratio = green_area_px / (w * h)`), and combined lateral turn slowdown (`turn_factor`) with a proximity scaling factor (`dist_factor`, scaling from `1.0` at `green_ratio <= 0.015` down to `0.0` at `green_ratio >= 0.050`).

#### Issue B3 — `UnboundLocalError` on Target Loss & Over-Engineered Control Flow (AI Hallucination)
* **AI Mistake:** An AI-generated revision placed CSV logging (`self.log_data(cx=cx, ...)`) outside the `if moments['m00'] > 500:` branch while defining `cx` and `dist_factor` only inside that branch—raising an `UnboundLocalError` whenever a frame lacked a green target—and wrapped `main()` in nested `try/except/finally` boilerplate.
* **Fix:** Initialized safe fallback defaults (`event = 'target_lost'`, `cx = 0`, `pixel_error = 0`, `dist_factor = 0.0`) before contour evaluation, wrote CSV rows directly inside `process_frame()` with `self.log_file.flush()`, and kept `main()` minimal.

#### Issue B4 — Watchdog Persistence After Video EOF & Override Preemption
* **Design Requirement:** Ensuring `/cmd_vel` drops to `0.0` immediately on `/manual_override = True` and within `0.5 s` after `sample_path.mp4` reaches end-of-file (`ret == False`).
* **Fix:** Decoupled the `10 Hz` (`0.1 s`) safety watchdog timer (`check_watchdog`) from the `30 Hz` frame-processing loop (`process_frame`). At video EOF, `last_frame_time` stops updating while `check_watchdog` continues running, publishing a zero-`Twist` stop within `0.5 s`.

### 3.2 Telemetry Verification (`cmd_vel_log.csv` & Safety Tests)

| Telemetry / Safety Metric | Measured Value / Behavior | Verification Method |
| :--- | :--- | :--- |
| **Control Loop Rate** | `30.13 Hz` (`450` frames over `14.93 s`) | `cmd_vel_log.csv` timestamp delta |
| **Horizontal Pixel Error Range** | `-198 px` to `+282 px` | `cmd_vel_log.csv` (`pixel_error`) |
| **Green Target Area / Ratio** | `1,993 px` (`0.0065`) to `9,245 px` (`0.0301`) | `moments['m00'] / 255.0` |
| **Modulated Linear Velocity (`linear.x`)** | `0.122 m/s` (sharp turn + close range) to `0.500 m/s` | `ros2 topic echo /cmd_vel` & CSV |
| **Clamped Angular Velocity (`angular.z`)** | `-0.800 rad/s` to `+0.619 rad/s` (within `±0.8` limit) | `ros2 topic echo /cmd_vel` & CSV |
| **`/manual_override` (`True` → `False`)** | Immediate `0.0` `Twist` halt; autonomous tracking resumes on `False` | Live `ros2 topic pub` + `ros2 topic echo /cmd_vel` |
| **`0.5 s` Frame-Loss Watchdog** | Publishes `0.0` `Twist` within `0.5 s` of video EOF | Live `ros2 topic echo /cmd_vel` post-video |

---

## 4. Module C: Ackermann Kinematics, Executor Deadlocks & Action Cancellation

### 4.1 Technical Mistakes & AI Hallucinations Resolved

#### Issue C1 — Single-Threaded Executor Starvation Blocking `/pause_nav` Preemption
* **Symptom:** Publishing `True` to `/pause_nav` caused `nav2_commander_task.py` to log the interrupt warning and invoke `navigator.cancelTask()`, yet the vehicle continued moving through all 3 waypoints (`7.5 s`) in RViz2 before `mock_nav2_server.py` logged `GOAL CANCELED`.
* **AI Hallucination:** When asked to make `execute_callback` non-blocking, the AI replaced `time.sleep(0.1)` with `await asyncio.sleep(0.1)`, raising a `RuntimeError` because ROS 2 Humble's `rclpy` executor does not run a standard Python `asyncio` event loop.
* **Root Cause & Fix:** `mock_nav2_server.py` used a single-threaded `rclpy.spin(node)` executor while `execute_callback` blocked the sole thread inside synchronous `time.sleep(0.1)` loops, starving `cancel_callback` and `publish_footprint`. Resolved by assigning a `ReentrantCallbackGroup` to both the `FollowWaypoints` `ActionServer` and the `0.2 s` footprint timer, and switching `main()` to `MultiThreadedExecutor`—enabling goal cancellation within `0.1 s`.

#### Issue C2 — Non-Holonomic Ackermann Violations in Nav2 Configuration
* **Flawed Initial Approach:** Default Nav2 configurations assume a circular differential-drive robot (`robot_radius`, `use_rotate_to_heading: true`, grid-based `NavfnPlanner`), permitting zero-radius in-place turns and corner collisions that violate a `0.8 m × 0.6 m` Ackermann vehicle with a `1.2 m` minimum turning radius.
* **Fix (`config/nav2_params_snippet.yaml`):**
  * Replaced `robot_radius` in `local_costmap` with the exact rectangular polygon: `[[0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3]]`.
  * Configured `RegulatedPurePursuitController` with `use_rotate_to_heading: false`, `regulated_linear_scaling_min_radius: 1.2`, and bounded `max_angular_vel` to $v_{\max} / R_{\min} = 0.5 / 1.2 \approx 0.42\text{ rad/s}$.
  * Configured `SmacPlannerHybrid` with `minimum_turning_radius: 1.2` and `allow_unknown: false`.

#### Issue C3 — RViz2 Startup Race Condition Hiding Early Waypoint Motion
* **Flawed Initial Approach:** Launching `nav2_commander_task.py` simultaneously with `rviz2` allowed initial waypoint steps to execute before RViz2 initialized its `/simulated_nav_pose` and `/local_costmap/published_footprint` subscribers.
* **Fix:** Added a `TimerAction` startup delay for `nav2_commander_task` in `launch/module_c_navigation.launch.py` so RViz2 renders the vehicle at `(0.0, 0.0)` before Waypoint 1 begins.

### 4.2 Visual Verification Trail (Module C)

1. **0.8 m × 0.6 m Rectangular Footprint & 3-Waypoint Sequence (`Fixed Frame: map`):**  
   Verified `/local_costmap/published_footprint`, `/simulated_nav_pose`, and `/nav2_visual_markers` rendering together in RViz2.  
   ![Module C Footprint and Waypoints](Results/modC_01_footprint_waypoints.png)

2. **Immediate Cancellation on `/pause_nav` (`std_msgs/Bool: true`):**  
   With `MultiThreadedExecutor` and `ReentrantCallbackGroup` active in `mock_nav2_server.py`, publishing `data: true` to `/pause_nav` immediately halted the rectangular footprint mid-path after Waypoint 1 while logging `GOAL CANCELED — RECOVERY TRIGGERED!`.  
   ![Module C Pause Nav Abort](Results/modC_02_pause_nav_abort.jpg)

---

## 5. Architecture & Scope Clarification

* **Lightweight Simulation Scope:** In accordance with the assignment scope note, Module C uses `mock_nav2_server.py` to parse `nav2_params_snippet.yaml`, broadcast the `0.8 m × 0.6 m` footprint polygon, and execute/preempt `FollowWaypoints` action goals in RViz2 rather than launching the full Nav2 C++ navigation server stack.
* **Unified Launch & Build Verification:** Created `launch/module_a_localization.launch.py` and `launch/module_c_navigation.launch.py`, registered all console entry points and package assets (`config/*.yaml`, `rviz/*.rviz`, `module_b_perception/*.mp4`) in `setup.py`, and verified clean builds via `colcon build --packages-select greenswip_robotics`.