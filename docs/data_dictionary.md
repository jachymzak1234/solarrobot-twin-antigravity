# Data Dictionary & Message Interface Specification

Document version: 0.1  
Project: Solar Robot Digital Twin (`solarrobot_twin_project`)  
Reference: UTIA research concept v0.1

---

## 1. Overview of Data Separation

In accordance with the guiding principles, three data tiers are strictly decoupled:

1. **Ground Truth (`/ground_truth/*`)**: True pose, heading, and velocity published by the physics simulation. Used exclusively for benchmarking and validation.
2. **Synthetic Measurements (`/sensor/*`)**: Simulated raw sensor streams subject to configurable noise, biases, dropouts, latency, and degradation.
3. **Estimated State (`/localization/*`)**: Output of state estimation/sensor fusion filters (e.g., EKF/UKF). Evaluated against ground truth.

---

## 2. Topic & Interface Catalog

| Topic / Stream | Type / Format | Default Rate | Description |
| :--- | :--- | :--- | :--- |
| `/ground_truth/pose` | `geometry_msgs/msg/PoseStamped` | 50 Hz | True 3D position and orientation in `map` frame |
| `/ground_truth/twist` | `geometry_msgs/msg/TwistStamped` | 50 Hz | True linear and angular velocities in `base_link` frame |
| `/sensor/gnss/fix` | `sensor_msgs/msg/NavSatFix` | 5–10 Hz | Simulated GNSS fix (lat, lon, alt) with covariance |
| `/sensor/gnss/pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | 5–10 Hz | Converted local metric pose in `map` frame |
| `/sensor/imu/data` | `sensor_msgs/msg/Imu` | 100 Hz | 3-axis angular rates and accelerations in `imu_link` |
| `/machine/state` | `std_msgs/msg/String` / Custom Msg | 10 Hz / on change | Current task state, active target ID, fault code |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 10–20 Hz | Target forward linear ($v_x$) and yaw rate ($\omega_z$) |

---

## 3. Machine State Enumeration

The task execution state machine logs all transitions with standard ISO-8601 or ROS 2 nanosecond timestamps:

- `IDLE`: Machine powered on, awaiting scenario start.
- `TRAVEL`: Autonomous navigation towards designated target drilling coordinate.
- `ALIGN`: Fine positioning and heading orientation at target coordinate.
- `ANCHOR`: Deployment of stabilizing outriggers/jacks.
- `DRILL`: Simulated vertical auger penetration to target depth.
- `VERIFY`: Depth and orientation check of completed anchor.
- `COMPLETE`: Scenario/target completed successfully.
- `FAULT`: Safety stop triggered by sensor loss, timeout, or boundary violation.

---

## 4. Export Formats

- **ROS 2 Bags (`rosbag2`)**: High-rate binary capture of all active topics for determinism and replay.
- **CSV Evaluation Log**:
  - Columns: `timestamp_s`, `target_id`, `state`, `gt_x`, `gt_y`, `gt_yaw`, `est_x`, `est_y`, `est_yaw`, `pos_error_m`, `heading_error_deg`, `gnss_status`.
