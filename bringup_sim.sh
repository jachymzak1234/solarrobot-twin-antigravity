#!/bin/bash
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export SOLARROBOT_REPO_DIR="$REPO_DIR"
export GZ_SIM_RESOURCE_PATH="${REPO_DIR}/worlds:${REPO_DIR}/assets:${GZ_SIM_RESOURCE_PATH}"

# Enable D3D12 hardware acceleration automatically under WSLg when available
if [ -e /dev/dxg ] && [ -z "${GALLIUM_DRIVER:-}" ]; then
  export GALLIUM_DRIVER=d3d12
fi

source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

URDF_XACRO="${REPO_DIR}/assets/urdf/ddm220.urdf.xacro"
URDF_GEN="/tmp/ddm220.urdf"
WORLD="${REPO_DIR}/worlds/pohorelice_worksite.sdf"
TERRAIN_OBJ="${REPO_DIR}/worlds/pohorelice_terrain.obj"

# Compute exact terrain height at spawn origin (0, 0) + small clearance (avoid 52 cm free-fall drop)
SPAWN_Z=$(python3 -c "
import math
best_d, best_z = 1e9, 1.45
try:
    with open('${TERRAIN_OBJ}', 'r') as f:
        for line in f:
            if line.startswith('v '):
                _, xs, ys, zs = line.split()[:4]
                d = math.hypot(float(xs), float(ys))
                if d < best_d:
                    best_d, best_z = d, float(zs)
except Exception:
    pass
print(f'{best_z + 0.05:.3f}')
")

xacro "$URDF_XACRO" repo_dir:="$REPO_DIR" -o "$URDF_GEN"
gz sim -r "$WORLD" &
GZ_PID=$!

# Start ROS <-> Gazebo bridge first so we can wait reliably for /clock
ros2 run ros_gz_bridge parameter_bridge \
  /cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist \
  /odom@nav_msgs/msg/Odometry[gz.msgs.Odometry \
  /wheel_odom@nav_msgs/msg/Odometry[gz.msgs.Odometry \
  /tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V \
  /joint_states@sensor_msgs/msg/JointState[gz.msgs.Model \
  /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
  /imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU \
  /lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked \
  /camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image \
  /camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo \
  /radar/raw_scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan &
BR_PID=$!

echo "Waiting for Gazebo /clock..."
for i in $(seq 1 30); do
  if timeout 1 ros2 topic echo --once /clock >/dev/null 2>&1; then
    break
  fi
  sleep 0.5
done

echo "Spawning rocco_ddm220 at (0, 0, ${SPAWN_Z})..."
ros2 run ros_gz_sim create -name rocco_ddm220 -file "$URDF_GEN" -z "$SPAWN_Z"

ros2 run robot_state_publisher robot_state_publisher "$URDF_GEN" --ros-args -p use_sim_time:=true &
RSP_PID=$!

ros2 run sensor_models synthetic_sensors --ros-args -p use_sim_time:=true &
SENS_PID=$!

ros2 run sensor_models state_estimator --ros-args -p use_sim_time:=true &
EKF_PID=$!

echo "Simulation + dual-antenna RTK sensors + EKF running (use_sim_time=true). Press Ctrl+C to stop."
trap "kill $GZ_PID $RSP_PID $BR_PID $SENS_PID $EKF_PID 2>/dev/null" EXIT
wait $GZ_PID
