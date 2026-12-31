#!/bin/bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
export GZ_SIM_RESOURCE_PATH="/mnt/d/solarrobot_twin_project/worlds:$GZ_SIM_RESOURCE_PATH"

URDF_XACRO="/mnt/d/solarrobot_twin_project/assets/urdf/ddm220.urdf.xacro"
URDF_GEN="/tmp/ddm220.urdf"
WORLD="/mnt/d/solarrobot_twin_project/worlds/pohorelice_worksite.sdf"

xacro "$URDF_XACRO" -o "$URDF_GEN"
gz sim -r "$WORLD" &
GZ_PID=$!
sleep 3

ros2 run ros_gz_sim create -name rocco_ddm220 -file "$URDF_GEN" -z 1.95
ros2 run robot_state_publisher robot_state_publisher "$URDF_GEN" &
RSP_PID=$!
ros2 run ros_gz_bridge parameter_bridge \
  /cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist \
  /odom@nav_msgs/msg/Odometry[gz.msgs.Odometry \
  /wheel_odom@nav_msgs/msg/Odometry[gz.msgs.Odometry \
  /tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V \
  /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
  /imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU \
  /lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked \
  /camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image \
  /camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo \
  /radar/raw_scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan &
BR_PID=$!

ros2 run sensor_models synthetic_sensors &
SENS_PID=$!

echo "Simulace + vsech 7 senzoru bezi. Pro ukonceni stisknete Ctrl+C."
trap "kill $GZ_PID $RSP_PID $BR_PID $SENS_PID 2>/dev/null" EXIT
wait $GZ_PID
