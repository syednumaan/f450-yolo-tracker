#!/usr/bin/env bash
set -e

# Kill all background processes cleanly on Ctrl+C
trap 'echo "Shutting down stack..."; kill 0' EXIT

export GZ_SIM_RESOURCE_PATH=$HOME/f450-yolo-tracker/models:$HOME/f450-yolo-tracker/worlds:$GZ_SIM_RESOURCE_PATH
source /opt/ros/jazzy/setup.bash

echo "[1/4] Starting Gazebo Harmonic..."
gz sim -r f450_tracking.sdf &
sleep 4

echo "[2/4] Starting ros_gz_bridge..."
ros2 run ros_gz_bridge parameter_bridge \
  /f450/camera/image@sensor_msgs/msg/Image[gz.msgs.Image \
  /f450/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image \
  /f450/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo &
sleep 1

echo "[3/4] Starting MAVROS (listening on UDP 14551)..."
ros2 launch mavros apm.launch fcu_url:=udp://:14551@ &
sleep 2

echo "[4/4] Starting YOLO26n Perception..."
source ~/venv-yolo/bin/activate
python3 ~/f450-yolo-tracker/scripts/yolo_perception.py &

echo "=================================================="
echo " All 4 nodes running! Press Ctrl+C to stop all."
echo "=================================================="
wait
