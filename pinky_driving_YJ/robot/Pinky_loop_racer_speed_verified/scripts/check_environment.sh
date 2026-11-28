#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
source "$HOME/pinky_pro/install/setup.bash"
python3 - <<'PY'
import importlib,glob
for name in ['rclpy','numpy','scipy','PIL']:
    try:importlib.import_module(name);print(name,'OK')
    except ImportError:raise SystemExit(name+' missing')
try:import cv2;print('USB camera OpenCV: OK')
except ImportError:print('USB camera OpenCV: NOT INSTALLED (ROS image input still works)')
print('Video devices:',glob.glob('/dev/video*'))
PY
ros2 topic info /scan
ros2 topic info /odom
ros2 topic info /cmd_vel
ros2 topic list -t | grep -E 'Image|CameraInfo' || true
