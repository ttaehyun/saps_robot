#!/usr/bin/env bash
set -e

if [ -f "/opt/ros/humble/setup.bash" ]; then
    source /opt/ros/humble/setup.bash
fi
if [ -f "/home/a/saps_robot/saps_ws/install/setup.bash" ]; then
    source /home/a/saps_robot/saps_ws/install/setup.bash
fi

export ROS_DOMAIN_ID=7

echo "[Launch] Starting VL53L8CX Node and RViz2 (ROS_DOMAIN_ID=7)..."
ros2 launch vl53l8cx_ft232h view_tof.launch.py
