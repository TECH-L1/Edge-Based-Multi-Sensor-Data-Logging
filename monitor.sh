#!/bin/bash
WS=/home/asecorin/Desktop/Multi_sensor_logging_ROS_260314
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export AMENT_PREFIX_PATH="$WS/install/multi_sensor_logging:${AMENT_PREFIX_PATH:-}"
export PYTHONPATH="/home/asecorin/Desktop/data/.venv/lib/python3.10/site-packages:${PYTHONPATH:-}"
ros2 run multi_sensor_logging monitor_node
