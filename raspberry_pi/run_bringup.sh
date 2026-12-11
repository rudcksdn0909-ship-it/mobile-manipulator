#!/bin/bash
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export ROS_DOMAIN_ID=30 TURTLEBOT3_MODEL=waffle_pi LDS_MODEL=LDS-03
exec ros2 launch turtlebot3_manipulation_bringup hardware.launch.py
