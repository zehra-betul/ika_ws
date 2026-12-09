#!/bin/bash
# Kill leftover Gazebo and ROS processes from previous runs
pkill -9 gzserver
pkill -9 gzclient
pkill -9 -f slam_toolbox
pkill -9 -f ekf_node
sleep 2
echo "cleaned"
