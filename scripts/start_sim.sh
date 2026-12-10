#!/bin/bash
# Запуск симуляції: Gazebo (maze) + ArduPilot SITL + micro-ROS
source ~/fpv_labs/scripts/env.sh
pkill -f "gz sim"; pkill -f ruby; pkill -f arducopter; pkill -f micro_ros; pkill -f parameter_bridge; pkill -f mavproxy
ros2 launch ardupilot_gz_bringup iris_maze.launch.py rviz:=false 2>&1 | tee ~/fpv_labs/sim.log
