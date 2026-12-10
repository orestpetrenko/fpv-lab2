#!/bin/bash
# Збирання пакета fpv_lab2
source /opt/ros/humble/setup.bash
source /opt/ardu_ws/install/setup.bash
cd ~/fpv_labs
colcon build --symlink-install --packages-select fpv_lab2
