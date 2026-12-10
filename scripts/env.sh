#!/bin/bash
source /opt/ros/humble/setup.bash
source /opt/ardu_ws/install/setup.bash
[ -f ~/fpv_labs/install/setup.bash ] && source ~/fpv_labs/install/setup.bash
export GZ_VERSION=harmonic
export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:/opt/ardu_ws/install/ardupilot_gazebo/share:/opt/ardu_ws/install/ardupilot_gz_description/share
export SDF_PATH=$GZ_SIM_RESOURCE_PATH
