#!/bin/bash
# Source ROS, Gazebo and the workspace, then run the command.
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh
source /ws/install/setup.bash
export GAZEBO_MODEL_PATH="/opt/gazebo_models:${GAZEBO_MODEL_PATH}"
export GAZEBO_MODEL_DATABASE_URI=""
exec "$@"
