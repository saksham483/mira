#!/bin/bash
set -e

unset VIRTUAL_ENV
unset PYTHONHOME
unset ROS_LOCALHOST_ONLY

source /opt/ros/humble/setup.bash
if [ -f "/workspace/install_perception/setup.bash" ]; then
    source /workspace/install_perception/setup.bash
fi

exec "$@"
