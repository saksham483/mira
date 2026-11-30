#!/bin/bash
set -e

unset VIRTUAL_ENV
unset PYTHONHOME
# Clear legacy ROS_LOCALHOST_ONLY baked into controls.Dockerfile (Jazzy deprecates it;
# loopback isolation is enforced via CYCLONEDDS_URI)
unset ROS_LOCALHOST_ONLY

source /opt/ros/jazzy/setup.bash
if [ -f "/workspace/install_controls/setup.bash" ]; then
    source /workspace/install_controls/setup.bash
fi

exec "$@"
