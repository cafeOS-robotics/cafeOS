#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source "$PWD/scripts/env.sh"
unset CYCLONEDDS_URI
export ROS_DOMAIN_ID=49
export ROS_LOCALHOST_ONLY=1
exec ros2 launch "$PWD/moveit/simulation.launch.py"
