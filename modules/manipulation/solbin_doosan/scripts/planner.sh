#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source "$PWD/scripts/env.sh"
export ROS_LOG_DIR="$PWD/logs/ros"
mkdir -p "$ROS_LOG_DIR"
exec ros2 launch "$PWD/moveit/real_planner.launch.py" "$@"
