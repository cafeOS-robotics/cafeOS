#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source "$PWD/scripts/env.sh"
unset CYCLONEDDS_URI
export ROS_LOG_DIR="$PWD/logs/ros"
mkdir -p "$ROS_LOG_DIR"
# Read-only visualization uses the existing ROS driver.
exec ros2 launch "$PWD/description/visualize.launch.py" "$@"
