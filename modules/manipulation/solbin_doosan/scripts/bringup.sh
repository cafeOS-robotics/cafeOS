#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source "$PWD/scripts/env.sh"
if [[ "${SOLBIN_DRIVER_EXTENSION:-0}" == 1 ]]; then
  source "$PWD/driver_overlay/install/local_setup.bash"
fi
unset CYCLONEDDS_URI
export ROS_LOG_DIR="$PWD/logs/ros"
mkdir -p "$ROS_LOG_DIR"
# User must confirm physical work area and start this in a terminal.
# The vendor hardware driver may request Servo ON during initialization.
exec ros2 launch "$PWD/description/bringup.launch.py" "$@"
