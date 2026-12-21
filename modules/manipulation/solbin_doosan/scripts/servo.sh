#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source "$PWD/scripts/env.sh"
servo_prefix="$PWD/dependencies/moveit_servo/opt/ros/jazzy"
if [[ -x "$servo_prefix/lib/moveit_servo/servo_node" ]]; then
  export AMENT_PREFIX_PATH="$servo_prefix:${AMENT_PREFIX_PATH:-}"
  export LD_LIBRARY_PATH="$servo_prefix/lib:${LD_LIBRARY_PATH:-}"
fi
export ROS_LOG_DIR="$PWD/logs/ros"
mkdir -p "$ROS_LOG_DIR"
exec ros2 launch "$PWD/moveit/servo.launch.py" "$@"
