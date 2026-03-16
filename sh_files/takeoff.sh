#!/bin/zsh
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/../../../.." && pwd)"

source /opt/ros/humble/setup.zsh || exit 1
if [[ -f "${WS_ROOT}/install/setup.zsh" ]]; then
	source "${WS_ROOT}/install/setup.zsh"
fi

ros2 topic pub --once /px4ctrl/takeoff_land quadrotor_msgs/msg/TakeoffLand "{takeoff_land_cmd: 1}"
