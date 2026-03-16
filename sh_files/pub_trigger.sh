#!/bin/zsh
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/../../../.." && pwd)"

source /opt/ros/humble/setup.zsh || exit 1
if [[ -f "${WS_ROOT}/install/setup.zsh" ]]; then
  source "${WS_ROOT}/install/setup.zsh"
fi

ros2 topic pub --once /move_base_simple/goal geometry_msgs/msg/PoseStamped "{header: {frame_id: ''}, pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 0.0}}}"