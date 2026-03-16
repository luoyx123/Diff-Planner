#!/bin/zsh
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/../../../.." && pwd)"

source /opt/ros/humble/setup.zsh || exit 1
if [[ -f "${WS_ROOT}/install/setup.zsh" ]]; then
	source "${WS_ROOT}/install/setup.zsh"
fi

mav_cmd_long() {
	local cmd="$1"
	local p1="$2"
	local p2="$3"
	local p3="$4"
	local p4="$5"
	local p5="$6"
	local p6="$7"
	local p7="$8"
	ros2 service call /mavros/cmd/command mavros_msgs/srv/CommandLong "{broadcast: false, command: ${cmd}, confirmation: 0, param1: ${p1}, param2: ${p2}, param3: ${p3}, param4: ${p4}, param5: ${p5}, param6: ${p6}, param7: ${p7}}"
}

echo 'nv' | sudo -S chmod 777 /dev/tty* & sleep 1
ros2 launch mavros px4.launch & sleep 6
mav_cmd_long 511 105 5000 0 0 0 0 0 & sleep 1
mav_cmd_long 511 31 5000 0 0 0 0 0 & sleep 1
ros2 launch realsense2_camera rs_camera.launch & sleep 10
ros2 launch vins vins_d435.launch & sleep 1
ros2 launch diff_planner exp_rviz.launch.py & sleep 1
wait
