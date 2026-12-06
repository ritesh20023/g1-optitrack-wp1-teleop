#!/usr/bin/env bash
set -euo pipefail
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SERVER_IP="${1:-10.8.9.191}"
RB_NAMES_JSON='{"1015":"Front","1016":"Head_marker","1017":"Left_hand","1018":"Right_hand"}'
exec python3 "${SCRIPT_DIR}/natnet_ros2_bridge.py" --server "${SERVER_IP}" --rb-names-json "${RB_NAMES_JSON}"
