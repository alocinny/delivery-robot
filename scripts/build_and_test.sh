#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --symlink-install --parallel-workers "${COLCON_WORKERS:-2}"
source install/setup.bash
colcon test --base-paths src --executor sequential --event-handlers console_direct+
colcon test-result --verbose
python3 -c 'import rclpy; from nav2_msgs.action import NavigateToPose; from robot_fabric_interfaces.action import Deliver'
python3 -m pytest -q tests
