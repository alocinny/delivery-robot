#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
docker build -t robot-fabric:jazzy .
docker run --rm -it --network host --ipc host --user "$(id -u):$(id -g)"   -e ROS_LOG_DIR=/tmp/robot-fabric-logs \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"   -v "$PWD:/ws" -w /ws robot-fabric:jazzy bash
