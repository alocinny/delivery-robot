#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
docker info >/dev/null
docker build -t robot-fabric:jazzy .
tty=()
if [[ -t 0 && -t 1 ]]; then
  tty=(-it)
fi
if [[ $# == 0 ]]; then
  set -- bash
fi
exec docker run --rm "${tty[@]}" --network host --ipc host --user "$(id -u):$(id -g)" \
  -e ROS_LOG_DIR=/tmp/robot-fabric-logs -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}" \
  -v "$PWD:/ws" -w /ws robot-fabric:jazzy "$@"
