#!/usr/bin/env bash
# Fallback for contract tests when apt access is unavailable. Does not install Nav2 runtime/SLAM.
set -euo pipefail
cd "$(dirname "$0")/.."
docker info >/dev/null
contracts_cache="${ROBOT_FABRIC_DEPS:-$PWD/.runtime/dependency-cache}"
nav_commit=94d1c2a345dda6ff637e6a72c9101d927ee99f19
mkdir -p "$contracts_cache"
if [ ! -d "$contracts_cache/navigation2/.git" ]; then
  git clone --depth 1 --branch jazzy --filter=blob:none --sparse \
    https://github.com/ros-navigation/navigation2.git "$contracts_cache/navigation2"
  if [ "$(git -C "$contracts_cache/navigation2" rev-parse HEAD)" != "$nav_commit" ]; then
    git -C "$contracts_cache/navigation2" fetch --depth 1 origin "$nav_commit"
    git -C "$contracts_cache/navigation2" checkout --detach "$nav_commit"
  fi
fi
if [ "$(git -C "$contracts_cache/navigation2" rev-parse HEAD)" != "$nav_commit" ]; then
  echo 'Dependency cache commit differs; use a fresh ROBOT_FABRIC_DEPS and fetch the documented commit.' >&2
  exit 1
fi
git -C "$contracts_cache/navigation2" sparse-checkout add nav2_common nav2_msgs
docker run --rm --user "$(id -u):$(id -g)" \
  -e ROS_LOG_DIR=/tmp/robot-fabric-logs -e ROS_DOMAIN_ID=43 -e CMAKE_BUILD_PARALLEL_LEVEL=2 \
  -v "$PWD:/ws" -v "$contracts_cache/navigation2:/deps:ro" -w /ws \
  ghcr.io/ros-navigation/navigation2:jazzy@sha256:243dec3ba8c7d7af47c27bd87056e8271c3a894d578d7860919e2d395a43724c \
  bash -c 'source /opt/underlay_ws/install/setup.bash; colcon --log-base log/nav2-contracts build --base-paths /deps/nav2_common /deps/nav2_msgs src --symlink-install --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF && source install/setup.bash && python3 -c "from nav2_msgs.action import NavigateToPose; from robot_fabric_interfaces.action import Deliver" && python3 -m pytest -q tests'
