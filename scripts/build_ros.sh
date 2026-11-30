#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
ros_setup=/opt/ros/humble/setup.bash
if [[ ! -r "$ros_setup" ]]; then
  echo "Missing ROS 2 Humble: $ros_setup. See README.md for setup." >&2
  exit 1
fi
source "$ros_setup"
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-3}"
colcon build --executor sequential --merge-install --build-base build/ros --base-paths \
  third_party/livox_ros_driver2 third_party/point_lio third_party/small_gicp_relocalization \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DFETCHCONTENT_FULLY_DISCONNECTED=ON
