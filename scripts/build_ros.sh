#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
pb=upstream/pb2025_sentry_nav
pin=8b23e297279a1eebba2f7a72659f2cd9e25c8c22
if [[ ! -d "$pb/.git" ]]; then
  git init "$pb"
  git -C "$pb" remote add origin https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav.git
  git -C "$pb" fetch --depth 1 origin "$pin"
  git -C "$pb" checkout --detach FETCH_HEAD
fi
if [[ "$(git -C "$pb" rev-parse HEAD)" != "$pin" ]]; then
  echo "Unexpected pb2025_sentry_nav revision; restore $pin" >&2
  exit 1
fi
git -C "$pb" submodule update --init --depth 1 livox_ros_driver2 point_lio small_gicp_relocalization
gicp=upstream/small_gicp
gicp_pin=ad7271525934970ce94a65d473a13926eabc7056
if [[ ! -d "$gicp/.git" ]]; then
  git init "$gicp"
  git -C "$gicp" remote add origin https://github.com/koide3/small_gicp.git
  git -C "$gicp" fetch --depth 1 origin "$gicp_pin"
  git -C "$gicp" checkout --detach FETCH_HEAD
fi
if [[ "$(git -C "$gicp" rev-parse HEAD)" != "$gicp_pin" ]]; then
  echo "Unexpected small_gicp revision; restore $gicp_pin" >&2
  exit 1
fi
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-3}"
colcon build --executor sequential --merge-install --base-paths \
  "$pb/livox_ros_driver2" "$pb/point_lio" "$pb/small_gicp_relocalization" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  "-DFETCHCONTENT_SOURCE_DIR_SMALL_GICP=$PWD/$gicp"
