#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
for asset in install/setup.bash .venv/bin/python assets/{nav_scene,guibu_assets,guibu_body}.xml; do
  if [[ ! -f "$asset" ]]; then
    echo "Missing $asset; follow the setup steps in README.md." >&2
    exit 1
  fi
done
for asset in assets/{arena.xml,arena.obj,terrain.npz,prior.pcd}; do
  if [[ ! -s "$asset" ]]; then
    ./scripts/import_rm27.sh
    break
  fi
done
if [[ ! -s assets/passages.npz || config/passages.json -nt assets/passages.npz \
      || scripts/bake_passages.py -nt assets/passages.npz || assets/arena.obj -nt assets/passages.npz ]]; then
  OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/bake_passages.py
fi
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-27}"
export ROS_LOCALHOST_ONLY="${RM_NAV_LOCALHOST_ONLY:-1}"
export OPENBLAS_NUM_THREADS="${RM_NAV_BLAS_THREADS:-1}"
.venv/bin/python -c 'import launch, launch_ros, rm_nav.terrain'
exec .venv/bin/python /opt/ros/humble/bin/ros2 launch "$PWD/launch/rm27.launch.py" "$@"
