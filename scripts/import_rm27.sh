#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
builtin=assets/GROUND_RM27.glb
default="$builtin"
if [[ ! -f "$default" ]]; then
  default=/mnt/c/Users/Jay/daedalus-vision-simulation/daedalus-simulator/assets/GROUND_RM27.glb
fi
mesh="${1:-$default}"
if [[ ! -f "$mesh" ]]; then
  echo 'Pass the RMUC2027 tessellated GLB as the first argument.' >&2
  exit 1
fi
if [[ ! "$mesh" -ef "$builtin" ]]; then
  install -m 0644 "$mesh" "$builtin"
fi
OPENBLAS_NUM_THREADS="${RM_NAV_BLAS_THREADS:-1}" .venv/bin/python -m rm_nav.assets
