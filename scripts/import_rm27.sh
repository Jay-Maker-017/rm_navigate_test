#!/usr/bin/env bash
set -euo pipefail
if [[ $# -gt 1 ]]; then
  echo "Usage: $0 [RM27.glb]" >&2
  exit 2
fi
root=$(cd -- "$(dirname -- "$0")/.." && pwd)
builtin="$root/assets/GROUND_RM27.glb"
mesh="${1:-$builtin}"
if [[ ! -s "$mesh" ]]; then
  echo "Missing or empty $mesh. Restore assets/GROUND_RM27.glb or pass a replacement GLB." >&2
  exit 1
fi
if [[ ! "$mesh" -ef "$builtin" ]]; then
  install -m 0644 -- "$mesh" "$builtin"
fi
cd -- "$root"
OPENBLAS_NUM_THREADS="${RM_NAV_BLAS_THREADS:-1}" .venv/bin/python -m rm_nav.assets
