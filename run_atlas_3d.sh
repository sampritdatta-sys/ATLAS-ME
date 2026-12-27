#!/usr/bin/env bash
cd "$(dirname "$0")"
if ! python3 -c "import mujoco" >/dev/null 2>&1; then
  echo "MuJoCo is not installed yet. Run: pip install mujoco"
  exit 1
fi
exec python3 python/atlas_3d.py "$@"
