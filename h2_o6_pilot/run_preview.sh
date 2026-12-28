#!/bin/bash
set -eu
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl
exec "$HOME/.venvs/g1-bimanual/bin/python" preview.py "$@"
