#!/bin/bash
set -e
cd "$(dirname "$0")"
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
export HF_HOME="$tmp/hf" HF_HUB_OFFLINE=1 HF_DATASETS_OFFLINE=1 CUDA_VISIBLE_DEVICES=""
/usr/bin/python3 -B keyboard_mock.py "$tmp"
"$HOME/miniforge3/envs/lerobot/bin/python" -B check_pipeline.py dataset "$tmp"
