#!/bin/bash
set -e
cd "$(dirname "$0")"
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
export HF_HOME="$tmp/hf" HF_HUB_OFFLINE=1 HF_DATASETS_OFFLINE=1 CUDA_VISIBLE_DEVICES="" HF_DATASETS_DISABLE_PROGRESS_BARS=1
(source /opt/ros/jazzy/setup.bash && /usr/bin/python3 -B check_pipeline.py ros "$tmp")
py="$HOME/miniforge3/envs/lerobot/bin/python"
"$py" -B check_pipeline.py dataset "$tmp"
"$py" -B check_act.py
