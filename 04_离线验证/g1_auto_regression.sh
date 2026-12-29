#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../h2_o6_pilot"
export OPENBLAS_NUM_THREADS=1
py="$HOME/.venvs/g1-bimanual/bin/python"
tmp=$(mktemp -d)
trap 'rm -f "$tmp/check"; rmdir "$tmp"' EXIT
for name in test_g1_gravity_hold test_g1_feedback_gate test_g1_auto_candidate test_g1_bilateral; do
    g++ -std=c++17 -Wall -Wextra -O2 "$name.cpp" -o "$tmp/check"
    "$tmp/check"
done
"$py" -B g1_bilateral_bench.py
"$py" -B g1_drag_bench.py
"$py" -B g1_drag_bench.py --candidate
g++ -DDAMPED -std=c++17 -Wall -Wextra -O2 test_g1_auto_candidate.cpp -o "$tmp/check"
"$tmp/check"
"$py" -B g1_drag_bench.py --damped
"$py" -B g1_drag_bench.py --candidate --replay
"$py" -B g1_drag_bench.py --damped --replay --ramp
g++ -DDAMPED -DG1_SIM_INTENT -std=c++17 -Wall -Wextra -O2 test_g1_auto_candidate.cpp -o "$tmp/check"
"$tmp/check"
"$py" -B g1_drag_bench.py --intent
"$py" -B g1_drag_bench.py --intent --replay --ramp
