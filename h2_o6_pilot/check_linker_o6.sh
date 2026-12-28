#!/bin/bash
set -eu
repo="$HOME/linker-lerobot"
cd "$repo"
export PYTHONPATH="$repo/src:$repo/third_party/primitive/hand_gesture_primitives"
"/usr/bin/python3" -B - <<'PY'
import numpy as np
import sys
sys.path.insert(0, "src/linker_lerobot/robots/hand")
import joint_tables as jt
for side in ('left','right'):
    manifest=jt.manifest("o6",side)
    assert manifest['active_dof']==manifest['sdk_dimension']==6
    lo,hi=jt.limits('o6',side)
    for q in [lo,hi,lo+(hi-lo)*np.arange(6)/5]:
        sdk=jt.radians_to_sdk('o6',q,side)
        np.testing.assert_allclose(jt.sdk_to_radians('o6',sdk,side),q,atol=1e-12)
    print(side,"O6 joint table OK",jt.radians_to_sdk('o6',lo,side))
PY
