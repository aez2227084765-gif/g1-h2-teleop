"""Local preview only. No ROS, DDS or hardware connections."""
from pathlib import Path
import sys
import numpy as np
root = Path.home() / "linker-lerobot"
sys.path[:0] = [str(root/"src/linker_lerobot/robots/hand"), str(root/"third_party/primitive/hand_gesture_primitives")]
import joint_tables as jt

def preview(side, level):
    lo, hi = jt.limits("o6", side)
    q = lo + level/4 * (hi-lo)
    sdk = jt.radians_to_sdk("o6", q, side)
    np.testing.assert_allclose(jt.sdk_to_radians("o6", sdk, side), q, atol=1e-10)
    return np.round(q, 3).tolist()

levels = dict(left=0, right=0)
print("Linker O6 离线关节预览，单位 rad。各通道按行程比例插值，无真机输出。")
for s in levels:
    print(s, jt.joint_names("o6",s))
print("a/s 左手开合，k/l 右手开合，r 重置，q 退出。按键后回车。")
for line in iter(lambda: sys.stdin.readline(), ''):
    key = line.strip().lower()
    if key == 'q':
        break
    if key not in ('a','s','k','l','r'):
        continue
    if key == 'r':
        levels = dict(left=0, right=0)
    else:
        s = 'left' if key in 'as' else 'right'
        levels[s] = int(np.clip(levels[s]+(1 if key in 'sl' else -1),0,4))
    print({side:preview(side,level) for side,level in levels.items()})
