"""Keyboard -> mock dual-hand channels -> local LeRobot round trip only."""
import json
import sys
from pathlib import Path

values = dict(left=0, right=0)
rows = []
print("仅模拟，无设备连接。每行输入一个键并回车。a/s 左手张开/合拢，k/l 右手张开/合拢，空行保持，q 结束并校验。")
while True:
    try:
        key = input("> ").strip().lower()
    except EOFError:
        key = "q"
    if key == "q":
        break
    if key and key not in list("askl"):
        continue
    if key:
        side = "left" if key in "as" else "right"
        values[side] = max(0, min(4, values[side] + (1 if key in "sl" else -1)))
    rows.append({s: [0.0]*7 + [v/4]*6 for s,v in values.items()})
    print(len(rows), " ".join(f"{s}={v*25}%" for s,v in values.items()))
if len(rows) < 2:
    sys.exit("至少需要两帧")
Path(sys.argv[1], "mock.json").write_text(json.dumps(rows))
