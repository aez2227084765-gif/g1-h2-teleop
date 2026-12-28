#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
umask 077
ip route get 192.168.123.162 | grep -F '192.168.123.162 dev enx00e04c680568 '
stamp=brainco_$(date +%Y%m%d_%H%M%S)
./read_brainco > "$stamp.csv" 2> "$stamp.log"
wc -l "$stamp.csv"
cat "$stamp.log"
/usr/bin/python3 - "$stamp.csv" <<'PY'
import csv, sys, math
stats = {k:[] for k in ('left','right')}
with open(sys.argv[1]) as f:
    rows=csv.reader(f)
    next(rows)
    for t,side,writer,n,*q in rows:
        if int(n)!=6 or len(q)!=6 or not all(math.isfinite(float(x)) for x in q):
            sys.exit("Unexpected hand data, inspect raw file")
        stats[side].append((int(t),writer))
ok=True
for side,rows in stats.items():
    sources=len({w for _,w in rows})
    print(side, "frames",len(rows),"sources",sources)
    ok &= len(rows)>1 and sources==1
if not ok: sys.exit("Missing or ambiguous feedback")
PY
