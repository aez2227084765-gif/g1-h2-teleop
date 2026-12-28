"""Summarize the actual kp=0 window, excluding both spring ramps."""
import csv,sys,math
from itertools import groupby
with open(sys.argv[1]) as f: rows=list(csv.DictReader(f))
joints=range(15,29)
phase=[m for m,_ in groupby(x['mode'] for x in rows)]
free=[x for x in rows if x['mode']=='1' and all(float(x[f'kp_{j}'])==0 for j in joints)]
print('phase',phase,'free samples',len(free),'writes',rows[-1]['writes'])
if not free:sys.exit('no FLOAT samples')
print('free window',free[0]['t_s'],free[-1]['t_s'])
for j in joints:
    q=[math.degrees(float(r[f'q_rad_{j}'])) for r in free]
    print(j,'delta/range deg',round(q[-1]-q[0],4),round(max(q)-min(q),4))
assert phase==['0','1','0'] and 35<=len(free)<=42
assert all(float(r['weight'])==1 and r['left_hold']==r['right_hold']=='0' for r in free)
assert all(r['left_hold']==r['right_hold']=='1' and all(float(r[f'kp_{j}'])>0 for j in joints) for r in rows[-10:])
assert all(r[f'motor_flags_{j}']=='0' for j in range(29) for r in rows)
assert all(r[f'motor_mode_{j}']=='1' for j in range(29) for r in rows if float(r['weight'])>0)
print('phase and feedback checks OK')
