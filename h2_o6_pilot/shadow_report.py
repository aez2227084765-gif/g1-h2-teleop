"""Summarise static posture offsets and sampling gaps, without generating commands."""
import csv,sys
from pathlib import Path
import numpy as np
from g1_h2 import NAMES
path=Path(sys.argv[1])
with path.open() as f:
    rows=list(csv.DictReader(f))
if len(rows)<2:sys.exit('样本不足')
def vec(key):
    a=np.array([float(r[key]) for r in rows])
    if not np.isfinite(a).all():sys.exit('无效字段 '+key)
    return a
def mat(prefix):
    return np.column_stack([vec(prefix+n) for n in NAMES])
t=vec('elapsed_s')
if np.any(np.diff(t)<=0):sys.exit('时间戳无效')
print(path.name,len(t),'frames',round(t[-1],2),'s','max gap %.1f ms'%(1000*np.diff(t).max()))
if path.name.startswith('live_'):
    print('本机接收时间差绝对值 P50/P95/max ms',np.round(np.percentile(abs(vec('arrival_offset_ms')),[50,95,100]),2))
    for side in ['g1_tick','h2_tick']:
        if len(set(vec(side)))!=len(t):sys.exit(side+' 有重复')
d=mat('diff_deg_')
for s in ('g1_rad_','actual_rad_'):
    print(s,'最大角度变化范围 %.3f°'%np.degrees(np.ptp(mat(s),axis=0)).max())
print('中位偏差，目标减实测 (°)')
for n,x in zip(NAMES,np.median(d,axis=0)):print(n,round(x,2))
for s in ['left_mm','right_mm','left_deg','right_deg']:
    print(s,'P50/P95',np.round(np.percentile(vec(s),[50,95]),2))
print('峰值偏差 %.2f°'%abs(d).max(),'限速帧',int(vec('limited').sum()))
# The body model here assumes a neutral waist and legs, not measured full-body geometry.
from g1_h2 import Pair, mj
p=Pair()
for prefix in ('actual_rad_', 'mapped_rad_'):
    q=mat(prefix)
    p.h.set(np.median(q,axis=0))
    mj.mj_fwdPosition(p.h.m,p.h.d)
    print(prefix,'各关节中位角组合，固定下肢模型腕髋间距 mm (100 为截断值)',
          np.round([1000*p.clearance(i) for i in (0,1)],2))
