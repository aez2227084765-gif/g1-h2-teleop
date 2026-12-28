"""Offline comparison only. Compare changes relative to each arm's own starting pose."""
import csv,sys
from pathlib import Path
import numpy as np
from g1_h2 import NAMES, Robot,H2,rotvec

def analyse(path):
    with path.open() as f: rows=list(csv.DictReader(f))
    def field(key):
        v=np.array([float(row[key]) for row in rows])
        if not np.isfinite(v).all():raise ValueError(key)
        return v
    t=field('elapsed_s')
    if len(t)<100 or t[0]>.1 or t[-1]<29 or not np.all((np.diff(t)>0)&(np.diff(t)<.2)):
        raise ValueError('incomplete stream')
    if np.max(abs(field('arrival_offset_ms')))>50:raise ValueError('arrival offset')
    for name in ['g1_tick','h2_tick']:
        delta=np.diff(field(name))%2**32
        if not np.all((delta>0)&(delta<2**31)):raise ValueError(name)
    if field('limited').any():raise ValueError('limited frames')
    model=Robot(H2)
    def relative(prefix):
        q=np.column_stack([field(prefix+n) for n in NAMES])
        if np.max(np.ptp(q[t<3],axis=0))>np.deg2rad(1):raise ValueError('unstable reference')
        base=np.median(q[t<3],axis=0)
        def fk(a):
            model.set(a)
            return model.xyz().copy(),model.d.xmat[model.w].reshape(2,3,3).copy()
        x0,r0=fk(base)
        ref=[fk(a) for a in q[t>=3]]
        xyz,ori=map(np.array,zip(*ref))
        return np.degrees(q[t>=3]-base),1000*(xyz-x0),ori@r0.transpose(0,2,1)
    qm,xm,rm=relative('mapped_rad_')
    qa,xa,ra=relative('actual_rad_')
    d=np.abs(qm-qa)
    dp=np.linalg.norm(xm-xa,axis=2)
    dr=np.degrees(np.linalg.norm([rotvec(m) for m in (rm@ra.transpose(0,1,3,2)).reshape(-1,3,3)],axis=1)).reshape(-1,2)
    print('静止参考帧',sum(t<3),'独立复核帧',len(d))
    for name,v in [('关节相对变化差 °',d),('腕相对位移差 mm',dp),('腕相对旋转差 °',dr)]:
        print(name,'P95 / max',np.percentile(v,[95,100]).round(5))
    return d,dp,dr

if __name__=='__main__':analyse(Path(sys.argv[1]))
