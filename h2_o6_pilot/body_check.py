"""Passive paired arm and lower body capture. No command or SDK control calls."""
import csv,time,sys
from shadow import live, logs, NAMES, np, Pair
from g1_h2 import mj
hips=['hip_pitch','hip_roll','hip_yaw','knee']
def columns(side):
    ankle=['ankle_roll','ankle_pitch'] if side=='h2' else ['ankle_pitch','ankle_roll']
    body=[s+'_'+n+'_joint' for s in ('left','right') for n in hips+ankle]
    body+=['waist_'+n+'_joint' for n in ('yaw','roll','pitch')]
    return [side+'_'+n for n in ['time_s','tick']+NAMES+body+['mode_pr']]
def set_body(p,lower):
    names=columns('h2')[16:31]
    ids=[p.h.m.joint(name[3:]).id for name in names]
    if len(lower)!=15 or not np.isfinite(lower).all(): raise ValueError('腰腿反馈无效')
    p.h.d.qpos[p.h.m.jnt_qposadr[ids]]=lower
def measure(p,arms,lower):
    set_body(p,lower)
    p.h.set(arms)
    mj.mj_fwdPosition(p.h.m,p.h.d)
    return np.array([p.clearance(i)*1000 for i in (0,1)])
def summary(path):
    with open(path) as file: rows=list(csv.DictReader(file))
    if len(rows)<100 or float(rows[-1]['elapsed_s'])<11: raise ValueError('有效记录不足')
    pair=Pair()
    for s in ('g1','h2'):
        data=np.array([[float(r[k]) for k in columns(s)] for r in rows])
        if not np.isfinite(data).all():raise ValueError('非有限值')
        print(s,'mode_pr',np.unique(data[:,-1]),'各关节最大变化幅度 °',round(np.degrees(np.ptp(data[:,2:31],axis=0)).max(),3))
        print('髋部左、右及腰部中位角 °',np.degrees(np.median(data[:,[16,17,18,22,23,24,28,29,30]],axis=0)).round(2))
    if (data[:,-1]!=0).any():raise ValueError('H2 腰腿模式需复核，不计算间距')
    arms=np.median(data[:,2:16],axis=0)
    print('默认腰腿模型左右间距 mm',measure(pair,arms,np.zeros(15)).round(2))
    gaps=np.stack([measure(pair,r[2:16],r[16:31]) for r in data])
    print('实测腰腿模型左右间距 mm 最小、中位、最大',np.percentile(gaps,[0,50,100],axis=0).round(2))
    print('有效帧',len(rows),path)
if __name__=='__main__':
    if len(sys.argv)>1: summary(sys.argv[1]);sys.exit()
    path=logs/time.strftime('body_pair_%Y%m%d_%H%M%S.csv')
    print('只读 12 秒 · 保持静止 ·',path,flush=True)
    stream=live(12)
    with path.open('x',newline='') as out:
        w=csv.writer(out);w.writerow(['elapsed_s','arrival_ms']+columns('g1')+columns('h2'))
        try:
            for i,(t,g,h,offset) in enumerate(stream):
                w.writerow([t,offset*1000,*g,*h])
                if i%30==0:print('%.1f s  G1/H2 mode_pr %d/%d'%(t,g[-1],h[-1]),flush=True);out.flush()
        finally:stream.close()
    summary(path)
