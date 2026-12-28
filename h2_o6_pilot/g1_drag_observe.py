"""Read-only kinematic observations, no inference about human contact or actuator state."""
import csv, subprocess, math, argparse
from datetime import datetime
from pathlib import Path
root=Path(__file__).resolve().parent
logs=root.parent/'03_轨迹和日志'
names=['g1_'+s+'_'+j+'_rad' for s in ('left','right') for j in
       ('shoulder_pitch','shoulder_roll','shoulder_yaw','elbow','wrist_roll','wrist_pitch','wrist_yaw')]

def capture(seconds):
    dst=logs/datetime.now().strftime('g1_observe_%Y%m%d_%H%M%S.csv')
    print('仅接收 G1 反馈，无控制输出',dst,flush=True)
    with dst.open('x') as file, subprocess.Popen([str(root/'shadow_input'),'enx00e04c680568'],stdout=subprocess.PIPE,text=True) as proc:
        writer=csv.writer(file)
        writer.writerow(['t_s','tick',*names])
        start=None
        try:
            for line in proc.stdout:
                x=list(map(float,line.split()))
                if len(x)!=32 or not all(map(math.isfinite,x)):raise ValueError('invalid frame')
                if start is None:start=x[0]
                writer.writerow([x[0]-start,int(x[1]),*x[2:16]])
                if x[0]-start>=seconds:break
            else:raise RuntimeError('observer stopped')
        finally:proc.terminate()
    return dst

def analyze(path):
    with open(path) as f:rows=list(csv.DictReader(f))
    t=[float(r['t_s']) for r in rows]
    if len(t)<10 or not all(math.isfinite(v) for v in t) or any(b<=a for a,b in zip(t,t[1:])):raise ValueError('invalid times')
    print(len(t),'frames,',round(t[-1]-t[0],2),'s')
    for side in (0,1):
        q=[[math.degrees(float(r[k])) for k in names[7*side:7*side+7]] for r in rows]
        if not all(math.isfinite(v) for p in q for v in p):raise ValueError('invalid angle')
        spans=[max(a)-min(a) for a in zip(*q)]
        print(['左','右'][side],'最大关节幅度 %.4f°'%max(spans))
        events=[];anchor=0;moving=False;quiet=None
        for i in range(1,len(t)):
            if t[i]-t[i-1]>.1:
                anchor=i;quiet=None;moving=False;continue
            if not moving:
                if max(abs(a-b) for a,b in zip(q[i],q[anchor]))>=1:
                    moving=True;quiet=i
                continue
            if max(abs(a-b) for a,b in zip(q[i],q[quiet]))>.2:quiet=i
            if t[i]-t[quiet]>=.4:
                delta=[a-b for a,b in zip(q[quiet],q[anchor])]
                j=max(range(7),key=lambda j:abs(delta[j]))
                turn=max(abs(q[k][j]-q[anchor][j]) for k in range(anchor,i+1))-abs(delta[j])
                events.append((round(t[quiet],2),names[7*side+j],round(delta[j],2),round(turn,2)))
                anchor=i;quiet=None;moving=False
        print('停顿段数',len(events),'示例（秒、主关节、净位移°、峰值回退°）',events[:2])
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--csv')
    p.add_argument('--seconds',type=int,choices=range(2,61),default=10,metavar='2..60')
    args=p.parse_args()
    analyze(args.csv or capture(args.seconds))
