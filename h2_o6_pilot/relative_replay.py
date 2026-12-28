"""Offline single-arm retargeting diagnostic. No command interface."""
import sys,csv
from pathlib import Path
from body_check import columns, set_body
from g1_h2 import Pair, previous, np, mj
from shadow import logs

def pose(robot,q):
    robot.set(q)
    rt=robot.d.xmat[robot.torso].reshape(3,3).copy()
    return robot.xyz()@rt,rt.T@robot.d.xmat[robot.w].reshape(2,3,3)

class Relative(Pair):
    def __init__(self,g0,h0,lower):
        super().__init__()
        set_body(self,lower)
        self.gx,self.gr=pose(self.g,g0)
        self.hx,self.hr=pose(self.h,h0)
        self.seed=h0.copy()
        self.anchor=h0.copy()
        if np.any(h0<self.lo) or np.any(h0>self.hi):raise ValueError('初始关节越界')
    def targets(self,seed):
        # Pair.solve uses this method to construct wrist goals before solving.
        x,r=pose(self.g,self.sample)
        rt=self.h.d.xmat[self.h.torso].reshape(3,3)
        self.goal=(self.hx+self.scale[:,None]*(x-self.gx))@rt.T
        self.R=rt@(r@self.gr.transpose(0,2,1))@self.hr
    def frame(self,q):
        self.sample=q
        u=super().solve(self.seed,iterations=8,avoid=False)
        u[7:]=self.anchor[7:]
        self.h.set(u)
        dp,dr=self.errors()
        contacts=self.h.contacts()
        gaps=np.array([self.clearance(i)*1000 for i in range(2)])
        speed=np.max(abs(u-self.seed))
        self.seed=u.copy()
        return u,dp,dr,gaps,contacts,speed

def load_baseline(path):
    with path.open() as f: rows=list(csv.DictReader(f))
    if len(rows)<100 or float(rows[-1]['elapsed_s'])<11:raise ValueError('静态参考不足')
    a=np.array([[float(row[k]) for k in columns('h2')] for row in rows])
    if not np.isfinite(a).all() or np.any(a[:,-1]!=0) or np.ptp(a[:,2:31],axis=0).max()>np.deg2rad(1):
        raise ValueError('姿态不稳定或模式异常')
    return np.median(a[:,2:16],axis=0),np.median(a[:,16:31],axis=0)

def replay(h0,lower,scale):
    t,q=previous()
    idx=np.searchsorted(t,np.arange(0,t[-1],1/30))
    m=Relative(q[0],h0,lower)
    metrics=[]; pairs=set()
    for i in idx:
        g=q[0].copy()
        g[:7]+=scale*(q[i,:7]-g[:7])
        u,dp,dr,gaps,c,step=m.frame(g)
        if i==0:np.testing.assert_allclose(u,h0,atol=1e-7)
        assert np.array_equal(u[7:],h0[7:])
        assert np.all((u>=m.lo)&(u<=m.hi))
        pairs.update(c)
        metrics.append([t[i],dp[0],dr[0],*gaps,int(bool(c)),step])
    a=np.array(metrics)
    print('scale',scale,'frames',len(a),'contacts',int(a[:,5].sum()),sorted(pairs))
    print('left wrist P95/max mm,deg',np.percentile(a[:,1:3],[95,100],axis=0).round(2),
          'min gaps mm',a[:,3:5].min(axis=0).round(2),'max rad/s',round(max(a[1:,6]/np.diff(a[:,0])),3))
    return a

if __name__=='__main__':
    path=Path(sys.argv[1])
    base=load_baseline(path)
    for scale in (1.,.25):
        out=replay(*base,scale)
        np.savetxt(logs/f'sim_left_{path.stem}_{scale}.csv',out,delimiter=',',
            header='time_s,left_mm,left_deg,left_clearance_mm,right_clearance_mm,contact,max_step_rad',comments='')
