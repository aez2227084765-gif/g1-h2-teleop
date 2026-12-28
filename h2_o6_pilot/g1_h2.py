"""G1 feedback -> H2 kinematic preview only. No robot command interface."""
from pathlib import Path
import numpy as np
import mujoco as mj
import xml.etree.ElementTree as ET
ROOT=Path(__file__).resolve().parent
LAB=ROOT.parent/'g1-bimanual-lab'
G1=ROOT.parent/'g1-bimanual-sim/unitree_robots/g1/g1_29dof.xml'
H2=ROOT/'h2_model/h2_mujoco.xml'
SIDES=('left','right')
DOF=('shoulder_pitch','shoulder_roll','shoulder_yaw','elbow','wrist_roll','wrist_pitch','wrist_yaw')
NAMES=[side+'_'+j+'_joint' for side in SIDES for j in DOF]

class Robot:
    def __init__(self,path):
        self.m=m=mj.MjModel.from_xml_path(str(path))
        self.d=d=mj.MjData(m)
        self.ids=np.array([m.joint(k).id for k in NAMES])
        self.qa=m.jnt_qposadr[self.ids]
        self.va=m.jnt_dofadr[self.ids]
        self.lim=m.jnt_range[self.ids].copy()
        self.w=[m.body(k+'_wrist_yaw_link').id for k in SIDES]
        self.torso=m.body('torso_link').id
        self.set(np.zeros(14))
        self.zero=self.xyz()
        self.neutral=d.xmat[self.w].reshape(2,3,3).copy()
        p=d.xanchor[self.ids].reshape(2,7,3)
        self.reach=np.linalg.norm(p[:,3]-p[:,1],axis=1)+np.linalg.norm(p[:,6]-p[:,3],axis=1)
    def set(self,q):
        self.d.qpos[self.qa]=q
        mj.mj_kinematics(self.m,self.d)
        mj.mj_comPos(self.m,self.d)
    def xyz(self):
        return self.d.xpos[self.w]-self.d.xpos[self.torso]
    def contacts(self):
        mj.mj_forward(self.m,self.d)
        return sorted({tuple(self.m.body(self.m.geom_bodyid[i]).name for i in c.geom)
                       for c in self.d.contact if c.dist<0})

def rotvec(R):
    quat=np.empty(4)
    mj.mju_mat2Quat(quat,R.ravel())
    v=np.empty(3)
    mj.mju_quat2Vel(v,quat,1.)
    return v

class Pair:
    def __init__(self):
        self.g=Robot(G1)
        self.h=Robot(H2)
        self.scale=self.h.reach/self.g.reach
        # Guard against accidentally using raw H2 model order (head appears before arms).
        assert np.array_equal(self.g.ids,np.arange(16,30))
        assert np.min((self.g.d.xaxis[self.g.ids]*self.h.d.xaxis[self.h.ids]).sum(1))>.999
        self.lo,self.hi=self.h.lim.T
        self.jacp=np.empty((3,self.h.m.nv))
        self.jacr=np.empty_like(self.jacp)
        self.goal=None
        def collider(name):
            ids=[i for i in range(self.h.m.ngeom) if self.h.m.geom_bodyid[i]==self.h.m.body(name).id
                 and self.h.m.geom_contype[i]]
            if len(ids)!=1:raise ValueError(name)
            return ids[0]
        self.pairs=[tuple(collider(side+'_'+k+'_link') for k in ('wrist_yaw','hip_roll','hip_yaw')) for side in SIDES]
    def clearance(self,i):
        w,r,y=self.pairs[i]
        return min(mj.mj_geomDistance(self.h.m,self.h.d,w,k,.10,None) for k in (r,y))
    def targets(self,q):
        if q.shape!=(14,) or not np.isfinite(q).all():raise ValueError('invalid G1 pose')
        self.g.set(q)
        # Both torsos held at rest: no direct transfer of pelvis motion, waist or head.
        self.goal=self.h.zero+self.scale[:,None]*(self.g.xyz()-self.g.zero)
        self.R=self.g.d.xmat[self.g.w].reshape(2,3,3) @ self.g.neutral.transpose(0,2,1) @ self.h.neutral
    def errors(self):
        h=self.h
        dp=np.linalg.norm(self.goal-h.xyz(),axis=1)*1000
        dr=np.array([np.linalg.norm(rotvec(self.R[i]@h.d.xmat[w].reshape(3,3).T)) for i,w in enumerate(h.w)])
        return dp,np.rad2deg(dr)
    def solve(self,q,iterations=5,avoid=True):
        self.targets(q)
        h=self.h
        seed=np.clip(q,self.lo,self.hi)
        result=seed.copy()
        # Independent bounded damped least squares, plus a joint-space posture prior.
        for i,w in enumerate(h.w):
            sl=slice(7*i,7*i+7)
            for _ in range(iterations):
                h.set(result)
                pos=self.goal[i]+h.d.xpos[h.torso]-h.d.xpos[w]
                rv=rotvec(self.R[i]@h.d.xmat[w].reshape(3,3).T)
                mj.mj_jacBody(h.m,h.d,self.jacp,self.jacr,w)
                J=np.vstack((self.jacp[:,h.va[sl]],.14*self.jacr[:,h.va[sl]]))
                e=np.concatenate((pos,.14*rv))
                A=J.T@J+.038**2*np.eye(7)
                b=J.T@e+.038**2*(seed[sl]-result[sl])
                delta=np.linalg.solve(A,b)
                free=np.ones(7,dtype=bool)
                lower=self.lo[sl]-result[sl]
                upper=self.hi[sl]-result[sl]
                for _ in range(7):
                    bounded=np.clip(delta,lower,upper)
                    violation=abs(bounded-delta)
                    if violation.max()<1e-10:break
                    k=np.argmax(violation)
                    delta[k]=bounded[k]
                    free[k]=False
                    if free.any():
                        delta[free]=np.linalg.solve(A[free][:,free],b[free]-A[free][:,~free]@delta[~free])
                result[sl]+=np.clip(delta,-.18,.18)
                if abs(delta).max()<1e-5:break
        result=np.clip(result,self.lo,self.hi)
        h.set(result)
        if avoid:
            # Correct same-side wrist/hip proximity. Other contacts are handled
            # separately. Preserve original wrist goals when reporting errors.
            for _ in range(4):
                mj.mj_fwdPosition(h.m,h.d)
                margins=np.array([self.clearance(i) for i in range(2)])
                if min(margins)>=.00599:break
                for i,side in enumerate((1.,-1.)):
                    j=7*i+1
                    delta=min(.09,max(0.,.006-margins[i])/.61)
                    result[j]=np.clip(result[j]+side*delta,self.lo[j],self.hi[j])
                h.set(result)
            h.set(result)
        return result
    def compare(self,q):
        self.targets(q)
        self.h.set(np.clip(q,self.lo,self.hi))
        original=self.errors()
        out=self.solve(q)
        return out,original,self.errors()

def previous():
    """Align both arms to the previously verified 37.438 s G1 motion segment."""
    cache=ROOT/'recorded_g1.npz'
    if cache.exists():
        with np.load(cache) as z:return z['t'],z['q']
    def read(name):
        with (LAB/name).open() as f:
            header=f.readline().strip().split(',')
            return np.loadtxt(f,delimiter=',',usecols=[header.index(k) for k in ['tick']+[f'q{i}' for i in range(15,29)]])
    a,b=map(read,['dynamic_l353ezya.csv','dynamic_ickbg9g2.csv'])
    r=np.vstack((a,b[b[:,0]>a[-1,0]]))
    v=np.rad2deg(np.diff(r[:,1:8],axis=0))
    moved=np.flatnonzero(np.max(abs(v),axis=1)>.02)
    r=r[moved[0]-2000:moved[-1]+2001]
    t=(r[:,0]-r[0,0])*.001
    q=r[:,1:]
    verified=np.loadtxt(LAB/'28_left.csv',skiprows=1,delimiter=',')
    np.testing.assert_allclose(t,verified[:,0],atol=1e-8)
    np.testing.assert_allclose(np.rad2deg(q[:,:7]),verified[:,1:8],atol=1e-7)
    np.savez_compressed(cache,t=t,q=q)
    return t,q

if __name__=='__main__':
    import time
    t,q=previous()
    p=Pair()
    print('G1/H2 reach',p.g.reach,p.h.reach,'scale',p.scale)
    print('H2 qpos',p.h.qa)
    over=(q<p.lo)|(q>p.hi)
    print('joint limits',[(NAMES[j],int(over[:,j].sum())) for j in range(14) if over[:,j].any()])
    idx=np.searchsorted(t,np.arange(0,t[-1],1/60))
    output=[];errors=[];contacts={};cost=[]
    for j in idx:
        start=time.perf_counter()
        h,base,after=p.compare(q[j])
        cost.append((time.perf_counter()-start)*1000)
        output.append(h)
        errors.append(np.array([base,after]))
        for c in p.h.contacts():contacts[c]=contacts.get(c,0)+1
    errs=np.array(errors)
    print('frames',len(idx),'contacts',contacts,'time ms',np.percentile(cost,[50,95,100]))
    for k in range(2):
        for i in range(2):
            print(('direct','IK')[k],SIDES[i],'mm/deg median p95 max',np.percentile(errs[:,k,:,i],[50,95,100],axis=0).round(3))
    output=np.array(output)
    print('max step deg',np.rad2deg(abs(np.diff(output,axis=0))).max(axis=0))
    assert np.all(output<=p.hi+1e-8)
    assert np.all(output>=p.lo-1e-8)
    np.savez_compressed(ROOT/'preview.npz',t=t[idx],q=q[idx],h=output,errors=errs)
