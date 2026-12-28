"""Validate current joint order and replay the actual display pipeline without hardware."""
from g1_h2 import *
from follow import Follower,Input
from collections import deque
import time
import csv

def test():
    p=Pair()
    urdf=ET.parse(ROOT/'h2_model/H2.urdf')
    diffs=[]
    for i,n in enumerate(NAMES):
        j=urdf.find(f"joint[@name='{n}']")
        assert j is not None
        axis=np.fromstring(j.find('axis').get('xyz'),sep=' ')
        np.testing.assert_allclose(axis,p.h.m.jnt_axis[p.h.ids[i]],atol=1e-5)
        diffs.append([float(j.find('limit').get(k)) for k in ('lower','upper')])
    print('URDF versus XML max limit difference rad',np.max(abs(p.h.lim-diffs)))
    print('H2 kinematic qpos indices',p.h.qa)
    base=np.array([-.4,.4,0,.35,0,0,0,-.4,-.4,0,.35,0,0,0])
    origin=p.solve(base)
    for j in range(14):
        for sign in (-1,1):
            q=base.copy()
            q[j]+=.15*sign
            h=p.solve(q)
            assert sign*(h[j]-origin[j])>0,(j,sign,h-origin)
            other=slice(7,None) if j<7 else slice(None,7)
            np.testing.assert_allclose(h[other],origin[other],atol=1e-10)
            np.testing.assert_allclose(p.h.d.qpos[p.h.m.jnt_qposadr[16:18]],0)
    print('28 independent +/- arm tests passed, no cross-arm or head changes')
    dummy=Input.__new__(Input)
    dummy.message=None
    dummy.latest=deque([np.array([time.monotonic()-.25])])
    try: dummy.sample()
    except RuntimeError:pass
    else:raise AssertionError('stale sample accepted')
    for bad in (np.ones(13),np.full(14,np.nan)):
        try:p.solve(bad)
        except ValueError:pass
        else:raise AssertionError('invalid pose accepted')
    print('invalid and stale sample checks passed')
    t,q=previous()
    idx=np.searchsorted(t,np.arange(0,t[-1],1/60))
    f=Follower(p)
    rows=[]
    contacts=0
    for j in idx:
        p.solve(q[j],avoid=False)
        contacts+=bool(p.h.contacts())
        u,(mm,ang)=f.update(q[j],t[j])
        assert (u>=p.lo).all() and (u<=p.hi).all()
        assert not p.h.contacts()
        rows.append([t[j],*q[j],*u,*mm,*ang,int(f.limited),int(bool(f.reason)),min(p.clearance(k) for k in range(2))*1000])
    with (ROOT/'replay_verified.csv').open('w',newline='') as out:
        w=csv.writer(out)
        w.writerow(['time_s']+[pre+n for pre in ['g1_','sim_h2_'] for n in NAMES]+['left_mm','right_mm','left_deg','right_deg','rate_limited','contact_hold','wrist_hip_min_mm'])
        w.writerows(rows)
    rows=np.array(rows)
    print(len(rows),'samples. Before clearance correction, contact frames',contacts)
    print('after correction: rate-limited frames, blocked frames',rows[:,33:35].sum(0),'minimum sampled ipsilateral wrist-hip mm',rows[:,-1].min())
    print('wrist errors L/R mm and L/R deg at 50%,95%,max',np.percentile(rows[:,29:33],[50,95,100],axis=0).round(3))
    print('speed rad/s',np.max(abs(np.diff(rows[:,15:29],axis=0))/np.diff(rows[:,0])[:,None]))
if __name__=='__main__':test()
