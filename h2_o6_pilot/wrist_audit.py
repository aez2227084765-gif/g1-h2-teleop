"""Offline URDF vs MJCF. No robot I/O."""
from g1_h2 import ROOT, H2, ET, mj, np, NAMES, SIDES, Pair, rotvec
from body_check import set_body
from relative_replay import logs, load_baseline

assets=ROOT.parent/'xr_model_ref/assets'
baseline=logs/'body_pair_20261226_173755.csv'

def rotation(axis,q):
    quat=np.empty(4)
    mj.mju_axisAngle2Quat(quat,np.array(axis,float),q)
    out=np.empty(9)
    mj.mju_quat2Mat(out,quat)
    return out.reshape(3,3)

def origin(node):
    o=node.find('origin')
    T=np.eye(4)
    if o is not None:
        T[:3,3]=np.fromstring(o.get('xyz','0 0 0'),sep=' ')
        for axis,q in zip(np.eye(3),np.fromstring(o.get('rpy','0 0 0'),sep=' ')):
            T[:3,:3]=rotation(axis,q)@T[:3,:3]
    return T

def audit(h,q,u):
    h.set(q)
    errors=[]
    for k,w in enumerate(h.w):
        T=np.eye(4)
        T[:3,3]=h.d.xpos[h.torso]
        T[:3,:3]=h.d.xmat[h.torso].reshape(3,3)
        parent='torso_link'
        for i in range(k*7,k*7+7):
            j=u.find(f"joint[@name='{NAMES[i]}']")
            assert j.find('parent').get('link')==parent
            parent=j.find('child').get('link')
            T=T@origin(j)
            axis=np.fromstring(j.find('axis').get('xyz'),sep=' ')
            idx=h.ids[i]
            errors.append([np.linalg.norm(T[:3,3]-h.d.xanchor[idx])*1000,
                           np.linalg.norm(T[:3,:3]@axis-h.d.xaxis[idx])])
            T[:3,:3]=T[:3,:3]@rotation(axis,q[i])
        assert parent==h.m.body(w).name
        errors[-1].append(np.rad2deg(np.linalg.norm(rotvec(T[:3,:3]@h.d.xmat[w].reshape(3,3).T))))
    return np.array([row if len(row)==3 else row+[0.] for row in errors])

if __name__=='__main__':
    a,l=load_baseline(baseline)
    p=Pair()
    set_body(p,l)
    for path in [assets/'h2/H2.urdf',H2.with_name('H2.urdf')]:
        u=ET.parse(path)
        e=audit(p.h,a,u)
        print(path.name,path.parent.name,'pitch mm / yaw mm / orientation deg (L,R)')
        print(e[[5,12],0], e[[6,13],0], e[[6,13],2])
        tests=[audit(p.h,a+v,u) for v in np.vstack([np.eye(14),-np.eye(14)])*.05]
        print('max anchor mm, unit axis delta, angle deg',np.max([e]+tests,axis=(0,1)))
    from relative_replay import previous, Relative
    t,q=previous()
    p=Relative(q[0],a,l)
    delta=p.gr[0].T@p.hr[0]
    print('G1 vs H2 initial left wrist frame angle (deg)', np.degrees(np.linalg.norm(rotvec(delta))))
    print('Shoulder yaw G1/H2 (deg)',np.degrees([q[0,2],a[2]]))
