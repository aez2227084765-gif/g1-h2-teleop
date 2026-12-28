"""Static offline alternatives. No transport, trajectories or robot commands."""
import csv
from hand_view import visual,sync,view,Image,ui,W,H
from wrist_audit import baseline,load_baseline,ROOT,np,mj,rotation,rotvec,SIDES
from relative_replay import Relative,columns,pose

# Columns: assumed palm normal, transverse axis, finger direction.
mount=np.array([[[0,0,1],[s,0,0],[0,s,0]] for s in (-1,1)],float)

def difference(a,b):
    return np.degrees(np.arccos(np.clip(np.sum(a*b,axis=1),-1,1)))

def paired():
    with baseline.open() as f:
        data=np.array([[float(d[k]) for k in columns('g1')] for d in csv.DictReader(f)])
    if not np.isfinite(data).all() or np.any(data[:,-1]) or np.ptp(data[:,2:31],axis=0).max()>np.deg2rad(1):
        raise ValueError('G1 static reference invalid')
    g=np.median(data[:,2:16],axis=0)
    p=Static(g,*load_baseline(baseline))
    for key,val in zip(columns('g1')[16:31],np.median(data[:,16:31],axis=0)):
        p.g.d.joint(key[3:]).qpos[0]=val
    p.gx,p.gr=pose(p.g,g)
    return p

class Static(Relative):
    def targets(self,seed):
        rt=self.h.d.xmat[self.h.torso].reshape(3,3)
        self.goal=self.hx@rt.T
        self.R=rt@self.desired

def candidate(p,amount):
    # Independent static solves, not a path. Original model joint limits.
    p.desired=np.array([rotation(v/np.linalg.norm(v),amount*np.linalg.norm(v))@h
      if np.linalg.norm(v)>1e-10 else h for h,v in zip(p.hr,map(rotvec,p.gr@p.hr.transpose(0,2,1)))])
    q=p.anchor.copy()
    for _ in range(12):
        q=p.solve(q,iterations=10,avoid=False)
    return q

def distance(v,side):
    m=v.m
    wrist=m.body(side+'_wrist_yaw_link').id
    hips=[m.body(side+'_'+s+'_link').id for s in ('hip_roll','hip_yaw')]
    hand=[i for i in range(m.ngeom) if m.geom_bodyid[i]==wrist and m.geom(i).name]
    hip=[i for i in range(m.ngeom) if m.geom_bodyid[i] in hips and m.geom_contype[i]]
    return min((1000*mj.mj_geomDistance(m,v.d,i,j,.3,None),m.geom(i).name) for i in hand for j in hip)

def main():
    p=paired()
    v=visual()
    im=Image.new('RGB',(W*3,H+148),ui.BG)
    mj.mj_forward(p.g.m,p.g.d)
    def panel(n,model,title,detail):
        r=view(model)
        try:
            r.cam.distance=1.18 if n==0 else 1.65
            r.cam.lookat[:]=model.d.body('torso_link').xpos+[0,0,.065]
            ui.put(im,n*W+16,28,title,20,ui.TEXT,True)
            front=model.d.body("torso_link").xmat.reshape(3,3)[:,0]
            im.paste(r.frame(180+np.degrees(np.arctan2(front[1],front[0]))),(n*W,54))
            ui.put(im,n*W+16,H+82,detail,16,ui.MINT,True)
        finally:r.close()
    panel(0,p.g,'G1  /  采样姿态','假设掌心朝向身体内侧，黑色手套未建模')
    print('frames assumed in torso XYZ; rows L/R')
    print('G1 normals', (p.gr@mount)[:,:,0].round(3))
    print('H2 normals', (p.hr@mount)[:,:,0].round(3))
    for i,f in enumerate([0,.5,1]):
        q=candidate(p,f)
        _,r=pose(p.h,q)
        e=difference(p.gr@mount,r@mount)
        c=p.h.contacts()
        sync(v,p.h)
        change=np.max(abs(np.degrees(q-p.anchor)))
        print(f,'normal/fingers deg',e[:,[0,2]].round(2),'max joint delta',round(change,2),
              'wrist error mm',p.errors()[0].round(2),'original contacts',c,
              'proxy mm',[distance(v,s) for s in SIDES])
        if not i:np.testing.assert_allclose(q,p.anchor,atol=1e-7)
        if i!=1:
            panel(1 if i==0 else 2,v,'H2  /  采样姿态' if i==0 else 'H2  /  虚拟对齐终点 · 禁止直接执行',
                  f'掌面法向与 G1 夹角   左 {e[0,0]:.1f}°    右 {e[1,0]:.1f}°')
    ui.put(im,16,H+122,'同轮静态采样  ·  青色为机器人左臂  ·  相对各自躯干比较  ·  掌面安装和手型为假设  ·  头部取自另一次预检  ·  仅比较静态姿态，未验证过渡路径',17,ui.AMBER)
    im.save(ROOT.parent/'02_视频和截图/双机掌面核对.png')


def sensitivity():
    """Perturb only the visual mount, keeping each virtual arm fixed."""
    p=paired()
    v=visual()
    for amount in (0,1):
        q=candidate(p,amount)
        sync(v,p.h)
        for side in SIDES:
            m=v.m
            ids=[i for i in range(m.ngeom) if m.geom_bodyid[i]==m.body(side+'_wrist_yaw_link').id
                 and m.geom(i).name and 'adapter' not in m.geom(i).name]
            assert ids
            pos=m.geom_pos[ids].copy()
            quat=m.geom_quat[ids].copy()
            gaps=[]
            for angle in (-10,0,10):
                R=rotation([1,0,0],np.deg2rad(angle))
                dq=np.empty(4)
                mj.mju_mat2Quat(dq,R.flatten())
                for k,i in enumerate(ids):
                    mj.mju_mulQuat(m.geom_quat[i],dq,quat[k])
                for mm in (-10,0,10):
                    m.geom_pos[ids]=pos@R.T+[mm/1000,0,0]
                    sync(v,p.h)
                    gaps.append(distance(v,side)[0])
            m.geom_pos[ids]=pos
            m.geom_quat[ids]=quat
            sync(v,p.h)
            np.testing.assert_allclose(gaps[4],distance(v,side)[0],atol=1e-5)
            print(amount,side,'proxy gaps mm',np.round(gaps,1))

if __name__=="__main__":
    main()
    sensitivity()
