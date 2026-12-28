"""Offline-only pose search. Never outputs joint targets or connects to hardware."""
from palm_compare import paired,visual,sync,pose,mount,difference,rotation,np,mj,SIDES,ROOT
from wrist_audit import ET,assets,rotvec
from g1_h2 import NAMES
from relative_replay import logs
import csv

MARGIN=20.0  # mm, exploration criterion only
def variants():
    return [(rotation([1,0,0],np.deg2rad(a)),np.array([mm/1000,0,0])) for a in (-10,0,10) for mm in (-10,0,10)]

class Check:
    def __init__(self,p):
        self.p=p
        self.v=visual()
        m=self.v.m
        self.parts=[]
        for side in SIDES:
            w=m.body(side+'_wrist_yaw_link').id
            ids=np.array([i for i,b in enumerate(m.geom_bodyid) if b==w and m.geom(i).name])
            assert len(ids)>10 and m.geom(ids[0]).name.endswith('adapter')
            obstacles=np.array([i for i,b in enumerate(m.geom_bodyid) if m.geom_contype[i] and
                m.body(b).name in ('pelvis','torso_link',side+'_hip_roll_link',side+'_hip_yaw_link',side+'_knee_link')])
            assert len(obstacles)==5
            self.parts.append((w,ids,obstacles))
        u=ET.parse(assets/'h2/H2.urdf')
        limits=np.array([[float(u.find(f"joint[@name='{n}']/limit").get(k)) for k in ('lower','upper')] for n in NAMES])
        p.lo=np.maximum(p.lo,limits[:,0])
        p.hi=np.minimum(p.hi,limits[:,1])
        self.cases=variants()

    def gaps(self,w,ids,obs):
        m,d=self.v.m,self.v.d
        x=d.geom_xpos[ids].copy()
        mat=d.geom_xmat[ids].copy()
        R=d.xmat[w].reshape(3,3)
        origin=d.xpos[w]
        radius=m.geom_rbound[ids,None]+m.geom_rbound[obs]
        best=.20
        for A,t in self.cases:
            B=R@A@R.T
            d.geom_xpos[ids[1:]]=(x[1:]-origin)@B.T+origin+R@t
            d.geom_xmat[ids[1:]]=(B@mat[1:].reshape(-1,3,3)).reshape(-1,9)
            lower=np.linalg.norm(d.geom_xpos[ids,None]-d.geom_xpos[obs],axis=2)-radius
            for a,b in zip(*np.where(lower<max(best,0))):
                if lower[a,b]>max(best,0):continue
                dist=mj.mj_geomDistance(m,d,ids[a],obs[b],.30,None)
                if not np.isfinite(dist):raise ValueError('nonfinite distance')
                best=min(best,dist)
        d.geom_xpos[ids]=x
        d.geom_xmat[ids]=mat
        return best*1000

    def measure(self,q):
        p=self.p
        if not np.isfinite(q).all() or np.any(q<p.lo) or np.any(q>p.hi):raise ValueError('invalid pose')
        x,r=pose(p.h,q)
        contacts=p.h.contacts()
        stock=np.array([1000*p.clearance(i) for i in range(2)])
        sync(self.v,p.h)
        proxy=np.array([self.gaps(*spec) for spec in self.parts])
        angle=difference(p.gr@mount,r@mount)[:,0]
        shifts=np.linalg.norm(x-p.hx,axis=1)*1000
        return np.r_[stock,proxy,len(contacts),angle,shifts,np.max(abs(np.degrees(q-p.anchor)))]

def clear(row):
    return np.isfinite(row).all() and min(row[:4])>=MARGIN and row[4]==0

def solve(p,offset,fraction,seed):
    p.desired=p.hr.copy()
    for i,v in enumerate(map(rotvec,p.gr@p.hr.transpose(0,2,1))):
        a=np.linalg.norm(v)
        if a>1e-10:p.desired[i]=rotation(v/a,a*fraction)@p.hr[i]
    original=p.hx
    p.hx=original+np.array([[0,offset/1000,0],[0,-offset/1000,0]])
    try:
        for _ in range(3):seed=p.solve(seed,iterations=8,avoid=False)
        return seed
    finally:p.hx=original

def sample(a,b,step):
    n=max(1,int(np.ceil(np.max(abs(np.degrees(b-a)))/step)))
    return np.linspace(a,b,n+1)

def search(c):
    p=c.p
    for mm in range(0,121,10):
        wide=solve(p,mm,0,p.anchor)
        end=solve(p,mm,1,wide)
        metrics=np.array([c.measure(q) for q in sample(wide,end,3)])
        if min(metrics[:,:4].flat)<MARGIN+10 or not all(map(clear,metrics)):continue
        if max(metrics[-1,5:7])>1:continue
        turn=sample(wide,end,.25)
        rows=np.array([c.measure(q) for q in turn])
        if min(rows[:,:4].flat)>=MARGIN+10 and all(map(clear,rows)):
            return mm,turn,rows
    raise RuntimeError('no feasible offline candidate')

def render(c,poses,metrics):
    from hand_view import view,ui,Image,W,H
    v=c.v
    r=view(v)
    r.cam.distance=1.75
    r.cam.lookat[:]=v.d.body('torso_link').xpos+[0,0,.06]
    im=Image.new('RGB',(3*W,H+150),ui.BG)
    try:
        for i,(q,row,title) in enumerate(zip(poses,metrics,['实测起点  /  模型重叠','虚拟预备姿态  /  保持掌向','虚拟对齐姿态  /  掌心向内'])):
            c.p.h.set(q)
            sync(v,c.p.h)
            x=i*W
            color=ui.MINT if clear(row) else ui.AMBER
            ui.put(im,x+16,28,title,20,color,True)
            im.paste(r.frame(180),(x,56))
            ui.put(im,x+16,H+82,f'左右最小间距   {min(row[0],row[2]):+.1f}  /  {min(row[1],row[3]):+.1f} mm',17,color,True)
    finally:r.close()
    ui.put(im,16,H+125,'离线模型估计  ·  青色为机器人左臂  ·  比较原手型和 9 组安装假设  ·  起点未通过，整段禁止执行  ·  未计入线束、吊架和周边物体',17,ui.AMBER)
    im.save(ROOT.parent/'02_视频和截图/初始姿态避碰.png')

def run():
    c=Check(paired())
    mm,turn,rows=search(c)
    pre=sample(c.p.anchor,turn[0],.25)
    before=np.array([c.measure(q) for q in pre])
    print('offset',mm,'samples',len(pre),len(turn))
    for name,data in [('pre',before),('turn',rows)]:
        print(name,'failed',sum(not clear(x) for x in data),'minima',data[:,:4].min(0))
        print('start/end',data[[0,-1]].round(3))
    print('OFFLINE ONLY; complete path passes sampled geometry:',all(map(clear,np.vstack((before,rows)))))
    with (logs/'clearance_173755.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow('segment,index,stock_L_mm,stock_R_mm,proxy_L_mm,proxy_R_mm,contact_pairs,palm_L_deg,palm_R_deg,wrist_L_mm,wrist_R_mm,max_joint_change_deg,meets_20mm'.split(','))
        for name,data in [('pre',before),('turn',rows)]:
            for i,row in enumerate(data):w.writerow([name,i,*row,clear(row)])
    render(c,[pre[0],turn[0],turn[-1]],[before[0],rows[0],rows[-1]])

if __name__=='__main__':run()
