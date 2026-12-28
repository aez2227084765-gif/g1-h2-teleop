"""Side by side fixed-torso kinematic viewer. H2 is always simulated."""
import os
os.environ.setdefault('MUJOCO_GL','egl')
import argparse, sys,time,tkinter as tk
from importlib import import_module
from PIL import Image,ImageTk,ImageDraw
from follow import Follower,Input,Log
from g1_h2 import Pair,ROOT,LAB,np,mj
sys.path.insert(0,str(LAB))
ui=import_module('37_panel')
W=532
H=444
class Render:
    def __init__(self,robot,h2=False):
        self.robot=robot
        model=robot.m
        self.cam=mj.MjvCamera()
        self.cam.distance=2.21 if h2 else 1.74
        self.cam.lookat[:]=robot.d.body('torso_link').xpos+np.array([.06,0,.12 if h2 else .075])
        self.cam.elevation=-12
        model.vis.headlight.ambient[:]=[.52,.57,.64]
        model.vis.headlight.diffuse[:]=[.85,.88,.91]
        model.vis.headlight.specular[:]=.12
        for i in range(model.ngeom):
            name=model.body(model.geom_bodyid[i]).name
            if any(part in name for part in ['shoulder','wrist','elbow']):
                model.geom_rgba[i,:3]=[.15,.67,.62] if name.startswith('left') else [.91,.52,.16]
        self.r=mj.Renderer(model,H,W)
    def frame(self,az):
        self.cam.azimuth=az
        self.r.update_scene(self.robot.d,camera=self.cam)
        return Image.fromarray(self.r.render())
    def close(self):self.r.close()

class Display:
    def __init__(self,p):
        self.views=[Render(p.g),Render(p.h,True)]
        self.az=197
    def image(self,p,status,live,detail,err,warning='',logging=False):
        im=Image.new('RGB',(2*W+2,H+176),ui.BG)
        draw=ImageDraw.Draw(im)
        put=ui.put
        for i,(name,title) in enumerate([('G1','主臂输入'),('H2','仿真跟随')]):
            x=i*(W+2)
            put(im,x+20,29,name,24,ui.MINT,True)
            put(im,x+77,29,title,18,ui.TEXT,True)
            put(im,x+W-20,29,status if i==0 else '仅本机模拟  ·  无控制输出',15,
                ui.AMBER if warning else ui.MUTED,align='right',width=295)
            im.paste(self.views[i].frame(self.az),(x,58))
        y=H+58
        for i,(side,col) in enumerate([('左腕',ui.MINT),('右腕',ui.AMBER)]):
            x=20+i*278
            put(im,x,y+24,side,16,col,True)
            put(im,x+52,y+24,f'{err[0][i]:.1f} mm  /  {err[1][i]:.1f}°',16,width=207)
        put(im,2*W-18,y+24,warning or detail,15,ui.AMBER if warning else ui.MUTED,align='right',width=470)
        draw.line((20,y+48,2*W-20,y+48),ui.LINE)
        put(im,20,y+68,'位置和朝向偏差以缩放后的腕关节目标为准    ·    躯干固定    ·    未建模 O6',14,ui.MUTED)
        if live:put(im,2*W-18,y+68,'正在记录本地 CSV' if logging else '未记录',14,ui.MINT,align='right')
        keys='空格  暂停 / 继续      ←  →  旋转视角      R  '+('开始 / 结束记录' if live else '从头回放')+'      Esc  退出'
        put(im,20,y+97,keys,15,ui.TEXT)
        return im
    def close(self):
        for view in self.views:view.close()

class Viewer:
    def __init__(self,root,interface):
        self.root=root
        self.p=Pair()
        self.f=Follower(self.p)
        self.live=interface is not None
        self.disp=Display(self.p)
        self.canvas=tk.Canvas(root,width=2*W+2,height=H+176,highlightthickness=0,bg=ui.BG)
        self.canvas.pack()
        self.pic=self.canvas.create_image(0,0,anchor='nw')
        root.title('G1 双臂 → H2 仿真   /   '+('实时只读' if self.live else '已录轨迹'))
        root.resizable(False,False)
        root.bind('<KeyPress>',self.key)
        self.log=None
        self.paused=False
        self.error=''
        self.src=Input(interface) if self.live else None
        if not self.live:
            z=np.load(ROOT/'preview.npz')
            self.t,self.q=z['t'],z['q']
        self.start=time.monotonic()
        self.frames=0
        self.err=np.zeros((2,2))
        self.last_age=None
        self.detail=''
        self.status='等待反馈'
        self.lastdraw=0
        root.after(10,self.next)
    def endlog(self):
        if self.log:
            self.log.close()
            self.log=None
    def key(self,e):
        k=e.keysym.lower()
        if k=='escape':self.root.destroy()
        if k in ('left','right'):self.disp.az+=(-8 if k=='left' else 8)
        if k=='space':
            self.paused=not self.paused
            self.endlog()
            if self.paused:self.frozen=time.monotonic()
            else:self.start+=time.monotonic()-self.frozen
        if k=='r' and not self.paused:
            if not self.live:self.start=time.monotonic();self.f=Follower(self.p)
            elif self.log:self.endlog()
            elif self.frames and not self.error:
                self.log=Log(ROOT/('sim_pair_'+str(time.time_ns())+'.csv'))
                print('recording',self.log.file.name,flush=True)
    def next(self):
        now=time.monotonic()
        if not self.paused and not self.error:
            if self.live:
                try:row=self.src.sample()
                except RuntimeError as ex:
                    self.error=str(ex)+'，画面冻结'
                    self.endlog()
                    row=None
                if row is not None and row[0]!=self.f.last:
                    u,self.err=self.f.update(row[2:],row[0])
                    if self.log:self.log.record(row,u,self.err,self.f)
                    self.frames+=1
                    self.status='实时只读'
                    self.detail=f'G1 反馈序号  {int(row[1])}    ·    本地接收后 {(time.monotonic()-row[0])*1000:.0f} ms'
                    if self.frames==1 or self.frames%180==0:
                        print(self.detail,'wrist mm',self.err[0].round(1),self.f.reason,flush=True)
            else:
                ts=(now-self.start)%self.t[-1]
                i=min(len(self.t)-1,np.searchsorted(self.t,ts))
                if self.f.last is not None and self.t[i]<self.f.last:self.f=Follower(self.p)
                _,self.err=self.f.update(self.q[i],self.t[i])
                self.status='轨迹回放'
                self.detail=f'{ts:.1f}  /  {self.t[-1]:.1f} 秒'
        if now-self.lastdraw>=.028:
            self.lastdraw=now
            mj.mj_forward(self.p.g.m,self.p.g.d)
            warn=self.error or self.f.reason or ('仿真限速中' if self.f.limited else '')
            im=self.disp.image(self.p,'已暂停' if self.paused else self.status,self.live,self.detail,self.err,warn,bool(self.log))
            self.photo=ImageTk.PhotoImage(im)
            self.canvas.itemconfigure(self.pic,image=self.photo)
        self.root.after(4,self.next)
    def close(self):
        self.endlog()
        if self.src:self.src.close()
        self.disp.close()

if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--g1-readonly',metavar='INTERFACE')
    cli.add_argument('--snapshot',action='store_true')
    args=cli.parse_args()
    if args.snapshot:
        p=Pair()
        z=np.load(ROOT/'preview.npz')
        d=Display(p)
        try:
            for sec in (5,23,27):
                i=np.searchsorted(z['t'],sec)
                p.solve(z['q'][i])
                p.h.contacts()
                mj.mj_forward(p.g.m,p.g.d)
                im=d.image(p,'轨迹回放',False,f'{sec:.1f}  /  {z["t"][-1]:.1f} 秒',p.errors())
                im.save(ROOT/f'pair_{sec}.png')
        finally:d.close()
    else:
        root=tk.Tk()
        viewer=Viewer(root,args.g1_readonly)
        try:root.mainloop()
        finally:viewer.close()
