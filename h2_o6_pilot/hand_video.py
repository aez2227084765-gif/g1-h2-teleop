"""Offline comparison of archived G1 movement and simulated H2. No DDS."""
from preview import Display,ROOT,mj,np,W,H,ui,ImageDraw
from PIL import Image
from relative_replay import Relative, previous, logs, load_baseline
import subprocess
base=load_baseline(logs/'body_pair_20261226_173755.csv')
t,q=previous()
p=Relative(q[0],*base)
from hand_view import visual,view,sync
v=visual()
sync(v,p.h)
r=view(v)
dest=ROOT.parent/'02_视频和截图'/'H2_左腕安装假设_离线.mp4'
metrics=np.loadtxt(logs/'sim_left_body_pair_20261226_173755_1.0.csv',delimiter=',',skiprows=1)
rate=15
args=['ffmpeg','-v','error','-y','-f','rawvideo','-pixel_format','rgb24','-video_size',f'{2*W+2}x{H+176}','-framerate',str(rate),'-i','-','-an','-vcodec','libx264','-threads','3','-preset','veryfast','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(dest)]
try:
    with subprocess.Popen(args,stdin=subprocess.PIPE) as proc:
        for k,i in enumerate(np.searchsorted(t,np.arange(0,t[-1],1/30))):
            g=q[0].copy();g[:7]=q[i,:7]
            u,dp,dr,gaps,c,step=p.frame(g)
            assert bool(c)==bool(metrics[k,5])
            if k%2:continue
            sync(v,p.h)
            im=Image.new('RGB',(2*W+2,H+176),ui.BG)
            draw=ImageDraw.Draw(im)
            for j,title in enumerate(['H2   历史 G1 左臂相对映射','左腕特写 · 斜前方']):
                x=j*(W+2)
                ui.put(im,x+20,29,title,21,ui.TEXT,True)
                r.cam.distance=.63 if j else 1.82
                r.cam.lookat[:]=(v.d.xpos[p.h.w[0]]+.09*v.d.xmat[p.h.w[0]].reshape(3,3)[:,0] if j else v.d.body('torso_link').xpos+[.06,0,.135])
                im.paste(r.frame(213 if j else 180),(x,58))
            red='#ff8376'
            ui.put(im,im.width-20,29,'离线回放  /  无控制输出',15,ui.MUTED,align='right')
            y=H+58
            ui.put(im,20,y+22,f'左腕求解残差   {dp[0]:.1f} mm    {dr[0]:.1f}°',17,ui.MINT,True)
            ui.put(im,395,y+22,f'原模型腕髋间距   {gaps[0]:+.1f} mm',17,red if gaps[0]<0 else ui.TEXT,True)
            ui.put(im,im.width-20,y+22,'左腕与髋部模型接触' if c else '当前采样未检出接触',17,red if c else ui.MUTED,align='right')
            ui.put(im,20,y+57,'BrainCo 手型、安装角与偏移为假设，头部取自另一次预检。间距和红色接触标记仍按原模型计算。',15,ui.MUTED)
            ui.put(im,20,y+92,f'{t[i]:04.1f} / {t[-1]:.1f} s',16,ui.TEXT)
            for j,hit in enumerate(metrics[:,5]):
                x=165+int((im.width-190)*j/len(metrics))
                draw.line((x,y+89,x,y+96),fill=red if hit else ui.MINT if j<=k else '#435867')
            x=165+int((im.width-190)*k/len(metrics))
            draw.rectangle((x-1,y+83,x+1,y+101),fill='white')
            proc.stdin.write(im.tobytes())
        proc.stdin.close()
        if proc.wait()!=0:raise RuntimeError('ffmpeg failed')
finally:r.close()
print(dest)
