"""Offline comparison of archived G1 movement and simulated H2. No DDS."""
from preview import Display,ROOT,mj,np,W,H,ui,ImageDraw
from PIL import Image
from relative_replay import Relative, previous, logs, load_baseline
import subprocess
base=load_baseline(logs/'body_pair_20261226_173755.csv')
t,q=previous()
p=Relative(q[0],*base)
r=Display(p)
dest=ROOT.parent/'02_视频和截图'/'G1左臂_H2相对映射_只读仿真.mp4'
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
            for robot in (p.g,p.h):mj.mj_forward(robot.m,robot.d)
            im=Image.new('RGB',(2*W+2,H+176),ui.BG)
            draw=ImageDraw.Draw(im)
            for j,title in enumerate(['G1   历史左臂轨迹','H2   虚拟相对跟随']):
                x=j*(W+2)
                ui.put(im,x+20,29,title,21,ui.TEXT,True)
                im.paste(r.views[j].frame(197),(x,58))
            red='#ff8376'
            ui.put(im,im.width-20,29,'离线回放  /  无控制输出',15,ui.MUTED,align='right')
            y=H+58
            ui.put(im,20,y+22,f'左腕目标偏差   {dp[0]:.1f} mm    {dr[0]:.1f}°',17,ui.MINT,True)
            ui.put(im,395,y+22,f'模型腕髋间距   {gaps[0]:+.1f} mm',17,red if gaps[0]<0 else ui.TEXT,True)
            ui.put(im,im.width-20,y+22,'左腕与髋部模型接触' if c else '当前采样未检出接触',17,red if c else ui.MUTED,align='right')
            ui.put(im,20,y+57,'青色为左臂，右臂固定。H2 使用实测腰腿姿态，未建模实装 Revo 2。红色时间段表示模型接触。',15,ui.MUTED)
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
