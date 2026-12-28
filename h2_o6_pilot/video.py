"""Render the verified paired trajectory. No connection to hardware."""
from preview import Display,Pair,ROOT,mj,np,W,H,ui,ImageDraw
import subprocess
p=Pair()
x=np.loadtxt(ROOT/'replay_verified.csv',delimiter=',',skiprows=1)
r=Display(p)
rate=20
dest=ROOT/'G1_to_H2.mp4'
args=['ffmpeg','-v','error','-y','-f','rawvideo','-pixel_format','rgb24','-video_size',f'{2*W+2}x{H+176}','-framerate',str(rate),'-i','-','-an','-vcodec','libx264','-threads','3','-preset','veryfast','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(dest)]
try:
    with subprocess.Popen(args,stdin=subprocess.PIPE) as proc:
        for row in x[::3]:
            p.g.set(row[1:15])
            p.h.set(row[15:29])
            for robot in (p.g,p.h):mj.mj_forward(robot.m,robot.d)
            im=r.image(p,'实测轨迹回放',False,f'{row[0]:.1f}  /  {x[-1,0]:.1f} 秒',row[29:33].reshape(2,2))
            draw=ImageDraw.Draw(im)
            draw.rectangle((0,H+145,im.width,im.height),fill=ui.BG)
            ui.put(im,20,H+156,'青色   左臂',14,ui.MINT)
            ui.put(im,125,H+156,'橙色   右臂',14,ui.AMBER)
            draw.line((260,H+156,im.width-20,H+156),fill='#334d60',width=4)
            draw.line((260,H+156,260+int((im.width-280)*row[0]/x[-1,0]),H+156),fill=ui.MINT,width=4)
            proc.stdin.write(im.tobytes())
        proc.stdin.close()
        if proc.wait()!=0:raise RuntimeError('ffmpeg failed')
finally:r.close()
print(dest)
