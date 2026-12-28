"""Read-only comparison. Never imports a command backend."""
import csv, os, sys, subprocess, time, selectors
from g1_h2 import ROOT, NAMES, DOF, Pair, np, rotvec
from follow import Follower

logs=ROOT.parent/'03_轨迹和日志'
def parse(line, prev, width=16):
    fields=line.split()
    if len(fields)!=width: raise ValueError('反馈字段数错误')
    v=np.array([float(x) for x in fields])
    if not np.isfinite(v).all() or not v[1].is_integer(): raise ValueError('无效反馈')
    if prev is not None and not (0<v[0]-prev[0]<.20 and 0<(int(v[1])-int(prev[1]))%2**32<2**31):
        raise ValueError('采样中断或顺序异常')
    return v

def live(duration=30):
    sel=selectors.DefaultSelector()
    sel.register(0,selectors.EVENT_READ,'H2')
    rows={}; rx={}; buf={'G1':b'','H2':b''}
    proc=None; start=None; last=None; boot=time.monotonic()
    try:
        while True:
            for key,_ in sel.select(.02):
                side=key.data
                chunk=os.read(key.fd,65536)
                if not chunk: raise RuntimeError(side+' 数据流关闭')
                buf[side]+=chunk
                if len(buf[side])>131072: raise ValueError('异常行长度')
                while b'\n' in buf[side]:
                    line,buf[side]=buf[side].split(b'\n',1)
                    if not line.strip(): continue
                    row=parse(line,rows.get(side),32)
                    now=time.monotonic()
                    if side in rx and now-rx[side]>.2: raise RuntimeError(side+' 本机接收中断')
                    rows[side]=row
                    rx[side]=now
                if proc is None and 'H2' in rows:
                    proc=subprocess.Popen([str(ROOT/'shadow_input'),'enx00e04c680568'],stdout=subprocess.PIPE)
                    sel.register(proc.stdout,selectors.EVENT_READ,'G1')
            now=time.monotonic()
            if any(now-t>.2 for t in rx.values()): raise RuntimeError('反馈超时，停止记录')
            if len(rows)!=2:
                if now-boot>120: raise RuntimeError('启动超时')
                continue
            if not start: start=now
            if now-start>=duration: return
            g,h=rows['G1'],rows['H2']
            if now-g[0]>.20: raise RuntimeError('G1 数据过期')
            if last and (now-last[0]<.03 or g[1]==last[1] or h[1]==last[2]): continue
            if abs(rx['H2']-g[0])>.05: continue
            last=(now,g[1],h[1])
            yield now-start,g,h,rx['H2']-g[0]
    finally:
        sel.close()
        if proc:
            proc.terminate()
            proc.wait(timeout=3)

def offline():
    saved=(logs/'pc2_arm_status_20261226_172634.log').read_text().splitlines()
    joints={int(a[0]):float(a[2]) for a in map(str.split,saved) if a and a[0].isdigit() and len(a)==8}
    h=np.array([np.nan,np.nan]+[joints[i] for i in range(15,29)])
    data=np.loadtxt(logs/'g1_arms_20261226_172604.txt')
    for g in data[::4]: yield g[0]-data[0,0],g,h,np.nan

def compare(p,f,g,h):
    if np.any(h[2:]<p.lo) or np.any(h[2:]>p.hi): raise ValueError('H2 实测超出模型范围')
    q,_=f.update(g[2:],g[0])
    if f.reason: raise RuntimeError('映射发生模型接触，停止对比')
    model=p.h
    xyz=model.xyz().copy()
    R=model.d.xmat[model.w].reshape(2,3,3).copy()
    model.set(h[2:])
    mm=1000*np.linalg.norm(xyz-model.xyz(),axis=1)
    deg=np.rad2deg([np.linalg.norm(rotvec(x@y.T)) for x,y in zip(R,model.d.xmat[model.w].reshape(2,3,3))])
    return q,np.rad2deg(q-h[2:]),mm,deg

def main(sim):
    p=Pair(); f=Follower(p)
    stream=offline() if sim else live()
    label='离线静态参考' if sim else '双机只读'
    file=logs/time.strftime(('offline' if sim else 'live')+'_shadow_%Y%m%d_%H%M%S.csv')
    print(label,'· 无控制输出 · CSV',file,flush=True)
    last=-1; count=0; peak=0
    with file.open('x',newline='') as out:
        w=csv.writer(out)
        w.writerow(['elapsed_s','g1_local_s','g1_tick','h2_pc2_s','h2_tick','arrival_offset_ms']+
            [side+'_'+n for side in ('g1_rad','mapped_rad','actual_rad','diff_deg') for n in NAMES]+
            ['left_mm','right_mm','left_deg','right_deg','limited'])
        try:
            for t,g,h,offset in stream:
                q,d,mm,deg=compare(p,f,g[:16],h[:16])
                w.writerow([t,*g[:2],*h[:2],offset*1000,*g[2:16],*q,*h[2:16],*d,*mm,*deg,int(f.limited)])
                count+=1
                peak=max(peak,abs(d).max())
                if t-last<.25: continue
                out.flush();last=t
                if sys.stdout.isatty():print('\033[H\033[J',end='')
                print(f'{label}  {t:5.1f}s   固定躯干 · 角度 ° · 无控制输出')
                print('关节              左目标   实测     差值     右目标   实测     差值')
                for i,n in enumerate(DOF):
                    print(f'{n:16}'+''.join(f'{np.degrees(q[j]):8.1f}{np.degrees(h[j+2]):8.1f}{d[j]:+8.1f}  ' for j in (i,i+7)))
                print('腕差 左 %.1f mm / %.1f°   右 %.1f mm / %.1f°'%(mm[0],deg[0],mm[1],deg[1]))
                print('最大偏差',NAMES[abs(d).argmax()],f'{abs(d).max():.1f}°',flush=True)
        finally: stream.close()
    print(f'{count} 帧，最大关节偏差 {peak:.2f}°',file)
    if count<100 or (not sim and last<29): raise RuntimeError('有效记录不足')
if __name__=='__main__':
    os.umask(0o077)
    try: main(sys.argv[1:]==['--offline'])
    except (ValueError,RuntimeError,KeyboardInterrupt) as exc: sys.exit('已停止，画面失效。'+str(exc))
