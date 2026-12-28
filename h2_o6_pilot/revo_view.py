"""Render paired readbacks on the local terminal; store raw PC2 samples."""
import csv, datetime, os, select, statistics, sys, time
from pathlib import Path

names = ['thumb','thumb_aux','index','middle','ring','pinky']
header = ['frame']
for side in ['left','right']:
    header.append(side+'_us')
    header.extend(f'{side}_{n}_{v}_raw' for n in names for v in ['pos','speed','current'])

def lines():
    buf=b''
    deadline=None
    while True:
        wait=None if deadline is None else max(0,deadline-time.monotonic())
        if wait==0 or not select.select([0],[],[],wait)[0]:
            raise ValueError('SSH 数据超过 2 秒未更新')
        data=os.read(0,65536)
        if not data:
            if buf: raise ValueError('尾帧不完整')
            return
        buf+=data
        if len(buf)>131072: raise ValueError('行过长')
        while b'\n' in buf:
            line,buf=buf.split(b'\n',1)
            deadline=time.monotonic()+2
            yield line

def draw(row,hz):
    if sys.stdout.isatty(): print('\033[H\033[J',end='')
    print(f'Revo 2 Touch   只读   {row[0]+1}/600   {hz:.1f} Hz   左右间隔 {(row[20]-row[1])/1000:.2f} ms')
    print('通道          左手 位置  速度  电流       右手 位置  速度  电流')
    for i,name in enumerate(names):
        a,b=2+3*i,21+3*i
        print(f'{name:10}       %5d %5d %5d           %5d %5d %5d'%tuple(row[a:a+3]+row[b:b+3]))
    print('SDK 原始值，电流列未换算为安培。Ctrl+C 结束。',flush=True)

def run(path):
    times=[]; gaps=[]
    print('等待 PC2 双手反馈…',flush=True)
    with path.open("x",newline="") as f:
        writer=csv.writer(f)
        for line in lines():
            row=list(map(int,line.split(b',')))
            if len(row)!=len(header) or row[0]!=len(times) or row[0]>=600: raise ValueError('帧格式或序号异常')
            l,r=row[1],row[20]
            if l<0 or r<l or (times and l<=times[-1]): raise ValueError('时间顺序异常')
            if r-l>500000 or (times and r-times[-1]>500000): raise ValueError('采样间隔超过 500 ms')
            if not times: writer.writerow(header)
            writer.writerow(row); f.flush()
            times.append(r); gaps.append(r-l)
            count=min(20,len(times)-1)
            hz=count*1e6/(r-times[-count-1]) if count else 0
            if row[0]%4==0 or len(times)==600: draw(row,hz)
    if len(times)!=600: raise ValueError(f'仅收到 {len(times)}/600 帧')
    print(f'600 帧完成，平均 {599e6/(times[-1]-times[0]):.2f} Hz，左右读取间隔中位数 {statistics.median(gaps)/1000:.2f} ms')

if __name__=='__main__':
    os.umask(0o077)
    path=Path(sys.argv[1])/datetime.datetime.now().strftime('revo_%Y%m%d_%H%M%S_%f.csv')
    try: run(path)
    except (ValueError,KeyboardInterrupt) as exc:
        print('已停止，画面数据失效。',exc,file=sys.stderr)
        sys.exit(1)
    finally:
        if path.exists() and path.stat().st_size: print('CSV',path)

