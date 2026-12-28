"""Check time and channel variation without inferring units or motion."""
from pathlib import Path
import sys,csv,statistics
from revo_view import header,names

def report(path):
    with path.open() as f:
        reader=csv.reader(f)
        if next(reader,[])!=header: raise ValueError('表头不符')
        rows=[list(map(int,row)) for row in reader]
    if len(rows)<2 or any(len(row)!=39 or row[0]!=i for i,row in enumerate(rows)):
        raise ValueError('缺帧或字段错误')
    print(path.name,len(rows),'frames', '完整' if len(rows)==600 else '未完成')
    def stats(label,values):
        ordered=sorted(values)
        if ordered[0]<0: raise ValueError('时间回退')
        print(f'{label} ms   P50={statistics.median(values)/1000:.2f}  P95={ordered[(95*len(values)-1)//100]/1000:.2f}  max={ordered[-1]/1000:.2f}')
    stats('右手读完减左手读完',[r[20]-r[1] for r in rows])
    for side,offset in [('left',1),('right',20)]:
        stamps=[r[offset] for r in rows]
        intervals=[b-a for a,b in zip(stamps,stamps[1:])]
        if min(intervals)<=0: raise ValueError('非递增时间戳')
        print(f'{side} {(len(stamps)-1)*1e6/(stamps[-1]-stamps[0]):.2f} Hz')
        stats('相邻间隔',intervals)
        print('通道           位置范围    速度范围    电流范围 (SDK raw)')
        for i,n in enumerate(names):
            spans=[]
            for j in range(3):
                v=[r[offset+1+i*3+j] for r in rows]
                spans.append(f'{min(v)}..{max(v)}')
            print(f'{n:12}',*(f'{s:11}' for s in spans))
if __name__=='__main__':
    folder=Path(__file__).resolve().parents[1]/'03_轨迹和日志'
    paths=[Path(sys.argv[1])] if len(sys.argv)>1 else sorted(folder.glob('revo_*.csv'))
    if not paths: sys.exit('暂无采样文件')
    report(paths[-1])
