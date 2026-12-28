"""Read-only live arm mapping and optional local preview logs."""
import time, csv, subprocess, threading
from collections import deque
from g1_h2 import ROOT,NAMES,Pair,np

class Input:
    def __init__(self,interface):
        self.latest=deque(maxlen=1)
        self.message=None
        self.reader=subprocess.Popen([str(ROOT/'g1_input'),interface],stdout=subprocess.PIPE,text=True)
        self.worker=threading.Thread(target=self._receive,daemon=True)
        self.worker.start()
    def _receive(self):
        for line in self.reader.stdout:
            row=np.fromstring(line,sep=' ')
            if len(row)!=16 or not np.isfinite(row).all():
                self.message='输入异常'
                return
            self.latest.append(row)
        self.message='G1 反馈中断'
    def sample(self):
        if self.message:raise RuntimeError(self.message)
        if not self.latest:return None
        row=self.latest[-1]
        if not 0<=time.monotonic()-row[0]<.20:raise RuntimeError('反馈已过期')
        return row
    def close(self):
        if self.reader.poll() is None:self.reader.terminate()
        self.reader.wait(timeout=3)
        self.worker.join(timeout=1)

class Follower:
    def __init__(self,pair):
        self.p=pair
        self.prev=None
        self.last=None
        self.limited=False
        self.reason=''
    def update(self,q,now):
        if self.last is not None and now<self.last:raise ValueError('time reversed')
        h=self.p.h
        target=self.p.solve(q)
        u=target.copy()
        self.limited=False
        self.reason=''
        if self.prev is not None:
            step=min(.05,now-self.last)*3.5
            u=self.prev+np.clip(target-self.prev,-step,step)
            self.limited=bool(np.max(abs(u-target))>1e-6)
        # Test the displayed sample with the supplied H2 collision geometries.
        h.set(u)
        if h.contacts():
            self.reason='模型接触，暂停跟随'
            u=self.prev.copy() if self.prev is not None else np.zeros(14)
            h.set(u)
            h.contacts()
        self.prev=u.copy()
        self.last=now
        return u,self.p.errors()

class Log:
    def __init__(self,name):
        self.file=open(name,'x',newline='')
        self.writer=csv.writer(self.file)
        self.writer.writerow(['host_s','g1_tick','read_age_ms']+[pre+n for pre in ['g1_','sim_h2_'] for n in NAMES]+
                             ['left_mm','right_mm','left_deg','right_deg','rate_limited','contact_hold'])
    def record(self,row,u,error,f):
        self.writer.writerow([row[0],int(row[1]),1000*(time.monotonic()-row[0]),*row[2:],*u,*error[0],*error[1],int(f.limited),int(bool(f.reason))])
    def close(self):self.file.close()
if __name__=='__main__':
    import sys
    f=Follower(Pair())
    src=Input(sys.argv[1])
    log=Log(ROOT/time.strftime('live_check_%Y%m%d_%H%M%S.csv'))
    start=time.monotonic()
    count=0
    try:
        while time.monotonic()-start<12:
            row=src.sample()
            if row is not None and row[0]!=f.last:
                u,error=f.update(row[2:],row[0])
                log.record(row,u,error,f)
                count+=1
                if count==1:print('first G1 pose deg',np.rad2deg(row[2:]).round(1),'H2 simulation deg',np.rad2deg(u).round(1),flush=True)
            time.sleep(.012)
    finally:
        src.close()
        log.close()
    print(log.file.name,count,'frames')
    if count<100:raise RuntimeError('insufficient input')
