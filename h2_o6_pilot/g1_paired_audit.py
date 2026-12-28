"""One timed run. Default read-only. Observer starts lowcmd subscription after first UI."""
import argparse,csv,os,re,subprocess as sp,sys,select
from pathlib import Path
from datetime import datetime
os.umask(0o077)
os.chdir(Path(__file__).resolve().parent)
arg=argparse.ArgumentParser()
arg.add_argument('observer')
arg.add_argument('--execute',action='store_true')
arg.add_argument('--float-test',action='store_true')
a=arg.parse_args()
if not re.fullmatch(r'/tmp/g1watch\.[a-zA-Z0-9]+/observe',a.observer):sys.exit(2)
if 'dev enx00e04c680568 ' not in sp.check_output(['ip','-4','route','get','192.168.123.164'],text=True):sys.exit(3)
kind='execute' if a.execute else 'dry'
dest=Path('../03_轨迹和日志')/('orin_'+kind+'_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'.csv')
ssh='ssh -o BatchMode=yes -o ConnectTimeout=6 -o ControlMaster=auto -o ControlPath=/tmp/ssh_g1_orin_%r_%h_%p -o ControlPersist=600 -T unitree@192.168.123.164'.split()
with sp.Popen(ssh+['timeout 55s '+a.observer],stdin=sp.PIPE,stdout=sp.PIPE,text=True) as o:
    if not select.select([o.stdout],[],[],12)[0] or o.stdout.readline().strip()!='READY':sys.exit('Orin not ready')
    print('Orin state observer ready',flush=True)
    cmd=['bash','../06_设备检查/g1_gravity_hold.sh','--execute' if a.execute else '--dry-run','--float-test' if a.float_test else '--auto-test']
    trace=None
    watched=False
    with sp.Popen(cmd,stdin=sp.DEVNULL,stdout=sp.PIPE,text=True) as p:
        for line in p.stdout:
            if '本机写入' in line and not watched:
                watched=True
                try:
                    o.stdin.write('WATCH\n')
                    o.stdin.flush()
                except BrokenPipeError:print('Observer disconnected',flush=True)
            if line.startswith('启动记录 '):trace=Path(line.split()[1])
            if any(x in line for x in ('启动记录','test elapsed','Mode','release','RELEASE_OK','RESTORE_OK','预检','ERROR','WARN')):print(line.strip(),flush=True)
        rc=p.wait()
    if not watched:o.stdin.close()
    raw=o.stdout.read()
    observer_rc=o.wait()
    if raw:dest.write_text(raw)
    print('Orin',dest,'observer_rc',observer_rc,'controller_rc',rc)
    if rc or observer_rc or not trace:sys.exit(rc or observer_rc or 5)
def read(path):
    with path.open() as f:return list(csv.DictReader(f))
local=read(trace)
remote=read(dest)
ticks=set(int(r['tick']) for r in remote)
hits=[x for x in local if any(int(x['tick'])+k in ticks for k in range(-4,5))]
print('overlap +/-4 ticks',len(hits),'/',len(local),'sources',len(set(r['source'] for r in remote)))
if not a.execute:
    assert all(float(x['writes'])==0 and int(x['cmd_crc'])==0 for x in local)
    assert len(hits)>len(local)*.7 and len(local)>=200 and len(remote)>500
else:
    by_crc={r['crc']:r for r in remote}
    match=[x for x in local if x['cmd_crc'] in by_crc and abs(int(by_crc[x['cmd_crc']]['tick'])-int(x['tick']))<30]
    print('matched CRC and tick',len(match),'/',len(local))
