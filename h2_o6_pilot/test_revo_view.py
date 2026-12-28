import subprocess,tempfile,csv,pathlib,sys
def frame(i):
    return (','.join(map(str,[i,i*50000+1000]+list(range(18))+[i*50000+3000]+list(range(21,39))))+'\n').encode()
with tempfile.TemporaryDirectory() as tmp:
    for data,ok in [(b''.join(map(frame,range(600))),True),(frame(0)+frame(2),False),(frame(0)+b'bad\n',False),(frame(0),False),(frame(0)+frame(1).replace(b'53000',b'900000'),False)]:
        p=subprocess.run([sys.executable,'revo_view.py',tmp],input=data,capture_output=True)
        assert (p.returncode==0)==ok,p.stderr
        if ok:
            rows=list(csv.reader(next(pathlib.Path(tmp).glob('*.csv')).open()))
            assert len(rows)==601 and rows[0][21]=='right_thumb_pos_raw' and rows[1][21]=='21'
            print(p.stdout.decode().splitlines()[-2])
            result=subprocess.check_output([sys.executable,"-B","revo_report.py",str(next(pathlib.Path(tmp).glob("*.csv")))])
            assert b"right 20.00 Hz" in result and b"P95=2.00" in result
    p=subprocess.Popen([sys.executable,'revo_view.py',tmp],stdin=subprocess.PIPE,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE)
    p.stdin.write(frame(0));p.stdin.flush()
    assert p.wait(timeout=4)==1 and '2 秒' in p.stderr.read().decode()
    print('CSV, sequence, malformed, incomplete, gap and SSH stall OK')
