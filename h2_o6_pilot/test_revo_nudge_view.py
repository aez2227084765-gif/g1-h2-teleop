"""Self-test for revo_nudge_view.py streaming, CSV recording, and closed-loop verification."""
import subprocess, sys, tempfile, pathlib

BASE_L = [400, 399, 49, 50, 49, 49]
BASE_R = [400, 400, 49, 49, 50, 50]

def make_stream(mode='execute', side=0, finger=2, delta=50, fault=None):
    total = 10 if mode == 'dry' else 60
    pos = [BASE_L[:], BASE_R[:]]
    base_val = pos[side][finger]
    target_val = base_val + delta
    out = []
    for i in range(total):
        if i < 10:
            phase, cmd = 0, -1
        elif i < 30:
            phase, cmd = 1, target_val
        elif i < 50:
            phase, cmd = 2, base_val
        else:
            phase, cmd = 3, base_val

        spd = [[0]*6, [0]*6]
        cur = [[5]*6, [6]*6]
        st = [[0]*6, [0]*6]

        if phase in (1, 2):
            goal = target_val if phase == 1 else base_val
            if fault == 'dead_motor':
                goal = base_val
            elif fault == 'wrong_dir' and phase == 1:
                goal = base_val - delta
            elif fault == 'no_return' and phase == 2:
                goal = target_val
            diff = goal - pos[side][finger]
            step = int(round(diff * 0.45))
            if abs(diff) <= 1:
                step = diff
            pos[side][finger] += step
            spd[side][finger] = step * 5
            cur[side][finger] = 40 if step >= 0 else -40
            st[side][finger] = 1 if step != 0 else 0

        if fault == 'crosstalk' and i == 15:
            pos[1 - side][0] += 20
        if fault == 'stall' and i == 15:
            st[side][finger] = 2

        l_us = i * 50000 + 1000
        r_us = l_us + 1600
        row = [i, phase, side, finger, cmd, l_us]
        for f in range(6):
            row.extend([pos[0][f], spd[0][f], cur[0][f], st[0][f]])
        row.append(r_us)
        for f in range(6):
            row.extend([pos[1][f], spd[1][f], cur[1][f], st[1][f]])
        out.append((','.join(map(str, row)) + '\n').encode())
    return b''.join(out)

with tempfile.TemporaryDirectory() as tmp:
    # 1. Dry-run stream & standalone --report
    p = subprocess.run([sys.executable, '-B', 'revo_nudge_view.py', 'dry', tmp],
                       input=make_stream('dry'), capture_output=True)
    assert p.returncode == 0 and b'DRY-RUN PRECHECK OK' in p.stdout, p.stderr
    dry_csv = sorted(pathlib.Path(tmp).glob('revo_nudge_dry_*.csv'))[-1]
    rep = subprocess.run([sys.executable, '-B', 'revo_nudge_view.py', '--report', str(dry_csv), 'dry'],
                         capture_output=True)
    assert rep.returncode == 0 and b'DRY-RUN PRECHECK OK' in rep.stdout, rep.stderr

    # 2. Execute +50 (left.index) and -40 (right.thumb)
    for sd, fn, dl in [(0, 2, 50), (1, 0, -40)]:
        p = subprocess.run([sys.executable, '-B', 'revo_nudge_view.py', 'execute', tmp],
                           input=make_stream('execute', sd, fn, dl), capture_output=True)
        assert p.returncode == 0 and b'SINGLE-FINGER NUDGE VERIFIED' in p.stdout, p.stderr
        exe_csv = sorted(pathlib.Path(tmp).glob('revo_nudge_execute_*.csv'))[-1]
        rep = subprocess.run([sys.executable, '-B', 'revo_nudge_view.py', '--report', str(exe_csv), 'execute'],
                             capture_output=True)
        assert rep.returncode == 0 and b'SINGLE-FINGER NUDGE VERIFIED' in rep.stdout, rep.stderr

    # 3. Fault detections (dead motor, wrong direction, failure to return, crosstalk, stall, truncated)
    for fault in ('dead_motor', 'wrong_dir', 'no_return', 'crosstalk', 'stall'):
        p = subprocess.run([sys.executable, '-B', 'revo_nudge_view.py', 'execute', tmp],
                           input=make_stream('execute', 0, 2, 50, fault=fault), capture_output=True)
        assert p.returncode != 0, f'fault {fault} was not rejected'

    p = subprocess.run([sys.executable, '-B', 'revo_nudge_view.py', 'execute', tmp],
                       input=make_stream('dry'), capture_output=True)
    assert p.returncode != 0

    # 4. SSH 2-second stall detection
    first_line = make_stream('dry').splitlines(keepends=True)[0]
    proc = subprocess.Popen([sys.executable, '-B', 'revo_nudge_view.py', 'dry', tmp],
                            stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    proc.stdin.write(first_line)
    proc.stdin.flush()
    assert proc.wait(timeout=4) == 1 and '2 秒' in proc.stderr.read().decode()

print('revo_nudge_view dry, execute (+50/-40), report, fault rejections, and SSH stall OK')
