"""End-to-end integration test for revo_teleop_ui.py + mock revo_teleop daemon."""
import csv, pathlib, subprocess, sys, tempfile

root = pathlib.Path(__file__).resolve().parent

with tempfile.TemporaryDirectory() as tmp:
    mock_bin = pathlib.Path(tmp) / 'mock_revo_teleop'
    subprocess.check_call([
        'g++', '-std=c++17', '-Wall', '-Wextra',
        str(root / 'test_revo_teleop.cpp'),
        f'-I{root.parent / "brainco_hand_service_ref/include"}',
        '-o', str(mock_bin)
    ])

    # 1. Dry-run scripted keyboard session: s, s (left index +50), 4, l (right middle +25), r (reset), q
    p = subprocess.run([
        sys.executable, '-B', str(root / 'revo_teleop_ui.py'),
        'dry', tmp,
        '--local-cmd', str(mock_bin),
        '--scripted-keys', '60:s,140:s,240:4,320:l,480:r,700:q'
    ], capture_output=True, text=True)
    assert p.returncode == 0, p.stderr
    assert 'TELEOP LOG OK' in p.stdout, p.stdout
    dry_csv = sorted(pathlib.Path(tmp).glob('revo_teleop_dry_*.csv'))[-1]
    rows = list(csv.DictReader(dry_csv.open()))
    assert len(rows) >= 10
    # In dry-run, commanded target changed (49 -> 99 -> 49) while physical mock pos stayed 49 (0 writes!)
    assert max(int(r['left_index_cmd_raw']) for r in rows) == 99
    assert all(int(r['left_index_pos_raw']) == 49 for r in rows)
    assert max(int(r['right_middle_cmd_raw']) for r in rows) == 74
    assert all(int(r['right_middle_pos_raw']) == 49 for r in rows)

    # 2. Execute scripted keyboard session:
    #    - 0 (select all 6 channels!) + l, l (right hand all-6 move +50 with 1350mA startup inrush -> NO false lock!)
    #    - 3 (select index) + s, s (left index +50)
    #    - SPACE (pause lock), s (ignored while locked), ENTER (1-key unlock syncs PC2!), s (works immediately after Enter!), r (reset), q
    p = subprocess.run([
        sys.executable, '-B', str(root / 'revo_teleop_ui.py'),
        'execute', tmp,
        '--local-cmd', str(mock_bin),
        '--scripted-keys', '60:0,110:l,170:l,320:3,380:s,440:s,600:SPACE,660:s,720:ENTER,780:s,940:r,1350:q'
    ], capture_output=True, text=True)
    assert p.returncode == 0, p.stderr
    assert 'TELEOP LOG OK' in p.stdout, p.stdout
    exe_csv = sorted(pathlib.Path(tmp).glob('revo_teleop_execute_*.csv'))[-1]
    rows = list(csv.DictReader(exe_csv.open()))
    # Verify ALL 6 right-hand fingers moved together (~450 on thumb/thumb_aux, ~99 on 4 fingers) without false fault!
    assert max(int(r['right_thumb_pos_raw']) for r in rows) >= 445
    assert max(int(r['right_thumb_aux_pos_raw']) for r in rows) >= 445
    assert max(int(r['right_index_pos_raw']) for r in rows) >= 95
    assert max(int(r['right_pinky_pos_raw']) for r in rows) >= 95
    # Verify left index moved to ~99 before SPACE, AND moved higher (~120+) right after single ENTER unlock!
    assert max(int(r['left_index_pos_raw']) for r in rows) >= 115
    assert int(rows[-1]['left_index_pos_raw']) <= 60

    # 3. Standalone --report verification
    rep = subprocess.run([
        sys.executable, '-B', str(root / 'revo_teleop_ui.py'),
        '--report', str(exe_csv)
    ], capture_output=True, text=True)
    assert rep.returncode == 0 and 'TELEOP LOG OK' in rep.stdout, rep.stderr

    # 4. SSH login-shell two-level quoting + live open-pipe `head -c N` handoff regression test
    import revo_teleop_ui
    cpp_bytes = (root / 'revo_teleop.cpp').read_bytes()
    remote_arg = revo_teleop_ui.build_remote_cmd(len(cpp_bytes), 'dry', 200)
    # Simulate sshd running `/bin/bash -c <remote_arg>`, replacing PC2-only checks with mock_bin after `head -c`
    adapted_arg = remote_arg.replace(
        'test "$(hostname)" = unitree-H2-pc2; cd "$HOME/brainco_hand_service"; ', ''
    ).split('lib=')[0] + f'cmp -s "$work/teleop.cpp" "{root / "revo_teleop.cpp"}"; "{mock_bin}" dry 200\''
    sh_proc = subprocess.Popen(['/bin/bash', '-c', adapted_arg], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    sh_proc.stdin.write(cpp_bytes)
    sh_proc.stdin.flush()
    first = sh_proc.stdout.readline().decode()
    assert first.startswith('READY,dry,'), first
    sh_proc.stdin.write(b'HB\nSET 0 2 99\nQUIT\n')
    sh_proc.stdin.flush()
    rest = sh_proc.stdout.read().decode()
    assert sh_proc.wait(timeout=3) == 0 and 'EVENT,QUIT_OK' in rest, rest

print('revo_teleop_ui end-to-end (dry-run 0-write, execute multi-finger, lock/unlock, reset, SSH shell quoting, CSV report) OK')
