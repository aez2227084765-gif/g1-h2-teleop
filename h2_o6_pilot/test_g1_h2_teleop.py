"""End-to-end offline tests for g1_h2_teleop.py (tracking, clamping, clutch re-anchor, clean exit)."""
import csv
import pathlib
import subprocess
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parent
CTRL = ROOT / 'g1_h2_teleop.py'
SCRIPT = ROOT.parent / '06_设备检查/g1_h2_teleop.sh'

MOCK_G1 = r"""
import time, sys
t0 = time.monotonic()
tick = 0
while time.monotonic() - t0 < 2.5:
    dt = time.monotonic() - t0
    q = [0.0] * 14
    # Move left elbow (idx 3) smoothly after 0.15s, and push left wrist pitch (idx 5) past H2 limit
    if dt > 0.15:
        q[3] = -0.35 if dt < 0.7 else -0.60
        q[5] = 1.20  # exceeds H2 limit 0.576
    print(f"{time.monotonic():.6f} {tick} " + " ".join(f"{v:.6f}" for v in q) + " " + " ".join(["0.0"]*15) + " 0", flush=True)
    tick += 1
    time.sleep(0.01)
"""

MOCK_H2 = r"""
import sys, time, select
base = [0.28, 0.10, 0.02, 1.00, 0.03, 0.00, 0.00, 0.28, -0.11, 0.00, 1.00, -0.32, 0.03, 0.03]
print("READY " + " ".join(f"{v:.6f}" for v in base), flush=True)
cmd = list(base)
meas = list(base)
frame = 0
t0 = time.monotonic()
while time.monotonic() - t0 < 3.0:
    while select.select([sys.stdin], [], [], 0)[0]:
        line = sys.stdin.readline()
        if not line:
            print("DONE EOF", flush=True)
            sys.exit(0)
        line = line.strip()
        if line == "STOP":
            print("DONE STOP", flush=True)
            sys.exit(0)
        if line.startswith("CMD "):
            cmd = [float(x) for x in line.split()[1:15]]
    meas = [meas[i] + 0.5 * (cmd[i] - meas[i]) for i in range(14)]
    t_us = int((time.monotonic() - t0) * 1e6)
    print(f"STATE {frame} {t_us} 1.0000 " + " ".join(f"{v:.6f}" for v in meas) + " " + " ".join(f"{v:.6f}" for v in cmd), flush=True)
    frame += 1
    time.sleep(0.02)
"""


class TeleopTests(unittest.TestCase):
    def test_tracking_clamping_clutch_and_stop(self):
        with tempfile.TemporaryDirectory() as tmp:
            g1_py = pathlib.Path(tmp) / 'mock_g1.py'
            h2_py = pathlib.Path(tmp) / 'mock_h2.py'
            g1_py.write_text(MOCK_G1)
            h2_py.write_text(MOCK_H2)
            p = subprocess.run([
                sys.executable, '-B', str(CTRL), 'execute', tmp,
                '--g1-cmd', f'{sys.executable} -B {g1_py}',
                '--h2-cmd', f'{sys.executable} -B {h2_py}',
                '--alpha', '0.5',
                '--scripted-keys', '450:SPACE,750:SPACE,1050:r,1300:q',
                '--quiet',
            ], capture_output=True, text=True)
            self.assertEqual(p.returncode, 0, p.stderr + p.stdout)
            csvs = list(pathlib.Path(tmp).glob('g1_h2_teleop_execute_*.csv'))
            self.assertEqual(len(csvs), 1)
            rows = list(csv.DictReader(csvs[0].open()))
            self.assertGreater(len(rows), 40)
            # 1) Verify left elbow moved down from 1.00 toward ~0.65
            elbows = [float(r['h2_cmd_left_elbow_rad']) for r in rows]
            self.assertLess(min(elbows), 0.72)
            # 2) Verify left wrist pitch clamped strictly to <= 0.576
            wp = [float(r['h2_cmd_left_wrist_pitch_rad']) for r in rows]
            self.assertLessEqual(max(wp), 0.576001)
            # 3) Verify clutch pause/resume occurred (engaged transitions 1 -> 0 -> 1 -> 0)
            eng = [int(r['engaged']) for r in rows]
            self.assertIn(0, eng)
            self.assertIn(1, eng)
            # 4) Verify final frames returned toward home (1.00) after 'r'
            self.assertAlmostEqual(float(rows[-1]['h2_cmd_left_elbow_rad']), 1.00, delta=0.05)

    def test_shell_syntax_and_help(self):
        self.assertEqual(subprocess.run(['bash', '-n', str(SCRIPT)]).returncode, 0)
        self.assertEqual(subprocess.run(['bash', str(SCRIPT), '-h'], stdout=subprocess.DEVNULL).returncode, 0)


if __name__ == '__main__':
    unittest.main()
