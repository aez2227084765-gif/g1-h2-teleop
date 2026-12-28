"""Offline self-tests for h2_arm_nudge_report.py and 06_设备检查/h2_arm_nudge.sh guards."""
import math
import pathlib
import subprocess
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parent
SCRIPT = ROOT.parent / '06_设备检查/h2_arm_nudge.sh'
REPORT = ROOT / 'h2_arm_nudge_report.py'


def make_synthetic_stream(execute=True, abort=None):
    lines = [
        'frame,phase,t_us,weight,target_joint,cmd_rad,meas_rad,dq_rad_s,tau_est,err_deg,max_other_drift_deg,max_flags,abort_code'
    ]
    base = math.radians(57.38)
    delta = math.radians(-5.0)
    frame = 0

    def add(phase, weight, cmd, meas, other=0.05, flags=0, ab='NONE'):
        nonlocal frame
        t_us = frame * 20000 + 1000
        err = math.degrees(meas - cmd)
        lines.append(
            f'{frame},{phase},{t_us},{weight:.4f},18,{cmd:.6f},{meas:.6f},0.0100,-1.8000,{err:.3f},{other:.3f},{flags},{ab}'
        )
        frame += 1

    for _ in range(25):
        add(0, 0.0, base, base)
    if not execute:
        return '\n'.join(lines) + '\n'

    for s in range(1, 101):
        add(1, 0.5 * (1 - math.cos(math.pi * s / 100)), base, base + math.radians(0.05))
    for s in range(1, 76):
        u = 0.5 * (1 - math.cos(math.pi * s / 75))
        cmd = base + delta * u
        if abort and s == 20:
            add(2, 1.0, cmd, cmd + math.radians(9.0), ab=abort)
            return '\n'.join(lines) + '\n'
        add(2, 1.0, cmd, cmd + math.radians(0.15))
    for _ in range(50):
        cmd = base + delta
        add(3, 1.0, cmd, cmd + math.radians(0.10))
    for s in range(1, 76):
        u = 0.5 * (1 - math.cos(math.pi * s / 75))
        cmd = base + delta * (1.0 - u)
        add(4, 1.0, cmd, cmd - math.radians(0.12))
    for s in range(1, 101):
        add(5, 1.0 - 0.5 * (1 - math.cos(math.pi * s / 100)), base, base + math.radians(0.03))
    return '\n'.join(lines) + '\n'


class ArmNudgeTests(unittest.TestCase):
    def test_dry_run_report(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = subprocess.run(
                [sys.executable, '-B', str(REPORT), 'dry', tmp],
                input=make_synthetic_stream(execute=False),
                text=True, capture_output=True,
            )
            self.assertEqual(p.returncode, 0, p.stderr)
            self.assertIn('ARM NUDGE DRY-RUN OK', p.stdout)

    def test_execute_report(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = subprocess.run(
                [sys.executable, '-B', str(REPORT), 'execute', tmp],
                input=make_synthetic_stream(execute=True),
                text=True, capture_output=True,
            )
            self.assertEqual(p.returncode, 0, p.stderr)
            self.assertIn('ARM NUDGE EXECUTE OK', p.stdout)
            csv_path = next(pathlib.Path(tmp).glob('h2_arm_nudge_execute_*.csv'))
            rep = subprocess.run(
                [sys.executable, '-B', str(REPORT), '--report', str(csv_path)],
                text=True, capture_output=True,
            )
            self.assertEqual(rep.returncode, 0, rep.stderr)
            self.assertIn('ARM NUDGE EXECUTE OK', rep.stdout)

    def test_abort_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = subprocess.run(
                [sys.executable, '-B', str(REPORT), 'execute', tmp],
                input=make_synthetic_stream(execute=True, abort='TRACK_ERR'),
                text=True, capture_output=True,
            )
            self.assertNotEqual(p.returncode, 0)
            self.assertIn('TRACK_ERR', p.stderr)

    def test_shell_guards(self):
        self.assertEqual(subprocess.run(['bash', '-n', str(SCRIPT)]).returncode, 0)
        self.assertEqual(subprocess.run(['bash', str(SCRIPT), '-h'], stdout=subprocess.DEVNULL).returncode, 0)
        # Reject out-of-range delta (> 60 deg) and non-arm joint (29 = head_pitch)
        self.assertNotEqual(subprocess.run(['bash', str(SCRIPT), '-d', '75'], stderr=subprocess.DEVNULL).returncode, 0)
        self.assertNotEqual(subprocess.run(['bash', str(SCRIPT), '-d', '0.5'], stderr=subprocess.DEVNULL).returncode, 0)
        self.assertNotEqual(subprocess.run(['bash', str(SCRIPT), '-j', '29'], stderr=subprocess.DEVNULL).returncode, 0)


if __name__ == '__main__':
    unittest.main()
