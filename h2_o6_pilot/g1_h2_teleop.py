"""Real-time 50 Hz G1 dual-arm -> H2 dual-arm teleoperation orchestrator, clutch UI & CSV recorder."""
import argparse
import csv
import datetime
import math
import os
import select
import signal
import socket
import struct
import subprocess
import sys
import termios
import threading
import time
import tty
from pathlib import Path

JOINT_NAMES = [
    'left_shoulder_pitch', 'left_shoulder_roll', 'left_shoulder_yaw',
    'left_elbow', 'left_wrist_roll', 'left_wrist_pitch', 'left_wrist_yaw',
    'right_shoulder_pitch', 'right_shoulder_roll', 'right_shoulder_yaw',
    'right_elbow', 'right_wrist_roll', 'right_wrist_pitch', 'right_wrist_yaw',
]

H2_LO = [-2.618, -0.517, -2.618, -0.986, -2.618, -0.576, -1.220,
         -2.618, -2.494, -2.618, -0.986, -2.618, -0.576, -1.220]
H2_HI = [1.833, 2.494, 2.618, 3.071, 2.618, 0.576, 1.220,
         1.833, 0.517, 2.618, 3.071, 2.618, 0.576, 1.220]

HEADER = (
    ['frame', 't_s', 'weight', 'engaged']
    + [f'g1_{n}_rad' for n in JOINT_NAMES]
    + [f'h2_cmd_{n}_rad' for n in JOINT_NAMES]
    + [f'h2_meas_{n}_rad' for n in JOINT_NAMES]
    + [f'h2_tau_{n}_Nm' for n in JOINT_NAMES]
)

H2_FB_MAGIC = 0x48324731  # "H2G1" matching g1_bilateral_core.hpp
H2_FB_STRUCT = struct.Struct('<IIIf14f14f14f')


def clamp_h2(q):
    return [max(lo, min(hi, v)) for v, lo, hi in zip(q, H2_LO, H2_HI)]


class LatestG1:
    def __init__(self, proc):
        self.proc = proc
        self.lock = threading.Lock()
        self.q = None
        self.t_rx = 0.0
        self.error = None
        self.stop = False
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        try:
            for line in self.proc.stdout:
                if self.stop:
                    break
                parts = line.strip().split()
                if len(parts) < 16:
                    continue
                vals = [float(x) for x in parts[2:16]]
                if not all(math.isfinite(v) for v in vals):
                    continue
                with self.lock:
                    self.q = vals
                    self.t_rx = time.monotonic()
        except Exception as exc:
            with self.lock:
                self.error = str(exc)

    def get(self):
        with self.lock:
            return (list(self.q) if self.q is not None else None), self.t_rx, self.error


class LatestH2:
    def __init__(self, proc):
        self.proc = proc
        self.lock = threading.Lock()
        self.ready = None
        self.state = None  # (frame, t_us, weight, meas[14], cmd[14])
        self.done = None
        self.error = None
        self.stop = False
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        try:
            for line in self.proc.stdout:
                if self.stop:
                    break
                s = line.strip()
                if not s:
                    continue
                if s.startswith('READY '):
                    vals = [float(x) for x in s.split()[1:]]
                    if len(vals) == 14:
                        with self.lock:
                            self.ready = vals
                elif s.startswith('STATE '):
                    parts = s.split()
                    if len(parts) in (32, 46):
                        fr = int(parts[1])
                        t_us = int(parts[2])
                        w = float(parts[3])
                        meas = [float(x) for x in parts[4:18]]
                        cmd = [float(x) for x in parts[18:32]]
                        tau = [float(x) for x in parts[32:46]] if len(parts) == 46 else [0.0] * 14
                        with self.lock:
                            self.state = (fr, t_us, w, meas, cmd, tau)
                elif s.startswith('DONE'):
                    with self.lock:
                        self.done = s
                    break
        except Exception as exc:
            with self.lock:
                self.error = str(exc)

    def get_ready(self):
        with self.lock:
            return list(self.ready) if self.ready is not None else None, self.error

    def get_state(self):
        with self.lock:
            return self.state, self.done, self.error


def draw_panel(mode, engaged, homing, weight, frame, hz, g1_q, h2_cmd, h2_meas, scale, status_msg):
    if sys.stdout.isatty():
        sys.stdout.write('\033[H\033[J')
    if homing:
        state_tag = '慢速回位中 (HOMING · 按空格随时暂停)'
    elif engaged:
        state_tag = '跟随中 (LIVE)'
    else:
        state_tag = '暂停保持 (CLUTCH PAUSED)'
    print(f'=== G1 双臂 -> H2 双臂实时遥操作 [{mode.upper()}] ===')
    print(f'状态: {state_tag} | frame={frame} | {hz:.1f} Hz | weight={weight:.2f} | scale={scale:.2f}')
    if status_msg:
        print(f'提示: {status_msg}')
    print('关节(deg)         | 左G1    左H2指令  左H2实测  左差   || 右G1    右H2指令  右H2实测  右差')
    short = ['肩俯仰 sh_p', '肩侧摆 sh_r', '肩偏航 sh_y', '肘关节 elbow', '腕滚转 wr_r', '腕俯仰 wr_p', '腕偏航 wr_y']
    for i in range(7):
        lg, lc, lm = math.degrees(g1_q[i]), math.degrees(h2_cmd[i]), math.degrees(h2_meas[i])
        rg, rc, rm = math.degrees(g1_q[i + 7]), math.degrees(h2_cmd[i + 7]), math.degrees(h2_meas[i + 7])
        print(
            f'{short[i]:14s} | {lg:+6.1f}  {lc:+7.1f}  {lm:+7.1f}  {lm-lc:+5.1f}  '
            f'|| {rg:+6.1f}  {rc:+7.1f}  {rm:+7.1f}  {rm-rc:+5.1f}'
        )
    print('按键: [空格/p]=暂停/离合续接(无跳变)   [r]=平滑回FixStand初始位   [q/Ctrl+C]=平滑卸载并保存退出', flush=True)


def run_teleop(args):
    os.umask(0o077)
    g1_cmd = args.g1_cmd.split() if args.g1_cmd else [str(Path(__file__).resolve().parent / 'shadow_input'), args.g1_iface]
    if args.h2_cmd:
        h2_cmd_list = args.h2_cmd.split()
    else:
        raise ValueError('必须通过 --h2-cmd 传入 PC2 启动命令')

    g1_proc = subprocess.Popen(g1_cmd, stdout=subprocess.PIPE, stderr=sys.stderr, text=True, bufsize=1)
    h2_proc = subprocess.Popen(h2_cmd_list, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=sys.stderr, text=True, bufsize=1)

    g1_rx = LatestG1(g1_proc)
    h2_rx = LatestH2(h2_proc)

    stop_flag = [False]

    def on_sig(_sig, _frame):
        stop_flag[0] = True

    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    tty_fd = None
    orig_term = None
    fb_sock = None
    fb_addr = ('127.0.0.1', args.fb_port) if args.fb_port > 0 else None
    if fb_addr is not None:
        fb_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        fb_sock.setblocking(False)
    fb_seq = 0
    csv_path = Path(args.out_dir) / datetime.datetime.now().strftime(f'g1_h2_teleop_{args.mode}_%Y%m%d_%H%M%S.csv')
    frames_written = 0

    try:
        print('等待 G1 反馈与 H2 PC2 就绪...', flush=True)
        deadline = time.monotonic() + 25.0
        g1_init = None
        h2_init = None
        while time.monotonic() < deadline and not stop_flag[0]:
            if g1_proc.poll() is not None:
                raise RuntimeError(f'G1 读取进程异常退出 rc={g1_proc.returncode}')
            if h2_proc.poll() is not None:
                raise RuntimeError(f'H2 PC2 进程异常退出 rc={h2_proc.returncode}')
            gq, _, gerr = g1_rx.get()
            hr, herr = h2_rx.get_ready()
            if gerr:
                raise RuntimeError(f'G1 读取错误: {gerr}')
            if herr:
                raise RuntimeError(f'H2 读取错误: {herr}')
            if gq is not None and hr is not None:
                g1_init = gq
                h2_init = hr
                break
            time.sleep(0.05)

        if g1_init is None or h2_init is None:
            raise RuntimeError('等待 G1 或 H2 就绪超时')

        # Open /dev/tty for single-key clutch controls if interactive
        if not args.scripted_keys and sys.stdin.isatty():
            try:
                tty_fd = os.open('/dev/tty', os.O_RDONLY | os.O_NONBLOCK)
                orig_term = termios.tcgetattr(tty_fd)
                tty.setcbreak(tty_fd)
            except OSError:
                tty_fd = None

        scripted = []
        if args.scripted_keys:
            for item in args.scripted_keys.split(','):
                if not item.strip():
                    continue
                ms_s, key = item.strip().split(':', 1)
                scripted.append((float(ms_s) / 1000.0, key))
            scripted.sort(key=lambda x: x[0])

        g1_anchor = list(g1_init)
        h2_anchor = list(h2_init)
        h2_home = list(h2_init)
        smooth_cmd = list(h2_init)
        engaged = True
        homing = False
        home_start = list(h2_init)
        home_t0 = 0.0
        home_dur = 2.0
        status_msg = '已锚定初始位姿，现在拖动 G1 双臂即可实时带动 H2（按空格可暂停/离合重锚）'

        t0 = time.monotonic()
        next_tick = t0
        last_draw = 0.0
        script_idx = 0

        with csv_path.open('x', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(HEADER)

            while not stop_flag[0]:
                now = time.monotonic()
                elapsed = now - t0

                # Drain keyboard or scripted events
                keys = []
                while script_idx < len(scripted) and elapsed >= scripted[script_idx][0]:
                    keys.append(scripted[script_idx][1])
                    script_idx += 1
                if tty_fd is not None:
                    while select.select([tty_fd], [], [], 0)[0]:
                        b = os.read(tty_fd, 1)
                        if not b:
                            break
                        ch = b.decode('latin1').lower()
                        keys.append('SPACE' if ch == ' ' else ch)

                gq, g_trx, _ = g1_rx.get()
                h_state, h_done, _ = h2_rx.get_state()
                if h_done is not None or h2_proc.poll() is not None:
                    break
                if gq is None:
                    gq = g1_anchor
                if (now - g_trx) > 0.5 and engaged:
                    engaged = False
                    status_msg = 'G1 反馈超过 0.5s 未更新，已自动暂停保持当前位置（恢复后按空格续接）'

                for k in keys:
                    if k in ('q', '\x03'):
                        stop_flag[0] = True
                        break
                    elif k in ('SPACE', 'p'):
                        if homing:
                            homing = False
                            engaged = False
                            status_msg = '已中止回位并原地保持（按空格重新锚定恢复跟随，或按 r 继续慢速回位）'
                        elif engaged:
                            engaged = False
                            status_msg = '已暂停（H2 原地保持）；重新摆好 G1 后按空格无跳变续接'
                        else:
                            # Clutch re-anchor: align current G1 to current smooth_cmd
                            g1_anchor = list(gq)
                            h2_anchor = list(smooth_cmd)
                            engaged = True
                            status_msg = '已重新锚定并恢复跟随（无跳变）'
                    elif k == 'r':
                        engaged = False
                        homing = True
                        home_start = list(smooth_cmd)
                        home_t0 = now
                        max_delta = max(abs(h2_home[i] - home_start[i]) for i in range(14))
                        # Cosine trajectory peak velocity is (pi/2) * delta / T <= args.home_vel (default 0.30 rad/s ≈ 17 deg/s)
                        home_dur = max(args.home_min_sec, (0.5 * math.pi * max_delta) / max(args.home_vel, 0.05))
                        status_msg = f'正在慢速平滑回 FixStand 初始位（预计 {home_dur:.1f}s，最大 {math.degrees(args.home_vel):.0f}°/s；按空格随时停住）'

                if stop_flag[0]:
                    break

                if homing:
                    u = min(1.0, max(0.0, (now - home_t0) / max(home_dur, 1e-3)))
                    s = 0.5 * (1.0 - math.cos(math.pi * u))  # smooth cosine S-curve (zero start/end velocity)
                    smooth_cmd = clamp_h2([home_start[i] + s * (h2_home[i] - home_start[i]) for i in range(14)])
                    if u >= 1.0:
                        homing = False
                        status_msg = '已安全回到 FixStand 初始基线（按空格重新锚定恢复跟随）'
                elif engaged:
                    raw_target = [
                        h2_anchor[i] + args.scale * (gq[i] - g1_anchor[i])
                        for i in range(14)
                    ]
                    raw_target = clamp_h2(raw_target)
                    a = args.alpha
                    smooth_cmd = [smooth_cmd[i] + a * (raw_target[i] - smooth_cmd[i]) for i in range(14)]
                    smooth_cmd = clamp_h2(smooth_cmd)

                line = 'CMD ' + ' '.join(f'{v:.6f}' for v in smooth_cmd) + '\n'
                try:
                    h2_proc.stdin.write(line)
                    h2_proc.stdin.flush()
                except BrokenPipeError:
                    break

                if h_state is not None:
                    h_fr, _t_us, w, h_meas, h_cmd_echo, h_tau = h_state
                else:
                    h_fr, w, h_meas, h_cmd_echo, h_tau = 0, 0.0, list(h2_init), list(smooth_cmd), [0.0] * 14

                if fb_sock is not None:
                    fb_seq += 1
                    try:
                        pkt = H2_FB_STRUCT.pack(
                            H2_FB_MAGIC, fb_seq, int(engaged), float(w),
                            *h_meas, *h_cmd_echo, *h_tau
                        )
                        fb_sock.sendto(pkt, fb_addr)
                    except OSError:
                        pass

                writer.writerow(
                    [frames_written, f'{elapsed:.4f}', f'{w:.4f}', int(engaged)]
                    + [f'{v:.6f}' for v in gq]
                    + [f'{v:.6f}' for v in h_cmd_echo]
                    + [f'{v:.6f}' for v in h_meas]
                    + [f'{v:.6f}' for v in h_tau]
                )
                frames_written += 1
                if frames_written % 25 == 0:
                    f.flush()

                if (now - last_draw) >= 0.12 and not args.quiet:
                    hz = frames_written / max(elapsed, 1e-3)
                    draw_panel(args.mode, engaged, homing, w, frames_written, hz, gq, h_cmd_echo, h_meas, args.scale, status_msg)
                    last_draw = now

                next_tick += 0.02
                sleep_s = next_tick - time.monotonic()
                if sleep_s > 0:
                    time.sleep(sleep_s)
                else:
                    next_tick = time.monotonic()

        # Request graceful smooth ramp-out on PC2
        try:
            h2_proc.stdin.write('STOP\n')
            h2_proc.stdin.flush()
        except Exception:
            pass
        try:
            h2_proc.wait(timeout=4.0)
        except subprocess.TimeoutExpired:
            h2_proc.terminate()

    finally:
        g1_rx.stop = True
        h2_rx.stop = True
        if fb_sock is not None:
            try:
                fb_seq += 1
                zeros = [0.0] * 14
                fb_sock.sendto(H2_FB_STRUCT.pack(H2_FB_MAGIC, fb_seq, 0, 0.0, *zeros, *zeros, *zeros), fb_addr)
            except OSError:
                pass
            fb_sock.close()
        if tty_fd is not None:
            if orig_term is not None:
                termios.tcsetattr(tty_fd, termios.TCSADRAIN, orig_term)
            os.close(tty_fd)
        for p in (g1_proc, h2_proc):
            if p.poll() is None:
                p.terminate()
                try:
                    p.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    p.kill()

    print(f'\n遥操作已安全释放并退出 | 总帧数={frames_written} | CSV={csv_path}')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('mode', choices=['dry', 'execute'])
    ap.add_argument('out_dir')
    ap.add_argument('--g1-iface', default='enx00e04c680568')
    ap.add_argument('--scale', type=float, default=1.0)
    ap.add_argument('--alpha', type=float, default=0.35)
    ap.add_argument('--home-vel', type=float, default=0.25, help='按 r 回初始位时的最大峰值角速度 rad/s（默认 0.25 ≈ 14 deg/s）')
    ap.add_argument('--home-min-sec', type=float, default=2.5, help='按 r 回初始位的最短平滑耗时 s（默认 2.5s）')
    ap.add_argument('--g1-cmd', help='自定义 G1 输入命令（离线自检用）')
    ap.add_argument('--h2-cmd', help='PC2 SSH 或本地模拟命令')
    ap.add_argument('--fb-port', type=int, default=19850, help='向 G1 主臂发送 50 Hz 双向力反馈 UDP 端口（0 关闭，默认 19850）')
    ap.add_argument('--scripted-keys', help='自动化按键序列 ms:key,...（离线自检用）')
    ap.add_argument('--quiet', action='store_true')
    args = ap.parse_args()
    if not (0.1 <= args.scale <= 1.5):
        sys.exit('scale 必须在 0.1..1.5 范围内')
    if not (0.05 <= args.alpha <= 1.0):
        sys.exit('alpha 必须在 0.05..1.0 范围内')
    run_teleop(args)


if __name__ == '__main__':
    main()
