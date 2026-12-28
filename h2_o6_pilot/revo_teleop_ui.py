"""Local keyboard teleoperation controller, live 20 Hz UI, CSV recorder, and report analyzer."""
import argparse, csv, datetime, os, select, shlex, subprocess, sys, termios, time, tty
from pathlib import Path

sides = ['left', 'right']
cn_sides = ['左手', '右手']
names = ['thumb', 'thumb_aux', 'index', 'middle', 'ring', 'pinky']
cn_names = ['拇指', '拇指辅助', '食指', '中指', '无名指', '小指']
SAFE_MIN = [20, 20, 35, 35, 35, 35]
SAFE_MAX = [550, 550, 850, 850, 850, 850]
STEPS = [10, 25, 50]

header = ['frame', 'fault_latched']
for side in sides:
    header.append(f'{side}_us')
    for n in names:
        header.extend(f'{side}_{n}_{v}_raw' for v in ['cmd', 'pos', 'speed', 'current', 'state'])

LEFT_US = 2
RIGHT_US = 33

def chan_offset(side_idx, finger_idx):
    base = LEFT_US + 1 if side_idx == 0 else RIGHT_US + 1
    return base + 5 * finger_idx

def clamp_target(finger_idx, val):
    return max(SAFE_MIN[finger_idx], min(SAFE_MAX[finger_idx], val))

def selected_indices(sel_mode):
    if 0 <= sel_mode < 6:
        return [sel_mode]
    if sel_mode == 9:
        return [2, 3, 4, 5]
    return [0, 1, 2, 3, 4, 5]

def sel_label(sel_mode):
    if 0 <= sel_mode < 6:
        return f'{sel_mode+1}:{cn_names[sel_mode]}'
    if sel_mode == 9:
        return '9:四指联动(食~小)'
    return '0:全部六通道'

def build_remote_cmd(cpp_len, mode, speed):
    script = (
        'set -euo pipefail; '
        'test "$(hostname)" = unitree-H2-pc2; '
        'cd "$HOME/brainco_hand_service"; '
        'work=$(mktemp -d); '
        'cleanup() { rm -rf -- "$work"; }; '
        'trap cleanup EXIT; '
        f'head -c {cpp_len} > "$work/teleop.cpp"; '
        'lib="$PWD/lib/$(uname -m)"; '
        'g++ -std=c++17 "$work/teleop.cpp" -Iinclude -L"$lib" -Wl,-rpath,"$lib" -lbc_stark_sdk -o "$work/teleop"; '
        'test "$(readlink -f /dev/ttyUN0)" = /dev/ttyACM0; '
        'test "$(readlink -f /dev/ttyUN1)" = /dev/ttyACM2; '
        'for port in /dev/ttyUN0 /dev/ttyUN1; do test -c "$port" && test -r "$port" && test -w "$port" || exit 2; done; '
        'command -v fuser >/dev/null; '
        'exec 9<"$HOME/brainco_hand_service"; '
        'flock -n 9 || exit 3; '
        'if pgrep -x brainco_hand_se >/dev/null || fuser /dev/ttyACM0 /dev/ttyACM2 >/dev/null 2>&1; then '
        'echo "Serial device or service busy. Skipping." >&2; exit 3; fi; '
        f'"$work/teleop" {mode} {speed}'
    )
    return 'bash -c ' + shlex.quote(script)

def bar(pos, goal):
    w = 16
    p = max(0, min(w, round(pos * w / 1000)))
    g = max(0, min(w - 1, round(goal * (w - 1) / 1000)))
    chars = ['#' if i < p else '-' for i in range(w)]
    chars[g] = '|'
    return ''.join(chars)

def render_ui(mode, row, base, goals, sel_mode, step_val, locked, last_event, hz):
    if not sys.stdout.isatty():
        return
    tag = '真机遥操作 (EXECUTE)' if mode == 'execute' else '只读演练 (DRY-RUN · 0写入)'
    lock_str = ' [已暂停锁定 · 按回车或空格一键恢复]' if (locked or row[1] == 1) else ''
    gap_ms = (row[RIGHT_US] - row[LEFT_US]) / 1000
    out = [
        '\033[H\033[J'
        f'Revo 2 Touch 键盘双手遥操作  |  {tag}{lock_str}',
        f'帧={row[0]+1}  {hz:.1f} Hz  左右间隔={gap_ms:.2f} ms  当前选择=[{sel_label(sel_mode)}]  步长={step_val}',
        '通道            左手  [实测# / 目标|]  目标  实测  速度  电流  |   右手  [实测# / 目标|]  目标  实测  速度  电流',
    ]
    active_set = set(selected_indices(sel_mode))
    for i in range(6):
        mk = '*' if i in active_set else ' '
        la, ra = chan_offset(0, i), chan_offset(1, i)
        l_cmd, l_pos, l_spd, l_cur, _ = row[la:la+5]
        r_cmd, r_pos, r_spd, r_cur, _ = row[ra:ra+5]
        lb = bar(l_pos, goals[0][i])
        rb = bar(r_pos, goals[1][i])
        label = f'{i+1}.{cn_names[i]}'
        out.append(
            f'{mk}{label:<9}   [{lb}] {goals[0][i]:4d} {l_pos:4d} {l_spd:5d} {l_cur:5d}  |'
            f'   [{rb}] {goals[1][i]:4d} {r_pos:4d} {r_spd:5d} {r_cur:5d}'
        )
    out.append('按键: 1-6单指  9四指  0全选 | 左手 A张/S合  右手 K张/L合 | [/]步长  R回基线  空格暂停/恢复  回车解锁  Q退出')
    if last_event:
        out.append(f'状态: {last_event}')
    print('\n'.join(out), flush=True)

def evaluate_teleop_csv(csv_path):
    with Path(csv_path).open() as f:
        reader = csv.reader(f)
        if next(reader, []) != header:
            raise ValueError('CSV 表头不符')
        rows = [list(map(int, r)) for r in reader]
    if len(rows) < 2:
        raise ValueError('有效采样少于 2 帧')
    for idx, r in enumerate(rows):
        if len(r) != len(header) or r[0] != idx:
            raise ValueError('帧格式或序号异常')
        if r[LEFT_US] < 0 or r[RIGHT_US] < r[LEFT_US]:
            raise ValueError('左右时间戳异常')
        if idx > 0 and (r[LEFT_US] <= rows[idx-1][LEFT_US] or r[RIGHT_US] <= rows[idx-1][RIGHT_US]):
            raise ValueError('时间戳未单调递增')

    hz = (len(rows) - 1) * 1e6 / (rows[-1][RIGHT_US] - rows[0][RIGHT_US])
    lock_frames = sum(1 for r in rows if r[1] == 1)
    relief_frames = sum(1 for r in rows if r[1] == 2)
    moved = []
    max_cur = 0
    for s in (0, 1):
        for i in range(6):
            off = chan_offset(s, i)
            cmds = [r[off] for r in rows]
            poss = [r[off + 1] for r in rows]
            curs = [abs(r[off + 3]) for r in rows]
            sts = [r[off + 4] for r in rows]
            max_cur = max(max_cur, max(curs))
            if any(st == 3 for st in sts):
                raise ValueError(f'{sides[s]}.{names[i]} 记录到异常 Turbo 状态')
            if max(cmds) != min(cmds) or max(poss) - min(poss) > 3:
                moved.append(f'{sides[s]}.{names[i]}(cmd:{min(cmds)}..{max(cmds)},pos:{min(poss)}..{max(poss)})')

    moved_str = ', '.join(moved) if moved else '无通道变化(全静止)'
    summary = (
        f'TELEOP LOG OK | {len(rows)} frames | {hz:.2f} Hz | 暂停帧={lock_frames} | 自动卸力帧={relief_frames} | '
        f'峰值电流原值={max_cur} | 活跃通道: {moved_str}'
    )
    print(Path(csv_path).name, summary)
    return summary

class KeySource:
    def __init__(self, scripted_spec=None):
        self.script = []
        self.tty_fd = None
        self.old_term = None
        if scripted_spec is not None:
            for item in scripted_spec.split(','):
                item = item.strip()
                if not item:
                    continue
                ms_s, k = item.split(':', 1)
                tok = {'SPACE': ' ', 'ENTER': '\n', 'ESC': '\x1b'}.get(k.upper(), k)
                self.script.append((float(ms_s) / 1000.0, tok))
            self.script.sort(key=lambda x: x[0])
        self.start_t = None

    def activate_after_ready(self):
        self.start_t = time.monotonic()
        if not self.script and os.path.exists('/dev/tty'):
            try:
                fd = os.open('/dev/tty', os.O_RDONLY | os.O_NONBLOCK)
                if os.isatty(fd):
                    self.old_term = termios.tcgetattr(fd)
                    tty.setcbreak(fd)
                    self.tty_fd = fd
                else:
                    os.close(fd)
            except OSError:
                self.tty_fd = None

    def poll_keys(self):
        if self.start_t is None:
            return []
        keys = []
        if self.script:
            elapsed = time.monotonic() - self.start_t
            while self.script and self.script[0][0] <= elapsed:
                _, k = self.script.pop(0)
                keys.append(k)
            return keys
        if self.tty_fd is not None:
            while select.select([self.tty_fd], [], [], 0)[0]:
                try:
                    chunk = os.read(self.tty_fd, 32)
                except BlockingIOError:
                    break
                if not chunk:
                    break
                text = chunk.decode('utf-8', errors='ignore')
                i = 0
                while i < len(text):
                    if text[i] == '\x1b':
                        if i + 1 < len(text) and text[i + 1] == '[':
                            i += 3
                        else:
                            keys.append('\x1b')
                            i += 1
                    else:
                        keys.append(text[i])
                        i += 1
        return keys

    def close(self):
        if self.tty_fd is not None:
            try:
                if self.old_term is not None:
                    termios.tcsetattr(self.tty_fd, termios.TCSADRAIN, self.old_term)
            finally:
                os.close(self.tty_fd)
                self.tty_fd = None

def run_session(args):
    root = Path(__file__).resolve().parent
    cpp_bytes = (root / 'revo_teleop.cpp').read_bytes()

    if args.local_cmd:
        cmd = [args.local_cmd, args.mode, str(args.speed)]
        proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    else:
        remote_arg = build_remote_cmd(len(cpp_bytes), args.mode, args.speed)
        cmd = [
            'ssh', '-T',
            '-o', 'StrictHostKeyChecking=yes',
            '-o', 'ConnectTimeout=6',
            '-o', 'NumberOfPasswordPrompts=1',
            'unitree@192.168.123.162',
            remote_arg
        ]
        print('正在连接 PC2 (192.168.123.162) 并编译启动受控程序（如需密码请在提示后输入）…', flush=True)
        proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        proc.stdin.write(cpp_bytes)
        proc.stdin.flush()

    csv_path = Path(args.target) / datetime.datetime.now().strftime(
        f'revo_teleop_{args.mode}_%Y%m%d_%H%M%S_%f.csv'
    )
    key_src = KeySource(args.scripted_keys)
    out_fd = proc.stdout.fileno()
    rx_buf = b''
    ready = False
    base = [[0]*6, [0]*6]
    goals = [[0]*6, [0]*6]
    sel_mode = 2       # Default: index finger (3.食指)
    step_idx = 1       # Default: 25 normalized units
    locked = False
    last_event = '就绪'
    last_hb_sent = 0.0
    last_rx_time = time.monotonic()
    quit_sent = False
    rows = []

    def send_cmd(line_str):
        if proc.poll() is None and proc.stdin:
            try:
                proc.stdin.write((line_str + '\n').encode('ascii'))
                proc.stdin.flush()
            except BrokenPipeError:
                pass

    def sync_goals_from_latest():
        if rows:
            for s in (0, 1):
                for i in range(6):
                    goals[s][i] = clamp_target(i, rows[-1][chan_offset(s, i) + 1])

    def unlock_both_sides():
        nonlocal locked, last_event
        sync_goals_from_latest()
        send_cmd('UNLOCK')
        locked = False
        last_event = '已恢复控制（目标已同步至当前实测位置）'

    try:
        with csv_path.open('x', newline='') as f:
            writer = csv.writer(f)
            while True:
                now = time.monotonic()
                timeout = 30.0 if not ready else 2.0
                if now - last_rx_time > timeout:
                    raise ValueError(f'PC2 数据超过 {int(timeout)} 秒未响应')

                if ready and not quit_sent and (now - last_hb_sent >= 0.15):
                    send_cmd('HB')
                    last_hb_sent = now

                if ready and not quit_sent:
                    remote_locked = bool(rows and rows[-1][1] == 1)
                    for ch in key_src.poll_keys():
                        k = ch.lower()
                        if ch == '\x1b':
                            locked = True
                            send_cmd('STOP')
                            sync_goals_from_latest()
                            last_event = '已急停锁定（按回车或空格一键恢复）'
                        elif ch == ' ':
                            if locked or remote_locked:
                                unlock_both_sides()
                            else:
                                locked = True
                                send_cmd('STOP')
                                sync_goals_from_latest()
                                last_event = '已急停锁定（再按空格或回车恢复）'
                        elif ch in ('\r', '\n'):
                            if locked or remote_locked:
                                unlock_both_sides()
                        elif k == 'q':
                            send_cmd('QUIT')
                            quit_sent = True
                            last_event = '正在安全停机退出…'
                            break
                        elif not (locked or remote_locked):
                            if k in '123456':
                                sel_mode = int(k) - 1
                                last_event = f'已选通道 {sel_label(sel_mode)}'
                            elif k == '9':
                                sel_mode = 9
                                last_event = f'已选 {sel_label(sel_mode)}'
                            elif k == '0':
                                sel_mode = -1
                                last_event = f'已选 {sel_label(sel_mode)}'
                            elif ch == '[':
                                step_idx = max(0, step_idx - 1)
                                last_event = f'步长切换为 {STEPS[step_idx]}'
                            elif ch == ']':
                                step_idx = min(len(STEPS) - 1, step_idx + 1)
                                last_event = f'步长切换为 {STEPS[step_idx]}'
                            elif k == 'r':
                                for s in (0, 1):
                                    for i in range(6):
                                        goals[s][i] = clamp_target(i, base[s][i])
                                send_cmd('RESET')
                                last_event = '正在平滑恢复初始采样基线'
                            elif k in ('a', 's', 'k', 'l'):
                                s = 0 if k in ('a', 's') else 1
                                delta = -STEPS[step_idx] if k in ('a', 'k') else STEPS[step_idx]
                                for idx in selected_indices(sel_mode):
                                    goals[s][idx] = clamp_target(idx, goals[s][idx] + delta)
                                    send_cmd(f'SET {s} {idx} {goals[s][idx]}')
                                last_event = f'{cn_sides[s]} [{sel_label(sel_mode)}] {delta:+d}'

                rlist, _, _ = select.select([out_fd], [], [], 0.02)
                if not rlist:
                    if proc.poll() is not None and not rx_buf:
                        break
                    continue

                chunk = os.read(out_fd, 65536)
                if not chunk:
                    if rx_buf:
                        raise ValueError('远端输出尾行不完整')
                    break
                last_rx_time = time.monotonic()
                rx_buf += chunk
                if len(rx_buf) > 262144:
                    raise ValueError('远端单行过长')

                while b'\n' in rx_buf:
                    raw_line, rx_buf = rx_buf.split(b'\n', 1)
                    text = raw_line.decode('ascii', errors='replace').strip()
                    if not text:
                        continue
                    parts = text.split(',')
                    tag = parts[0]
                    if tag == 'READY':
                        if len(parts) != 14:
                            raise ValueError(f'READY 握手字段异常: {text}')
                        vals = list(map(int, parts[2:]))
                        base = [vals[:6], vals[6:]]
                        goals = [
                            [clamp_target(i, vals[i]) for i in range(6)],
                            [clamp_target(i, vals[6 + i]) for i in range(6)],
                        ]
                        ready = True
                        key_src.activate_after_ready()
                        send_cmd('HB')
                        last_hb_sent = time.monotonic()
                    elif tag == 'EVENT':
                        ev_type = parts[1] if len(parts) > 1 else ''
                        if ev_type == 'STALL_RELIEF' and len(parts) >= 7:
                            s_i, f_i, cur_v, _, pos_v = map(int, parts[2:7])
                            goals[s_i][f_i] = clamp_target(f_i, pos_v)
                            last_event = f'{cn_sides[s_i]}.{cn_names[f_i]} 持续受阻(cur={cur_v})已自动卸力停在 {pos_v}，可直接继续按键控制'
                        elif ev_type == 'FAULT_HOLD':
                            locked = True
                            sync_goals_from_latest()
                            last_event = f'异常保护锁定 ({",".join(parts[1:])}) · 按回车或空格恢复'
                        elif ev_type == 'UNLOCK_OK':
                            locked = False
                            last_event = '远端已解锁并同步当前姿态'
                        else:
                            last_event = ','.join(parts[1:])
                    elif tag == 'DATA':
                        nums = list(map(int, parts[1:]))
                        if len(nums) != len(header) or nums[0] != len(rows):
                            raise ValueError('DATA 帧格式或序号异常')
                        if not rows:
                            writer.writerow(header)
                        writer.writerow(nums)
                        f.flush()
                        rows.append(nums)
                        cnt = min(20, len(rows) - 1)
                        hz = cnt * 1e6 / (nums[RIGHT_US] - rows[-cnt - 1][RIGHT_US]) if cnt else 0.0
                        if nums[0] % 2 == 0:
                            render_ui(args.mode, nums, base, goals, sel_mode,
                                      STEPS[step_idx], locked, last_event, hz)
                    else:
                        raise ValueError(f'未知远端消息: {text}')
    finally:
        key_src.close()
        if proc.poll() is None:
            send_cmd('QUIT')
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.terminate()
                proc.wait(timeout=2)
        if proc.stdin:
            proc.stdin.close()

    rc = proc.wait()
    if not csv_path.exists() or csv_path.stat().st_size == 0:
        if csv_path.exists():
            csv_path.unlink()
        raise ValueError(f'未收到有效遥操作数据帧 (exit={rc})')
    summary = evaluate_teleop_csv(csv_path)
    print('CSV', csv_path)
    if rc != 0:
        raise ValueError(f'远端受控进程非零退出 (rc={rc}, 最后事件={last_event})')
    return summary

def main():
    os.umask(0o077)
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('mode', nargs='?', choices=['dry', 'execute'])
    ap.add_argument('target', nargs='?', help='输出目录')
    ap.add_argument('--report', metavar='CSV_PATH', help='离线检查已有遥操作 CSV')
    ap.add_argument('--speed', type=int, default=200)
    ap.add_argument('--local-cmd', help='本地模拟二进制路径（仅离线自检使用）')
    ap.add_argument('--scripted-keys', help='自动化按键序列 ms:key,...（仅离线自检使用）')
    args = ap.parse_args()

    try:
        if args.report:
            evaluate_teleop_csv(args.report)
        elif args.mode in ('dry', 'execute') and args.target:
            if not (100 <= args.speed <= 350):
                raise ValueError('speed 必须在 100..350 范围内')
            run_session(args)
        else:
            raise ValueError('用法: revo_teleop_ui.py <dry|execute> <out_dir> [--speed 200] | --report <csv_path>')
    except (ValueError, KeyboardInterrupt) as exc:
        print('\n遥操作已停止:', exc, file=sys.stderr)
        sys.exit(1)

if __name__ == '__main__':
    main()
