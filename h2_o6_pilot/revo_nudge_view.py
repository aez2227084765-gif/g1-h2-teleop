"""Stream viewer, CSV recorder, and closed-loop evaluator for Revo 2 single-finger nudge."""
import csv, datetime, os, select, sys, time
from pathlib import Path

sides = ['left', 'right']
names = ['thumb', 'thumb_aux', 'index', 'middle', 'ring', 'pinky']
phases = ['baseline', 'nudge', 'return', 'settle']

header = ['frame', 'phase', 'target_side', 'target_finger', 'cmd_pos']
for side in sides:
    header.append(f'{side}_us')
    for n in names:
        header.extend(f'{side}_{n}_{v}_raw' for v in ['pos', 'speed', 'current', 'state'])

LEFT_US = 5
RIGHT_US = 30

def chan_offset(side_idx, finger_idx):
    base = LEFT_US + 1 if side_idx == 0 else RIGHT_US + 1
    return base + 4 * finger_idx

def lines():
    buf = b''
    deadline = None
    while True:
        wait = None if deadline is None else max(0, deadline - time.monotonic())
        if wait == 0 or not select.select([0], [], [], wait)[0]:
            raise ValueError('SSH 数据超过 2 秒未更新')
        data = os.read(0, 65536)
        if not data:
            if buf:
                raise ValueError('尾帧不完整')
            return
        buf += data
        if len(buf) > 131072:
            raise ValueError('行过长')
        while b'\n' in buf:
            line, buf = buf.split(b'\n', 1)
            deadline = time.monotonic() + 2
            yield line

def draw(row, total, hz):
    if sys.stdout.isatty():
        print('\033[H\033[J', end='')
    ph = phases[row[1]] if 0 <= row[1] < len(phases) else str(row[1])
    sd = sides[row[2]]
    fn = names[row[3]]
    cmd = '只读预检' if row[4] < 0 else f'目标={row[4]}'
    gap_ms = (row[RIGHT_US] - row[LEFT_US]) / 1000
    print(f'Revo 2 Touch 单指验证  [{ph}]  {row[0]+1}/{total}  {hz:.1f} Hz  {sd}.{fn} ({cmd})  左右间隔 {gap_ms:.2f} ms')
    print('通道          左手 位置  速度  电流 状态       右手 位置  速度  电流 状态')
    for i, name in enumerate(names):
        a, b = chan_offset(0, i), chan_offset(1, i)
        mark_l = '*' if (row[2] == 0 and row[3] == i) else ' '
        mark_r = '*' if (row[2] == 1 and row[3] == i) else ' '
        print(f'{name:10}     {mark_l}%5d %5d %5d %4d         {mark_r}%5d %5d %5d %4d' %
              tuple(row[a:a+4] + row[b:b+4]))
    print('SDK 归一化原值 (0..1000)，* 为目标通道。Ctrl+C 中止并停机。', flush=True)

def evaluate_rows(rows, expected_mode=None):
    if not rows:
        raise ValueError('无有效采样帧')
    for idx, row in enumerate(rows):
        if len(row) != len(header) or row[0] != idx:
            raise ValueError('帧格式或序号异常')
        if row[1] not in (0, 1, 2, 3) or row[2] not in (0, 1) or not (0 <= row[3] < 6):
            raise ValueError('阶段或目标索引异常')
        l_us, r_us = row[LEFT_US], row[RIGHT_US]
        if l_us < 0 or r_us < l_us:
            raise ValueError('左右时间戳顺序异常')
        if idx > 0:
            prev_l, prev_r = rows[idx - 1][LEFT_US], rows[idx - 1][RIGHT_US]
            if l_us <= prev_l or r_us <= prev_r:
                raise ValueError('帧间时间戳未递增')
            if (r_us - l_us) > 500000 or (r_us - prev_r) > 500000:
                raise ValueError('采样间隔超过 500 ms')

    mode = 'dry' if len(rows) == 10 else ('execute' if len(rows) == 60 else None)
    if mode is None or (expected_mode and mode != expected_mode):
        raise ValueError(f'帧数 {len(rows)} 与模式 {expected_mode or "dry(10)/execute(60)"} 不符')

    side_idx, finger_idx = rows[0][2], rows[0][3]
    if any(r[2] != side_idx or r[3] != finger_idx for r in rows):
        raise ValueError('目标通道在运行中发生变化')

    t_off = chan_offset(side_idx, finger_idx)
    base_rows = [r for r in rows if r[1] == 0]
    if len(base_rows) != 10 or any(r[4] != -1 for r in base_rows):
        raise ValueError('基线阶段帧数或指令标记异常')

    base_positions = [r[t_off] for r in base_rows]
    if max(base_positions) - min(base_positions) > 5:
        raise ValueError('基线阶段目标通道抖动超过 5')
    base_pos = base_rows[-1][t_off]

    base_all = {(s, f): base_rows[-1][chan_offset(s, f)] for s in (0, 1) for f in range(6)}
    max_other_drift = 0
    max_target_current = 0
    max_other_current = 0
    for r in rows:
        for s in (0, 1):
            for f in range(6):
                off = chan_offset(s, f)
                pos, spd, cur, st = r[off:off+4]
                if st in (2, 3):
                    raise ValueError(f'{sides[s]}.{names[f]} 出现堵转或 Turbo 状态 ({st})')
                if abs(cur) > 500:
                    raise ValueError(f'{sides[s]}.{names[f]} 电流原值超限 ({cur})')
                if s == side_idx and f == finger_idx:
                    max_target_current = max(max_target_current, abs(cur))
                else:
                    max_other_drift = max(max_other_drift, abs(pos - base_all[(s, f)]))
                    max_other_current = max(max_other_current, abs(cur))

    if max_other_drift > 15:
        raise ValueError(f'非目标通道最大漂移 {max_other_drift} > 15')

    hz = (len(rows) - 1) * 1e6 / (rows[-1][RIGHT_US] - rows[0][RIGHT_US])
    target_label = f'{sides[side_idx]}.{names[finger_idx]}'

    if mode == 'dry':
        return (
            f'DRY-RUN PRECHECK OK | 目标={target_label} | 静止基线={base_pos} | '
            f'其余11通道最大漂移={max_other_drift} | 采样率={hz:.2f} Hz | 写入指令=0'
        )

    nudge_rows = [r for r in rows if r[1] == 1]
    return_rows = [r for r in rows if r[1] == 2]
    settle_rows = [r for r in rows if r[1] == 3]
    if len(nudge_rows) != 20 or len(return_rows) != 20 or len(settle_rows) != 10:
        raise ValueError('各阶段帧数不符合 10/20/20/10 规范')

    cmd_target = nudge_rows[0][4]
    delta = cmd_target - base_pos
    if abs(delta) < 10 or abs(delta) > 100:
        raise ValueError(f'目标增量 {delta} 超出 10..100 范围')
    if any(r[4] != cmd_target for r in nudge_rows) or any(r[4] != base_pos for r in return_rows + settle_rows):
        raise ValueError('阶段目标值序列不一致')

    nudge_positions = [r[t_off] for r in nudge_rows]
    nudge_speeds = [r[t_off + 1] for r in nudge_rows]
    nudge_end_pos = nudge_rows[-1][t_off]
    achieved = nudge_end_pos - base_pos
    peak_disp = (max(nudge_positions) - base_pos) if delta > 0 else (min(nudge_positions) - base_pos)

    if delta > 0:
        if achieved <= 0 or max(nudge_speeds) <= 0:
            raise ValueError(f'正向微动未检测到正向位移/速度 (achieved={achieved}, max_speed={max(nudge_speeds)})')
        if achieved < max(8, abs(delta) // 2):
            raise ValueError(f'正向微动幅度不足 (achieved={achieved}, expected>={max(8, abs(delta)//2)})')
    else:
        if achieved >= 0 or min(nudge_speeds) >= 0:
            raise ValueError(f'反向微动未检测到反向位移/速度 (achieved={achieved}, min_speed={min(nudge_speeds)})')
        if abs(achieved) < max(8, abs(delta) // 2):
            raise ValueError(f'反向微动幅度不足 (achieved={achieved}, expected<=-{max(8, abs(delta)//2)})')

    final_pos = settle_rows[-1][t_off]
    residual = final_pos - base_pos
    if abs(residual) > 12:
        raise ValueError(f'回零残差过大 (final={final_pos}, base={base_pos}, residual={residual})')

    return (
        f'SINGLE-FINGER NUDGE VERIFIED | 目标={target_label} | 基线={base_pos} -> 目标={cmd_target} (delta={delta:+d}) | '
        f'实测到位={nudge_end_pos} (位移={achieved:+d}, 峰值={peak_disp:+d}) | 回零={final_pos} (残差={residual:+d}) | '
        f'其余11通道最大漂移={max_other_drift} | 峰值电流={max_target_current} (其余={max_other_current}) | {hz:.2f} Hz'
    )

def report_file(csv_path, expected_mode=None):
    with Path(csv_path).open() as f:
        reader = csv.reader(f)
        if next(reader, []) != header:
            raise ValueError('CSV 表头不符')
        rows = [list(map(int, r)) for r in reader]
    summary = evaluate_rows(rows, expected_mode=expected_mode)
    print(Path(csv_path).name, summary)
    return summary

def run_stream(mode, out_dir):
    total = 10 if mode == 'dry' else 60
    path = Path(out_dir) / datetime.datetime.now().strftime(f'revo_nudge_{mode}_%Y%m%d_%H%M%S_%f.csv')
    rows = []
    print(f'等待 PC2 双手反馈 ({mode}, 预期 {total} 帧)…', flush=True)
    with path.open('x', newline='') as f:
        writer = csv.writer(f)
        for line in lines():
            row = list(map(int, line.split(b',')))
            if len(row) != len(header) or row[0] != len(rows) or row[0] >= total:
                raise ValueError('帧格式或序号异常')
            l_us, r_us = row[LEFT_US], row[RIGHT_US]
            if l_us < 0 or r_us < l_us or (rows and l_us <= rows[-1][LEFT_US]):
                raise ValueError('时间顺序异常')
            if (r_us - l_us) > 500000 or (rows and (r_us - rows[-1][RIGHT_US]) > 500000):
                raise ValueError('采样间隔超过 500 ms')
            if not rows:
                writer.writerow(header)
            writer.writerow(row)
            f.flush()
            rows.append(row)
            count = min(10, len(rows) - 1)
            hz = count * 1e6 / (r_us - rows[-count - 1][RIGHT_US]) if count else 0
            if row[0] % 2 == 0 or len(rows) == total:
                draw(row, total, hz)
    summary = evaluate_rows(rows, expected_mode=mode)
    print(summary)
    print('CSV', path)

if __name__ == '__main__':
    os.umask(0o077)
    try:
        if len(sys.argv) >= 3 and sys.argv[1] == '--report':
            exp = sys.argv[3] if len(sys.argv) >= 4 else None
            report_file(sys.argv[2], exp)
        elif len(sys.argv) == 3 and sys.argv[1] in ('dry', 'execute'):
            run_stream(sys.argv[1], sys.argv[2])
        else:
            raise ValueError('用法: revo_nudge_view.py <dry|execute> <out_dir> | --report <csv_path> [dry|execute]')
    except (ValueError, KeyboardInterrupt) as exc:
        print('验证未通过或已中止:', exc, file=sys.stderr)
        sys.exit(1)
