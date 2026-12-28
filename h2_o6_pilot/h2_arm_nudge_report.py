"""Stream receiver, CSV writer, and closed-loop verification analyzer for h2_arm_nudge."""
import csv
import datetime
import math
import os
import statistics
import sys
from pathlib import Path

EXPECTED_HEADER = [
    'frame', 'phase', 't_us', 'weight', 'target_joint',
    'cmd_rad', 'meas_rad', 'dq_rad_s', 'tau_est',
    'err_deg', 'max_other_drift_deg', 'max_flags', 'abort_code',
]

JOINT_NAMES = {
    15: 'left_shoulder_pitch', 16: 'left_shoulder_roll', 17: 'left_shoulder_yaw',
    18: 'left_elbow', 19: 'left_wrist_roll', 20: 'left_wrist_pitch', 21: 'left_wrist_yaw',
    22: 'right_shoulder_pitch', 23: 'right_shoulder_roll', 24: 'right_shoulder_yaw',
    25: 'right_elbow', 26: 'right_wrist_roll', 27: 'right_wrist_pitch', 28: 'right_wrist_yaw',
}


def analyze_csv(path):
    p = Path(path)
    with p.open() as f:
        reader = csv.reader(f)
        header = next(reader, [])
        if header != EXPECTED_HEADER:
            raise ValueError(f'表头不符: {header}')
        rows = list(reader)
    if len(rows) < 25:
        raise ValueError(f'帧数不足: {len(rows)}')

    parsed = []
    for idx, r in enumerate(rows):
        if len(r) != len(EXPECTED_HEADER):
            raise ValueError(f'第 {idx} 行列数异常')
        fr = int(r[0])
        if fr != idx:
            raise ValueError(f'帧号不连续: {fr} != {idx}')
        parsed.append({
            'frame': fr,
            'phase': int(r[1]),
            't_us': int(r[2]),
            'weight': float(r[3]),
            'joint': int(r[4]),
            'cmd_deg': math.degrees(float(r[5])),
            'meas_deg': math.degrees(float(r[6])),
            'dq': float(r[7]),
            'tau': float(r[8]),
            'err_deg': float(r[9]),
            'other_deg': float(r[10]),
            'flags': int(r[11]),
            'abort': r[12],
        })

    times = [r['t_us'] for r in parsed]
    dts = [b - a for a, b in zip(times, times[1:])]
    if min(dts) <= 0:
        raise ValueError('时间戳非递增')
    hz = (len(times) - 1) * 1e6 / (times[-1] - times[0])
    joint = parsed[0]['joint']
    jname = JOINT_NAMES.get(joint, f'joint_{joint}')
    aborts = sorted({r['abort'] for r in parsed if r['abort'] != 'NONE'})
    max_flags = max(r['flags'] for r in parsed)

    p0 = [r for r in parsed if r['phase'] == 0]
    base_deg = statistics.mean(r['meas_deg'] for r in p0)
    base_span = max(r['meas_deg'] for r in p0) - min(r['meas_deg'] for r in p0)

    phases_seen = sorted({r['phase'] for r in parsed})
    is_dry = phases_seen == [0]

    print(f'=== H2 单关节微动闭环报告: {p.name} ===')
    print(f'模式: {"DRY-RUN(只读)" if is_dry else "EXECUTE(真机闭环)"} | 关节: {joint} ({jname}) | 帧数: {len(parsed)} | 频率: {hz:.2f} Hz')
    print(f'帧间隔 ms: P50={statistics.median(dts)/1000:.2f}  max={max(dts)/1000:.2f} | max_flags={max_flags} | aborts={aborts or "NONE"}')
    print(f'基线 Phase 0: 均值={base_deg:+.2f}°  抖动范围={base_span:.3f}°')

    if is_dry:
        if aborts or max_flags != 0:
            raise ValueError(f'DRY-RUN 异常: aborts={aborts}, flags={max_flags}')
        print('ARM NUDGE DRY-RUN OK')
        return

    p1 = [r for r in parsed if r['phase'] == 1]
    p3 = [r for r in parsed if r['phase'] == 3]
    p5 = [r for r in parsed if r['phase'] == 5]

    max_abs_err = max(abs(r['err_deg']) for r in parsed if r['phase'] in (1, 2, 3, 4, 5))
    max_other = max(r['other_deg'] for r in parsed if r['phase'] in (1, 2, 3, 4, 5))
    taus = [r['tau'] for r in parsed]
    max_dq = max(abs(r['dq']) for r in parsed)

    print(f'最大跟踪误差: {max_abs_err:.2f}° | 其余15关节最大漂移: {max_other:.2f}° | 峰值速度: {max_dq:.3f} rad/s | 力矩范围: {min(taus):+.2f}..{max(taus):+.2f} Nm')
    if p1:
        p1_err = max(abs(r['err_deg']) for r in p1)
        print(f'Phase 1 权重渐入(0->1)最大偏差: {p1_err:.2f}°')
    if p3:
        hold_cmd = statistics.mean(r['cmd_deg'] for r in p3)
        hold_meas = statistics.mean(r['meas_deg'] for r in p3[-10:])
        print(f'Phase 3 目标保持: 指令={hold_cmd:+.2f}°  稳态实测={hold_meas:+.2f}°  稳态误差={hold_meas - hold_cmd:+.2f}°  实测位移={hold_meas - base_deg:+.2f}°')
    if p5:
        end_meas = statistics.mean(r['meas_deg'] for r in p5[-10:])
        print(f'Phase 5 回零释放(1->0): 终态实测={end_meas:+.2f}°  回零残差={end_meas - base_deg:+.2f}°')

    if aborts or max_flags != 0 or 5 not in phases_seen:
        raise ValueError(f'闭环未完整通过: phases={phases_seen}, aborts={aborts}, flags={max_flags}')
    print('ARM NUDGE EXECUTE OK')


def capture_stdin(mode, out_dir):
    os.umask(0o077)
    out_path = Path(out_dir) / datetime.datetime.now().strftime(f'h2_arm_nudge_{mode}_%Y%m%d_%H%M%S.csv')
    written = 0
    header_seen = False
    with out_path.open('x', newline='') as f:
        for line in sys.stdin:
            if not header_seen:
                if line.strip() == ','.join(EXPECTED_HEADER):
                    header_seen = True
                    f.write(line)
                    f.flush()
                continue
            f.write(line)
            written += 1
            if written % 25 == 0:
                parts = line.strip().split(',')
                if len(parts) == len(EXPECTED_HEADER):
                    print(
                        f'  frame={parts[0]:>3} phase={parts[1]} w={parts[3]} '
                        f'cmd={math.degrees(float(parts[5])):+6.2f}° '
                        f'meas={math.degrees(float(parts[6])):+6.2f}° '
                        f'err={parts[9]:>6}° other={parts[10]}° tau={parts[8]}',
                        flush=True,
                    )
                f.flush()
    print(f'CSV {out_path}')
    if not header_seen or written == 0:
        raise ValueError('未收到有效遥测数据（请查看上方错误信息）')
    analyze_csv(out_path)


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--report':
        analyze_csv(sys.argv[2])
    elif len(sys.argv) == 3 and sys.argv[1] in ('dry', 'execute'):
        capture_stdin(sys.argv[1], sys.argv[2])
    else:
        sys.exit('Usage: h2_arm_nudge_report.py <dry|execute> <out_dir> | --report <csv_path>')
