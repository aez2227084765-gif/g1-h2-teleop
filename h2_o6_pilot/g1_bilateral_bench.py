"""Offline MuJoCo closed-loop bilateral teleop benchmark (G1 500 Hz <-> H2 50 Hz, 30 ms RTT delay).
Compares: unilateral vs bilateral (no passivity damping) vs bilateral (passivity-damped) on:
  1) Rigid contact wall on left elbow (stability, overshoot, H2 contact peak torque)
  2) Hip/wrist-camera lateral clearance avoidance on left shoulder roll
Saves time-series CSV to 03_轨迹和日志/g1_bilateral_bench.csv for plotting.
"""
import collections
import csv
import ctypes as ct
import importlib
import subprocess
import sys
import tempfile
from pathlib import Path

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parent
LOGS = ROOT.parent / '03_轨迹和日志'
sys.path.insert(0, str(ROOT.parent / 'g1-bimanual-lab'))
g1_model = importlib.import_module('17_hold_model')

CPP_BRIDGE = r'''
#include "g1_gravity_core.hpp"
#include "g1_bilateral_core.hpp"
#include <algorithm>
#include <cstring>

struct SimState {
    g1_hold::ArmChannel arm[2];
    g1_bilat::BilateralController bilat;
    double last_fb[14]{};
    double last_kd_extra[14]{};
};
static SimState S;

extern "C" void sim_reset(const double* q14, const double* tau14) {
    S = SimState{};
    S.arm[0].init(q14, tau14);
    S.arm[1].init(q14 + 7, tau14 + 7);
    S.bilat.reset();
}

extern "C" void sim_ingest_h2(double now_s, uint32_t seq, int engaged, float weight,
                              const double* q_meas14, const double* q_cmd14, const double* tau14) {
    g1_bilat::H2FeedbackPacket p{};
    p.magic = g1_bilat::kPacketMagic;
    p.seq = seq;
    p.engaged = engaged ? 1u : 0u;
    p.weight = weight;
    for (int i = 0; i < 14; ++i) {
        p.q_meas[i] = static_cast<float>(q_meas14[i]);
        p.q_cmd[i]  = static_cast<float>(q_cmd14[i]);
        p.tau_est[i] = static_cast<float>(tau14[i]);
    }
    S.bilat.ingest(p, now_s);
}

extern "C" void sim_h2_grav(const double* q14, double* g14) {
    auto g = h2_grav::gravity(q14);
    for (int i = 0; i < 14; ++i) g14[i] = g[i];
}

extern "C" int sim_step_g1(double now_s, bool bilat_on, double fb_gain, bool passivity_on,
                           const double* q14, const double* dq14, const double* meas14,
                           double* drive14, double* fb_out14) {
    shadow::Pose pose{};
    std::copy(q14, q14 + 14, pose.begin() + 3);
    auto g = g1_hold::gravity_with_payload({1, 0, 0, 0}, pose);
    g1_hold::JointOut out[14];
    int bits = 0;
    for (int s = 0; s < 2; ++s) {
        int off = 7 * s;
        S.arm[s].step(q14 + off, dq14 + off, meas14 + off, g.data() + off,
                      0.002, g1_hold::HoldMode::AUTO, 1.0, 1.0, 1.0, out + off);
        if (S.arm[s].latched) bits |= (1 << s);
    }
    auto fb = S.bilat.step(now_s, 0.002, bilat_on, fb_gain, dq14,
                           S.arm[0].blend, S.arm[1].blend, passivity_on);
    for (int i = 0; i < 14; ++i) {
        int ax = i % 7;
        double tau_cmd = std::clamp(out[i].tau + fb.tau_fb[i], -g1_hold::kMaxTauNm[ax], g1_hold::kMaxTauNm[ax]);
        double kd_cmd = out[i].kd + fb.kd_extra[i];
        drive14[i] = tau_cmd + out[i].kp * (out[i].q - q14[i]) - kd_cmd * dq14[i];
        fb_out14[i] = fb.tau_fb[i];
    }
    return bits;
}
'''


def run_scenario(m_g1, q0_g1, lib, scenario, mode_name, bilat_on, passivity_on, fb_gain=1.0, rtt_ms=30):
    d = mj.MjData(m_g1)
    d.qpos[:] = q0_g1
    mj.mj_forward(m_g1, d)
    meas = d.qfrc_bias.copy()
    drive = np.zeros(14)
    fb_out = np.zeros(14)
    lib.sim_reset(d.qpos, meas)

    # H2 simplified compliant 14-DoF plant (50 Hz command + RTT delay + real H2 gravity + rigid contact wall)
    h2_q0 = np.array([0.28, 0.11, 0.02, 1.00, 0.03, 0.0, 0.0,
                      0.28, -0.11, 0.00, 1.00, -0.32, 0.03, 0.03], dtype=np.float64)
    h2_g0 = np.zeros(14)
    lib.sim_h2_grav(h2_q0, h2_g0)
    h2_q = h2_q0.copy()
    h2_dq = np.zeros(14)
    h2_cmd0 = h2_q0 + h2_g0 / 110.0  # start in exact static gravity equilibrium
    h2_cmd = h2_cmd0.copy()
    h2_tau = h2_g0.copy()

    # Delay queues: half RTT forward (G1->H2), half RTT backward (H2->G1)
    half_steps = max(1, int(round((rtt_ms / 2.0) / 2.0)))
    fwd_q = collections.deque([h2_cmd0.copy() for _ in range(half_steps)], maxlen=half_steps)
    bwd_q = collections.deque([(h2_q0.copy(), h2_cmd0.copy(), h2_g0.copy()) for _ in range(half_steps)], maxlen=half_steps)

    dt = 0.002
    dur = 4.0
    seq = 0
    rows = []

    wall_elbow = h2_q0[3] + np.deg2rad(10.0)   # rigid obstacle at +10 deg on left elbow
    peak_wall_tau = 0.0
    min_hip_deg = 999.0
    rebound_vel_sq = 0.0
    rebound_n = 0
    free_spread_peak_fb = 0.0
    free_spread_hold_q = None
    free_spread_drift_deg = 0.0
    free_spread_relocked = False

    for step in range(int(dur / dt)):
        t = step * dt

        # 50 Hz H2 feedback arrival (delayed by half RTT)
        if step % 10 == 0:
            qm_d, qc_d, tau_d = bwd_q[0]
            seq += 1
            lib.sim_ingest_h2(t, seq, 1, 1.0, qm_d, qc_d, tau_d)

        bits = lib.sim_step_g1(t, bilat_on, fb_gain, passivity_on, d.qpos, d.qvel, meas, drive, fb_out)

        # Operator hand applied torque on G1 (after 0.6s settle)
        human = np.zeros(14)
        if scenario == 'contact_wall':
            if 0.6 <= t < 3.2:
                # Smooth human push trying to bend left elbow +25 deg into rigid wall at +10 deg
                des = q0_g1[3] + np.deg2rad(25.0) * min(1.0, (t - 0.6) / 0.8)
                human[3] = np.clip(12.0 * (des - d.qpos[3]) - 0.8 * d.qvel[3], -3.0, 3.0)
        elif scenario == 'hip_avoidance':
            if 0.6 <= t < 3.2:
                # Human pushes left shoulder roll inward toward H2 hip (-15 deg)
                des = q0_g1[1] - np.deg2rad(15.0) * min(1.0, (t - 0.6) / 0.8)
                human[1] = np.clip(14.0 * (des - d.qpos[1]) - 0.8 * d.qvel[1], -3.2, 3.2)
        elif scenario == 'free_air_spread':
            if 0.6 <= t < 2.2:
                # Human smoothly spreads left shoulder_roll +45 deg in free air, pauses, then RELEASES hand at t=2.2s
                des = q0_g1[1] + np.deg2rad(45.0) * min(1.0, (t - 0.6) / 1.0)
                human[1] = np.clip(16.0 * (des - d.qpos[1]) - 1.2 * d.qvel[1], -4.5, 4.5)
            elif t >= 2.2:
                # Hand completely released! Arm MUST stay suspended and AUTO-relock without drooping!
                free_spread_peak_fb = max(free_spread_peak_fb, float(np.max(np.abs(fb_out))))
                if free_spread_hold_q is None:
                    free_spread_hold_q = float(d.qpos[1])
                free_spread_drift_deg = max(free_spread_drift_deg, abs(np.rad2deg(d.qpos[1] - free_spread_hold_q)))
                if bits & 1:
                    free_spread_relocked = True

        d.qfrc_applied[:] = drive + human
        meas[:] = drive
        mj.mj_step(m_g1, d)

        # Forward G1->H2 relative command (50 Hz update + half RTT delay)
        if step % 10 == 0:
            raw_cmd = h2_cmd0 + (d.qpos - q0_g1)
            h2_cmd = h2_cmd + 0.35 * (raw_cmd - h2_cmd)
        fwd_q.append(h2_cmd.copy())
        cmd_at_h2 = fwd_q[0]

        # H2 500 Hz physical plant dynamics WITH REAL H2 GRAVITY (kp=110, kd=2.2, I=0.18 kg*m^2)
        h2_g = np.zeros(14)
        lib.sim_h2_grav(h2_q, h2_g)
        h2_motor_tau = 110.0 * (cmd_at_h2 - h2_q) - 2.2 * h2_dq
        ext_wall = np.zeros(14)
        if scenario == 'contact_wall' and h2_q[3] > wall_elbow:
            # Rigid contact surface (stiffness 400 Nm/rad + damping 6)
            ext_wall[3] = -400.0 * (h2_q[3] - wall_elbow) - 6.0 * max(0.0, h2_dq[3])
            peak_wall_tau = max(peak_wall_tau, abs(ext_wall[3]))
        h2_ddq = (h2_motor_tau - h2_g + ext_wall - 0.4 * h2_dq) / 0.18
        h2_dq += h2_ddq * dt
        h2_q += h2_dq * dt
        h2_tau = h2_motor_tau
        bwd_q.append((h2_q.copy(), cmd_at_h2.copy(), h2_tau.copy()))

        hip_deg = float(np.rad2deg(h2_q[1]))
        min_hip_deg = min(min_hip_deg, hip_deg)
        if scenario == 'contact_wall' and 1.4 <= t <= 3.1:
            rebound_vel_sq += float(d.qvel[3] ** 2)
            rebound_n += 1

        if step % 5 == 0:  # 100 Hz log
            rows.append([
                scenario, mode_name, f'{t:.4f}', int(bits & 1),
                f'{np.rad2deg(d.qpos[3] - q0_g1[3]):.3f}',
                f'{np.rad2deg(h2_q[3] - h2_q0[3]):.3f}',
                f'{fb_out[3]:.3f}',
                f'{abs(ext_wall[3]):.3f}',
                f'{hip_deg:.3f}',
                f'{fb_out[1]:.3f}',
            ])

    rms_vel = np.sqrt(rebound_vel_sq / max(1, rebound_n))
    extra = (free_spread_peak_fb, free_spread_drift_deg, free_spread_relocked)
    return rows, peak_wall_tau, min_hip_deg, rms_vel, extra


def main():
    with (LOGS / 'g1_start_execute_oAWtRb.csv').open() as f:
        row = next(csv.DictReader(f))
    q0_g1 = np.array([float(row[f'q_rad_{i}']) for i in range(15, 29)])
    m_g1, _ = g1_model.setup(np.r_[np.zeros(3), q0_g1])
    m_g1.opt.timestep = 0.002

    with tempfile.TemporaryDirectory() as tmp:
        so = Path(tmp) / 'bilat.so'
        subprocess.run([
            'g++', '-std=c++17', '-O2', '-Wall', '-Wextra', '-shared', '-fPIC',
            '-I', str(ROOT), '-x', 'c++', '-', '-o', str(so)
        ], input=CPP_BRIDGE, text=True, check=True)
        lib = ct.CDLL(str(so))
        arr14 = np.ctypeslib.ndpointer(dtype=np.float64, shape=(14,), flags='C_CONTIGUOUS')
        lib.sim_reset.argtypes = [arr14, arr14]
        lib.sim_h2_grav.argtypes = [arr14, arr14]
        lib.sim_ingest_h2.argtypes = [ct.c_double, ct.c_uint32, ct.c_int, ct.c_float, arr14, arr14, arr14]
        lib.sim_step_g1.argtypes = [ct.c_double, ct.c_bool, ct.c_double, ct.c_bool, arr14, arr14, arr14, arr14, arr14]
        lib.sim_step_g1.restype = ct.c_int

        all_rows = []
        results = {}
        configs = [
            ('unilateral', False, False),
            ('bilateral_no_pass', True, False),
            ('bilateral_passivity', True, True),
        ]
        for scenario in ('contact_wall', 'hip_avoidance'):
            for name, b_on, p_on in configs:
                rows, peak_wall, min_hip, rms_vel, _ = run_scenario(
                    m_g1, q0_g1, lib, scenario, name, b_on, p_on, fb_gain=1.0, rtt_ms=30
                )
                all_rows.extend(rows)
                results[(scenario, name)] = (peak_wall, min_hip, rms_vel)
                print(f'bench {scenario:14s} {name:20s} | H2_wall_peak={peak_wall:6.2f} Nm | '
                      f'H2_min_hip_roll={min_hip:+6.2f} deg | G1_contact_vel_rms={rms_vel:.4f} rad/s')

        # Free-air wide-spread release test: arm spread +45 deg under real H2 gravity MUST produce 0 fake force & AUTO-relock!
        rows, _, _, _, (fs_fb, fs_drift, fs_lock) = run_scenario(
            m_g1, q0_g1, lib, 'free_air_spread', 'bilateral_passivity', True, True, fb_gain=1.0, rtt_ms=30
        )
        all_rows.extend(rows)
        print(f'bench {"free_air_spread":14s} {"bilateral_passivity":20s} | release_peak_fb={fs_fb:.4f} Nm | '
              f'release_drift={fs_drift:.3f} deg | auto_relocked={fs_lock}')
        assert fs_fb < 0.05, f'Free-air wide-spread fake feedback too high: {fs_fb} Nm'
        assert fs_lock and fs_drift < 1.5, f'G1 failed to AUTO-hold after wide-spread release: lock={fs_lock}, drift={fs_drift} deg'

        # High-delay stress test (60 ms RTT, gain=1.6) to verify passivity damping prevents delayed bounce
        for name, p_on in [('delay60_no_pass', False), ('delay60_passivity', True)]:
            rows, peak_wall, min_hip, rms_vel, _ = run_scenario(
                m_g1, q0_g1, lib, 'contact_wall', name, True, p_on, fb_gain=1.6, rtt_ms=60
            )
            all_rows.extend(rows)
            results[('delay60', name)] = (peak_wall, min_hip, rms_vel)
            print(f'bench {"delay60_stress":14s} {name:20s} | H2_wall_peak={peak_wall:6.2f} Nm | '
                  f'H2_min_hip_roll={min_hip:+6.2f} deg | G1_contact_vel_rms={rms_vel:.4f} rad/s')

        out_csv = LOGS / 'g1_bilateral_bench.csv'
        with out_csv.open('w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['scenario', 'mode', 't_s', 'g1_left_hold', 'g1_elbow_deg', 'h2_elbow_deg',
                        'g1_fb_elbow_Nm', 'h2_wall_tau_Nm', 'h2_hip_roll_deg', 'g1_fb_sh_r_Nm'])
            w.writerows(all_rows)

        # Quantitative engineering assertions:
        # 1) Bilateral passivity substantially reduces H2 contact wall peak torque vs unilateral
        uni_wall = results[('contact_wall', 'unilateral')][0]
        bil_wall = results[('contact_wall', 'bilateral_passivity')][0]
        bil_rms  = results[('contact_wall', 'bilateral_passivity')][2]
        assert bil_wall < uni_wall * 0.72, (uni_wall, bil_wall)
        assert bil_rms < 0.08, f'contact oscillation too high: {bil_rms}'

        # 2) Bilateral virtual barrier keeps H2 shoulder roll safely away from hip (> +5 deg gain vs unilateral)
        uni_hip = results[('hip_avoidance', 'unilateral')][1]
        bil_hip = results[('hip_avoidance', 'bilateral_passivity')][1]
        assert bil_hip > uni_hip + 5.0, (uni_hip, bil_hip)

        # 3) Under 60 ms RTT + 1.6x gain stress, passivity damping cuts oscillation by >50% vs no-passivity
        d60_nopass = results[('delay60', 'delay60_no_pass')][2]
        d60_pass   = results[('delay60', 'delay60_passivity')][2]
        assert d60_pass < d60_nopass * 0.50, (d60_nopass, d60_pass)

        print(f'BILATERAL MUJOCO BENCH OK (wall peak {uni_wall:.2f} -> {bil_wall:.2f} Nm, '
              f'min hip roll {uni_hip:+.2f} -> {bil_hip:+.2f} deg, 60ms_rms {d60_nopass:.4f} -> {d60_pass:.4f}, CSV={out_csv})')


if __name__ == '__main__':
    main()
