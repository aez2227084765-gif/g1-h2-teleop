// Sensorless bilateral force-feedback core (H2 50 Hz -> G1 500 Hz).
// Computes three safe, passivity-preserving haptic feedback torques on G1's 14 arm joints:
//   1) H2 joint soft-limit virtual wall (tau_lim)
//   2) H2 wrist/hip self-collision clearance barrier (tau_col)
//   3) H2 contact / tracking-error reflection with deadzone + LPF (tau_ext)
// Safeguards:
//   - Clutch-aware gating: scales by (1 - arm.blend) so AUTO-HOLD never fights or self-unlocks
//   - Passivity damping injection whenever tau_fb * dq_g1 > 0 (eliminates 20-40ms delay bounce)
//   - Hard per-joint torque clamps + smooth 150ms decay on 100ms UDP timeout / clutch pause.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include "h2_gravity.hpp"

namespace g1_bilat {

constexpr uint32_t kPacketMagic = 0x48324731u;  // "H2G1"
constexpr uint16_t kDefaultUdpPort = 19850;
constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;

// Packed binary UDP packet sent at 50 Hz from g1_h2_teleop.py -> g1_gravity_hold (127.0.0.1:19850).
// Layout: magic(4) + seq(4) + engaged(4) + weight(4) + 3 * 14 floats (168) = 184 bytes.
struct __attribute__((packed)) H2FeedbackPacket {
    uint32_t magic;
    uint32_t seq;
    uint32_t engaged;      // 1 = teleop actively tracking, 0 = paused/clutched
    float weight;          // H2 arm_sdk weight [0..1]
    float q_meas[14];      // H2 measured arm joint angles (rad)
    float q_cmd[14];       // H2 slew-limited commanded angles (rad)
    float tau_est[14];     // H2 measured joint torque estimates (Nm)
};
static_assert(sizeof(H2FeedbackPacket) == 184, "H2FeedbackPacket layout mismatch");

// H2 arm URDF limits (matches h2_arm_teleop.cpp & g1_h2_teleop.py)
constexpr std::array<double, 14> kH2Lo = {
    -2.618, -0.517, -2.618, -0.986, -2.618, -0.576, -1.220,
    -2.618, -2.494, -2.618, -0.986, -2.618, -0.576, -1.220
};
constexpr std::array<double, 14> kH2Hi = {
     1.833,  2.494,  2.618,  3.071,  2.618,  0.576,  1.220,
     1.833,  0.517,  2.618,  3.071,  2.618,  0.576,  1.220
};

// Per-axis parameters (mirrored for left [0..6] and right [7..13]):
// [0]=sh_p, [1]=sh_r, [2]=sh_y, [3]=elbow, [4]=wr_r, [5]=wr_p, [6]=wr_y
constexpr double kH2ArmKp = 110.0;  // matches default g1_h2_teleop.sh --kp 110 (used to cancel H2 gravity droop)
constexpr std::array<double, 7> kH2LagS      = {0.055, 0.055, 0.050, 0.050, 0.030, 0.030, 0.030};  // H2 free-air tracking lag (s)
constexpr std::array<double, 7> kH2ViscD     = {2.2,   2.5,   1.5,   2.0,   0.3,   0.3,   0.3};    // H2 free-air viscous drag (Nm/(rad/s))
constexpr std::array<double, 7> kTrackGain   = {42.0, 42.0, 28.0, 38.0, 15.0, 15.0, 15.0};  // Nm/rad on DOB residual (q_meas - q_cmd)
constexpr std::array<double, 7> kTrackDead   = {0.045, 0.045, 0.045, 0.040, 0.052, 0.052, 0.052};  // 2.3..3.0 deg above real H2 free-air DOB P95
constexpr std::array<double, 7> kTauScale    = {0.25, 0.25, 0.22, 0.25, 0.25, 0.25, 0.25};  // direct H2 DOB residual torque reflection
constexpr std::array<double, 7> kTauDeadNm   = {3.5,  3.5,  2.6,  2.6,  1.5,  1.5,  1.5};   // deadzone above real H2 free-air DOB residual P95
constexpr std::array<double, 7> kLimitMargin = {0.175, 0.175, 0.175, 0.175, 0.175, 0.140, 0.175};  // 8..10 deg soft wall
constexpr std::array<double, 7> kLimitGain   = {55.0, 55.0, 35.0, 48.0, 18.0, 22.0, 18.0};  // Nm/rad wall stiffness
constexpr std::array<double, 7> kMaxFbTauNm  = {7.5,  7.5,  4.5,  6.0,  2.2,  2.2,  2.2};   // firm, unmistakably felt yet safe clamp (~2.1 kgf)
constexpr std::array<double, 7> kPassKdScale = {1.35, 1.35, 0.85, 1.10, 0.55, 0.55, 0.55};  // extra kd per Nm for dead-beat passivity
constexpr std::array<double, 7> kMaxExtraKd  = {6.5,  6.5,  3.5,  5.0,  1.5,  1.5,  1.5};

// Hip/wrist-camera lateral clearance virtual barrier on shoulder_roll when arm is near torso
// FixStand neutral is +6.0 deg (L) / -6.6 deg (R), so 4.5 deg stays 0.00 Nm at neutral yet cushions 0 deg hip contact smoothly.
constexpr double kHipRollSafeRad = 4.5 * kDeg2Rad;    // begin outward push below +4.5 deg (L) / above -4.5 deg (R)
constexpr double kHipPitchFullRad = 22.0 * kDeg2Rad;  // full barrier strength when |sh_pitch| <= 22 deg (includes FixStand 16 deg)
constexpr double kHipPitchZoneRad = 42.0 * kDeg2Rad;  // smoothly tapers to 0 between 22..42 deg
constexpr double kHipColGain = 45.0;                  // Nm/rad dead-beat smooth outward repulsive barrier

constexpr double kWatchdogTimeoutS = 0.12;  // 120 ms without fresh UDP packet -> fade out
constexpr double kFadeInS = 0.15;
constexpr double kFadeOutS = 0.15;
constexpr double kLpfCutoffHz = 16.0;       // low phase lag for maximum stability margin + smooth 500 Hz feel

struct BilateralOutput {
    std::array<double, 14> tau_fb{};     // total reflected haptic torque to add to G1 tau_ff
    std::array<double, 14> tau_lim{};    // component: joint soft-limit wall
    std::array<double, 14> tau_col{};    // component: wrist/hip clearance barrier
    std::array<double, 14> tau_ext{};    // component: contact / tracking-error reflection
    std::array<double, 14> kd_extra{};   // passivity-preserving damping to add to G1 kd
    double active_weight = 0.0;          // overall link fade [0..1]
    double peak_abs_tau = 0.0;
    bool limit_active = false;
    bool col_active = false;
    bool contact_active = false;
};

struct BilateralController {
    bool has_packet = false;
    bool link_ok = false;
    double last_rx_s = -1.0;
    double last_vel_rx_s = -1.0;
    double link_fade = 0.0;
    uint32_t last_seq = 0;
    H2FeedbackPacket pkt{};
    std::array<double, 14> last_vel_q{};
    std::array<double, 14> dq_meas_filt{};
    std::array<double, 14> tau_filt{};
    std::array<double, 14> err_zero{};
    std::array<double, 14> tau_zero{};
    bool err_zero_ready = false;

    void reset() {
        has_packet = false;
        link_ok = false;
        last_rx_s = -1.0;
        last_vel_rx_s = -1.0;
        link_fade = 0.0;
        last_seq = 0;
        last_vel_q.fill(0.0);
        dq_meas_filt.fill(0.0);
        tau_filt.fill(0.0);
        err_zero.fill(0.0);
        tau_zero.fill(0.0);
        err_zero_ready = false;
    }

    // Validate & ingest a 50 Hz packet from g1_h2_teleop.py.
    bool ingest(const H2FeedbackPacket& in, double now_s) {
        if (in.magic != kPacketMagic) return false;
        if (!std::isfinite(in.weight) || in.weight < -0.01f || in.weight > 1.05f) return false;
        for (int i = 0; i < 14; ++i) {
            if (!std::isfinite(in.q_meas[i]) || !std::isfinite(in.q_cmd[i]) || !std::isfinite(in.tau_est[i])) {
                return false;
            }
        }
        // Reject out-of-order stale duplicates (allow seq restart on new teleop run if seq <= 2)
        if (has_packet && in.seq <= last_seq && in.seq > 2) return false;

        // Estimate H2 measured joint velocity (causal LPF with >=12 ms spacing guard against UDP bursts).
        // Using measured velocity dq_meas cancels free-air tracking lag & viscous drag while dropping to 0 on impact!
        if (last_vel_rx_s < 0.0 || (now_s - last_vel_rx_s) > 0.15) {
            for (int i = 0; i < 14; ++i) last_vel_q[i] = double(in.q_meas[i]);
            dq_meas_filt.fill(0.0);
            last_vel_rx_s = now_s;
        } else if ((now_s - last_vel_rx_s) >= 0.012) {
            const double dt_v = now_s - last_vel_rx_s;
            for (int i = 0; i < 14; ++i) {
                const double raw_v = std::clamp((double(in.q_meas[i]) - last_vel_q[i]) / dt_v, -3.0, 3.0);
                dq_meas_filt[i] = 0.65 * dq_meas_filt[i] + 0.35 * raw_v;
                last_vel_q[i] = double(in.q_meas[i]);
            }
            last_vel_rx_s = now_s;
        }

        pkt = in;
        last_seq = in.seq;
        last_rx_s = now_s;
        has_packet = true;
        if (!err_zero_ready && in.engaged && in.weight >= 0.85f) {
            // Capture small residual zero-offset AFTER subtracting H2's exact 3D gravity model
            double q14[14];
            for (int i = 0; i < 14; ++i) q14[i] = double(in.q_meas[i]);
            const auto g_h2 = h2_grav::gravity(q14);
            for (int i = 0; i < 14; ++i) {
                const double e_comp = (double(in.q_meas[i]) - double(in.q_cmd[i])) + g_h2[i] / kH2ArmKp;
                err_zero[i] = std::clamp(e_comp, -0.05, 0.05);
                tau_zero[i] = std::clamp(double(in.tau_est[i]) - g_h2[i], -3.0, 3.0);
            }
            err_zero_ready = true;
        }
        if (!in.engaged) {
            err_zero_ready = false;
            dq_meas_filt.fill(0.0);
        }
        return true;
    }

    static double apply_deadzone(double x, double dz) {
        if (x > dz) return x - dz;
        if (x < -dz) return x + dz;
        return 0.0;
    }

    // Step at G1 control rate (500 Hz, dt = 0.002s).
    // left_blend / right_blend in [0..1] come from G1 ArmChannel (0=DRAG/FLOAT, 1=HOLD locked).
    BilateralOutput step(double now_s, double dt, bool enabled, double gain,
                         const double* dq_g1_14, double left_blend, double right_blend,
                         bool passivity_damping = true) {
        BilateralOutput out{};
        if (!(dt > 0.0 && dt <= 0.02)) return out;

        const bool fresh = has_packet && (now_s - last_rx_s) <= kWatchdogTimeoutS;
        const bool active_teleop = enabled && fresh && (pkt.engaged != 0) && (pkt.weight >= 0.5f);
        link_ok = fresh;

        if (active_teleop) {
            link_fade = std::min(1.0, link_fade + dt / kFadeInS);
        } else {
            link_fade = std::max(0.0, link_fade - dt / kFadeOutS);
        }
        out.active_weight = link_fade;

        const double g_scale = std::clamp(gain, 0.0, 2.5);
        const double alpha = std::clamp((2.0 * 3.14159265358979323846 * kLpfCutoffHz * dt) /
                                        (1.0 + 2.0 * 3.14159265358979323846 * kLpfCutoffHz * dt), 0.0, 1.0);

        std::array<double, 14> g_h2{};
        if (has_packet) {
            double q14[14];
            for (int i = 0; i < 14; ++i) q14[i] = double(pkt.q_meas[i]);
            g_h2 = h2_grav::gravity(q14);
        }

        for (int i = 0; i < 14; ++i) {
            const int ax = i % 7;
            const double arm_blend = (i < 7) ? left_blend : right_blend;
            // Clutch-aware gating: full haptic feel while dragging (blend=0), fades to 0 when auto-locked (blend=1)
            const double clutch_gate = std::clamp(1.0 - arm_blend, 0.0, 1.0);
            const double eff_w = link_fade * clutch_gate * g_scale;

            double t_lim = 0.0, t_col = 0.0, t_ext = 0.0;
            if (eff_w > 0.0 && has_packet) {
                const double qm = double(pkt.q_meas[i]);
                const double qc = double(pkt.q_cmd[i]);

                // 1) H2 joint soft-limit wall
                const double lo_wall = kH2Lo[i] + kLimitMargin[ax];
                const double hi_wall = kH2Hi[i] - kLimitMargin[ax];
                if (qm < lo_wall) {
                    t_lim = +kLimitGain[ax] * (lo_wall - qm);
                } else if (qm > hi_wall) {
                    t_lim = -kLimitGain[ax] * (qm - hi_wall);
                }

                // 2) H2 wrist/hip lateral clearance barrier on shoulder_roll (left=1, right=8)
                //    Evaluated on min(qm, qc) (left) / max(qm, qc) (right) to eliminate ~50ms H2 lag bounce!
                if (i == 1) {
                    const double ap = std::abs(double(pkt.q_meas[0]));
                    const double q_inward = std::min(qm, qc);
                    if (ap < kHipPitchZoneRad && q_inward < kHipRollSafeRad) {
                        const double pitch_w = (ap <= kHipPitchFullRad)
                            ? 1.0 : (kHipPitchZoneRad - ap) / (kHipPitchZoneRad - kHipPitchFullRad);
                        t_col = +kHipColGain * pitch_w * (kHipRollSafeRad - q_inward);
                    }
                } else if (i == 8) {
                    const double ap = std::abs(double(pkt.q_meas[7]));
                    const double q_inward = std::max(qm, qc);
                    if (ap < kHipPitchZoneRad && q_inward > -kHipRollSafeRad) {
                        const double pitch_w = (ap <= kHipPitchFullRad)
                            ? 1.0 : (kHipPitchZoneRad - ap) / (kHipPitchZoneRad - kHipPitchFullRad);
                        t_col = -kHipColGain * pitch_w * (q_inward - (-kHipRollSafeRad));
                    }
                }

                // 3) Model-based sensorless disturbance observer (DOB) contact reflection:
                //    Subtracts H2's exact 3D pose-dependent gravity g_h2(q_meas) AND H2's free-air dynamic
                //    tracking lag (kH2LagS * dq_meas) + viscous drag (kH2ViscD * dq_meas).
                //    - In free air (static wide spread OR brisk swing): residual stays inside deadzone -> 0.00 Nm!
                //    - On rigid contact: dq_meas -> 0 immediately -> zero attenuation, sharp crisp pushback!
                const double e_contact = (qm - qc) + g_h2[i] / kH2ArmKp + kH2LagS[ax] * dq_meas_filt[i]
                                         - (err_zero_ready ? err_zero[i] : 0.0);
                const double dz_err = apply_deadzone(e_contact, kTrackDead[ax]);
                const double tau_res = (double(pkt.tau_est[i]) - g_h2[i]) - kH2ViscD[ax] * dq_meas_filt[i]
                                       - (err_zero_ready ? tau_zero[i] : 0.0);
                const double dz_tau = apply_deadzone(tau_res, kTauDeadNm[ax]);
                t_ext = kTrackGain[ax] * dz_err - kTauScale[ax] * dz_tau;
            }

            // Clamp BEFORE LPF to prevent filter windup under extreme penetration
            const double raw_total = std::clamp(eff_w * (t_lim + t_col + t_ext), -kMaxFbTauNm[ax], kMaxFbTauNm[ax]);
            tau_filt[i] = (1.0 - alpha) * tau_filt[i] + alpha * raw_total;
            const double clamped = std::clamp(tau_filt[i], -kMaxFbTauNm[ax], kMaxFbTauNm[ax]);

            out.tau_lim[i] = eff_w * t_lim;
            out.tau_col[i] = eff_w * t_col;
            out.tau_ext[i] = eff_w * t_ext;
            out.tau_fb[i] = clamped;

            if (std::abs(out.tau_lim[i]) > 0.08) out.limit_active = true;
            if (std::abs(out.tau_col[i]) > 0.08) out.col_active = true;
            if (std::abs(out.tau_ext[i]) > 0.08) out.contact_active = true;
            out.peak_abs_tau = std::max(out.peak_abs_tau, std::abs(clamped));

            // Passivity-preserving damping injection:
            // - On rebound (tau_fb * dq_g1 > 0, active energy injection): strong damping to guarantee passivity;
            // - On approach into virtual wall (|tau_fb| > 0.15 Nm): mild viscoelastic contact damping to kill 60ms delay bounce.
            if (passivity_damping && dq_g1_14 != nullptr && std::abs(clamped) > 0.05) {
                const double power = clamped * dq_g1_14[i];
                if (power > 0.0) {
                    out.kd_extra[i] = std::min(kMaxExtraKd[ax], 1.5 * kPassKdScale[ax] * std::abs(clamped));
                } else if (std::abs(clamped) > 0.15) {
                    out.kd_extra[i] = std::min(kMaxExtraKd[ax], 0.65 * kPassKdScale[ax] * std::abs(clamped));
                }
            }
        }
        return out;
    }
};

}  // namespace g1_bilat
