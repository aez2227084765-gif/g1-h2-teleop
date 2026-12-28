// G1 fixed-hand gravity compensation. The stock wrist yaw link already
// includes the 0.170 kg rubber hand. Payload means incremental mass only.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include "../g1-bimanual-lab/27_gravity.hpp"

namespace g1_hold {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg2Rad = kPi / 180.0;
constexpr double kRad2Deg = 180.0 / kPi;

constexpr double kDefaultExtraKg = 0.0;
constexpr double kWristMargin = 5.0 * kDeg2Rad; // local screening margin, not an OEM spec
inline bool wrist_in_bounds(int axis, double rad) {
    constexpr double limits[] = {1.97222, 1.61443, 1.61443};
    return axis>=0 && axis<3 && std::isfinite(rad) && std::abs(rad)<limits[axis]-kWristMargin;
}

enum class HoldMode {
    AUTO = 0,   // Drag freely; pause 0.18s -> rock-solid hold; push with hand -> smooth unlock
    FLOAT = 1,  // Pure gravity compensation (kp = 0)
    LOCK = 2,   // Hard lock at current pose (Space toggles LOCK <-> FLOAT)
};

inline const char* mode_name(HoldMode m) {
    switch (m) {
        case HoldMode::AUTO: return "AUTO(拖动悬浮+松手锁住)";
        case HoldMode::FLOAT: return "FLOAT(纯重力悬浮)";
        case HoldMode::LOCK: return "LOCK(双臂硬锁定)";
    }
    return "UNKNOWN";
}

// Analytical 3D gravity solver extending 27_gravity.hpp with optional extra payload
inline shadow::Arms gravity_with_payload(shadow::Q base, const shadow::Pose& q, double hand_mass_kg=kDefaultExtraKg) {
    using namespace shadow;
    const double norm = std::sqrt(base.w * base.w + base.x * base.x + base.y * base.y + base.z * base.z);
    if (!(norm >= 0.95 && norm <= 1.05)) {
        base = {1.0, 0.0, 0.0, 0.0};
    } else {
        base = {base.w / norm, base.x / norm, base.y / norm, base.z / norm};
    }
    const V support = base.inverse().rotate({0, 0, 9.81});
    V up[17], moment[17];
    double mass[17];
    Q hinge[17];
    const double m_hand = std::clamp(hand_mass_kg, 0.0, 2.5);
    const V hand_com{0.095, 0.0, 0.0};  // palm CoM ~9.5 cm beyond wrist_yaw joint

    for (int i = 0; i < 17; ++i) {
        if (!std::isfinite(q[i])) throw std::runtime_error("invalid joint angle");
        const auto& b = links[i];
        const V u = std::sin(q[i] / 2.0) * b.axis;
        hinge[i] = {std::cos(q[i] / 2.0), u.x, u.y, u.z};
        const V parent = (b.parent < 0) ? support : up[b.parent];
        up[i] = hinge[i].inverse().rotate(b.rest.inverse().rotate(parent));
        mass[i] = b.mass;
        moment[i] = b.mass * b.com;
        if ((i == 9 || i == 16) && m_hand > 0.0) {
            mass[i] += m_hand;
            moment[i] = moment[i] + m_hand * hand_com;
        }
    }
    Arms g{};
    for (int i = 16; i >= 3; --i) {
        const auto& b = links[i];
        g[i - 3] = dot(b.axis, cross(moment[i], up[i]));
        if (b.parent >= 3) {
            mass[b.parent] += mass[i];
            moment[b.parent] = moment[b.parent] + mass[i] * b.pos +
                               b.rest.rotate(hinge[i].rotate(moment[i]));
        }
    }
    return g;
}

// [0]=sh_pitch, [1]=sh_roll, [2]=sh_yaw, [3]=elbow, [4]=wr_roll, [5]=wr_pitch, [6]=wr_yaw
constexpr std::array<double, 7> kKpHold      = {95.0, 95.0, 65.0, 80.0, 32.0, 32.0, 32.0};
constexpr std::array<double, 7> kKiHold      = {18.0, 18.0, 10.0, 15.0,  6.0,  6.0,  6.0};
constexpr std::array<double, 7> kKdDrag      = {0.75, 0.75, 0.45, 0.55, 0.18, 0.18, 0.18};
constexpr std::array<double, 7> kKdHold      = {2.50, 2.50, 1.80, 2.20, 0.80, 0.80, 0.80};
// External human push torque delta (Nm above settled static equilibrium tau_eq) required to break hold:
constexpr std::array<double, 7> kBreakTauNm  = {1.5,  1.5,  1.1,  1.3,  0.65, 0.65, 0.65};
constexpr std::array<double, 7> kMaxBiasNm   = {5.0,  5.0,  3.0,  4.0,  1.8,  1.8,  1.8};
constexpr std::array<double, 7> kMaxTauNm    = {18.0, 18.0, 12.0, 15.0, 5.0,  5.0,  5.0};

constexpr double kEnterVelRadS = 0.085;    // ~4.9 deg/s stationary threshold
constexpr double kEnterHoldTimeS = 0.16;   // pause 0.16s -> latch pose
constexpr double kSettleGraceS = 0.42;     // 0.42s grace after latch so letting go never self-triggers breakout
constexpr double kBaseBreakVelRadS = 0.25; // active hand motion speed breakout (after settle grace)
constexpr double kBreakCooldownS = 0.28;   // anti-retrigger cooldown right after breakout
constexpr double kLatchFadeS = 0.16;       // 160 ms smooth spring ramp-in
constexpr double kReleaseFadeS = 0.08;     // 80 ms smooth spring melt-away

struct JointOut {
    double q = 0.0;
    double kp = 0.0;
    double kd = 0.0;
    double tau = 0.0;
};

struct ArmChannel {
    bool latched = true;
    double blend = 1.0;
    double quiet_s = 0.0;
    double cooldown_s = 0.0;
    double latched_age_s = 1.0;
    std::array<double, 7> anchor{};
    std::array<double, 7> dq_filt{};
    std::array<double, 7> tau_eq{};
    std::array<double, 7> tau_bias{};

    void init(const double* q7, const double* tau_est7 = nullptr) {
        latched = true;
        blend = 1.0;
        quiet_s = 0.0;
        cooldown_s = 0.0;
        latched_age_s = 0.0;  // allow 0.42s initial equilibrium learning
        for (int j = 0; j < 7; ++j) {
            anchor[j] = q7[j];
            dq_filt[j] = 0.0;
            tau_eq[j] = tau_est7 ? tau_est7[j] : 0.0;
            tau_bias[j] = 0.0;
        }
    }

    void force_latch(const double* q7, const double* tau_est7 = nullptr) {
        latched = true;
        quiet_s = 0.0;
        cooldown_s = 0.0;
        latched_age_s = 0.0;
        for (int j = 0; j < 7; ++j) {
            anchor[j] = q7[j];
            if (tau_est7) tau_eq[j] = tau_est7[j];
            tau_bias[j] = 0.0;
        }
    }

    void force_release() {
        latched = false;
        quiet_s = 0.0;
        cooldown_s = kBreakCooldownS;
        for (int j = 0; j < 7; ++j) tau_bias[j] = 0.0;
    }

    void step(const double* q7, const double* dq7, const double* tau_est7, const double* grav7,
              double dt, HoldMode mode, double grav_scale, double breakout_scale,
              double master_weight, JointOut* out7) {
        double max_speed = 0.0;
        for (int j = 0; j < 7; ++j) {
            dq_filt[j] = 0.85 * dq_filt[j] + 0.15 * dq7[j];
            max_speed = std::max(max_speed, std::abs(dq_filt[j]));
        }

        if (cooldown_s > 0.0) {
            cooldown_s = std::max(0.0, cooldown_s - dt);
        }

        if (mode == HoldMode::FLOAT) {
            latched = false;
            quiet_s = 0.0;
            for (int j = 0; j < 7; ++j) tau_bias[j] = 0.0;
        } else if (mode == HoldMode::LOCK) {
            if (!latched) force_latch(q7, tau_est7);
            latched_age_s += dt;
            if (latched_age_s >= 0.20 && max_speed < 0.05) {
                for (int j = 0; j < 7; ++j) {
                    tau_bias[j] = std::clamp(
                        tau_bias[j] + kKiHold[j] * (anchor[j] - q7[j]) * dt,
                        -kMaxBiasNm[j], kMaxBiasNm[j]);
                }
            }
        } else {
            // HoldMode::AUTO
            if (latched) {
                latched_age_s += dt;
                if (latched_age_s < kSettleGraceS) {
                    // During hand release grace window, track static equilibrium torque rapidly
                    for (int j = 0; j < 7; ++j) {
                        tau_eq[j] = 0.90 * tau_eq[j] + 0.10 * tau_est7[j];
                    }
                } else {
                    bool pushed = (max_speed > kBaseBreakVelRadS * breakout_scale);
                    for (int j = 0; j < 7 && !pushed; ++j) {
                        if (std::abs(tau_est7[j] - tau_eq[j]) > kBreakTauNm[j] * breakout_scale) {
                            pushed = true;
                        }
                    }
                    if (pushed) {
                        latched = false;
                        quiet_s = 0.0;
                        cooldown_s = kBreakCooldownS;
                    } else if (max_speed < 0.04) {
                        // Slowly track ultra-slow thermal/static equilibrium & integrate zero-droop bias
                        for (int j = 0; j < 7; ++j) {
                            tau_eq[j] = 0.995 * tau_eq[j] + 0.005 * tau_est7[j];
                            tau_bias[j] = std::clamp(
                                tau_bias[j] + kKiHold[j] * (anchor[j] - q7[j]) * dt,
                                -kMaxBiasNm[j], kMaxBiasNm[j]);
                        }
                    }
                }
            } else {
                // Decay hold bias smoothly while dragging
                for (int j = 0; j < 7; ++j) tau_bias[j] *= 0.92;
                if (cooldown_s <= 0.0 && max_speed < kEnterVelRadS) {
                    quiet_s += dt;
                    if (quiet_s >= kEnterHoldTimeS) {
                        force_latch(q7, tau_est7);
                    }
                } else {
                    quiet_s = 0.0;
                }
            }
        }

        if (latched) {
            blend = std::min(1.0, blend + dt / kLatchFadeS);
        } else {
            blend = std::max(0.0, blend - dt / kReleaseFadeS);
            if (blend == 0.0) {
                for (int j = 0; j < 7; ++j) anchor[j] = q7[j];
            }
        }

        const double lock_boost = (mode == HoldMode::LOCK) ? 1.25 : 1.0;
        const double w = std::clamp(master_weight, 0.0, 1.0);

        for (int j = 0; j < 7; ++j) {
            const double eff_blend = w * blend;
            const double kp = eff_blend * kKpHold[j] * lock_boost;
            const double kd_active = kKdDrag[j] + blend * (kKdHold[j] - kKdDrag[j]);
            const double kd = (1.0 - w) * 1.2 + w * kd_active;
            const double raw_tau = w * (grav_scale * grav7[j] + blend * tau_bias[j]);
            const double tau = std::clamp(raw_tau, -kMaxTauNm[j], kMaxTauNm[j]);

            out7[j].q = (blend > 0.0) ? anchor[j] : q7[j];
            out7[j].kp = kp;
            out7[j].kd = kd;
            out7[j].tau = tau;
        }
    }
};

}  // namespace g1_hold
