// Auto-generated exact 3D analytical gravity torque model for Unitree H2 dual arms (14-DoF).
// Extracted from h2_o6_pilot/h2_model/h2_mujoco.xml (includes 0.616 kg wrist_yaw/hand links).
// Used by g1_bilateral_core.hpp to cancel H2 arm weight in free air so only TRUE contact torque reflects to G1.
#pragma once
#include <array>
#include <cmath>

namespace h2_grav {

struct V { double x, y, z; };
struct Q { double w, x, y, z; };

inline V operator+(V a, V b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V operator*(double s, V a) { return {s * a.x, s * a.y, s * a.z}; }
inline double dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V cross(V a, V b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline V qrot(Q q, V v) {
    V u{q.x, q.y, q.z};
    V t = 2.0 * cross(u, v);
    return v + q.w * t + cross(u, t);
}
inline V qrot_inv(Q q, V v) { return qrot({q.w, -q.x, -q.y, -q.z}, v); }

struct Link {
    int parent;  // -1 = torso_link
    V pos;
    Q rest;
    V axis;
    V com;
    double mass;
};

constexpr std::array<Link, 14> kLinks = {{
    {-1, {0.0030848, 0.11, 0.36008}, {0.990959139439, 0.134164018878, 0, 0}, {0, 1, 0}, {-0.0027817, 0.050393, -0.023914}, 1.1927},  // left_shoulder_pitch_link
    { 0, {-0.0032074, 0.059938, -0.039865}, {0.990959139439, -0.134164018878, 0, 0}, {1, 0, 0}, {-0.00126759, 0.00399799, -0.0665267}, 1.10983},  // left_shoulder_roll_link
    { 1, {-0.0025601, 0.0036752, -0.10421}, {1, 0, 0, 0}, {0, 0, 1}, {0.00265957, 0.0123454, -0.059622}, 0.352739},  // left_shoulder_yaw_link
    { 2, {0.016655, 0.02211, -0.12792}, {1, 0, 0, 0}, {0, 1, 0}, {0.0506767, -0.0216173, -0.00672238}, 1.70612},  // left_elbow_link
    { 3, {0.13119, -0.021497, -0.013769}, {1, 0, 0, 0}, {1, 0, 0}, {0.035915, -0.00154506, 0.00012879}, 0.77426},  // left_wrist_roll_link
    { 4, {0.037994, 0.031144, 0.00045104}, {1, 0, 0, 0}, {0, 1, 0}, {0.0651093, -0.0317607, 0.00235463}, 0.615258},  // left_wrist_pitch_link
    { 5, {0.069283, -0.031045, -0.0006247}, {1, 0, 0, 0}, {0, 0, 1}, {0.0800267, -0.00476807, 0.00340465}, 0.616082},  // left_wrist_yaw_link
    {-1, {0.0030848, -0.11, 0.36008}, {0.990959139439, -0.134164018878, 0, 0}, {0, 1, 0}, {-0.0027814, -0.050393, -0.023914}, 1.1927},  // right_shoulder_pitch_link
    { 7, {-0.0032074, -0.059938, -0.039865}, {0.990959139439, 0.134164018878, 0, 0}, {1, 0, 0}, {-0.00126782, -0.0039981, -0.0665261}, 1.10982},  // right_shoulder_roll_link
    { 8, {-0.0025601, -0.0036752, -0.10421}, {1, 0, 0, 0}, {0, 0, 1}, {0.00266059, -0.0123451, -0.0596234}, 0.352742},  // right_shoulder_yaw_link
    { 9, {0.016655, -0.02211, -0.12792}, {1, 0, 0, 0}, {0, 1, 0}, {0.0506784, 0.0216171, -0.00672338}, 1.70617},  // right_elbow_link
    {10, {0.13119, 0.021497, -0.013769}, {1, 0, 0, 0}, {1, 0, 0}, {0.0359137, 0.00155865, 0.00014187}, 0.774265},  // right_wrist_roll_link
    {11, {0.037994, -0.031144, 0.00045104}, {1, 0, 0, 0}, {0, 1, 0}, {0.0651131, 0.0317523, 0.00231986}, 0.615837},  // right_wrist_pitch_link
    {12, {0.069283, 0.031045, -0.0006247}, {1, 0, 0, 0}, {0, 0, 1}, {0.0800267, 0.00476817, 0.00340501}, 0.616082},  // right_wrist_yaw_link
}};

// Computes exact static gravity-compensation torque (Nm) for H2 arms [0..6]=L, [7..13]=R.
inline std::array<double, 14> gravity(const double* q14) {
    const V support{0.0, 0.0, 9.81};
    V up[14], moment[14];
    double mass[14];
    Q hinge[14];
    for (int i = 0; i < 14; ++i) {
        const auto& b = kLinks[i];
        const double qi = std::isfinite(q14[i]) ? q14[i] : 0.0;
        const V u = std::sin(0.5 * qi) * b.axis;
        hinge[i] = {std::cos(0.5 * qi), u.x, u.y, u.z};
        const V parent_up = (b.parent < 0) ? support : up[b.parent];
        up[i] = qrot_inv(hinge[i], qrot_inv(b.rest, parent_up));
        mass[i] = b.mass;
        moment[i] = b.mass * b.com;
    }
    std::array<double, 14> g{};
    for (int i = 13; i >= 0; --i) {
        const auto& b = kLinks[i];
        g[i] = dot(b.axis, cross(moment[i], up[i]));
        if (b.parent >= 0) {
            mass[b.parent] += mass[i];
            moment[b.parent] = moment[b.parent] + mass[i] * b.pos +
                               qrot(b.rest, qrot(hinge[i], moment[i]));
        }
    }
    return g;
}

}  // namespace h2_grav
