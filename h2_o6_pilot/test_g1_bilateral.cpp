// Unit tests for g1_bilateral_core.hpp (H2 50Hz -> G1 500Hz sensorless bilateral force feedback).
#include "g1_bilateral_core.hpp"
#include <arpa/inet.h>
#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

using namespace g1_bilat;

static H2FeedbackPacket make_base_pkt(uint32_t seq) {
    H2FeedbackPacket p{};
    p.magic = kPacketMagic;
    p.seq = seq;
    p.engaged = 1;
    p.weight = 1.0f;
    // Neutral FixStand-like H2 pose (well away from limits and hip), populated with exact free-air gravity equilibrium
    const double q0[14] = {
        0.28,  0.20, 0.0, 1.00, 0.0, 0.0, 0.0,
        0.28, -0.20, 0.0, 1.00, 0.0, 0.0, 0.0
    };
    const auto g_h2 = h2_grav::gravity(q0);
    for (int i = 0; i < 14; ++i) {
        p.q_meas[i] = static_cast<float>(q0[i]);
        p.q_cmd[i] = static_cast<float>(q0[i] + g_h2[i] / kH2ArmKp);  // exact free-air PD equilibrium
        p.tau_est[i] = static_cast<float>(g_h2[i]);                   // exact free-air gravity torque
    }
    return p;
}

int main() {
    // 1. Packet validation (magic, NaN, out-of-order seq)
    BilateralController c;
    auto p = make_base_pkt(1);
    p.magic = 0x12345678u;
    assert(!c.ingest(p, 0.0));
    p = make_base_pkt(1);
    p.q_meas[3] = NAN;
    assert(!c.ingest(p, 0.0));
    p = make_base_pkt(10);
    assert(c.ingest(p, 0.0));
    auto stale = make_base_pkt(9);
    assert(!c.ingest(stale, 0.02));  // reject out-of-order stale seq

    // 2. CRITICAL REGRESSION TEST: Arms spread WIDE OPEN (+45 deg sh_r, -35 deg sh_p) in FREE AIR
    //    H2's own gravity jumps to ~12 Nm & PD sag jumps to ~6 deg — MUST produce EXACT 0.00 Nm fake force on G1!
    c.reset();
    p = make_base_pkt(1);
    assert(c.ingest(p, 0.0));
    double dq_zero[14]{};
    BilateralOutput out{};
    const double q_wide[14] = {
        -0.60, +0.85, 0.0, 0.50, 0.0, 0.0, 0.0,
        -0.60, -0.85, 0.0, 0.50, 0.0, 0.0, 0.0
    };
    const auto g_wide = h2_grav::gravity(q_wide);
    assert(std::abs(g_wide[1]) > 8.0);  // confirm H2's real arm weight is huge (>8 Nm) when spread wide!
    for (int i = 0; i < 14; ++i) {
        p.q_meas[i] = static_cast<float>(q_wide[i]);
        p.q_cmd[i]  = static_cast<float>(q_wide[i] + g_wide[i] / kH2ArmKp);  // H2 sags ~6 deg under own weight
        p.tau_est[i] = static_cast<float>(g_wide[i]);                        // H2 holds ~12 Nm of own weight
    }
    for (int k = 1; k <= 120; ++k) {
        double t = k * 0.002;
        if (k % 10 == 0) {
            p.seq = 1 + k / 10;
            c.ingest(p, t);
        }
        out = c.step(t, 0.002, true, 1.0, dq_zero, 0.0, 0.0, true);
    }
    assert(out.active_weight == 1.0);
    assert(out.peak_abs_tau < 1e-4 && !out.contact_active);

    // 3. Contact reflection sign check: H2 blocked moving + (q_meas < q_cmd) -> negative pushback on G1
    p = make_base_pkt(20);
    p.q_cmd[3] += 0.25f;  // operator pushed G1 +14.3 deg, H2 blocked at wall
    assert(c.ingest(p, 0.25));
    for (int k = 1; k <= 60; ++k) {
        double t = 0.25 + k * 0.002;
        if (k % 10 == 0) { p.seq += 1; c.ingest(p, t); }
        out = c.step(t, 0.002, true, 1.0, dq_zero, 0.0, 0.0, true);
    }
    assert(out.contact_active);
    assert(out.tau_ext[3] < -2.0 && out.tau_fb[3] < -2.0);  // pushes G1 backward (-)

    // Opposite direction: H2 blocked moving - (q_meas > q_cmd) -> positive pushback on G1
    p.q_cmd[3] = p.q_meas[3] - 0.25f;
    for (int k = 1; k <= 80; ++k) {
        double t = 0.38 + k * 0.002;
        if (k % 10 == 0) { p.seq += 1; c.ingest(p, t); }
        out = c.step(t, 0.002, true, 1.0, dq_zero, 0.0, 0.0, true);
    }
    assert(out.tau_ext[3] > 2.0 && out.tau_fb[3] > 2.0);

    // 3b. Direct H2 residual motor-torque reflection (even with 0 contact error): +10 Nm ABOVE gravity -> negative pushback
    c.reset();
    p = make_base_pkt(1);
    c.ingest(p, 0.0);
    p.seq = 2;
    p.tau_est[3] += 10.0f;  // +10 Nm excess torque above H2 gravity against rigid obstacle
    c.ingest(p, 0.02);
    for (int k = 1; k <= 120; ++k) {
        double t = 0.02 + k * 0.002;
        if (k % 10 == 0) { p.seq += 1; c.ingest(p, t); }
        out = c.step(t, 0.002, true, 1.0, dq_zero, 0.0, 0.0, true);
    }
    assert(out.contact_active && out.tau_ext[3] < -1.5 && out.tau_fb[3] < -1.5);

    // 4. H2 joint soft-limit wall (left wrist pitch hi=0.576, margin=0.140 -> wall at 0.436)
    c.reset();
    p = make_base_pkt(1);
    p.q_meas[5] = 0.55f;
    {
        double q14[14];
        for (int i = 0; i < 14; ++i) q14[i] = double(p.q_meas[i]);
        auto g = h2_grav::gravity(q14);
        for (int i = 0; i < 14; ++i) {
            p.q_cmd[i] = static_cast<float>(q14[i] + g[i] / kH2ArmKp);
            p.tau_est[i] = static_cast<float>(g[i]);
        }
    }
    c.ingest(p, 0.0);
    for (int k = 1; k <= 120; ++k) {
        double t = k * 0.002;
        if (k % 10 == 0) { p.seq += 1; c.ingest(p, t); }
        out = c.step(t, 0.002, true, 1.0, dq_zero, 0.0, 0.0, true);
    }
    assert(out.limit_active && out.tau_lim[5] < -0.5 && out.tau_fb[5] < -0.5);

    // 5. H2 wrist/hip lateral clearance barrier (left sh_r inward < +3.5 deg while |sh_p| < 38 deg;
    //    also verify FixStand neutral +6.0 deg / -6.6 deg produces EXACT 0.00 Nm!)
    c.reset();
    p = make_base_pkt(1);
    p.q_meas[0] = 0.28f; p.q_meas[1] = static_cast<float>(6.0 * kDeg2Rad);
    p.q_meas[7] = 0.28f; p.q_meas[8] = static_cast<float>(-6.6 * kDeg2Rad);
    {
        double q14[14];
        for (int i = 0; i < 14; ++i) q14[i] = double(p.q_meas[i]);
        auto g = h2_grav::gravity(q14);
        for (int i = 0; i < 14; ++i) {
            p.q_cmd[i] = static_cast<float>(q14[i] + g[i] / kH2ArmKp);
            p.tau_est[i] = static_cast<float>(g[i]);
        }
    }
    c.ingest(p, 0.0);
    for (int k = 1; k <= 120; ++k) {
        double t = k * 0.002;
        if (k % 10 == 0) { p.seq += 1; c.ingest(p, t); }
        out = c.step(t, 0.002, true, 1.0, dq_zero, 0.0, 0.0, true);
    }
    assert(!out.col_active && out.peak_abs_tau < 1e-4);  // FixStand neutral MUST be 0.00 Nm!

    c.reset();
    p = make_base_pkt(1);
    p.q_meas[0] = 0.10f; p.q_meas[1] = -0.05f;
    p.q_meas[7] = 0.10f; p.q_meas[8] = +0.05f;
    {
        double q14[14];
        for (int i = 0; i < 14; ++i) q14[i] = double(p.q_meas[i]);
        auto g = h2_grav::gravity(q14);
        for (int i = 0; i < 14; ++i) {
            p.q_cmd[i] = static_cast<float>(q14[i] + g[i] / kH2ArmKp);
            p.tau_est[i] = static_cast<float>(g[i]);
        }
    }
    c.ingest(p, 0.0);
    for (int k = 1; k <= 120; ++k) {
        double t = k * 0.002;
        if (k % 10 == 0) { p.seq += 1; c.ingest(p, t); }
        out = c.step(t, 0.002, true, 1.0, dq_zero, 0.0, 0.0, true);
    }
    assert(out.col_active);
    assert(out.tau_col[1] > 1.5 && out.tau_fb[1] > 1.5);   // pushes LEFT outward (+)
    assert(out.tau_col[8] < -1.5 && out.tau_fb[8] < -1.5); // pushes RIGHT outward (-)

    // 6. Clutch-aware gating: when left arm auto-locks (blend=1.0), left tau_fb decays to 0 while right stays active!
    for (int k = 1; k <= 120; ++k) {
        double t = 0.25 + k * 0.002;
        if (k % 10 == 0) { p.seq += 1; c.ingest(p, t); }
        out = c.step(t, 0.002, true, 1.0, dq_zero, 1.0 /*left locked*/, 0.0 /*right dragging*/, true);
    }
    assert(std::abs(out.tau_fb[1]) < 0.02);
    assert(out.tau_fb[8] < -1.5);

    // 7. Passivity damping injection: strong damping on rebound (tau_fb * dq > 0) > approach damping
    //    Settle at a moderate non-saturated torque (~2 Nm) so neither branch saturates kMaxExtraKd
    p.q_meas[8] = -0.035f;  // ~2.5 deg inside -4.5 deg barrier -> ~2.0 Nm
    {
        double q14[14];
        for (int i = 0; i < 14; ++i) q14[i] = double(p.q_meas[i]);
        auto g = h2_grav::gravity(q14);
        for (int i = 0; i < 14; ++i) {
            p.q_cmd[i] = static_cast<float>(q14[i] + g[i] / kH2ArmKp);
            p.tau_est[i] = static_cast<float>(g[i]);
        }
    }
    for (int k = 1; k <= 80; ++k) {
        double t = 0.50 + k * 0.002;
        if (k % 10 == 0) { p.seq += 1; c.ingest(p, t); }
        c.step(t, 0.002, true, 1.0, dq_zero, 1.0, 0.0, true);
    }
    double dq_rebound[14]{};
    dq_rebound[8] = -0.3;  // moving in same (-) direction as tau_fb[8] -> rebounding!
    auto out_reb = c.step(0.662, 0.002, true, 1.0, dq_rebound, 1.0, 0.0, true);
    double dq_push[14]{};
    dq_push[8] = +0.3;     // operator pushing into wall (opposing tau_fb[8]) -> milder approach damping
    auto out_push = c.step(0.664, 0.002, true, 1.0, dq_push, 1.0, 0.0, true);
    assert(out_reb.kd_extra[8] > out_push.kd_extra[8] * 1.8 && out_reb.kd_extra[8] > 1.0);

    // 8. Hard torque clamp check under extreme penetration
    p.q_cmd[3] = p.q_meas[3] + 5.0f;
    p.seq += 1;
    c.ingest(p, 0.67);
    for (int k = 1; k <= 120; ++k) {
        double t = 0.67 + k * 0.002;
        if (k % 10 == 0) { p.seq += 1; c.ingest(p, t); }
        out = c.step(t, 0.002, true, 2.0, dq_zero, 0.0, 0.0, true);
        for (int j = 0; j < 14; ++j) {
            assert(std::abs(out.tau_fb[j]) <= kMaxFbTauNm[j % 7] + 1e-9);
        }
    }

    // 9. Watchdog timeout (120ms without packets) -> smooth decay to 0 Nm
    for (int k = 1; k <= 200; ++k) {
        double t = 0.92 + k * 0.002;  // no ingest() calls -> watchdog fires at +0.12s, fades over 0.15s
        out = c.step(t, 0.002, true, 1.0, dq_zero, 0.0, 0.0, true);
    }
    assert(!c.link_ok && out.active_weight == 0.0 && out.peak_abs_tau < 1e-3);

    // 10. Localhost UDP socket roundtrip check (184-byte binary struct)
    int rx = socket(AF_INET, SOCK_DGRAM, 0);
    int tx = socket(AF_INET, SOCK_DGRAM, 0);
    assert(rx >= 0 && tx >= 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;  // ephemeral port
    assert(bind(rx, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
    socklen_t alen = sizeof(addr);
    assert(getsockname(rx, reinterpret_cast<sockaddr*>(&addr), &alen) == 0);
    auto sent = make_base_pkt(42);
    sent.q_meas[3] = 1.234f;
    assert(sendto(tx, &sent, sizeof(sent), 0, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == sizeof(sent));
    H2FeedbackPacket recvd{};
    assert(recv(rx, &recvd, sizeof(recvd), 0) == sizeof(recvd));
    assert(recvd.magic == kPacketMagic && recvd.seq == 42 && std::abs(recvd.q_meas[3] - 1.234f) < 1e-6f);
    close(rx);
    close(tx);

    std::cout << "G1 BILATERAL HAPTIC + PASSIVITY + CLUTCH-GATE + UDP TESTS OK (10/10)\n";
    return 0;
}
