// Offline unit tests for fixed-hand G1 G1 gravity compensation + payload + no-self-release auto-hold.
#include <cassert>
#include <cmath>
#include <iostream>

#include "g1_auto_candidate.hpp"

int main() {
    using namespace g1_hold;

    // 1. Synthetic extra payload regression against stock wrist including fixed hand
    shadow::Pose pose{};
    pose[3 + 1] = 1.2;  // left shoulder roll abducted outward
    pose[3 + 3] = 0.8;
    auto stock = gravity_with_payload({1.0, 0.0, 0.0, 0.0}, pose);
    auto loaded = gravity_with_payload({1.0, 0.0, 0.0, 0.0}, pose, 0.72);
    assert(loaded[1] > stock[1] + 1.2);  // Extra mass significantly increases shoulder roll torque

    static_assert(kDefaultExtraKg==0.0);
    for (int i: {9,16}) assert(std::abs(shadow::links[i].mass-.254576)<1e-8);
    assert(stock==shadow::gravity({1,0,0,0},pose));
    assert(!wrist_in_bounds(1,-93.3*kDeg2Rad));
    assert(!wrist_in_bounds(1,-90.9*kDeg2Rad));
    assert(!wrist_in_bounds(2,91*kDeg2Rad));
    assert(wrist_in_bounds(0,-95*kDeg2Rad));
    assert(wrist_in_bounds(1,-80*kDeg2Rad));
    assert(!wrist_in_bounds(1,NAN));

    // Feedforward starts with stationary feedback, with no foot or leg input.
    ArmChannel startup;
    double zero[7]={};
    startup.init(zero,zero);
    JointOut cmd[7]{};
    for (int i=1;i<=400;++i) {
        double w=i/400.;
        startup.step(zero,zero,zero,stock.data(),.002,HoldMode::AUTO,1.,1.,w,cmd);
        assert(std::abs(cmd[1].tau-w*stock[1])<1e-9);
    }
    assert(startup.latched);
    for (int i=0;i<50;++i)
        startup.step(zero,zero,zero,stock.data(),.002,HoldMode::FLOAT,1.,1.,1.,cmd);
    for (int j=0;j<7;++j) {
        assert(cmd[j].kp==0);
        assert(std::abs(cmd[j].tau-stock[j])<1e-9);
    }

    // 2. CRITICAL REGRESSION TEST: When letting go of the arm, even if unmodeled weight causes
    //    a 5-deg static sag and 4.5 Nm steady holding torque, it MUST NEVER self-release!
    double q[7] = {0.1, 0.8, 0.0, 0.6, 0.0, 0.0, 0.0};
    double dq[7] = {0, 0, 0, 0, 0, 0, 0};
    double tau_est[7] = {0.5, 4.8, 0.2, -2.5, 0.0, 0.0, 0.0};
    ArmChannel arm;
    arm.init(q, tau_est);
    JointOut out[7]{};

    // Simulate hand letting go during 0.42s settle window: arm sags 5 deg and tau_est rises by +2.5 Nm
    for (int k = 0; k < 250; ++k) {  // 1.0 full second!
        if (k < 30) {
            q[1] -= (5.0 * kDeg2Rad) / 30.0;
            tau_est[1] = 7.3;  // heavy steady gravity load
        }
        arm.step(q, dq, tau_est, &loaded[0], 0.004, HoldMode::AUTO, 1.0, 1.0, 1.0, out);
    }
    // MUST STILL BE LATCHED WITH FULL STIFFNESS (95 Nm/rad) AND POSITIVE INTEGRAL BIAS!
    assert(arm.latched);
    assert(std::abs(out[1].kp - kKpHold[1]) < 1e-6);
    assert(arm.tau_bias[1] > 0.2);

    // 3. Now simulate human hand grabbing and pushing the elbow (+4.0 Nm external torque delta):
    //    MUST smoothly unlock into free DRAG (kp -> 0)!
    tau_est[3] += 4.0;
    for (int k = 0; k < 30; ++k) {
        arm.step(q, dq, tau_est, &loaded[0], 0.004, HoldMode::AUTO, 1.0, 1.0, 1.0, out);
    }
    assert(!arm.latched);
    assert(out[3].kp == 0.0);

    // 4. Drag to a new angle, then stop hand motion -> automatically re-latches and holds!
    dq[3] = 0.4;
    for (int k = 0; k < 80; ++k) {
        q[3] += dq[3] * 0.004;
        arm.step(q, dq, tau_est, &loaded[0], 0.004, HoldMode::AUTO, 1.0, 1.0, 1.0, out);
        assert(!arm.latched);
    }
    const double new_elbow = q[3];
    dq[3] = 0.0;
    for (int k = 0; k < 200; ++k) {
        arm.step(q, dq, tau_est, &loaded[0], 0.004, HoldMode::AUTO, 1.0, 1.0, 1.0, out);
    }
    assert(arm.latched);
    assert(std::abs(arm.anchor[3] - new_elbow) < 1e-9);
    assert(std::abs(out[3].kp - kKpHold[3]) < 1e-6);

    // 5. v3.4 live Candidate mode transitions: startup ramp -> FLOAT (0.85s) -> re-anchor AUTO -> LOCK -> fault latch
    Candidate live;
    live.enable_damped = true;
    live.enable_intent = false;
    double lq[7] = {0.1, 0.2, 0.0, 0.7, 0.0, 0.0, 0.0};
    double ldq[7]{};
    double ltau[7] = {0.2, 0.5, 0.0, -0.4, 0.0, 0.0, 0.0};
    JointOut lout[7]{};
    live.init(lq, ltau);
    // Startup ramp 0 -> 1 over 0.8s
    for (int i = 1; i <= 400; ++i) {
        live.step(lq, ldq, ltau, stock.data(), 0.002, HoldMode::AUTO, 1.0, 1.0, i / 400.0, lout);
        assert(live.fault == Candidate::OK && live.latched);
    }
    // Enter FLOAT (--float-test / SPACE): must not fault, kp reaches 0
    live.force_release();
    for (int i = 0; i < 425; ++i) {
        live.step(lq, ldq, ltau, stock.data(), 0.002, HoldMode::FLOAT, 1.0, 1.0, 1.0, lout);
        assert(live.fault == Candidate::OK && !live.latched);
    }
    assert(lout[3].kp == 0.0);
    // Re-anchor back to AUTO at current pose
    lq[3] += 0.15;
    live.force_latch(lq, ltau);
    for (int i = 0; i < 250; ++i) {
        live.step(lq, ldq, ltau, stock.data(), 0.002, HoldMode::AUTO, 1.0, 1.0, 1.0, lout);
        assert(live.fault == Candidate::OK && live.latched);
    }
    assert(std::abs(live.anchor[3] - lq[3]) < 1e-9 && std::abs(lout[3].kp - kKpHold[3]) < 1e-6);
    // Switch to LOCK and back to AUTO without faulting
    for (int i = 0; i < 100; ++i) {
        live.step(lq, ldq, ltau, stock.data(), 0.002, HoldMode::LOCK, 1.0, 1.0, 1.0, lout);
        assert(live.fault == Candidate::OK && live.latched);
    }
    assert(std::abs(lout[3].kp - kKpHold[3] * 1.25) < 1e-6);
    // Inject NaN -> must trip Invalid and stay latched even after valid inputs resume
    ltau[3] = NAN;
    live.step(lq, ldq, ltau, stock.data(), 0.002, HoldMode::AUTO, 1.0, 1.0, 1.0, lout);
    assert(live.fault == Candidate::Invalid && live.joint == 3 && !live.latched);
    ltau[3] = -0.4;
    for (int i = 0; i < 50; ++i) {
        live.step(lq, ldq, ltau, stock.data(), 0.002, HoldMode::AUTO, 1.0, 1.0, 1.0, lout);
        assert(live.fault == Candidate::Invalid && lout[3].kp == 0.0 && lout[3].tau == 0.0);
    }

    std::cout << "G1 GRAVITY + PAYLOAD + NO-SELF-RELEASE + V3.4 LIVE MODES TESTS OK\n";
    return 0;
}
