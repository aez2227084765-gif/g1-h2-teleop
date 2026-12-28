#include "g1_feedback_gate.hpp"
#include "g1_auto_candidate.hpp"
#include <cassert>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>

int main(){
    using Gate=g1_hold::FeedbackGate;
    using Result=Gate::Result;

    // 1. Existing startup / stale / rollback / zero-weight assertions
    Gate normal,off,stale,back,bad_time;
    for(int i=0;i<150;++i)assert(off.check(i*.002,2*i,0)==Result::waiting);
    assert(off.check(.3,300,0)==Result::stop);
    assert(off.check(.302,302,29)==Result::stop);
    assert(normal.check(0,10,29)==Result::waiting);
    for(int i=1;i<10;++i)assert(normal.check(.002*i,10+i,29)==Result::waiting);
    assert(normal.check(.020,20,28)==Result::waiting);
    for(int i=1;i<10;++i)assert(normal.check(.020+i*.002,20+i,29)==Result::waiting);
    assert(normal.check(.040,30,29)==Result::ready);
    assert(normal.check(.042,31,28)==Result::stop);
    for(int i=0;i<25;++i)assert(stale.check(i*.002,7,29)==Result::waiting);
    assert(stale.check(.052,7,29)==Result::stop);
    back.check(0,4,29);assert(back.check(.002,3,29)==Result::stop);
    // Non-finite or backward elapsed time must latch stop immediately
    assert(bad_time.check(0.0,1,29)==Result::waiting);
    assert(bad_time.check(NAN,2,29)==Result::stop);
    assert(bad_time.check(0.004,3,29)==Result::stop);
    Gate neg_dt;
    assert(neg_dt.check(0.010,1,29)==Result::waiting);
    assert(neg_dt.check(0.008,2,29)==Result::stop);
    assert(neg_dt.check(0.012,3,29)==Result::stop);

    double zero[7]={},g_unit[7]={1,2,3,4,5,6,7};
    g1_hold::ArmChannel arm0;arm0.init(zero);
    g1_hold::JointOut cmd0[7]{};
    arm0.step(zero,zero,zero,g_unit,.002,g1_hold::HoldMode::AUTO,1.,1.,0.,cmd0);
    for(auto& c:cmd0)assert(c.kp==0 && c.tau==0 && c.kd>0);

    // 2. Phase-level communication fault + recovery tests across HOLD / DRAG / RELOCK
    // Verifies: duplicate tick, feedback stall gap, brief jitter recovery, mode drop, tick rollback,
    // exact detection latency (ms), and zero unexpected re-energization after recovery.
    constexpr double kDt = 0.002;
    const double g[7] = {0.4, 1.2, 0.1, -0.8, 0.05, -0.05, 0.02};
    const char* phases[3] = {"HOLD", "DRAG", "RELOCK"};
    const char* faults[5] = {"dup_tick", "stall_60ms", "brief_30ms_ok", "mode_drop", "tick_rollback"};

    int scenarios_passed = 0;
    for(int p=0; p<3; ++p) {
        for(int f=0; f<5; ++f) {
            Gate gate;
            g1_hold::ArmChannel arm;
            double q[7]={0.1, 0.2, 0.0, 0.8, 0.0, 0.0, 0.0};
            double dq[7]{};
            double tau[7]={0.4, 1.2, 0.1, -0.8, 0.05, -0.05, 0.02};
            g1_hold::JointOut out[7]{};
            arm.init(q, tau);

            double elapsed = 0.0;
            uint32_t tick = 100;
            auto run_normal = [&](int steps) {
                for(int k=0; k<steps; ++k) {
                    auto res = gate.check(elapsed, tick, 29);
                    double w = (res == Result::ready) ? 1.0 : 0.0;
                    if(res == Result::stop) {
                        std::fill(out, out+7, g1_hold::JointOut{});
                    } else {
                        arm.step(q, dq, tau, g, kDt, g1_hold::HoldMode::AUTO, 1.0, 1.0, w, out);
                    }
                    elapsed += kDt;
                    tick += 2;
                }
            };

            // Arm gate + settle past kSettleGraceS (0.42s) -> clean HOLD phase
            run_normal(260);
            assert(gate.armed && arm.latched && arm.blend == 1.0);
            assert(out[3].kp > 70.0);

            if(p >= 1) {
                // Enter DRAG phase by pushing elbow
                tau[3] += 3.0;
                run_normal(2);
                tau[3] -= 3.0;
                dq[3] = 0.35;
                for(int k=0; k<60; ++k) {
                    q[3] += dq[3] * kDt;
                    run_normal(1);
                }
                assert(!arm.latched && arm.blend == 0.0 && out[3].kp == 0.0);
            }
            if(p == 2) {
                // Stop motion -> enter RELOCK phase (re-latched, stiffness ramping in 0 < blend < 1)
                dq[3] = 0.0;
                // Wait past cooldown + enter_hold_time until freshly re-latched
                for(int k=0; k<260 && !arm.latched; ++k) run_normal(1);
                run_normal(20); // ~40ms into 160ms latch ramp
                assert(arm.latched && arm.blend > 0.05 && arm.blend < 0.95 && out[3].kp > 1.0);
            }

            // Inject fault at t_fault
            const double t_fault = elapsed;
            const uint32_t frozen_tick = tick - 2; // last already-seen tick
            double detect_ms = -1.0;
            bool tripped = false;

            if(f == 0) {
                // Duplicate tick: tick stays at frozen_tick every 2ms until gate stops
                for(int k=0; k<60; ++k) {
                    auto res = gate.check(elapsed, frozen_tick, 29);
                    if(res == Result::stop) {
                        detect_ms = (elapsed - t_fault + kDt) * 1000.0; // time since last fresh tick
                        tripped = true;
                        break;
                    }
                    elapsed += kDt;
                }
                assert(tripped && detect_ms >= 50.0 && detect_ms <= 54.0);
            } else if(f == 1) {
                // Feedback stall gap: 60ms blackout with no tick advance
                elapsed += 0.060;
                auto res = gate.check(elapsed, frozen_tick, 29);
                assert(res == Result::stop);
                detect_ms = (elapsed - t_fault + kDt) * 1000.0;
                tripped = true;
            } else if(f == 2) {
                // Brief 30ms duplicate-tick burst (<50ms) then clean recovery: must stay ready!
                for(int k=0; k<15; ++k) {
                    assert(gate.check(elapsed, frozen_tick, 29) == Result::ready);
                    elapsed += kDt;
                }
                // Recover with fresh advancing ticks for 50 steps -> stays ready
                for(int k=0; k<50; ++k) {
                    assert(gate.check(elapsed, tick, 29) == Result::ready);
                    elapsed += kDt;
                    tick += 2;
                }
                // Verify a subsequent >50ms stall STILL trips cleanly
                const uint32_t f2 = tick - 2;
                const double t2 = elapsed;
                for(int k=0; k<60; ++k) {
                    if(gate.check(elapsed, f2, 29) == Result::stop) {
                        detect_ms = (elapsed - t2 + kDt) * 1000.0;
                        tripped = true;
                        break;
                    }
                    elapsed += kDt;
                }
                assert(tripped && detect_ms >= 50.0 && detect_ms <= 54.0);
            } else if(f == 3) {
                // Mode drop: only 28/29 motors in mode=1 -> immediate 0ms stop
                auto res = gate.check(elapsed, tick, 28);
                assert(res == Result::stop);
                detect_ms = 0.0;
                tripped = true;
                elapsed += kDt;
                tick += 2;
            } else if(f == 4) {
                // Tick rollback: tick goes backward -> immediate 0ms stop
                auto res = gate.check(elapsed, frozen_tick - 1, 29);
                assert(res == Result::stop);
                detect_ms = 0.0;
                tripped = true;
                elapsed += kDt;
                tick += 2;
            }

            // Recovery phase: 500 clean steps (1.0s) with advancing tick and count=29.
            // Gate MUST remain latched in stop, and gated outputs MUST stay zero (no unexpected re-energize).
            bool unexpected_reenergize = false;
            for(int k=0; k<500; ++k) {
                elapsed += kDt;
                tick += 2;
                auto res = gate.check(elapsed, tick, 29);
                if(res != Result::stop) unexpected_reenergize = true;
                g1_hold::JointOut gated[7]{};
                if(res == Result::ready) {
                    arm.step(q, dq, tau, g, kDt, g1_hold::HoldMode::AUTO, 1.0, 1.0, 1.0, gated);
                    unexpected_reenergize = true;
                }
                for(const auto& c: gated) {
                    if(c.kp != 0.0 || c.tau != 0.0) unexpected_reenergize = true;
                }
            }
            assert(!unexpected_reenergize);
            std::cout << "gate_phase " << std::left << std::setw(6) << phases[p]
                      << " " << std::setw(14) << faults[f]
                      << " detect_ms=" << std::fixed << std::setprecision(1) << detect_ms
                      << " latched_stop_500=OK re_energize=NO\n";
            ++scenarios_passed;
        }
    }

    std::cout << "gate and zero-weight outputs OK (" << scenarios_passed << " phase fault/recovery scenarios passed)\n";
}
