// Supervised single-joint micro-nudge closed-loop validator for Unitree H2 (runs on PC2).
// Default 'dry' mode NEVER creates a LowCmd publisher or calls EnableArmSDK.
// 'execute' mode checks single H2(mode=1) source, FSM==4 (FixStand), 0 external rt/arm_sdk,
// captures a 0.5 s stationary baseline across all 16 upper-body joints (15..30), then runs:
//   Phase 1 (2.0s): weight 0 -> 1 holding measured baseline (0 motion)
//   Phase 2 (1.5s): cosine smooth nudge on 1 target arm joint (1..10 deg, default -5 deg on left_elbow 18)
//   Phase 3 (1.0s): hold target
//   Phase 4 (1.5s): cosine smooth return to baseline
//   Phase 5 (2.0s): weight 1 -> 0 release + DisableArmSDK()
// Any fault or SIGINT freezes command at current measured pose and smoothly ramps weight -> 0 over 1.0s.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>

#include <dds/dds.h>
#include <unitree/dds_wrapper/common/crc.h>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/h2/loco/h2_loco_client.hpp>

using Clock = std::chrono::steady_clock;
using LowState = unitree_hg::msg::dds_::LowState_;
using LowCmd = unitree_hg::msg::dds_::LowCmd_;
using namespace std::chrono_literals;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg2Rad = kPi / 180.0;
constexpr double kRad2Deg = 180.0 / kPi;

constexpr char kArmSdkTopic[] = "rt/arm_sdk";
constexpr char kLowStateTopic[] = "rt/lowstate";
constexpr int kArmSdkWeightJoint = 31;
constexpr int kControlMs = 20;  // 50 Hz

constexpr double kMinDeltaDeg = 1.0;
constexpr double kMaxDeltaDeg = 60.0;
constexpr double kLimitMarginRad = 2.0 * kDeg2Rad;
constexpr double kMaxBaselineJitterRad = 3.0 * kDeg2Rad;

constexpr float kArmKp = 80.0f;
constexpr float kArmKd = 1.5f;
constexpr float kHeadKp = 30.0f;
constexpr float kHeadKd = 1.0f;

struct JointMeta {
    int idx;
    const char* name;
    double lo_rad;
    double hi_rad;
};

constexpr std::array<JointMeta, 16> kUpperJoints = {{
    {15, "left_shoulder_pitch",  -2.618,  1.833},
    {16, "left_shoulder_roll",   -0.517,  2.494},
    {17, "left_shoulder_yaw",    -2.618,  2.618},
    {18, "left_elbow",           -0.986,  3.071},
    {19, "left_wrist_roll",      -2.618,  2.618},
    {20, "left_wrist_pitch",     -0.576,  0.576},
    {21, "left_wrist_yaw",       -1.220,  1.220},
    {22, "right_shoulder_pitch", -2.618,  1.833},
    {23, "right_shoulder_roll",  -2.494,  0.517},
    {24, "right_shoulder_yaw",   -2.618,  2.618},
    {25, "right_elbow",          -0.986,  3.071},
    {26, "right_wrist_roll",     -2.618,  2.618},
    {27, "right_wrist_pitch",    -0.576,  0.576},
    {28, "right_wrist_yaw",      -1.220,  1.220},
    {29, "head_pitch",           -0.5236, 0.83775},
    {30, "head_yaw",             -1.7453, 1.7453},
}};

std::atomic<bool> g_stop_requested{false};
void handle_signal(int) { g_stop_requested.store(true); }

int find_upper_slot(int joint_idx) {
    for (int i = 0; i < 16; ++i) {
        if (kUpperJoints[i].idx == joint_idx) return i;
    }
    return -1;
}

double cosine_blend(double u) {
    u = std::clamp(u, 0.0, 1.0);
    return 0.5 * (1.0 - std::cos(kPi * u));
}

struct StateMonitor {
    dds::sub::DataReader<LowState>& reader;
    dds_instance_handle_t source = 0;
    bool has_source = false;
    bool source_fault = false;
    unsigned valid_frames = 0;
    unsigned bad_crc = 0;
    Clock::time_point last_valid{};
    LowState latest{};

    void drain() {
        auto batch = reader.take();
        const auto now = Clock::now();
        for (auto it = batch.begin(); it != batch.end(); ++it) {
            if (!it->info().valid()) continue;
            const auto handle = it->info().publication_handle().delegate().handle();
            const auto& msg = it->data();
            uint32_t calc_crc = crc32_core(
                const_cast<uint32_t*>(reinterpret_cast<const uint32_t*>(&msg)),
                (sizeof(LowState) >> 2) - 1);
            if (msg.crc() != calc_crc) {
                ++bad_crc;
                continue;
            }
            if (!has_source) {
                source = handle;
                has_source = true;
            } else if (source != handle) {
                source_fault = true;
            }
            if (int(msg.mode_machine()) != 1) {
                source_fault = true;
            }
            latest = msg;
            last_valid = now;
            ++valid_frames;
        }
    }

    bool fresh(std::chrono::milliseconds max_age) const {
        return has_source && !source_fault && valid_frames > 0 &&
               (Clock::now() - last_valid) <= max_age;
    }
};

void fill_command(LowCmd& cmd, const std::array<double, 16>& q_cmd, double weight) {
    for (int i = 0; i < 16; ++i) {
        const int j = kUpperJoints[i].idx;
        auto& m = cmd.motor_cmd().at(j);
        m.q(static_cast<float>(q_cmd[i]));
        m.dq(0.0f);
        m.tau(0.0f);
        if (j >= 29) {
            m.kp(kHeadKp);
            m.kd(kHeadKd);
        } else {
            m.kp(kArmKp);
            m.kd(kArmKd);
        }
    }
    cmd.motor_cmd().at(kArmSdkWeightJoint).q(static_cast<float>(std::clamp(weight, 0.0, 1.0)));
    cmd.crc() = crc32_core(reinterpret_cast<uint32_t*>(&cmd), (sizeof(LowCmd) >> 2) - 1);
}

void emit_row(int frame, int phase, int64_t t_us, double weight, int target_joint,
              double cmd_rad, double meas_rad, double dq_rad_s, double tau_est,
              double max_other_drift_deg, uint32_t max_flags, const std::string& abort_code) {
    const double err_deg = (meas_rad - cmd_rad) * kRad2Deg;
    std::cout << frame << ',' << phase << ',' << t_us << ','
              << std::fixed << std::setprecision(4) << weight << ','
              << target_joint << ','
              << std::setprecision(6) << cmd_rad << ',' << meas_rad << ','
              << std::setprecision(4) << dq_rad_s << ',' << tau_est << ','
              << std::setprecision(3) << err_deg << ',' << max_other_drift_deg << ','
              << max_flags << ',' << abort_code << '\n' << std::flush;
}

}  // namespace

int main(int argc, char** argv) try {
    if (argc != 5) {
        std::cerr << "Usage: h2_arm_nudge <iface> <dry|execute> <joint_15_28> <delta_deg>\n";
        return 2;
    }
    const std::string iface = argv[1];
    const std::string mode = argv[2];
    const int target_joint = std::stoi(argv[3]);
    const double delta_deg = std::stod(argv[4]);

    if (mode != "dry" && mode != "execute") {
        std::cerr << "ERROR: mode must be dry or execute\n";
        return 2;
    }
    if (target_joint < 15 || target_joint > 28) {
        std::cerr << "ERROR: target_joint must be an arm joint in 15..28\n";
        return 2;
    }
    if (!std::isfinite(delta_deg) || std::abs(delta_deg) < kMinDeltaDeg || std::abs(delta_deg) > kMaxDeltaDeg) {
        std::cerr << "ERROR: |delta_deg| must be in [1.0, 60.0]\n";
        return 2;
    }
    const int target_slot = find_upper_slot(target_joint);
    if (target_slot < 0 || target_slot >= 14) {
        std::cerr << "ERROR: invalid target slot\n";
        return 2;
    }
    const double delta_rad = delta_deg * kDeg2Rad;
    const bool is_execute = (mode == "execute");

    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);
    std::signal(SIGHUP, handle_signal);
    std::signal(SIGPIPE, handle_signal);

    auto* factory = unitree::robot::ChannelFactory::Instance();
    factory->Init(0, iface);

    // 1. Passive monitor on rt/arm_sdk BEFORE creating any publisher.
    std::atomic<unsigned> ext_arm_frames{0};
    auto arm_mon = factory->CreateRecvChannel<LowCmd>(
        kArmSdkTopic, [&](const void*) { ++ext_arm_frames; }, 0);
    (void)arm_mon;

    auto base_ch = factory->CreateRecvChannel<LowState>(kLowStateTopic, [](const void*) {}, 0);
    auto base = base_ch->GetReader()->GetNative();
    auto sub = base.subscriber();
    dds::topic::Topic<LowState> topic(sub.participant(), kLowStateTopic);
    auto qos = base.qos();
    qos << dds::core::policy::History::KeepLast(256);
    dds::sub::DataReader<LowState> reader(sub, topic, qos);
    StateMonitor mon{reader};

    // 2. Discover single H2 source and verify FSM == 4 (FixStand) via LocoClient.
    unitree::robot::h2::LocoClient loco;
    loco.SetTimeout(2.0f);
    loco.Init();

    int fsm_id = -1;
    bool rpc_ok = false;
    const auto disc_start = Clock::now();
    while (!g_stop_requested.load() && (Clock::now() - disc_start) < 12s) {
        mon.drain();
        if (mon.source_fault) {
            std::cerr << "ERROR: 检测到多路或非 H2(mode=1) 的 rt/lowstate 来源，拒绝执行。\n";
            return 4;
        }
        if (ext_arm_frames.load() != 0) {
            std::cerr << "ERROR: 检测到外部 rt/arm_sdk 正在发送控制帧，拒绝执行。\n";
            return 4;
        }
        if (mon.valid_frames >= 100 && (Clock::now() - disc_start) >= 1500ms) {
            int tmp = -1;
            if (loco.GetFsmId(tmp) == 0) {
                fsm_id = tmp;
                rpc_ok = true;
                break;
            }
        }
        std::this_thread::sleep_for(100ms);
    }

    if (!rpc_ok || !mon.fresh(200ms) || mon.bad_crc > 0) {
        std::cerr << "ERROR: 未能在 12 秒内确认单源 H2 状态与 LocoClient RPC 连通 (bad_crc="
                  << mon.bad_crc << ")。\n";
        return 3;
    }
    if (fsm_id != 4) {
        std::cerr << "ERROR: 当前 FSM=" << fsm_id
                  << "，单关节微动仅允许在 FSM 4 (FixStand) 下执行。\n";
        return 4;
    }
    if (ext_arm_frames.load() != 0) {
        std::cerr << "ERROR: 检测到外部 rt/arm_sdk 流量 (" << ext_arm_frames.load() << ")。\n";
        return 4;
    }

    // 3. Phase 0: 25-frame (0.5 s) stationary baseline capture (0 publish).
    std::cout << "frame,phase,t_us,weight,target_joint,cmd_rad,meas_rad,dq_rad_s,tau_est,err_deg,max_other_drift_deg,max_flags,abort_code\n"
              << std::flush;

    std::array<double, 16> q_min{}, q_max{}, q_sum{};
    q_min.fill(1e9);
    q_max.fill(-1e9);
    q_sum.fill(0.0);

    const auto run_start = Clock::now();
    int frame = 0;
    constexpr int kBaseFrames = 25;

    for (int k = 0; k < kBaseFrames; ++k) {
        auto tick = Clock::now();
        mon.drain();
        if (g_stop_requested.load() || !mon.fresh(150ms) || mon.bad_crc > 0 || ext_arm_frames.load() != 0) {
            std::cerr << "ERROR: 基线采样期间状态流异常或收到中止信号。\n";
            return 4;
        }
        uint32_t flags_or = 0;
        for (int i = 0; i < 16; ++i) {
            const auto& m = mon.latest.motor_state().at(kUpperJoints[i].idx);
            const double q = m.q();
            if (!std::isfinite(q) || !std::isfinite(m.dq()) || !std::isfinite(m.tau_est())) {
                std::cerr << "ERROR: 基线存在非有限数值。\n";
                return 4;
            }
            if (q < kUpperJoints[i].lo_rad || q > kUpperJoints[i].hi_rad) {
                std::cerr << "ERROR: 关节 " << kUpperJoints[i].name << " 当前角超限。\n";
                return 4;
            }
            flags_or |= m.motorstate();
            q_min[i] = std::min(q_min[i], q);
            q_max[i] = std::max(q_max[i], q);
            q_sum[i] += q;
        }
        if (flags_or != 0) {
            std::cerr << "ERROR: 基线期间检测到非零电机标志 flags=" << flags_or << "。\n";
            return 4;
        }
        const auto& tm = mon.latest.motor_state().at(target_joint);
        const auto t_us = std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - run_start).count();
        emit_row(frame++, 0, t_us, 0.0, target_joint, tm.q(), tm.q(), tm.dq(), tm.tau_est(), 0.0, flags_or, "NONE");
        std::this_thread::sleep_until(tick + std::chrono::milliseconds(kControlMs));
    }

    std::array<double, 16> q_base{};
    for (int i = 0; i < 16; ++i) {
        if ((q_max[i] - q_min[i]) > kMaxBaselineJitterRad) {
            std::cerr << "ERROR: 基线抖动过大 (" << kUpperJoints[i].name << " span="
                      << (q_max[i] - q_min[i]) * kRad2Deg << " deg > 1.0 deg)，拒绝执行。\n";
            return 4;
        }
        q_base[i] = q_sum[i] / kBaseFrames;
    }

    const double q_target = q_base[target_slot] + delta_rad;
    const auto& jm = kUpperJoints[target_slot];
    if (q_target < jm.lo_rad + kLimitMarginRad || q_target > jm.hi_rad - kLimitMarginRad) {
        std::cerr << "ERROR: 目标角度 " << q_target * kRad2Deg << " deg 过于接近限位 ["
                  << jm.lo_rad * kRad2Deg << ", " << jm.hi_rad * kRad2Deg << "] deg。\n";
        return 4;
    }

    std::cerr << "[PREFLIGHT OK] mode=" << mode << " fsm_id=" << fsm_id
              << " target=" << target_joint << "(" << jm.name << ")"
              << " base=" << std::fixed << std::setprecision(2) << q_base[target_slot] * kRad2Deg << "deg"
              << " goal=" << q_target * kRad2Deg << "deg"
              << " delta=" << std::showpos << delta_deg << std::noshowpos << "deg\n" << std::flush;

    if (!is_execute) {
        std::cerr << "[DRY-RUN COMPLETE] 0 LowCmd frames published, EnableArmSDK NOT called.\n";
        return 0;
    }

    // 4. Execute mode: enable ArmSDK and create publisher only after all pre-flight checks pass.
    int en_rc = loco.EnableArmSDK();
    if (en_rc != 0) {
        std::cerr << "ERROR: EnableArmSDK() failed rc=" << en_rc << "\n";
        return 5;
    }

    auto publisher = std::make_shared<unitree::robot::ChannelPublisher<LowCmd>>(kArmSdkTopic);
    publisher->InitChannel();
    LowCmd cmd{};
    std::array<double, 16> q_cmd = q_base;
    double cur_weight = 0.0;
    std::string abort_reason = "NONE";

    auto check_safety_and_measure = [&](int /*phase*/, double /*weight*/, double& max_other_deg, int& max_other_j, uint32_t& flags_or) -> bool {
        mon.drain();
        if (g_stop_requested.load()) {
            abort_reason = "SIGINT";
            return false;
        }
        if (!mon.fresh(500ms)) {
            abort_reason = "LOWSTATE_STALE";
            return false;
        }
        flags_or = 0;
        double max_other_rad = 0.0;
        max_other_j = -1;
        for (int i = 0; i < 16; ++i) {
            const auto& m = mon.latest.motor_state().at(kUpperJoints[i].idx);
            flags_or |= m.motorstate();
            if (i != target_slot && std::isfinite(m.q())) {
                const double d = std::abs(m.q() - q_base[i]);
                if (d > max_other_rad) {
                    max_other_rad = d;
                    max_other_j = kUpperJoints[i].idx;
                }
            }
        }
        max_other_deg = max_other_rad * kRad2Deg;
        return true;
    };

    int worst_other_joint = -1;
    double worst_other_deg = 0.0;

    auto run_phase = [&](int phase, int steps, auto step_fn) -> bool {
        for (int s = 1; s <= steps; ++s) {
            auto tick = Clock::now();
            const double u = static_cast<double>(s) / static_cast<double>(steps);
            step_fn(u);
            double max_other_deg = 0.0;
            int max_other_j = -1;
            uint32_t flags_or = 0;
            if (!check_safety_and_measure(phase, cur_weight, max_other_deg, max_other_j, flags_or)) {
                const auto& tm = mon.latest.motor_state().at(target_joint);
                const auto t_us = std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - run_start).count();
                emit_row(frame++, phase, t_us, cur_weight, target_joint, q_cmd[target_slot],
                         tm.q(), tm.dq(), tm.tau_est(), max_other_deg, flags_or, abort_reason);
                return false;
            }
            if (max_other_deg > worst_other_deg) {
                worst_other_deg = max_other_deg;
                worst_other_joint = max_other_j;
            }
            fill_command(cmd, q_cmd, cur_weight);
            publisher->Write(cmd);
            const auto& tm = mon.latest.motor_state().at(target_joint);
            const auto t_us = std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - run_start).count();
            emit_row(frame++, phase, t_us, cur_weight, target_joint, q_cmd[target_slot],
                     tm.q(), tm.dq(), tm.tau_est(), max_other_deg, flags_or, "NONE");
            std::this_thread::sleep_until(tick + std::chrono::milliseconds(kControlMs));
        }
        return true;
    };

    bool ok = true;
    // Phase 1: 1.0s smooth weight ramp 0 -> 1 holding baseline
    if (ok) ok = run_phase(1, 50, [&](double u) {
        q_cmd = q_base;
        cur_weight = cosine_blend(u);
    });
    // Phase 2: 2.0s cosine nudge on target joint only
    if (ok) ok = run_phase(2, 100, [&](double u) {
        q_cmd = q_base;
        q_cmd[target_slot] = q_base[target_slot] + delta_rad * cosine_blend(u);
        cur_weight = 1.0;
    });
    // Phase 3: 1.5s hold at target
    if (ok) ok = run_phase(3, 75, [&](double) {
        q_cmd = q_base;
        q_cmd[target_slot] = q_target;
        cur_weight = 1.0;
    });
    // Phase 4: 2.0s cosine return to baseline
    if (ok) ok = run_phase(4, 100, [&](double u) {
        q_cmd = q_base;
        q_cmd[target_slot] = q_base[target_slot] + delta_rad * (1.0 - cosine_blend(u));
        cur_weight = 1.0;
    });
    // Phase 5: 1.0s smooth weight ramp 1 -> 0 holding baseline
    if (ok) ok = run_phase(5, 50, [&](double u) {
        q_cmd = q_base;
        cur_weight = 1.0 - cosine_blend(u);
    });

    if (worst_other_joint >= 0) {
        const int slot = find_upper_slot(worst_other_joint);
        std::cerr << "[INFO] max_other_drift=" << std::fixed << std::setprecision(2)
                  << worst_other_deg << "deg on joint " << worst_other_joint
                  << "(" << (slot >= 0 ? kUpperJoints[slot].name : "?") << ")\n";
    }

    // Graceful ramp-out on abort (freeze at current measured pose so there is zero snapback)
    if (!ok) {
        std::cerr << "[ABORT] Triggered safe release due to: " << abort_reason << "\n" << std::flush;
        mon.drain();
        if (mon.valid_frames > 0) {
            for (int i = 0; i < 16; ++i) {
                const double qm = mon.latest.motor_state().at(kUpperJoints[i].idx).q();
                if (std::isfinite(qm)) q_cmd[i] = qm;
            }
        }
        const double w_start = cur_weight;
        constexpr int kAbortSteps = 50;  // 1.0 s smooth release
        for (int s = 1; s <= kAbortSteps; ++s) {
            auto tick = Clock::now();
            cur_weight = w_start * (1.0 - static_cast<double>(s) / kAbortSteps);
            fill_command(cmd, q_cmd, cur_weight);
            publisher->Write(cmd);
            mon.drain();
            const auto& tm = mon.latest.motor_state().at(target_joint);
            const auto t_us = std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - run_start).count();
            emit_row(frame++, 9, t_us, cur_weight, target_joint, q_cmd[target_slot],
                     tm.q(), tm.dq(), tm.tau_est(), 0.0, 0, abort_reason);
            std::this_thread::sleep_until(tick + std::chrono::milliseconds(kControlMs));
        }
    }

    // Final explicit weight=0 frames + DisableArmSDK()
    for (int s = 0; s < 5; ++s) {
        fill_command(cmd, q_cmd, 0.0);
        publisher->Write(cmd);
        std::this_thread::sleep_for(std::chrono::milliseconds(kControlMs));
    }
    int dis_rc = loco.DisableArmSDK();
    std::cerr << "[RELEASED] weight=0.0 DisableArmSDK rc=" << dis_rc
              << (ok ? " RESULT=OK\n" : (" RESULT=ABORT(" + abort_reason + ")\n"));
    return ok ? 0 : 6;
} catch (const std::exception& e) {
    std::cerr << "h2_arm_nudge error: " << e.what() << "\n";
    return 1;
}
