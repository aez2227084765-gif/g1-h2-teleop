// Real-time 50 Hz G1 -> H2 dual-arm teleoperation daemon (runs on PC2).
// 'dry' mode NEVER creates a LowCmd publisher or calls EnableArmSDK.
// 'execute' mode checks single H2(mode=1), FSM==4 (FixStand), 0 external rt/arm_sdk,
// captures 16-joint upper-body baseline (head 29..30 locked at baseline),
// ramps slot-31 weight 0 -> 1 over 1.0s, tracks latest stdin "CMD q0..q13" at 50 Hz
// with URDF joint-limit clamping and per-frame slew limiting, and on STOP / EOF / signal /
// 1.5s watchdog timeout smoothly ramps weight -> 0 over 1.0s and calls DisableArmSDK().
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
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>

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
constexpr char kArmSdkTopic[] = "rt/arm_sdk";
constexpr char kLowStateTopic[] = "rt/lowstate";
constexpr int kArmSdkWeightJoint = 31;
constexpr int kControlMs = 20;  // 50 Hz
constexpr double kControlDt = 0.02;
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

void fill_command(LowCmd& cmd, const std::array<double, 16>& q_cmd,
                  double weight, float arm_kp, float arm_kd) {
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
            m.kp(arm_kp);
            m.kd(arm_kd);
        }
    }
    cmd.motor_cmd().at(kArmSdkWeightJoint).q(static_cast<float>(std::clamp(weight, 0.0, 1.0)));
    cmd.crc() = crc32_core(reinterpret_cast<uint32_t*>(&cmd), (sizeof(LowCmd) >> 2) - 1);
}

void emit_state(int frame, int64_t t_us, double weight,
                const LowState& st, const std::array<double, 16>& q_cmd) {
    std::ostringstream os;
    os << "STATE " << frame << ' ' << t_us << ' '
       << std::fixed << std::setprecision(4) << weight << std::setprecision(6);
    for (int i = 0; i < 14; ++i) {
        os << ' ' << st.motor_state().at(kUpperJoints[i].idx).q();
    }
    for (int i = 0; i < 14; ++i) {
        os << ' ' << q_cmd[i];
    }
    for (int i = 0; i < 14; ++i) {
        os << ' ' << st.motor_state().at(kUpperJoints[i].idx).tau_est();
    }
    os << '\n';
    std::cout << os.str() << std::flush;
}

}  // namespace

int main(int argc, char** argv) try {
    if (argc < 3 || argc > 6) {
        std::cerr << "Usage: h2_arm_teleop <iface> <dry|execute> [kp=110] [kd=2.2] [max_vel=2.5]\n";
        return 2;
    }
    const std::string iface = argv[1];
    const std::string mode = argv[2];
    const float arm_kp = (argc >= 4) ? std::stof(argv[3]) : 110.0f;
    const float arm_kd = (argc >= 5) ? std::stof(argv[4]) : 2.2f;
    const double max_vel = (argc >= 6) ? std::stod(argv[5]) : 2.5;

    if (mode != "dry" && mode != "execute") {
        std::cerr << "ERROR: mode must be dry or execute\n";
        return 2;
    }
    if (!std::isfinite(arm_kp) || arm_kp < 20.0f || arm_kp > 200.0f ||
        !std::isfinite(arm_kd) || arm_kd < 0.5f || arm_kd > 8.0f ||
        !std::isfinite(max_vel) || max_vel < 0.2 || max_vel > 6.0) {
        std::cerr << "ERROR: kp/kd/max_vel out of range\n";
        return 2;
    }
    const bool is_execute = (mode == "execute");
    const double max_step_rad = max_vel * kControlDt;

    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);
    std::signal(SIGHUP, handle_signal);
    std::signal(SIGPIPE, handle_signal);

    auto* factory = unitree::robot::ChannelFactory::Instance();
    factory->Init(0, iface);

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

    unitree::robot::h2::LocoClient loco;
    loco.SetTimeout(2.0f);
    loco.Init();

    int fsm_id = -1;
    bool rpc_ok = false;
    const auto disc_start = Clock::now();
    while (!g_stop_requested.load() && (Clock::now() - disc_start) < 12s) {
        mon.drain();
        if (mon.source_fault) {
            std::cerr << "ERROR: 检测到多路或非 H2(mode=1) 的 rt/lowstate 来源。\n";
            return 4;
        }
        if (ext_arm_frames.load() != 0) {
            std::cerr << "ERROR: 检测到外部 rt/arm_sdk 占用。\n";
            return 4;
        }
        if (mon.valid_frames >= 80 && (Clock::now() - disc_start) >= 1000ms) {
            int tmp = -1;
            if (loco.GetFsmId(tmp) == 0) {
                fsm_id = tmp;
                rpc_ok = true;
                break;
            }
        }
        std::this_thread::sleep_for(100ms);
    }

    if (!rpc_ok || !mon.fresh(200ms)) {
        std::cerr << "ERROR: H2 状态或 LocoClient RPC 未就绪。\n";
        return 3;
    }
    if (fsm_id != 4) {
        std::cerr << "ERROR: 当前 FSM=" << fsm_id << "，遥操作需在 FSM 4 (FixStand) 下运行。\n";
        return 4;
    }

    // Capture 0.3s (15-frame) upper-body baseline (arms 15..28 + head 29..30)
    std::array<double, 16> q_base{};
    constexpr int kBaseFrames = 15;
    for (int k = 0; k < kBaseFrames; ++k) {
        auto tick = Clock::now();
        mon.drain();
        if (g_stop_requested.load() || !mon.fresh(200ms)) {
            std::cerr << "ERROR: 基线捕获失败。\n";
            return 4;
        }
        for (int i = 0; i < 16; ++i) {
            const double q = mon.latest.motor_state().at(kUpperJoints[i].idx).q();
            if (!std::isfinite(q)) {
                std::cerr << "ERROR: 非有限关节角。\n";
                return 4;
            }
            q_base[i] += q;
        }
        std::this_thread::sleep_until(tick + std::chrono::milliseconds(kControlMs));
    }
    for (int i = 0; i < 16; ++i) {
        q_base[i] /= kBaseFrames;
    }

    // Handshake: report H2 initial 14 arm joint positions to local controller
    {
        std::ostringstream os;
        os << "READY" << std::fixed << std::setprecision(6);
        for (int i = 0; i < 14; ++i) os << ' ' << q_base[i];
        os << '\n';
        std::cout << os.str() << std::flush;
    }

    LowCmd cmd{};
    std::array<double, 16> q_goal = q_base;
    std::array<double, 16> q_cmd = q_base;
    double cur_weight = 0.0;
    const auto run_start = Clock::now();
    int frame = 0;

    std::string in_buf;
    bool stop_cmd = false;
    bool eof_seen = false;
    bool got_first_cmd = false;
    auto last_rx = Clock::now();

    auto drain_stdin = [&]() {
        char chunk[4096];
        for (;;) {
            pollfd pfd{STDIN_FILENO, POLLIN, 0};
            if (poll(&pfd, 1, 0) <= 0) break;
            ssize_t n = read(STDIN_FILENO, chunk, sizeof(chunk));
            if (n == 0) {
                eof_seen = true;
                break;
            }
            if (n < 0) break;
            in_buf.append(chunk, static_cast<size_t>(n));
            if (in_buf.size() > 65536) {
                // Keep only tail if flooded
                auto pos = in_buf.rfind('\n');
                in_buf = (pos != std::string::npos) ? in_buf.substr(pos + 1) : "";
            }
        }
        size_t nl;
        while ((nl = in_buf.find('\n')) != std::string::npos) {
            std::string line = in_buf.substr(0, nl);
            in_buf.erase(0, nl + 1);
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (line.empty()) continue;
            last_rx = Clock::now();
            if (line == "STOP") {
                stop_cmd = true;
            } else if (line == "HB") {
                got_first_cmd = true;
            } else if (line.rfind("CMD ", 0) == 0) {
                std::istringstream is(line.substr(4));
                std::array<double, 14> parsed{};
                bool valid = true;
                for (int i = 0; i < 14; ++i) {
                    if (!(is >> parsed[i]) || !std::isfinite(parsed[i])) {
                        valid = false;
                        break;
                    }
                }
                if (valid) {
                    got_first_cmd = true;
                    for (int i = 0; i < 14; ++i) {
                        q_goal[i] = std::clamp(parsed[i], kUpperJoints[i].lo_rad, kUpperJoints[i].hi_rad);
                    }
                }
            }
        }
    };

    // Wait up to 20s for local controller to confirm G1 is ready and send first CMD before enabling ArmSDK
    const auto wait_start = Clock::now();
    while (!g_stop_requested.load() && !got_first_cmd && !stop_cmd && !eof_seen &&
           (Clock::now() - wait_start) < 20s) {
        mon.drain();
        drain_stdin();
        if (!mon.fresh(500ms)) {
            std::cerr << "ERROR: 等待握手期间 H2 rt/lowstate 超时。\n";
            return 4;
        }
        std::this_thread::sleep_for(10ms);
    }
    if (!got_first_cmd || stop_cmd || eof_seen || g_stop_requested.load()) {
        std::cerr << "[TELEOP CANCELED] 未收到主机首帧 CMD（不启用 ArmSDK）。\n";
        std::cout << "DONE HANDSHAKE_TIMEOUT\n" << std::flush;
        return 0;
    }

    std::shared_ptr<unitree::robot::ChannelPublisher<LowCmd>> publisher;
    if (is_execute) {
        int en_rc = loco.EnableArmSDK();
        if (en_rc != 0) {
            std::cerr << "ERROR: EnableArmSDK failed rc=" << en_rc << "\n";
            return 5;
        }
        publisher = std::make_shared<unitree::robot::ChannelPublisher<LowCmd>>(kArmSdkTopic);
        publisher->InitChannel();
    }

    // 1.0s smooth weight ramp-in (0 -> 1) holding q_base while keeping stdin drained
    constexpr int kRampInSteps = 50;
    for (int s = 1; s <= kRampInSteps && !g_stop_requested.load() && !stop_cmd && !eof_seen; ++s) {
        auto tick = Clock::now();
        mon.drain();
        drain_stdin();
        cur_weight = is_execute ? cosine_blend(static_cast<double>(s) / kRampInSteps) : 0.0;
        if (is_execute) {
            fill_command(cmd, q_cmd, cur_weight, arm_kp, arm_kd);
            publisher->Write(cmd);
        }
        const auto t_us = std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - run_start).count();
        emit_state(frame++, t_us, cur_weight, mon.latest, q_cmd);
        std::this_thread::sleep_until(tick + std::chrono::milliseconds(kControlMs));
    }

    // Main 50 Hz teleoperation loop
    last_rx = Clock::now();

    std::string exit_reason = "STOP";
    while (!g_stop_requested.load()) {
        auto tick = Clock::now();
        mon.drain();
        drain_stdin();

        if (stop_cmd) {
            exit_reason = "STOP";
            break;
        }
        if (eof_seen) {
            exit_reason = "EOF";
            break;
        }
        if ((Clock::now() - last_rx) > 1500ms) {
            exit_reason = "WATCHDOG_1500MS";
            break;
        }
        if (!mon.fresh(500ms)) {
            exit_reason = "LOWSTATE_TIMEOUT";
            break;
        }

        // Apply per-frame slew limit to arms; keep head locked at baseline
        for (int i = 0; i < 14; ++i) {
            double step = std::clamp(q_goal[i] - q_cmd[i], -max_step_rad, max_step_rad);
            q_cmd[i] = std::clamp(q_cmd[i] + step, kUpperJoints[i].lo_rad, kUpperJoints[i].hi_rad);
        }
        q_cmd[14] = q_base[14];
        q_cmd[15] = q_base[15];

        if (is_execute) {
            cur_weight = 1.0;
            fill_command(cmd, q_cmd, cur_weight, arm_kp, arm_kd);
            publisher->Write(cmd);
        }
        const auto t_us = std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - run_start).count();
        emit_state(frame++, t_us, cur_weight, mon.latest, q_cmd);
        std::this_thread::sleep_until(tick + std::chrono::milliseconds(kControlMs));
    }

    if (g_stop_requested.load()) exit_reason = "SIGNAL";

    // Smooth 1.0s weight ramp-out (cur_weight -> 0.0) holding current command
    if (is_execute) {
        const double w_start = cur_weight;
        constexpr int kRampOutSteps = 50;
        for (int s = 1; s <= kRampOutSteps; ++s) {
            auto tick = Clock::now();
            cur_weight = w_start * (1.0 - cosine_blend(static_cast<double>(s) / kRampOutSteps));
            fill_command(cmd, q_cmd, cur_weight, arm_kp, arm_kd);
            publisher->Write(cmd);
            std::this_thread::sleep_until(tick + std::chrono::milliseconds(kControlMs));
        }
        for (int s = 0; s < 5; ++s) {
            fill_command(cmd, q_cmd, 0.0, arm_kp, arm_kd);
            publisher->Write(cmd);
            std::this_thread::sleep_for(std::chrono::milliseconds(kControlMs));
        }
        int dis_rc = loco.DisableArmSDK();
        std::cerr << "[TELEOP RELEASED] reason=" << exit_reason
                  << " DisableArmSDK rc=" << dis_rc << "\n";
    } else {
        std::cerr << "[DRY-RUN DONE] reason=" << exit_reason << " (0 LowCmd frames)\n";
    }
    std::cout << "DONE " << exit_reason << '\n' << std::flush;
    return 0;
} catch (const std::exception& e) {
    std::cerr << "h2_arm_teleop error: " << e.what() << "\n";
    return 1;
}
