// Supervised interactive FSM & emergency-damp console for Unitree H2 (runs on PC2).
// Creates NO LowCmd publisher. Strictly safelists safe standing/damping FSMs:
//   1 = Passive (Damp, instant single-key SPACE / d)
//   4 = FixStand (requires current FSM == 1 and explicit "YES" confirmation)
//   0 = Invalid / ZeroTorque (requires explicit "ZERO" confirmation)
// Never exposes walking/mimic FSMs (e.g. 601/701/703).
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <iomanip>
#include <iostream>
#include <map>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include <dds/dds.h>
#include <unitree/dds_wrapper/common/crc.h>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/h2/loco/h2_loco_client.hpp>

using Clock = std::chrono::steady_clock;
using LowState = unitree_hg::msg::dds_::LowState_;
using LowCmd = unitree_hg::msg::dds_::LowCmd_;
using namespace std::chrono_literals;

namespace {

constexpr double kRad2Deg = 180.0 / 3.14159265358979323846;

std::atomic<bool> g_quit{false};
void handle_sig(int) { g_quit.store(true); }

struct TermGuard {
    bool active = false;
    termios orig{};
    TermGuard() {
        if (isatty(STDIN_FILENO) && tcgetattr(STDIN_FILENO, &orig) == 0) {
            active = true;
        }
    }
    void set_raw() {
        if (!active) return;
        termios raw = orig;
        raw.c_lflag &= ~(ICANON | ECHO);
        raw.c_cc[VMIN] = 0;
        raw.c_cc[VTIME] = 0;
        tcsetattr(STDIN_FILENO, TCSANOW, &raw);
    }
    void set_cooked() {
        if (!active) return;
        tcsetattr(STDIN_FILENO, TCSANOW, &orig);
    }
    ~TermGuard() { set_cooked(); }
};

std::string fsm_label(int id, const std::map<int, std::string>& names) {
    auto it = names.find(id);
    if (it != names.end() && !it->second.empty()) {
        return std::to_string(id) + ":" + it->second;
    }
    switch (id) {
        case 0: return "0:Invalid";
        case 1: return "1:Passive";
        case 2: return "2:Protection";
        case 3: return "3:Sit";
        case 4: return "4:FixStand";
        case 703: return "703:PhaseWalk";
        default: return std::to_string(id);
    }
}

struct BusMonitor {
    dds::sub::DataReader<LowState>& reader;
    std::atomic<unsigned>& arm_sdk_frames;
    dds_instance_handle_t source = 0;
    bool has_source = false;
    bool multi_source = false;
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
                multi_source = true;
            }
            if (int(msg.mode_machine()) != 1) {
                multi_source = true;
            }
            latest = msg;
            last_valid = now;
            ++valid_frames;
        }
    }

    bool healthy() const {
        if (!has_source || multi_source || valid_frames == 0) return false;
        return (Clock::now() - last_valid) < 500ms;
    }
};

bool prompt_confirm(TermGuard& term, const std::string& expected, const std::string& prompt) {
    term.set_cooked();
    std::cout << "\n" << prompt << std::flush;
    std::string line;
    bool ok = static_cast<bool>(std::getline(std::cin, line));
    while (!line.empty() && (line.back() == '\r' || line.back() == '\n' || line.back() == ' ')) {
        line.pop_back();
    }
    term.set_raw();
    return ok && line == expected;
}

void print_status(unitree::robot::h2::LocoClient& loco,
                  BusMonitor& bus,
                  const std::map<int, std::string>& names,
                  int& out_fsm_id) {
    bus.drain();
    int fsm_id = -1, fsm_mode = -1;
    bool arm_sdk = false;
    int r1 = loco.GetFsmId(fsm_id);
    int r2 = loco.GetFsmMode(fsm_mode);
    int r3 = loco.GetArmSdkStatus(arm_sdk);
    if (r1 == 0) out_fsm_id = fsm_id;

    std::cout << "\n------------------------------------------------------------\n";
    std::cout << "[状态] FSM=" << (r1 == 0 ? fsm_label(fsm_id, names) : "UNKNOWN(rc=" + std::to_string(r1) + ")")
              << " | fsm_mode=" << (r2 == 0 ? std::to_string(fsm_mode) : "?")
              << " | arm_sdk=" << (r3 == 0 ? (arm_sdk ? "true" : "false") : "?")
              << " | ext_arm_frames=" << bus.arm_sdk_frames.load() << "\n";
    if (bus.healthy()) {
        auto deg = [&](int j) { return bus.latest.motor_state().at(j).q() * kRad2Deg; };
        std::cout << std::fixed << std::setprecision(1)
                  << "  左臂(deg): sh_p=" << deg(15) << " sh_r=" << deg(16)
                  << " sh_y=" << deg(17) << " elbow=" << deg(18) << "\n"
                  << "  右臂(deg): sh_p=" << deg(22) << " sh_r=" << deg(23)
                  << " sh_y=" << deg(24) << " elbow=" << deg(25) << "\n"
                  << "  腰部(deg): yaw=" << deg(12) << " roll=" << deg(13) << " pitch=" << deg(14) << "\n";
    } else {
        std::cout << "  [警告] rt/lowstate 异常 (healthy=false, multi=" << bus.multi_source
                  << ", bad_crc=" << bus.bad_crc << ")\n";
    }
    std::cout << "按键: [空格/d]=立即阻尼(FSM 1)  [1]=Passive  [4]=FixStand(固定站立)  [0]=ZeroTorque  [r]=刷新  [q]=退出控制台(保持当前FSM)\n"
              << std::flush;
}

}  // namespace

int main(int argc, char** argv) try {
    if (argc != 2) {
        std::cerr << "Usage: h2_fsm_console <pc2_internal_iface>\n";
        return 2;
    }
    if (!isatty(STDIN_FILENO)) {
        std::cerr << "ERROR: h2_fsm_console 必须在交互式终端运行。\n";
        return 2;
    }

    std::signal(SIGINT, handle_sig);
    std::signal(SIGTERM, handle_sig);

    const std::string iface = argv[1];
    auto* factory = unitree::robot::ChannelFactory::Instance();
    factory->Init(0, iface);

    std::atomic<unsigned> arm_sdk_frames{0};
    auto arm_mon = factory->CreateRecvChannel<LowCmd>(
        "rt/arm_sdk", [&](const void*) { ++arm_sdk_frames; }, 0);
    (void)arm_mon;

    auto base_ch = factory->CreateRecvChannel<LowState>("rt/lowstate", [](const void*) {}, 0);
    auto base = base_ch->GetReader()->GetNative();
    auto sub = base.subscriber();
    dds::topic::Topic<LowState> topic(sub.participant(), "rt/lowstate");
    auto qos = base.qos();
    qos << dds::core::policy::History::KeepLast(256);
    dds::sub::DataReader<LowState> reader(sub, topic, qos);

    BusMonitor bus{reader, arm_sdk_frames};

    std::cout << "== H2 终端 FSM 切换与软件阻尼急停台 (" << iface << ") ==\n"
              << "正在检查单源 rt/lowstate 并连接 LocoClient RPC..." << std::endl;

    unitree::robot::h2::LocoClient loco;
    loco.SetTimeout(2.0f);
    loco.Init();

    int cur_fsm = -1;
    bool rpc_ready = false;
    const auto start = Clock::now();
    while (!g_quit.load() && (Clock::now() - start) < 15s) {
        bus.drain();
        if (bus.multi_source) {
            std::cerr << "ERROR: 检测到多路或非 H2(mode=1) 的 rt/lowstate 来源，拒绝启动控制。\n";
            return 4;
        }
        if (bus.valid_frames >= 100) {
            int tmp = -1;
            if (loco.GetFsmId(tmp) == 0) {
                cur_fsm = tmp;
                rpc_ready = true;
                break;
            }
        }
        std::this_thread::sleep_for(200ms);
    }

    if (!rpc_ready || !bus.healthy()) {
        std::cerr << "ERROR: 未能在 15 秒内确认单源 H2 状态与 LocoClient RPC 连通。\n";
        return 3;
    }

    std::map<int, std::string> names;
    {
        std::vector<int> ids;
        std::vector<std::string> nm;
        if (loco.GetAvailableFsmIds(ids, nm) == 0) {
            for (size_t i = 0; i < ids.size() && i < nm.size(); ++i) {
                names[ids[i]] = nm[i];
            }
        }
    }

    TermGuard term;
    term.set_raw();
    print_status(loco, bus, names, cur_fsm);

    while (!g_quit.load()) {
        bus.drain();
        pollfd pfd{STDIN_FILENO, POLLIN, 0};
        int pr = poll(&pfd, 1, 100);
        if (pr <= 0) continue;

        char ch = 0;
        if (read(STDIN_FILENO, &ch, 1) != 1) break;

        if (ch == ' ' || ch == 'd' || ch == 'D') {
            int rc = loco.Damp();
            std::cout << "\n[紧急阻尼] 已发送 Damp (FSM 1: Passive), rc=" << rc << std::endl;
            std::this_thread::sleep_for(400ms);
            print_status(loco, bus, names, cur_fsm);
        } else if (ch == '1') {
            int rc = loco.Damp();
            std::cout << "\n[切换] 已发送 SetFsmId(1: Passive), rc=" << rc << std::endl;
            std::this_thread::sleep_for(500ms);
            print_status(loco, bus, names, cur_fsm);
        } else if (ch == '4') {
            bus.drain();
            int tmp = -1;
            int r1 = loco.GetFsmId(tmp);
            if (r1 == 0) cur_fsm = tmp;
            if (!bus.healthy() || bus.arm_sdk_frames.load() != 0) {
                std::cout << "\n[拒绝] 状态流异常或存在外部 rt/arm_sdk 流量 (ext="
                          << bus.arm_sdk_frames.load() << ")，禁止切换 FixStand。\n" << std::flush;
                continue;
            }
            if (cur_fsm == 4) {
                std::cout << "\n[提示] H2 当前已在 FSM 4 (FixStand)。\n" << std::flush;
                continue;
            }
            if (cur_fsm != 1) {
                std::cout << "\n[拦截] 当前 FSM=" << fsm_label(cur_fsm, names)
                          << "。为安全起见，请先按 [1] 进入 1:Passive（阻尼）并确认平稳后，再按 [4] 切入 FixStand。\n"
                          << std::flush;
                continue;
            }
            bool confirmed = prompt_confirm(
                term, "YES",
                "[警告] 即将从 1:Passive 切换至 4:FixStand（固定站立，全身电机将上力进入站姿）。\n"
                "请确认：1) 保护吊架稳固、四周及双臂/腕部相机无阻挡；2) 切入后随时可按 [空格] 立即回阻尼。\n"
                "确认切换请输入大写 YES 后回车（其他任意输入取消）: ");
            if (!confirmed) {
                std::cout << "[已取消] 未发送 FixStand。\n" << std::flush;
                print_status(loco, bus, names, cur_fsm);
                continue;
            }
            int rc = loco.StandUp();
            std::cout << "[切换] 已发送 StandUp -> SetFsmId(4: FixStand), rc=" << rc
                      << "（接下来 4 秒监测过渡，期间随时按 [空格] 立即阻尼）\n" << std::flush;
            const auto t0 = Clock::now();
            auto next_poll = t0 + 500ms;
            while (!g_quit.load() && (Clock::now() - t0) < 4s) {
                bus.drain();
                pollfd epfd{STDIN_FILENO, POLLIN, 0};
                if (poll(&epfd, 1, 50) > 0) {
                    char ech = 0;
                    if (read(STDIN_FILENO, &ech, 1) == 1 && (ech == ' ' || ech == 'd' || ech == 'D')) {
                        int drc = loco.Damp();
                        std::cout << "\n[紧急阻尼] 过渡期触发 Damp (FSM 1), rc=" << drc << std::endl;
                        break;
                    }
                }
                if (Clock::now() >= next_poll) {
                    int f = -1;
                    int fr = loco.GetFsmId(f);
                    if (fr == 0) cur_fsm = f;
                    std::cout << "  t+" << std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count()
                              << "ms FSM=" << (fr == 0 ? fsm_label(f, names) : "?") << std::endl;
                    next_poll += 800ms;
                }
            }
            print_status(loco, bus, names, cur_fsm);
        } else if (ch == '0') {
            bool confirmed = prompt_confirm(
                term, "ZERO",
                "[警告] 即将切回 0:Invalid (ZeroTorque，将撤除所有阻尼！仅限吊架完全承重时使用)。\n"
                "确认请输入大写 ZERO 后回车（其他取消）: ");
            if (!confirmed) {
                std::cout << "[已取消] 未发送 ZeroTorque。\n" << std::flush;
                print_status(loco, bus, names, cur_fsm);
                continue;
            }
            int rc = loco.ZeroTorque();
            std::cout << "[切换] 已发送 ZeroTorque (FSM 0), rc=" << rc << std::endl;
            std::this_thread::sleep_for(500ms);
            print_status(loco, bus, names, cur_fsm);
        } else if (ch == 'r' || ch == 'R') {
            print_status(loco, bus, names, cur_fsm);
        } else if (ch == 'q' || ch == 'Q') {
            std::cout << "\n[退出] 正在离开 FSM 控制台（H2 保持在当前状态 FSM="
                      << fsm_label(cur_fsm, names) << "）。\n" << std::flush;
            break;
        }
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr << "h2_fsm_console error: " << e.what() << "\n";
    return 1;
}
