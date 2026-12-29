// 500 Hz Unitree G1 dual-arm gravity compensation + rock-solid auto-hold controller (v3.5 - direct rt/lowcmd).
// - Publishes directly to rt/lowcmd (official Unitree low-level path, matching g1_dual_arm_example.cpp)
//   after verifying ai_sport has been released via MotionSwitcherClient::ReleaseMode() (0 competing writers!).
// - Stock fixed hands included. Optional extra payload only.
// - v3.5: uses live ArmChannel (kEnterVelRadS=0.085 rad/s works with real encoder noise so AUTO actually re-locks!)
//   + tau_eq learn-freeze (0.006 rad) + elbow deceleration damping, without simulation-only 1.5deg/0.45rad/s false trips.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <cstdio>
#include <iostream>
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <termios.h>
#include <thread>
#include <unistd.h>

#include <dds/dds.h>
#include <unitree/dds_wrapper/common/crc.h>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>

#include "g1_auto_candidate.hpp"
#include "g1_bilateral_core.hpp"
#include "g1_spdp.hpp"
#include "g1_feedback_gate.hpp"

using Clock = std::chrono::steady_clock;
using LowState = unitree_hg::msg::dds_::LowState_;
using LowCmd = unitree_hg::msg::dds_::LowCmd_;
using namespace std::chrono_literals;

namespace {

constexpr char kLowCmdTopic[]   = "rt/lowcmd";
constexpr char kLowStateTopic[] = "rt/lowstate";
constexpr int kNumMotors = 29;
constexpr int kLoopUs = 2000;   // 500 Hz (matches Unitree g1_dual_arm_example.cpp)
constexpr double kLoopDt = 0.002;

std::atomic<bool> g_quit{false};
void handle_signal(int) { g_quit.store(true); }

struct TermGuard {
    bool active = false;
    termios orig{};
    TermGuard() {
        if (isatty(STDIN_FILENO) && tcgetattr(STDIN_FILENO, &orig) == 0) {
            active = true;
            termios raw = orig;
            raw.c_lflag &= ~(ICANON | ECHO);
            raw.c_cc[VMIN] = 0;
            raw.c_cc[VTIME] = 0;
            tcsetattr(STDIN_FILENO, TCSANOW, &raw);
        }
    }
    ~TermGuard() {
        if (active) tcsetattr(STDIN_FILENO, TCSANOW, &orig);
    }
};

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
            if (int(msg.mode_machine()) != 5) {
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

// Fixed-size startup trace. No filesystem calls in the control loop.
// Feedback is sampled before this cycle's write, not a synchronous acknowledgement.
struct StartupTrace {
    struct Row {
        double t, weight, leg_speed, mass, scale;
        int mode, subs;
        unsigned frames, writes;
        uint32_t tick, flags[29], cmd_crc;
        unsigned char motor_modes[29], machine, pr;
        double imu_norm;
        bool left, right;
        std::array<double, 14> q, dq, measured, ff, pd, kp, fb_tau;
    };
    std::array<Row, 800> rows{};
    size_t count=0;
    void record(double elapsed, const LowState& state, const g1_hold::JointOut* out,
                double w, double mass, double scale, int mode, int subs,
                unsigned frames, unsigned writes, bool left, bool right, uint32_t crc, double max_s=8.0,
                const std::array<double, 14>* fb_tau_ptr=nullptr) {
        if (count==rows.size() || elapsed>=max_s || elapsed<count*.020) return;
        auto& r=rows[count++];
        r.cmd_crc=crc; r.tick=state.tick(); r.machine=state.mode_machine(); r.pr=state.mode_pr();
        double norm2=0;
        for(double a:state.imu_state().quaternion()) norm2+=a*a;
        r.imu_norm=std::sqrt(norm2);
        for(int j=0;j<29;++j) {
            r.motor_modes[j]=state.motor_state()[j].mode();
            r.flags[j]=state.motor_state()[j].motorstate();
        }
        r.t=elapsed; r.weight=w; r.mass=mass; r.scale=scale;
        r.mode=mode; r.subs=subs; r.frames=frames; r.writes=writes; r.left=left; r.right=right;
        for(int i=0;i<12;++i)
            r.leg_speed=std::max(r.leg_speed,std::abs(double(state.motor_state().at(i).dq())));
        for(int j=0;j<14;++j) {
            auto& m=state.motor_state().at(j+15);
            r.q[j]=m.q(); r.dq[j]=m.dq(); r.measured[j]=m.tau_est(); r.kp[j]=out[j].kp; r.ff[j]=out[j].tau;
            r.pd[j]=out[j].kp*(out[j].q-m.q())-out[j].kd*m.dq();
            r.fb_tau[j]=fb_tau_ptr?(*fb_tau_ptr)[j]:0.0;
        }
    }
    void save(bool execute, bool drag_test=false) const {
        if(!count) return;
        std::string prefix = drag_test ? "../03_轨迹和日志/g1_drag_test_" : "../03_轨迹和日志/g1_start_";
        std::string name=prefix+(execute?"execute_":"dry_")+"XXXXXX.csv";
        int fd=mkstemps(name.data(),4);
        if(fd<0){std::perror("startup trace");return;}
        FILE* f=fdopen(fd,"w");
        if(!f){close(fd);std::perror("startup trace");return;}
        std::fprintf(f,"t_s,weight,leg_peak_rad_s,extra_kg,scale,mode,subs,frames,writes,left_hold,right_hold");
        for(const char* field: {"q_rad","dq_rad_s","tau_est","ff","pd_est","kp"})
            for(int j=15;j<=28;++j) std::fprintf(f,",%s_%d",field,j);
        std::fprintf(f,",tick,mode_machine,mode_pr,imu_norm,cmd_crc");
        for(int j=0;j<29;++j) std::fprintf(f,",motor_mode_%d,motor_flags_%d",j,j);
        for(int j=15;j<=28;++j) std::fprintf(f,",fb_tau_%d",j);
        for(size_t k=0;k<count;++k){
            const auto& r=rows[k];
            std::fprintf(f,"\n%.6f,%.4f,%.5f,%.2f,%.2f,%d,%d,%u,%u,%d,%d",
                r.t,r.weight,r.leg_speed,r.mass,r.scale,r.mode,r.subs,r.frames,r.writes,r.left,r.right);
            for(auto values:{&r.q,&r.dq,&r.measured,&r.ff,&r.pd,&r.kp})
                for(double x:*values) std::fprintf(f,",%.6f",x);
            std::fprintf(f,",%u,%d,%d,%.8f,%u",r.tick,r.machine,r.pr,r.imu_norm,r.cmd_crc);
            for(int j=0;j<29;++j) std::fprintf(f,",%d,%u",r.motor_modes[j],r.flags[j]);
            for(double x:r.fb_tau) std::fprintf(f,",%.6f",x);
        }
        std::fputc('\n',f);
        bool failed=std::ferror(f);
        if(std::fclose(f)!=0 || failed) std::cerr<<"启动记录写入失败"<<std::endl;
        else std::cout<<"启动记录 "<<name<<std::endl;
    }
};

// Validate feedback before release, again after DDS discovery, and during control.
int mode_count(const LowState& st) {
    int n=0;
    for(int i=0;i<29;++i)n+=st.motor_state()[i].mode()==1;
    return n;
}
bool usable(const LowState& st) {
    if(st.mode_pr()!=0 || st.mode_machine()!=5)return false;
    double n=0;
    for (double x: st.imu_state().quaternion()) n+=x*x;
    if (!(n>=0.95*0.95 && n<=1.05*1.05)) return false;
    for (int i=0;i<29;++i) {
        const auto& m=st.motor_state().at(i);
        if (m.motorstate()!=0 || m.mode()>1 || !std::isfinite(m.q()) || !std::isfinite(m.dq()) || !std::isfinite(m.tau_est())) return false;
    }
    return true;
}
int wrist_warning(const LowState& st) {
    for (int first: {19,26}) for(int axis=0;axis<3;++axis)
        if (!g1_hold::wrist_in_bounds(axis,st.motor_state().at(first+axis).q())) return first+axis;
    return -1;
}
bool preflight(const StateMonitor& mon, bool strict_wrist=true) {
    if (!mon.fresh(50ms) || mon.valid_frames<100 || !usable(mon.latest)) {
        std::cerr<<"预检未通过：状态来源、时效、IMU 或电机数据异常。"<<std::endl;
        return false;
    }
    int j=wrist_warning(mon.latest);
    if (j>=0) {
        if (strict_wrist) {
            std::cerr<<"腕关节 "<<j<<" = "<<mon.latest.motor_state().at(j).q()*g1_hold::kRad2Deg
                     <<"°，进入模型边界 5° 保护区或超界，禁止接管。"<<std::endl;
            return false;
        }
        std::cerr<<"提示：腕关节 "<<j<<" = "<<mon.latest.motor_state().at(j).q()*g1_hold::kRad2Deg
                 <<"° 接近边界，将由柔顺限位缓冲回推，不中断控制。"<<std::endl;
    }
    return true;
}

struct UdpFeedbackReceiver {
    int fd = -1;
    bool open_port(uint16_t port) {
        if (port == 0) return false;
        fd = socket(AF_INET, SOCK_DGRAM, 0);
        if (fd < 0) return false;
        int reuse = 1;
        setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
        int flags = fcntl(fd, F_GETFL, 0);
        if (flags >= 0) fcntl(fd, F_SETFL, flags | O_NONBLOCK);
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(port);
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
            close(fd);
            fd = -1;
            return false;
        }
        return true;
    }
    void drain(g1_bilat::BilateralController& ctrl, double now_s) {
        if (fd < 0) return;
        g1_bilat::H2FeedbackPacket pkt{};
        for (int k = 0; k < 32; ++k) {
            ssize_t n = recv(fd, &pkt, sizeof(pkt), 0);
            if (n == static_cast<ssize_t>(sizeof(pkt))) {
                ctrl.ingest(pkt, now_s);
            } else {
                break;
            }
        }
    }
    ~UdpFeedbackReceiver() {
        if (fd >= 0) close(fd);
    }
};

void draw_ui(bool is_execute, g1_hold::HoldMode mode, double grav_scale, double hand_mass,
             double breakout_scale, bool waist_locked, int mcu_subs,
             bool bilat_on, double fb_gain, bool bilat_link, const g1_bilat::BilateralOutput& fb,
             const g1_hold::ArmChannel& left, const g1_hold::ArmChannel& right,
             const LowState& st, const g1_hold::JointOut* out14, const std::string& note) {
    if (isatty(STDOUT_FILENO)) {
        std::cout << "\033[H\033[J";
    }
    std::cout << "=== G1 双臂重力补偿拖动 + 松手自动驻留 v3.6 (500Hz rt/lowcmd 直控 + 双向力反馈) ["
              << (is_execute ? "EXECUTE 真机直控" : "DRY-RUN 只读预览") << "] ===\n";
    std::cout << std::fixed << std::setprecision(2)
              << "模式: " << g1_hold::mode_name(mode)
              << " | 重力倍率: " << grav_scale << "x"
              << " | 附加手重: " << hand_mass << "kg"
              << " | 解锁松紧: " << breakout_scale << "x"
              << " | 腰部: " << (waist_locked ? "锁定" : "释放") << "\n";
    std::cout << "双向力反馈(H2->G1): " << (bilat_on ? "【开启 ON】" : "关闭 OFF")
              << " | 增益: " << fb_gain << "x"
              << " | H2链路: " << (bilat_link ? "在线" : "等待")
              << " | 反射峰值: " << fb.peak_abs_tau << " Nm"
              << " | 触发:[" << (fb.limit_active ? "限位 " : "")
              << (fb.col_active ? "髋部避碰 " : "")
              << (fb.contact_active ? "接触/跟踪" : "")
              << ((!fb.limit_active && !fb.col_active && !fb.contact_active) ? "无" : "") << "]\n";
    std::cout << "左臂: " << (left.latched ? "【已锁住 HOLD】" : "【悬浮拖动 DRAG】")
              << " (blend=" << left.blend << ")   ||   "
              << "右臂: " << (right.latched ? "【已锁住 HOLD】" : "【悬浮拖动 DRAG】")
              << " (blend=" << right.blend << ")";
    if (is_execute) {
        std::cout << "   | rt/lowcmd 订阅端=" << mcu_subs;
    }
    std::cout << "\n";
    if (!note.empty()) {
        std::cout << "提示: " << note << "\n";
    }
    const char* names[7] = {
        "肩俯仰 sh_p", "肩侧摆 sh_r", "肩偏航 sh_y", "肘关节 elbow",
        "腕滚转 wr_r", "腕俯仰 wr_p", "腕偏航 wr_y"
    };
    std::cout << "关节           | 左角(°)  左前馈tau 左力反馈 左实测   左kp || 右角(°)  右前馈tau 右力反馈 右实测   右kp\n";
    for (int j = 0; j < 7; ++j) {
        const auto& lm = st.motor_state().at(15 + j);
        const auto& rm = st.motor_state().at(22 + j);
        std::cout << std::left << std::setw(15) << names[j] << std::right
                  << "| " << std::setw(7) << std::setprecision(1) << (lm.q() * g1_hold::kRad2Deg)
                  << "  " << std::setw(8) << std::setprecision(2) << out14[j].tau
                  << " " << std::setw(8) << fb.tau_fb[j]
                  << " " << std::setw(7) << lm.tau_est()
                  << " " << std::setw(5) << std::setprecision(1) << out14[j].kp
                  << " || " << std::setw(7) << std::setprecision(1) << (rm.q() * g1_hold::kRad2Deg)
                  << "  " << std::setw(8) << std::setprecision(2) << out14[7 + j].tau
                  << " " << std::setw(8) << fb.tau_fb[7 + j]
                  << " " << std::setw(7) << rm.tau_est()
                  << " " << std::setw(5) << std::setprecision(1) << out14[7 + j].kp << "\n";
    }
    std::cout << "按键: [空格]=悬浮<->锁死  [a]=自动拖停  [f]=纯悬浮  [l]=硬锁  [b]=开关双向力反馈  [,/.]=力反馈增益±0.1\n"
              << "调参: [+/-]=重力倍率±0.05  [m/n]=附加手重±0.1kg  [[/]]=解锁松紧  [w]=腰锁  [q/Ctrl+C]=退出  [d]=急停阻尼\n"
              << std::flush;
}

}  // namespace

int main(int argc, char** argv) try {
    if (argc < 3) {
        std::cerr << "Usage: g1_gravity_hold <g1_iface> <dry|check|execute> [grav_scale=1.0] [hand_mass_kg=0] [--auto-test|--float-test|--drag-test] [--bilateral] [--fb-gain G] [--fb-port P]\n";
        return 2;
    }
    const std::string iface = argv[1];
    const std::string mode_arg = argv[2];
    double grav_scale = 1.00;
    double hand_mass = g1_hold::kDefaultExtraKg;
    std::string test_flag;
    bool bilat_on = false;
    double fb_gain = 1.00;
    uint16_t fb_port = g1_bilat::kDefaultUdpPort;

    int pos_idx = 0;
    for (int a = 3; a < argc; ++a) {
        const std::string tok = argv[a];
        if (tok == "--auto-test" || tok == "--float-test" || tok == "--drag-test") {
            if (!test_flag.empty()) return 2;
            test_flag = tok;
        } else if (tok == "--bilateral") {
            bilat_on = true;
        } else if (tok == "--fb-gain" && a + 1 < argc) {
            fb_gain = std::stod(argv[++a]);
        } else if (tok == "--fb-port" && a + 1 < argc) {
            fb_port = static_cast<uint16_t>(std::stoi(argv[++a]));
        } else if (tok.rfind("--", 0) == 0) {
            std::cerr << "Unknown option: " << tok << "\n";
            return 2;
        } else {
            if (pos_idx == 0) grav_scale = std::stod(tok);
            else if (pos_idx == 1) hand_mass = std::stod(tok);
            else return 2;
            ++pos_idx;
        }
    }
    if (mode_arg != "dry" && mode_arg != "check" && mode_arg != "execute") {
        std::cerr << "ERROR: mode must be dry, check or execute\n";
        return 2;
    }
    if (!(grav_scale>=0.50 && grav_scale<=1.60 && hand_mass>=0 && hand_mass<=1.80 && fb_gain>=0.0 && fb_gain<=2.5)) {
        std::cerr<<"无效的重力倍率、附加质量或力反馈增益。\n";
        return 2;
    }
    const bool timed = !test_flag.empty();
    const bool float_test = (test_flag == "--float-test");
    const bool drag_test  = (test_flag == "--drag-test");
    const bool auto_test  = (test_flag == "--auto-test");
    if (timed && (!drag_test && (grav_scale != 1.0 || hand_mass != 0.0 || bilat_on))) return 2;
    const bool is_execute = (mode_arg == "execute");

    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);
    std::signal(SIGHUP, handle_signal);
    std::signal(SIGPIPE, handle_signal);

    G1DiagnosticDDS transport(iface);
    std::cout<<"G1 DDS: SPDP discovery / unicast data"<<std::endl;

    // Pre-check competing rt/lowcmd frames BEFORE creating publisher
    std::atomic<unsigned> ext_lowcmd_frames{0};
    auto ext_mon = transport.receive<LowCmd>(kLowCmdTopic, [&](const void*) {
        ext_lowcmd_frames.fetch_add(1);
    });
    (void)ext_mon;

    auto base_ch = transport.receive<LowState>(kLowStateTopic, [](const void*) {});
    auto base = base_ch->GetReader()->GetNative();
    auto sub = base.subscriber();
    dds::topic::Topic<LowState> topic(sub.participant(), kLowStateTopic);
    auto qos = base.qos();
    qos << dds::core::policy::History::KeepLast(256);
    dds::sub::DataReader<LowState> reader(sub, topic, qos);
    StateMonitor mon{reader};

    std::cout << "正在连接 G1 (" << iface << ")..." << std::endl;
    const auto t_disc = Clock::now();
    while (!g_quit.load() && (Clock::now() - t_disc) < 8s) {
        mon.drain();
        if (mon.source_fault) {
            std::cerr << "ERROR: 检测到多路或非 G1(mode=5) 的 rt/lowstate 来源。\n";
            std::_Exit(4);
        }
        if (mon.valid_frames >= 100 && (Clock::now() - t_disc) >= 800ms) {
            break;
        }
        std::this_thread::sleep_for(50ms);
    }
    if (!mon.fresh(300ms)) {
        std::cerr << "ERROR: 未能收到 G1 rt/lowstate 状态帧。\n";
        std::_Exit(3);
    }

    std::cout<<"状态接收：有效帧="<<mon.valid_frames<<" CRC错误="<<mon.bad_crc
             <<" 附加质量="<<hand_mass<<" kg/侧"<<std::endl;
    if (mode_arg=="check" || is_execute) {
        if (!preflight(mon, auto_test || float_test)) std::_Exit(7);
        if (mode_arg=="check") {
            if(mode_count(mon.latest)!=29) {
                std::cerr<<"原厂控制下反馈 mode=1 数量不足 29，取消接管"<<std::endl;
                std::_Exit(7);
            }
            std::cout<<"只读预检通过，未发布控制帧。"<<std::endl;
            std::_Exit(0);
        }
    }
    unitree::common::DdsTopicChannelPtr<LowCmd> pub;
    dds_entity_t pub_wr = 0;
    int mcu_subs = 0;

    if (is_execute) {
        std::cout<<"检查竞争控制帧（600 ms）..."<<std::endl;
        ext_lowcmd_frames.store(0);
        std::this_thread::sleep_for(600ms);
        const unsigned competing = ext_lowcmd_frames.load();
        if (competing > 0) {
            std::cerr << "ERROR: 检测到 rt/lowcmd 仍有板载运控在发帧 (" << competing
                      << " 帧/0.6s)，必须先释放 ai_sport (ReleaseMode) 才能直控 rt/lowcmd！\n";
            std::_Exit(5);
        }

        std::cout<<"等待 DDS 订阅端..."<<std::endl;
        pub = transport.factory().CreateTopicChannel<LowCmd>(kLowCmdTopic);
        transport.factory().SetWriter(pub);
        pub_wr = pub->GetWriter()->GetNative().delegate()->get_ddsc_entity();
        for (int k = 0; k < 20; ++k) {
            mcu_subs = dds_get_matched_subscriptions(pub_wr, nullptr, 0);
            // Discovery alone does not establish MCU identity or actuation.
            if (mcu_subs >= 2) break;
            std::this_thread::sleep_for(50ms);
        }
        if (mcu_subs < 2) {
            std::cerr << "ERROR: rt/lowcmd 订阅端数量不足 (matched=" << mcu_subs << ")。\n";
            std::_Exit(6);
        }
    }

    mon.drain();
    if (is_execute && !preflight(mon, auto_test || float_test)) std::_Exit(7);
    std::array<double, 3> waist_anchor = {
        mon.latest.motor_state().at(12).q(),
        mon.latest.motor_state().at(13).q(),
        mon.latest.motor_state().at(14).q(),
    };

    double init_l[7], init_r[7], tau_l[7], tau_r[7];
    for (int j = 0; j < 7; ++j) {
        init_l[j] = mon.latest.motor_state().at(15 + j).q();
        tau_l[j] = mon.latest.motor_state().at(15 + j).tau_est();
        init_r[j] = mon.latest.motor_state().at(22 + j).q();
        tau_r[j] = mon.latest.motor_state().at(22 + j).tau_est();
    }

    g1_hold::ArmChannel left_arm, right_arm;
    left_arm.init(init_l, tau_l);
    right_arm.init(init_r, tau_r);

    g1_hold::HoldMode hold_mode = g1_hold::HoldMode::AUTO;
    double breakout_scale = 1.00;
    bool waist_locked = true;
    double waist_blend = 1.0;
    double master_w = 0.0;
    bool immediate_damp = false;
    std::string note = is_execute ? "v3.5 AUTO 初始驻留，手推即悬浮、停顿 0.16s 自动锁住（按 +/- 可调重力倍率）"
                                  : "仅计算，不发送。显示的前馈力矩不是实机接管确认。";
    if(auto_test) note="5 秒内自动退出（含卸载），仅 AUTO，限退出键";
    if(float_test) note="限时 AUTO / FLOAT / AUTO，禁止手动拖动，限退出键";
    if(drag_test) note="15 秒受控拖动测试（手推解锁 -> 停顿 0.16s 自动锁住 -> 再推解锁，含全程记录）";
    const auto active_limit = drag_test ? 14200ms : 4200ms;
    const auto hard_limit   = drag_test ? 15500ms : 5000ms;
    const double trace_max_s = drag_test ? 16.0 : 8.0;
    StartupTrace trace;
    const auto started=Clock::now();
    unsigned writes=0, loops=0;
    int fault=0;
    g1_hold::FeedbackGate gate;
    g1_bilat::BilateralController bilat;
    g1_bilat::BilateralOutput fb_out{};
    UdpFeedbackReceiver udp_rx;
    if (!auto_test && !float_test && fb_port > 0) {
        udp_rx.open_port(fb_port);
    }

    TermGuard term;
    LowCmd cmd{};
    auto last_ui = Clock::now() - 1s;

    while (!g_quit.load()) {
        auto tick = Clock::now();
        if (timed && tick-started >= active_limit) break;
        mon.drain();
        if (!mon.fresh(50ms) || !usable(mon.latest)) {
            std::cerr<<"状态过期、来源变化或反馈异常，停止输出。"<<std::endl;
            fault=8;
            break;
        }
        int guard=wrist_warning(mon.latest);
        if (guard>=0 && is_execute && (auto_test || float_test)) {
            std::cerr<<"限时测试腕部保护退出，关节 "<<guard<<" 角度 "
                     <<mon.latest.motor_state().at(guard).q()*g1_hold::kRad2Deg<<"°"<<std::endl;
            fault=9;
            immediate_damp=true;
            break;
        }
        ++loops;

        pollfd pfd{STDIN_FILENO, POLLIN, 0};
        while (poll(&pfd, 1, 0) > 0) {
            char ch = 0;
            if (read(STDIN_FILENO, &ch, 1) != 1) break;
            if (ch == 'q' || ch == 'Q' || ch == 3) {
                g_quit.store(true);
            } else if (ch == 'd' || ch == 'D') {
                immediate_damp = true;
                g_quit.store(true);
            } else if (timed) {
                continue;
            } else if (ch == ' ') {
                if (hold_mode == g1_hold::HoldMode::FLOAT) {
                    hold_mode = g1_hold::HoldMode::LOCK;
                    double ql[7], qr[7], tl[7], tr[7];
                    for (int j = 0; j < 7; ++j) {
                        ql[j] = mon.latest.motor_state().at(15 + j).q();
                        tl[j] = mon.latest.motor_state().at(15 + j).tau_est();
                        qr[j] = mon.latest.motor_state().at(22 + j).q();
                        tr[j] = mon.latest.motor_state().at(22 + j).tau_est();
                    }
                    left_arm.force_latch(ql, tl);
                    right_arm.force_latch(qr, tr);
                    note = "【空格锁死 LOCK】双臂已硬锁定在当前姿态！（再按空格解锁悬浮，按 a 回自动拖停）";
                } else {
                    hold_mode = g1_hold::HoldMode::FLOAT;
                    left_arm.force_release();
                    right_arm.force_release();
                    note = "【空格悬浮 FLOAT】双臂已进入纯重力悬浮拖动！（摆好姿势后按空格立刻锁死）";
                }
            } else if (ch == 'a' || ch == 'A') {
                hold_mode = g1_hold::HoldMode::AUTO;
                note = "已切为 AUTO：手推即走，松手停顿 0.16s 自动锁住";
            } else if (ch == 'f' || ch == 'F') {
                hold_mode = g1_hold::HoldMode::FLOAT;
                left_arm.force_release();
                right_arm.force_release();
                note = "已切为 FLOAT：纯重力补偿悬浮";
            } else if (ch == 'l' || ch == 'L') {
                hold_mode = g1_hold::HoldMode::LOCK;
                double ql[7], qr[7], tl[7], tr[7];
                for (int j = 0; j < 7; ++j) {
                    ql[j] = mon.latest.motor_state().at(15 + j).q();
                    tl[j] = mon.latest.motor_state().at(15 + j).tau_est();
                    qr[j] = mon.latest.motor_state().at(22 + j).q();
                    tr[j] = mon.latest.motor_state().at(22 + j).tau_est();
                }
                left_arm.force_latch(ql, tl);
                right_arm.force_latch(qr, tr);
                note = "已切为 LOCK：双臂硬锁定在当前姿态";
            } else if (ch == '+' || ch == '=') {
                grav_scale = std::min(1.60, grav_scale + 0.05);
                std::ostringstream os;
                os << "重力倍率 -> " << std::fixed << std::setprecision(2) << grav_scale << "x";
                note = os.str();
            } else if (ch == '-' || ch == '_') {
                grav_scale = std::max(0.50, grav_scale - 0.05);
                std::ostringstream os;
                os << "重力倍率 -> " << std::fixed << std::setprecision(2) << grav_scale << "x";
                note = os.str();
            } else if (ch == 'm' || ch == 'M') {
                hand_mass = std::min(1.80, hand_mass + 0.10);
                std::ostringstream os;
                os << "固定假手之外的附加重量 -> " << std::fixed << std::setprecision(2) << hand_mass << " kg";
                note = os.str();
            } else if (ch == 'n' || ch == 'N') {
                hand_mass = std::max(0.00, hand_mass - 0.10);
                std::ostringstream os;
                os << "固定假手之外的附加重量 -> " << std::fixed << std::setprecision(2) << hand_mass << " kg";
                note = os.str();
            } else if (ch == '[') {
                breakout_scale = std::max(0.40, breakout_scale - 0.15);
                std::ostringstream os;
                os << "手推解锁更轻 (阈值 " << std::fixed << std::setprecision(2) << breakout_scale << "x)";
                note = os.str();
            } else if (ch == ']') {
                breakout_scale = std::min(2.50, breakout_scale + 0.15);
                std::ostringstream os;
                os << "锁定更紧 (阈值 " << std::fixed << std::setprecision(2) << breakout_scale << "x)";
                note = os.str();
            } else if (ch == 'b' || ch == 'B') {
                bilat_on = !bilat_on;
                note = bilat_on ? "【双向力反馈已开启 ON】拖动 G1 时可感知 H2 限位/髋部避碰/接触阻力"
                                : "【双向力反馈已关闭 OFF】已平滑退回纯单向重力补偿";
            } else if (ch == ',' || ch == '<') {
                fb_gain = std::max(0.0, fb_gain - 0.10);
                std::ostringstream os;
                os << "双向力反馈增益 -> " << std::fixed << std::setprecision(2) << fb_gain << "x";
                note = os.str();
            } else if (ch == '.' || ch == '>') {
                fb_gain = std::min(2.0, fb_gain + 0.10);
                std::ostringstream os;
                os << "双向力反馈增益 -> " << std::fixed << std::setprecision(2) << fb_gain << "x";
                note = os.str();
            } else if (ch == 'w' || ch == 'W') {
                waist_locked = !waist_locked;
                if (waist_locked) {
                    waist_anchor = {
                        mon.latest.motor_state().at(12).q(),
                        mon.latest.motor_state().at(13).q(),
                        mon.latest.motor_state().at(14).q(),
                    };
                }
            }
        }
        if (g_quit.load()) break;

        const int responding=mode_count(mon.latest);
        const double elapsed=std::chrono::duration<double>(tick-started).count();
        auto step=gate.check(loops==1?0.:elapsed,mon.latest.tick(),responding);
        if(step==g1_hold::FeedbackGate::Result::stop) {
            std::cerr<<"反馈模式或 tick 未通过，停止输出。mode=1 "<<responding<<"/29"<<std::endl;
            fault=14;
            break;
        }
        const bool ready=step==g1_hold::FeedbackGate::Result::ready;
        if(ready)master_w = std::min(1.0,master_w+kLoopDt/0.8);
        waist_blend = waist_locked ? std::min(1.0, waist_blend + kLoopDt / 0.4)
                                   : std::max(0.0, waist_blend - kLoopDt / 0.3);

        const auto& imu_q = mon.latest.imu_state().quaternion();
        shadow::Pose pose17{};
        for (int i = 0; i < 17; ++i) pose17[i] = mon.latest.motor_state().at(12 + i).q();
        shadow::Arms g14 = g1_hold::gravity_with_payload(
            {imu_q[0], imu_q[1], imu_q[2], imu_q[3]}, pose17, hand_mass);

        double ql[7], dql[7], tl[7], qr[7], dqr[7], tr[7];
        for (int j = 0; j < 7; ++j) {
            const auto& ml = mon.latest.motor_state().at(15 + j);
            const auto& mr = mon.latest.motor_state().at(22 + j);
            ql[j] = ml.q(); dql[j] = ml.dq(); tl[j] = ml.tau_est();
            qr[j] = mr.q(); dqr[j] = mr.dq(); tr[j] = mr.tau_est();
        }

        g1_hold::JointOut out14[14];
        if(!ready) {
            left_arm.init(ql,tl);right_arm.init(qr,tr);
            for(int j=0;j<3;++j)waist_anchor[j]=mon.latest.motor_state()[12+j].q();
        }
        if(float_test && elapsed>=1.60 && elapsed<2.45) {
            if(!ready || master_w<1. || (mcu_subs<2 && is_execute)) {
                fault=15; immediate_damp=true; break;
            }
            if(hold_mode!=g1_hold::HoldMode::FLOAT) {
                left_arm.force_release();
                right_arm.force_release();
                hold_mode=g1_hold::HoldMode::FLOAT;
            }
        } else if(float_test && hold_mode==g1_hold::HoldMode::FLOAT) {
            // Re-anchor at measured pose, not at the original pose.
            left_arm.force_latch(ql,tl);
            right_arm.force_latch(qr,tr);
            hold_mode=g1_hold::HoldMode::AUTO;
        }
        auto step_live_arm = [&](g1_hold::ArmChannel& arm, const double* q7, const double* dq7,
                                 const double* tau7, const double* g7, g1_hold::JointOut* out7) {
            const bool was_latched = arm.latched;
            const auto eq_prev = arm.tau_eq;
            arm.step(q7, dq7, tau7, g7, kLoopDt, hold_mode, grav_scale, breakout_scale, master_w, out7);
            // Keep the two proven offline improvements without simulation-only 1.5deg/0.45rad/s false trips:
            // 1) Freeze tau_eq drift learning when deflected >= 0.006 rad;
            // 2) Add smooth elbow deceleration damping while fully unlocked.
            if (was_latched && arm.latched && arm.latched_age_s >= g1_hold::kSettleGraceS) {
                for (int j = 0; j < 7; ++j) {
                    if (std::abs(arm.anchor[j] - q7[j]) >= 0.006) arm.tau_eq[j] = eq_prev[j];
                }
            }
            const double v = arm.dq_filt[3];
            if (!arm.latched && arm.blend == 0.0 && v * dq7[3] > 0.0) {
                const double decel = std::clamp((0.80 * std::abs(v) - std::abs(dq7[3]) - 0.02) / 0.04, 0.0, 1.0);
                out7[3].kd += master_w * decel * (g1_hold::kKdHold[3] - g1_hold::kKdDrag[3]);
            }
        };
        step_live_arm(left_arm, ql, dql, tl, &g14[0], &out14[0]);
        step_live_arm(right_arm, qr, dqr, tr, &g14[7], &out14[7]);

        // Receive 50 Hz H2 feedback over localhost UDP and superimpose passivity-damped haptic torque
        udp_rx.drain(bilat, elapsed);
        double dq14[14];
        for (int j = 0; j < 7; ++j) {
            dq14[j] = dql[j];
            dq14[7 + j] = dqr[j];
        }
        fb_out = bilat.step(elapsed, kLoopDt, bilat_on && ready && master_w >= 0.99, fb_gain,
                            dq14, left_arm.blend, right_arm.blend, true);
        for (int j = 0; j < 14; ++j) {
            const int ax = j % 7;
            // Gentle soft spring cushion if G1 wrist nears its mechanical limit (instead of killing the controller!)
            double tau_wr_soft = 0.0;
            if (ax >= 4) {
                constexpr double kWrLim[3] = {1.97222, 1.61443, 1.61443};
                const double q_w = (j < 7) ? ql[ax] : qr[ax];
                const double edge = kWrLim[ax - 4] - g1_hold::kWristMargin;
                if (q_w > edge) tau_wr_soft = -12.0 * (q_w - edge);
                else if (q_w < -edge) tau_wr_soft = +12.0 * (-edge - q_w);
                tau_wr_soft = std::clamp(tau_wr_soft, -1.8, 1.8);
            }
            out14[j].tau = std::clamp(out14[j].tau + fb_out.tau_fb[j] + tau_wr_soft,
                                      -g1_hold::kMaxTauNm[ax], g1_hold::kMaxTauNm[ax]);
            out14[j].kd += fb_out.kd_extra[j];
        }

        if (timed && !drag_test) {
            bool abort = hold_mode != g1_hold::HoldMode::FLOAT && (!left_arm.latched || !right_arm.latched);
            const double max_delta = float_test ? 2 * g1_hold::kDeg2Rad : .087;
            const double max_rate = float_test ? .35 : 1.0;
            for (int j = 0; j < 7; ++j) {
                if (std::abs(ql[j] - init_l[j]) > max_delta || std::abs(qr[j] - init_r[j]) > max_delta ||
                    std::abs(dql[j]) > max_rate || std::abs(dqr[j]) > max_rate) abort = true;
            }
            if (abort) {
                std::cerr << "timed test: unlock, arm excursion or speed limit" << std::endl;
                fault = 11;
                immediate_damp = true;
                break;
            }
        }
        if (is_execute) {
            cmd.mode_pr() = 0;
            cmd.mode_machine() = mon.latest.mode_machine();
            for (int i = 0; i < 12; ++i) {
                auto& mc = cmd.motor_cmd().at(i);
                mc.mode() = 1;
                mc.q() = mon.latest.motor_state().at(i).q();
                mc.dq() = 0.0f;
                mc.kp() = 0.0f;
                mc.kd() = 1.5f;
                mc.tau() = 0.0f;
            }
            const double w_eff = master_w * waist_blend;
            for (int k = 0; k < 3; ++k) {
                auto& mc = cmd.motor_cmd().at(12 + k);
                mc.mode() = 1;
                mc.q() = static_cast<float>(w_eff > 0.0 ? waist_anchor[k] : mon.latest.motor_state().at(12 + k).q());
                mc.dq() = 0.0f;
                mc.kp() = static_cast<float>(80.0 * w_eff);
                mc.kd() = static_cast<float>(1.0 + 1.5 * w_eff);
                mc.tau() = 0.0f;
            }
            for (int j = 0; j < 14; ++j) {
                auto& mc = cmd.motor_cmd().at(15 + j);
                mc.mode() = 1;
                mc.q() = static_cast<float>(out14[j].q);
                mc.dq() = 0.0f;
                mc.kp() = static_cast<float>(out14[j].kp);
                mc.kd() = static_cast<float>(out14[j].kd);
                mc.tau() = static_cast<float>(out14[j].tau);
            }
            cmd.crc() = crc32_core(reinterpret_cast<uint32_t*>(&cmd), (sizeof(LowCmd) >> 2) - 1);
            if (timed && Clock::now()-started>=hard_limit) { fault=12; break; }
            if (!pub->Write(cmd, 0)) {
                std::cerr<<"DDS 写入失败。"<<std::endl;
                fault=10;
                break;
            }
            ++writes;
        }

        trace.record(std::chrono::duration<double>(tick-started).count(),mon.latest,out14,
                     master_w,hand_mass,grav_scale,static_cast<int>(hold_mode),mcu_subs,
                     mon.valid_frames,writes,left_arm.latched,right_arm.latched,is_execute?cmd.crc():0,trace_max_s,&fb_out.tau_fb);
        if ((Clock::now() - last_ui) >= 120ms) {
            if (is_execute && pub_wr) {
                mcu_subs = dds_get_matched_subscriptions(pub_wr, nullptr, 0);
            }
            draw_ui(is_execute, hold_mode, grav_scale, hand_mass, breakout_scale, waist_locked,
                    mcu_subs, bilat_on, fb_gain, bilat.link_ok, fb_out, left_arm, right_arm, mon.latest, out14, note);
            const double elapsed=std::chrono::duration<double>(Clock::now()-started).count();
            std::cout<<"启动后 "<<std::setprecision(2)<<elapsed<<"s  渐入 "<<master_w*100
                     <<"%  mode=1 "<<responding<<"/29  本机写入 "<<writes<<" 帧  状态帧 "<<mon.valid_frames
                     <<"  CRC错误 "<<mon.bad_crc;
            if (elapsed>0.2) std::cout<<"  循环 "<<std::setprecision(1)<<loops/elapsed<<" Hz";
            if (guard>=0) std::cout<<"  腕部警告：关节 "<<guard<<" 接近或超过模型边界";
            std::cout<<std::endl;
            last_ui = Clock::now();
        }

        std::this_thread::sleep_until(tick + std::chrono::microseconds(kLoopUs));
    }

    if (is_execute && pub && writes>0 && fault!=8 && fault!=10 && fault!=14) {
        const int fade_steps = immediate_damp ? 25 : 300;  // 50ms or 600ms smooth fade to damping
        const double start_w = master_w;
        for (int s = 1; s <= fade_steps; ++s) {
            auto tick = Clock::now();
            mon.drain();
            if (!mon.fresh(50ms) || !usable(mon.latest) || mode_count(mon.latest)!=29) {fault=8;break;}
            if ((auto_test || float_test) && wrist_warning(mon.latest)>=0) {immediate_damp=true;fault=9;}
            const double w = immediate_damp ? 0.0 : start_w * (1.0 - static_cast<double>(s) / fade_steps);
            const auto& imu_q = mon.latest.imu_state().quaternion();
            shadow::Pose pose17{};
            for (int i = 0; i < 17; ++i) pose17[i] = mon.latest.motor_state().at(12 + i).q();
            shadow::Arms g14 = g1_hold::gravity_with_payload(
                {imu_q[0], imu_q[1], imu_q[2], imu_q[3]}, pose17, hand_mass);

            cmd.mode_pr() = 0;
            cmd.mode_machine() = mon.latest.mode_machine();
            for (int i = 0; i < 15; ++i) {
                auto& mc = cmd.motor_cmd().at(i);
                mc.mode() = 1;
                mc.q() = mon.latest.motor_state().at(i).q();
                mc.dq() = 0.0f;
                mc.kp() = 0.0f;
                mc.kd() = 2.0f;
                mc.tau() = 0.0f;
            }
            for (int j = 0; j < 14; ++j) {
                auto& mc = cmd.motor_cmd().at(15 + j);
                mc.mode() = 1;
                mc.q() = mon.latest.motor_state().at(15 + j).q();
                mc.dq() = 0.0f;
                mc.kp() = 0.0f;
                mc.kd() = 2.0f;
                mc.tau() = static_cast<float>(std::clamp(w * grav_scale * g14[j],
                                                         -g1_hold::kMaxTauNm[j % 7],
                                                          g1_hold::kMaxTauNm[j % 7]));
            }
            cmd.crc() = crc32_core(reinterpret_cast<uint32_t*>(&cmd), (sizeof(LowCmd) >> 2) - 1);
            if (timed && Clock::now()-started>=hard_limit) { fault=12; break; }
            if (!pub->Write(cmd, 0)) {
                std::cerr<<"DDS 写入失败。"<<std::endl;
                fault=10;
                break;
            }
            ++writes;
            std::this_thread::sleep_until(tick + std::chrono::microseconds(kLoopUs));
        }
        if (!fault) std::cout << "\n[G1 rt/lowcmd 已发送退出阻尼帧]" << std::endl;
    }

    // Restore terminal before _Exit (avoids CycloneDDS destructor callback assert)
    if (term.active) {
        tcsetattr(STDIN_FILENO, TCSANOW, &term.orig);
    }
    if(timed) std::cout<<(drag_test?"DRAG":float_test?"FLOAT":"AUTO")<<" test elapsed_ms="<<std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now()-started).count()
                      <<" writes="<<writes<<" fault="<<fault<<std::endl;
    trace.save(is_execute, drag_test);
    std::cout.flush();
    std::_Exit(fault);
} catch (const std::exception& e) {
    std::cerr << "\ng1_gravity_hold error: " << e.what() << "\n";
    std::_Exit(1);
}
