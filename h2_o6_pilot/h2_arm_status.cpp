// Strict read-only H2 arm & DDS pre-flight inspector.
// Creates NO LowCmd publisher, never calls EnableArmSDK or SetFsmId.
// Inspects:
// 1) All active rt/lowstate publishers (detects if G1 mode=5 and H2 mode=1 share the same L2 bus)
// 2) Active external rt/arm_sdk traffic count (must be 0 before teleop)
// 3) H2 joints 15..30 (left arm 15..21, right arm 22..28, head 29..30) angles, limits, and flags
// 4) Read-only H2 LocoClient queries: GetFsmId, GetFsmMode, GetArmSdkStatus, GetAvailableFsmIds (only when 1 robot on bus)
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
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

struct JointMeta {
    int idx;
    const char* name;
    float lo_rad;
    float hi_rad;
};

// Exact H2 URDF / h2_mujoco.xml joint ranges for upper body (15..30)
constexpr std::array<JointMeta, 16> kH2UpperJoints = {{
    {15, "left_shoulder_pitch",  -2.618f,  1.833f},
    {16, "left_shoulder_roll",   -0.517f,  2.494f},
    {17, "left_shoulder_yaw",    -2.618f,  2.618f},
    {18, "left_elbow",           -0.986f,  3.071f},
    {19, "left_wrist_roll",      -2.618f,  2.618f},
    {20, "left_wrist_pitch",     -0.576f,  0.576f},
    {21, "left_wrist_yaw",       -1.220f,  1.220f},
    {22, "right_shoulder_pitch", -2.618f,  1.833f},
    {23, "right_shoulder_roll",  -2.494f,  0.517f},
    {24, "right_shoulder_yaw",   -2.618f,  2.618f},
    {25, "right_elbow",          -0.986f,  3.071f},
    {26, "right_wrist_roll",     -2.618f,  2.618f},
    {27, "right_wrist_pitch",    -0.576f,  0.576f},
    {28, "right_wrist_yaw",      -1.220f,  1.220f},
    {29, "head_pitch",           -0.5236f, 0.83775f},
    {30, "head_yaw",             -1.7453f, 1.7453f},
}};

struct SourceStats {
    std::string guid;
    unsigned frames = 0;
    unsigned bad_crc = 0;
    bool mode_changed = false;
    int mode_machine = -1;
    int mode_pr = -1;
    Clock::time_point first{};
    Clock::time_point last{};
    LowState latest{};
    uint32_t motor_flags_or[35]{};
};

std::string format_guid(dds_entity_t reader_entity, dds_instance_handle_t handle) {
    auto* p = dds_get_matched_publication_data(reader_entity, handle);
    if (!p) return "unknown_guid";
    std::ostringstream os;
    for (auto b : p->key.v) {
        os << std::hex << std::setfill('0') << std::setw(2) << unsigned(b);
    }
    dds_builtintopic_free_endpoint(p);
    return os.str();
}

}  // namespace

int main(int argc, char** argv) try {
    if (argc < 2 || argc > 3) {
        std::cerr << "Usage: h2_arm_status <network_interface> [--skip-rpc]\n";
        return 2;
    }
    const std::string iface = argv[1];
    const bool skip_rpc = (argc == 3 && std::string(argv[2]) == "--skip-rpc");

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
    auto rd_entity = reader.delegate()->get_ddsc_entity();

    std::map<dds_instance_handle_t, SourceStats> sources;
    const auto start = Clock::now();
    while (Clock::now() - start < 12s) {
        auto batch = reader.take();
        const auto now = Clock::now();
        for (auto it = batch.begin(); it != batch.end(); ++it) {
            if (!it->info().valid()) continue;
            const auto handle = it->info().publication_handle().delegate().handle();
            const auto& msg = it->data();
            auto& st = sources[handle];
            if (st.frames == 0) {
                st.first = now;
                st.guid = format_guid(rd_entity, handle);
            }
            st.last = now;
            ++st.frames;
            uint32_t calc_crc = crc32_core(
                const_cast<uint32_t*>(reinterpret_cast<const uint32_t*>(&msg)),
                (sizeof(LowState) >> 2) - 1);
            if (msg.crc() != calc_crc) {
                ++st.bad_crc;
                continue;
            }
            if (st.mode_machine >= 0 && st.mode_machine != int(msg.mode_machine())) st.mode_changed = true;
            st.mode_machine = int(msg.mode_machine());
            st.mode_pr = int(msg.mode_pr());
            st.latest = msg;
            for (size_t j = 0; j < 35 && j < msg.motor_state().size(); ++j) {
                st.motor_flags_or[j] |= msg.motor_state().at(j).motorstate();
            }
        }
        std::this_thread::sleep_for(500us);
    }

    std::cout << "== H2 / DDS Read-Only Pre-Flight (" << iface << ", 12.0s) ==\n";
    std::cout << "active_lowstate_publishers=" << sources.size()
              << " external_arm_sdk_frames=" << arm_sdk_frames.load() << "\n";

    if (sources.empty()) {
        std::cerr << "ERROR: 未在 " << iface << " 上收到任何 rt/lowstate 数据。\n";
        return 3;
    }

    bool saw_h2_candidate = false;
    bool saw_g1_candidate = false;
    const SourceStats* h2_src = nullptr;

    for (const auto& [handle, st] : sources) {
        (void)handle;
        const double span = std::chrono::duration<double>(st.last - st.first).count();
        const double hz = (st.frames > 1 && span > 0.0) ? (st.frames - 1) / span : 0.0;
        const float q29 = st.latest.motor_state().at(29).q();
        const float q30 = st.latest.motor_state().at(30).q();
        const float tau29 = st.latest.motor_state().at(29).tau_est();
        const float tau30 = st.latest.motor_state().at(30).tau_est();
        const bool has_head_slots = (std::abs(q29) > 1e-6f || std::abs(q30) > 1e-6f ||
                                     std::abs(tau29) > 1e-6f || std::abs(tau30) > 1e-6f);
        std::string guess = "unknown";
        if (st.mode_machine == 1) {
            guess = "H2_candidate(31dof/mode=1)";
            saw_h2_candidate = true;
            h2_src = &st;
        } else if (st.mode_machine == 5 && !has_head_slots) {
            guess = "G1_candidate(29dof/mode=5)";
            saw_g1_candidate = true;
        }
        std::cout << "SOURCE guid=" << st.guid
                  << " frames=" << st.frames
                  << " bad_crc=" << st.bad_crc
                  << " hz=" << std::fixed << std::setprecision(1) << hz
                  << " mode_machine=" << st.mode_machine
                  << " mode_pr=" << st.mode_pr
                  << " head_slots_active=" << (has_head_slots ? "yes" : "no")
                  << " role=" << guess << "\n";
    }

    if (saw_h2_candidate && saw_g1_candidate) {
        std::cout << "\n[WARNING] 同一二层网段同时检测到 G1(mode=5) 与 H2(mode=1) 的 rt/lowstate！\n"
                  << "  G1 与 H2 共用 192.168.123.164/.161 及 DDS 域 0 (rt/lowstate, rt/arm_sdk, sport RPC)。\n"
                  << "  在未完成物理双网卡或子网隔离前，禁止在该网口调用 sport RPC 或发布 rt/arm_sdk！\n";
    }

    bool valid = sources.size()==1 && h2_src && h2_src->bad_crc==0 &&
        !h2_src->mode_changed && h2_src->last-h2_src->first >= 2s &&
        Clock::now()-h2_src->last < 200ms && arm_sdk_frames.load()==0;
    if (h2_src && sources.size()==1) {
        std::cout << "\n== H2 Candidate Upper-Body Joints (15..30) ==\n";
        std::cout << "idx  joint                  q_rad     q_deg    dq_rad_s  tau_est  flags  limit_check\n";
        for (const auto& jm : kH2UpperJoints) {
            const auto& m = h2_src->latest.motor_state().at(jm.idx);
            const float q = m.q();
            const bool in_lim = std::isfinite(q) && q >= jm.lo_rad && q <= jm.hi_rad;
            valid = valid && in_lim && std::isfinite(m.dq()) && std::isfinite(m.tau_est()) &&
                    h2_src->motor_flags_or[jm.idx]==0;
            std::cout << std::setw(3) << jm.idx << "  "
                      << std::left << std::setw(21) << jm.name << std::right
                      << std::fixed << std::setprecision(4) << std::setw(8) << q << "  "
                      << std::setprecision(2) << std::setw(8) << (q * kRad2Deg) << "  "
                      << std::setprecision(3) << std::setw(9) << m.dq() << "  "
                      << std::setprecision(3) << std::setw(8) << m.tau_est() << "  "
                      << std::setw(5) << h2_src->motor_flags_or[jm.idx] << "  "
                      << (in_lim ? "OK" : "OUT_OF_LIMIT") << "\n";
        }
    }

    // Only query read-only LocoClient when strictly 1 H2 publisher is on the bus (no G1 RPC collision).
    if (!skip_rpc && valid && arm_sdk_frames.load()==0) {
        std::cout << "\n== H2 LocoClient Read-Only Status ==\n";
        unitree::robot::h2::LocoClient loco;
        loco.SetTimeout(2.5f);
        loco.Init();
        // Allow endpoint discovery. Abort if another writer appears during the wait.
        for(int i=0;i<120;++i){
            std::this_thread::sleep_for(100ms);
            auto pending=reader.take(); bool fresh=false;
            for(auto it=pending.begin();it!=pending.end();++it){
                if(!it->info().valid())continue;
                if(it->info().publication_handle().delegate().handle()!=sources.begin()->first || it->data().mode_machine()!=1) return 4;
                fresh=true;
            }
            if(!fresh || arm_sdk_frames.load()!=0){std::cerr<<"Feedback interrupted or arm traffic detected\n";return 4;}
        }
        int fsm_id = -1, fsm_mode = -1;
        bool arm_sdk_on = false;
        std::vector<int> avail_ids;
        std::vector<std::string> avail_names;
        int r1 = loco.GetFsmId(fsm_id);
        int r2 = loco.GetFsmMode(fsm_mode);
        int r3 = loco.GetArmSdkStatus(arm_sdk_on);
        int r4 = loco.GetAvailableFsmIds(avail_ids, avail_names);
        const bool arm_mode = r1==0 && (fsm_id==4 || fsm_id==703);
        valid = arm_mode && r2==0 && r3==0 && !arm_sdk_on;
        std::cout<<"arm_sdk_fsm="<<(r1 ? "UNKNOWN" : arm_mode ? "SUPPORTED" : "UNSUPPORTED")<<"\n";
        auto show = [](const char* name, int rc, std::string value) {
            std::cout << name << ": rc=" << rc << " " << (rc ? "UNKNOWN" : value)
                      << (rc==3104 ? " (timeout)" : "") << "\n";
        };
        show("GetFsmId",r1,"fsm_id="+std::to_string(fsm_id));
        show("GetFsmMode",r2,"fsm_mode="+std::to_string(fsm_mode));
        show("GetArmSdkStatus",r3,arm_sdk_on ? "enabled=true" : "enabled=false");
        if (r4 == 0) {
            std::ostringstream os;
            os << "count=" << avail_ids.size() << " [";
            for (size_t i = 0; i < avail_ids.size(); ++i) {
                if (i) os << ", ";
                os << avail_ids[i];
                if (i < avail_names.size() && !avail_names[i].empty()) {
                    os << ":" << avail_names[i];
                }
            }
            os << "]";
            show("GetAvailableFsmIds", r4, os.str());
        } else {
            show("GetAvailableFsmIds", r4, "");
        }
    } else if (!skip_rpc && sources.size() > 1) {
        std::cout << "\n[SKIPPED] 检测到多路发布源，已自动跳过 sport RPC 查询以避免跨机型误发。\n";
    }

    valid = valid && arm_sdk_frames.load()==0;
    std::cout << "feedback_checks=" << (valid ? "OK" : "REVIEW")
              << " (diagnostics only, no motion authorization)\n";
    return valid ? 0 : 4;
} catch (const std::exception& e) {
    std::cerr << "h2_arm_status error: " << e.what() << "\n";
    return 1;
}
