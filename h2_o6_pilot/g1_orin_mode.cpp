// Onboard G1 Orin helper (runs on 192.168.123.164 via eth0):
// Safely queries, releases, or restores Unitree high-level motion service (ai_sport)
// via MotionSwitcherClient so direct rt/lowcmd low-level control has zero competing writers.
#include <atomic>
#include <chrono>
#include <iostream>
#include <string>
#include <thread>
#include <dds/dds.h>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <unitree/robot/channel/channel_factory.hpp>

using namespace std::chrono_literals;

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "Usage: g1_orin_mode <eth0> <status|release|restore>\n";
        return 2;
    }
    const std::string iface = argv[1];
    const std::string action = argv[2];
    if (action != "status" && action != "release" && action != "restore") {
        std::cerr << "ERROR: action must be status, release, or restore\n";
        return 2;
    }

    auto* factory = unitree::robot::ChannelFactory::Instance();
    factory->Init(0, iface);

    std::atomic<unsigned> lc_frames{0};
    auto lc_sub = factory->CreateRecvChannel<unitree_hg::msg::dds_::LowCmd_>(
        "rt/lowcmd", [&](const void*) { lc_frames.fetch_add(1); }, 0);
    auto reader = lc_sub->GetReader()->GetNative().delegate()->get_ddsc_entity();

    unitree::robot::b2::MotionSwitcherClient msc;
    msc.SetTimeout(4.0f);
    msc.Init();

    auto sample_lowcmd = [&](int ms) -> unsigned {
        lc_frames.store(0);
        std::this_thread::sleep_for(std::chrono::milliseconds(ms));
        return lc_frames.load();
    };

    std::this_thread::sleep_for(400ms);
    std::string form, name;
    int rc = msc.CheckMode(form, name);
    unsigned frames = sample_lowcmd(600);
    int pubs = dds_get_matched_publications(reader, nullptr, 0);

    std::cout << "CheckMode rc=" << rc
              << " form=" << (form.empty() ? "NONE" : form)
              << " name=" << (name.empty() ? "NONE" : name)
              << " lowcmd_frames_600ms=" << frames
              << " lowcmd_pubs=" << pubs << std::endl;

    if (action == "status") {
        std::cout.flush();
        std::_Exit(rc == 0 ? 0 : 1);
    }

    if (action == "release") {
        if (rc != 0) {
            std::cerr << "ERROR: MotionSwitcherClient::CheckMode failed rc=" << rc << std::endl;
            std::_Exit(3);
        }
        for (int attempt = 0; attempt < 8; ++attempt) {
            if (name.empty() && frames == 0) {
                std::cout << "RELEASE_OK (ai_sport stopped, rt/lowcmd idle)" << std::endl;
                std::cout.flush();
                std::_Exit(0);
            }
            if (!name.empty()) {
                int rel_rc = msc.ReleaseMode();
                std::cout << "ReleaseMode attempt=" << (attempt + 1) << " rc=" << rel_rc << std::endl;
            }
            std::this_thread::sleep_for(1200ms);
            form.clear();
            name.clear();
            rc = msc.CheckMode(form, name);
            frames = sample_lowcmd(600);
            std::cout << "After release: rc=" << rc
                      << " name=" << (name.empty() ? "NONE" : name)
                      << " lowcmd_frames_600ms=" << frames << std::endl;
        }
        std::cerr << "ERROR: ReleaseMode did not clear rt/lowcmd in time." << std::endl;
        std::_Exit(4);
    }

    if (action == "restore") {
        int sel_rc = msc.SelectMode("ai");
        std::cout << "SelectMode(ai) rc=" << sel_rc << std::endl;
        for (int attempt = 0; attempt < 8; ++attempt) {
            std::this_thread::sleep_for(1000ms);
            form.clear();
            name.clear();
            rc = msc.CheckMode(form, name);
            frames = sample_lowcmd(500);
            std::cout << "After restore: rc=" << rc
                      << " name=" << (name.empty() ? "NONE" : name)
                      << " lowcmd_frames_500ms=" << frames << std::endl;
            if (rc == 0 && !name.empty() && frames > 0) {
                std::cout << "RESTORE_OK (ai_sport active)" << std::endl;
                std::cout.flush();
                std::_Exit(0);
            }
        }
        std::cerr << "WARN: SelectMode(ai) returned rc=" << sel_rc << " but ai_sport not confirmed active yet." << std::endl;
        std::_Exit(5);
    }

    std::_Exit(0);
}
