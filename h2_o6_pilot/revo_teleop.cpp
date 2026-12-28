// Supervised 20 Hz dual-hand teleoperation daemon for Revo 2 Touch on PC2.
// - 'dry' mode: streams live 12-channel feedback with 0 SDK setter calls.
// - 'execute' mode:
//   * 1 changed finger -> single-finger write; >=2 changed fingers -> 1 atomic batch write
//     (avoids 6-packet RS485 burst & softens multi-finger simultaneous ramp).
//   * Filters 1-2 frame motor startup/braking inrush spikes; detects sustained true stall
//     and applies per-finger automatic speed=0 relief without locking out keyboard control.
//   * 600 ms heartbeat / EOF watchdog auto-stop.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <memory>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>
#include "stark-sdk.h"

using namespace std::chrono;
using Clock = steady_clock;

namespace {

constexpr uint32_t kBaudrate = 460800;
constexpr int kMinSpeed = 100;
constexpr int kMaxSpeed = 350;
constexpr int kDefaultSpeed = 200;
constexpr int kMultiFingerMaxSpeed = 160;
constexpr int kMinThumbSafePos = 20;
constexpr int kMaxThumbSafePos = 550;
constexpr int kMinFingerSafePos = 35;  // Avoids mechanical open backstop (<25) spike
constexpr int kMaxFingerSafePos = 850;
constexpr int kSingleSlewPerFrame = 50;
constexpr int kMultiSlewPerFrame = 30;
constexpr int kMaxBaselineJitter = 5;
constexpr int kMaxBaselineSpeed = 15;
constexpr int kPrecheckCurrentLimit = 550;
// Sustained stall / blocked-rotor thresholds (ignores 1-2 frame acceleration/braking inrush):
constexpr int kBlockedCurrentRaw = 850;
constexpr int kBlockedMaxSpeedRaw = 25;
constexpr int kBlockedFramesTrip = 6;    // 300 ms sustained blocked rotor
constexpr int kExtremeCurrentRaw = 950;
constexpr int kExtremeFramesTrip = 10;   // 500 ms sustained extreme current
constexpr int kStallStateFramesTrip = 3; // 150 ms firmware MOTOR_STATE_STALL
constexpr int kFrameIntervalMs = 50;
constexpr int kInitialGraceMs = 2000;
constexpr int kWatchdogTimeoutMs = 600;

std::atomic<bool> g_stop_requested{false};
void handle_signal(int) { g_stop_requested.store(true); }

StarkFingerId finger_enum(int idx) {
    static constexpr StarkFingerId kIds[6] = {
        STARK_FINGER_ID_THUMB,  STARK_FINGER_ID_THUMB_AUX, STARK_FINGER_ID_INDEX,
        STARK_FINGER_ID_MIDDLE, STARK_FINGER_ID_RING,      STARK_FINGER_ID_PINKY,
    };
    return kIds[idx];
}

int clamp_safe_pos(int finger_idx, int pos) {
    const int lo = (finger_idx <= 1) ? kMinThumbSafePos : kMinFingerSafePos;
    const int hi = (finger_idx <= 1) ? kMaxThumbSafePos : kMaxFingerSafePos;
    return std::clamp(pos, lo, hi);
}

int parse_strict_int(const std::string& text, const char* label) {
    if (text.empty()) throw std::invalid_argument(label);
    char* end = nullptr;
    long v = std::strtol(text.c_str(), &end, 10);
    if (!end || *end != '\0' || v < -10000 || v > 10000) {
        throw std::invalid_argument(label);
    }
    return static_cast<int>(v);
}

struct Sample {
    int64_t us{0};
    int pos[6]{};
    int speed[6]{};
    int current[6]{};
    int state[6]{};
};

struct Hand {
    uint8_t id;
    std::unique_ptr<DeviceHandler, decltype(&modbus_close)> bus;

    Hand(const char* path, uint8_t address, int expected_sku)
        : id(address), bus(modbus_open(path, kBaudrate), modbus_close) {
        if (!bus) throw std::runtime_error(std::string("open failed: ") + path);
        std::unique_ptr<CDeviceInfo, decltype(&free_device_info)> info(
            stark_get_device_info(bus.get(), id), free_device_info);
        if (!info || int(info->hardware_type) != int(STARK_HARDWARE_TYPE_REVO2_TOUCH) ||
            int(info->sku_type) != expected_sku) {
            throw std::runtime_error("device hardware_type or sku_type mismatch");
        }
        if (stark_get_finger_unit_mode(bus.get(), id) != FINGER_UNIT_MODE_NORMALIZED) {
            throw std::runtime_error("finger unit mode is not NORMALIZED (0..1000)");
        }
        if (stark_get_turbo_mode_enabled(bus.get(), id)) {
            throw std::runtime_error("turbo mode is enabled; refusing teleop");
        }
    }

    Sample read(Clock::time_point start) {
        auto raw = stark_get_motor_status(bus.get(), id);
        std::unique_ptr<CMotorStatusData, decltype(&free_motor_status_data)> st(
            raw, free_motor_status_data);
        if (!st) throw std::runtime_error(id == 126 ? "left read timeout" : "right read timeout");
        Sample s;
        s.us = duration_cast<microseconds>(Clock::now() - start).count();
        for (int i = 0; i < 6; ++i) {
            s.pos[i] = int(st->positions[i]);
            s.speed[i] = int(st->speeds[i]);
            s.current[i] = int(st->currents[i]);
            s.state[i] = int(st->states[i]);
        }
        return s;
    }

    void stop_finger(int finger_idx) noexcept {
        if (bus) {
            stark_set_finger_speed(bus.get(), id, finger_enum(finger_idx), 0);
        }
    }

    void stop_all() noexcept {
        if (bus) {
            static constexpr int16_t kZero[6] = {0, 0, 0, 0, 0, 0};
            stark_set_finger_speeds(bus.get(), id, kZero, 6);
        }
    }
};

struct DualStopGuard {
    Hand* hands[2]{nullptr, nullptr};
    bool execute{false};
    bool hand_touched[2]{false, false};

    void stop_touched() noexcept {
        if (!execute) return;
        for (int s = 0; s < 2; ++s) {
            if (hand_touched[s] && hands[s]) {
                hands[s]->stop_all();
                hand_touched[s] = false;
            }
        }
    }
    ~DualStopGuard() { stop_touched(); }
};

}  // namespace

int main(int argc, char** argv) try {
    g_stop_requested.store(false);
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    if (argc < 2 || argc > 3) {
        std::cerr << "Usage: revo_teleop <dry|execute> [speed]\n";
        return 2;
    }
    const std::string mode = argv[1];
    if (mode != "dry" && mode != "execute") {
        throw std::invalid_argument("mode must be dry or execute");
    }
    const bool execute = (mode == "execute");
    const int speed = (argc == 3) ? parse_strict_int(argv[2], "invalid speed") : kDefaultSpeed;
    if (speed < kMinSpeed || speed > kMaxSpeed) {
        throw std::invalid_argument("speed out of safe bounds (100..350)");
    }

    init_logging(LogLevel::LOG_LEVEL_ERROR);
    Hand left("/dev/ttyUN0", 126, 2);
    Hand right("/dev/ttyUN1", 127, 1);
    Hand* hands[2] = {&left, &right};
    DualStopGuard guard{{&left, &right}, execute, {false, false}};

    const auto start = Clock::now();
    int min_pos[2][6]{};
    int max_pos[2][6]{};
    int base_pos[2][6]{};
    Sample cur[2]{};

    // 5-frame (250 ms) stationary precheck before accepting teleop input.
    for (int f = 0; f < 5; ++f) {
        if (g_stop_requested.load()) throw std::runtime_error("interrupted during precheck");
        const auto tick = Clock::now();
        cur[0] = left.read(start);
        cur[1] = right.read(start);
        for (int s = 0; s < 2; ++s) {
            for (int i = 0; i < 6; ++i) {
                if (std::abs(cur[s].current[i]) > kPrecheckCurrentLimit) {
                    throw std::runtime_error("current limit exceeded during precheck");
                }
                if (cur[s].state[i] == int(MOTOR_STATE_STALL) ||
                    cur[s].state[i] == int(MOTOR_STATE_TURBO)) {
                    throw std::runtime_error("stall or turbo detected during precheck");
                }
                if (std::abs(cur[s].speed[i]) > kMaxBaselineSpeed) {
                    throw std::runtime_error("hand not stationary during precheck");
                }
                if (f == 0) {
                    min_pos[s][i] = max_pos[s][i] = cur[s].pos[i];
                } else {
                    min_pos[s][i] = std::min(min_pos[s][i], cur[s].pos[i]);
                    max_pos[s][i] = std::max(max_pos[s][i], cur[s].pos[i]);
                    if (max_pos[s][i] - min_pos[s][i] > kMaxBaselineJitter) {
                        throw std::runtime_error("baseline position jitter exceeded 5");
                    }
                }
                base_pos[s][i] = cur[s].pos[i];
            }
        }
        if (f < 4) std::this_thread::sleep_until(tick + milliseconds(kFrameIntervalMs));
    }

    int cmd_pos[2][6]{};
    int goal_pos[2][6]{};
    bool dirty[2][6]{};
    bool chan_touched[2][6]{};
    int blocked_streak[2][6]{};
    int extreme_streak[2][6]{};
    int stall_streak[2][6]{};
    for (int s = 0; s < 2; ++s) {
        for (int i = 0; i < 6; ++i) {
            cmd_pos[s][i] = goal_pos[s][i] = base_pos[s][i];
        }
    }

    {
        std::ostringstream ready;
        ready << "READY," << mode;
        for (int s = 0; s < 2; ++s) {
            for (int i = 0; i < 6; ++i) ready << ',' << base_pos[s][i];
        }
        std::cout << ready.str() << std::endl;
    }

    auto last_hb = Clock::now();
    bool got_first_hb = false;
    bool paused_lock = false;
    bool stdin_eof = false;
    bool quit_requested = false;
    std::string rx_buf;
    int frame = 0;

    auto clear_streaks = [&]() {
        std::memset(blocked_streak, 0, sizeof(blocked_streak));
        std::memset(extreme_streak, 0, sizeof(extreme_streak));
        std::memset(stall_streak, 0, sizeof(stall_streak));
    };

    auto sync_all_to_measured = [&]() {
        for (int s = 0; s < 2; ++s) {
            for (int i = 0; i < 6; ++i) {
                cmd_pos[s][i] = goal_pos[s][i] = cur[s].pos[i];
                dirty[s][i] = false;
            }
        }
        clear_streaks();
    };

    auto process_line = [&](const std::string& line) {
        if (line.empty()) return;
        last_hb = Clock::now();
        got_first_hb = true;
        std::istringstream iss(line);
        std::string verb;
        iss >> verb;
        if (verb == "HB") {
            return;
        } else if (verb == "SET") {
            int s = -1, f = -1, val = 0;
            if (!(iss >> s >> f >> val) || (s != 0 && s != 1) || f < 0 || f >= 6) return;
            if (paused_lock) return;
            int clamped = clamp_safe_pos(f, val);
            if (clamped != goal_pos[s][f] || clamped != cmd_pos[s][f]) {
                goal_pos[s][f] = clamped;
                dirty[s][f] = true;
                chan_touched[s][f] = true;
            }
        } else if (verb == "RESET") {
            if (paused_lock) return;
            for (int s = 0; s < 2; ++s) {
                for (int i = 0; i < 6; ++i) {
                    if (chan_touched[s][i] || cmd_pos[s][i] != base_pos[s][i]) {
                        goal_pos[s][i] = clamp_safe_pos(i, base_pos[s][i]);
                        dirty[s][i] = true;
                    }
                }
            }
        } else if (verb == "STOP") {
            guard.stop_touched();
            sync_all_to_measured();
            paused_lock = true;
            std::cout << "EVENT,STOP_OK" << std::endl;
        } else if (verb == "UNLOCK") {
            sync_all_to_measured();
            paused_lock = false;
            std::cout << "EVENT,UNLOCK_OK" << std::endl;
        } else if (verb == "QUIT") {
            guard.stop_touched();
            quit_requested = true;
        }
    };

    while (!g_stop_requested.load()) {
        const auto tick = Clock::now();

        // Drain available non-blocking commands on STDIN.
        while (!stdin_eof && !quit_requested) {
            pollfd pfd{STDIN_FILENO, POLLIN, 0};
            int pr = ::poll(&pfd, 1, 0);
            if (pr <= 0) break;
            if (pfd.revents & (POLLIN | POLLHUP | POLLERR)) {
                char chunk[1024];
                ssize_t n = ::read(STDIN_FILENO, chunk, sizeof(chunk));
                if (n <= 0) {
                    stdin_eof = true;
                    break;
                }
                rx_buf.append(chunk, static_cast<size_t>(n));
                if (rx_buf.size() > 65536) throw std::runtime_error("command buffer overflow");
                size_t nl = 0;
                while ((nl = rx_buf.find('\n')) != std::string::npos) {
                    std::string line = rx_buf.substr(0, nl);
                    if (!line.empty() && line.back() == '\r') line.pop_back();
                    rx_buf.erase(0, nl + 1);
                    process_line(line);
                    if (quit_requested) break;
                }
            } else {
                break;
            }
        }

        if (quit_requested) {
            guard.stop_touched();
            std::cout << "EVENT,QUIT_OK" << std::endl;
            return 0;
        }

        if (stdin_eof) {
            guard.stop_touched();
            std::cout << "EVENT,EOF_STOP" << std::endl;
            return 1;
        }

        const auto hb_age_ms = duration_cast<milliseconds>(Clock::now() - last_hb).count();
        const int limit_ms = got_first_hb ? kWatchdogTimeoutMs : kInitialGraceMs;
        if (hb_age_ms > limit_ms) {
            guard.stop_touched();
            std::cout << "EVENT,WATCHDOG_STOP," << hb_age_ms << std::endl;
            return 1;
        }

        // Per-hand command dispatch:
        // - 0 changed channels -> 0 writes
        // - 1 changed channel  -> 1 single-finger write
        // - >=2 changed        -> 1 atomic multi-finger batch write (prevents 6-packet RS485 burst)
        if (!paused_lock) {
            for (int s = 0; s < 2; ++s) {
                int active_cnt = 0;
                int last_idx = -1;
                for (int i = 0; i < 6; ++i) {
                    if (dirty[s][i] || cmd_pos[s][i] != goal_pos[s][i]) {
                        ++active_cnt;
                        last_idx = i;
                    }
                }
                if (active_cnt == 0) continue;

                const int slew = (active_cnt >= 4) ? kMultiSlewPerFrame : kSingleSlewPerFrame;
                const int eff_spd = (active_cnt >= 4) ? std::min(speed, kMultiFingerMaxSpeed) : speed;

                for (int i = 0; i < 6; ++i) {
                    if (dirty[s][i] || cmd_pos[s][i] != goal_pos[s][i]) {
                        int diff = goal_pos[s][i] - cmd_pos[s][i];
                        cmd_pos[s][i] += std::clamp(diff, -slew, slew);
                        if (cmd_pos[s][i] == goal_pos[s][i]) dirty[s][i] = false;
                    }
                }

                if (execute) {
                    guard.hand_touched[s] = true;
                    if (active_cnt == 1) {
                        stark_set_finger_position_with_speed(
                            hands[s]->bus.get(), hands[s]->id, finger_enum(last_idx),
                            static_cast<uint16_t>(cmd_pos[s][last_idx]),
                            static_cast<uint16_t>(eff_spd));
                    } else {
                        uint16_t pos_arr[6];
                        uint16_t spd_arr[6];
                        for (int i = 0; i < 6; ++i) {
                            pos_arr[i] = static_cast<uint16_t>(cmd_pos[s][i]);
                            spd_arr[i] = static_cast<uint16_t>(eff_spd);
                        }
                        stark_set_finger_positions_and_speeds(
                            hands[s]->bus.get(), hands[s]->id, pos_arr, spd_arr, 6);
                    }
                }
            }
        }

        cur[0] = left.read(start);
        cur[1] = right.read(start);

        int relief_flag = paused_lock ? 1 : 0;
        for (int s = 0; s < 2; ++s) {
            for (int i = 0; i < 6; ++i) {
                const int ac = std::abs(cur[s].current[i]);
                const int av = std::abs(cur[s].speed[i]);
                const int st = cur[s].state[i];

                if (st == int(MOTOR_STATE_TURBO)) {
                    // Turbo should never be active; stop hand and lock immediately.
                    paused_lock = true;
                    relief_flag = 1;
                    guard.stop_touched();
                    sync_all_to_measured();
                    std::cout << "EVENT,FAULT_HOLD," << s << ',' << i << ','
                              << cur[s].current[i] << ',' << st << std::endl;
                    break;
                }

                blocked_streak[s][i] = (ac > kBlockedCurrentRaw && av <= kBlockedMaxSpeedRaw)
                                           ? (blocked_streak[s][i] + 1) : 0;
                extreme_streak[s][i] = (ac > kExtremeCurrentRaw)
                                           ? (extreme_streak[s][i] + 1) : 0;
                stall_streak[s][i]   = (st == int(MOTOR_STATE_STALL))
                                           ? (stall_streak[s][i] + 1) : 0;

                if (stall_streak[s][i] >= kStallStateFramesTrip ||
                    blocked_streak[s][i] >= kBlockedFramesTrip ||
                    extreme_streak[s][i] >= kExtremeFramesTrip) {
                    // Per-finger automatic torque relief without brick-locking keyboard control!
                    if (execute) {
                        hands[s]->stop_finger(i);
                    }
                    cmd_pos[s][i] = goal_pos[s][i] = cur[s].pos[i];
                    dirty[s][i] = false;
                    blocked_streak[s][i] = extreme_streak[s][i] = stall_streak[s][i] = 0;
                    relief_flag = 2;
                    std::cout << "EVENT,STALL_RELIEF," << s << ',' << i << ','
                              << cur[s].current[i] << ',' << st << ',' << cur[s].pos[i] << std::endl;
                }
            }
        }

        std::ostringstream row;
        row << "DATA," << frame << ',' << relief_flag;
        for (int s = 0; s < 2; ++s) {
            row << ',' << cur[s].us;
            for (int i = 0; i < 6; ++i) {
                row << ',' << cmd_pos[s][i] << ',' << cur[s].pos[i] << ','
                    << cur[s].speed[i] << ',' << cur[s].current[i] << ',' << cur[s].state[i];
            }
        }
        std::cout << row.str() << std::endl;
        if (!std::cout) {
            guard.stop_touched();
            return 1;
        }
        ++frame;
        std::this_thread::sleep_until(tick + milliseconds(kFrameIntervalMs));
    }

    guard.stop_touched();
    std::cout << "EVENT,SIGNAL_STOP" << std::endl;
    return 0;
} catch (const std::exception& e) {
    std::cerr << "RevoTeleop: " << e.what() << std::endl;
    return 1;
}
