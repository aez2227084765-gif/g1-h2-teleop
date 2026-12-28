// Controlled single-finger small-amplitude verification for Revo 2 Touch.
// Default 'dry' mode performs read-only prechecks (0 setter calls).
// 'execute' mode moves ONLY one finger within strict bounds and returns to baseline.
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
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include "stark-sdk.h"

using namespace std::chrono;
using Clock = steady_clock;

namespace {

constexpr uint32_t kBaudrate = 460800;
constexpr int kMinAbsDelta = 10;
constexpr int kMaxAbsDelta = 100;
constexpr int kMinSpeed = 100;
constexpr int kMaxSpeed = 300;
constexpr int kDefaultSpeed = 150;
constexpr int kMinSafePos = 20;
constexpr int kMaxSafePos = 900;
constexpr int kMaxThumbSafePos = 550;
constexpr int kMaxBaselineJitter = 5;
constexpr int kMaxBaselineSpeed = 10;
constexpr int kMaxOtherDrift = 15;
constexpr int kMaxOvershoot = 25;
constexpr int kMaxReverseDrift = 20;
constexpr int kMaxCurrentRaw = 500;
constexpr int kFrameIntervalMs = 50;

std::atomic<bool> g_stop_requested{false};
void handle_signal(int) { g_stop_requested.store(true); }

int parse_side(const std::string& s) {
    if (s == "left") return 0;
    if (s == "right") return 1;
    throw std::invalid_argument("invalid side (expected left|right)");
}

int parse_finger(const std::string& f, StarkFingerId& out_id) {
    if (f == "thumb")     { out_id = STARK_FINGER_ID_THUMB;     return 0; }
    if (f == "thumb_aux") { out_id = STARK_FINGER_ID_THUMB_AUX; return 1; }
    if (f == "index")     { out_id = STARK_FINGER_ID_INDEX;     return 2; }
    if (f == "middle")    { out_id = STARK_FINGER_ID_MIDDLE;    return 3; }
    if (f == "ring")      { out_id = STARK_FINGER_ID_RING;      return 4; }
    if (f == "pinky")     { out_id = STARK_FINGER_ID_PINKY;     return 5; }
    throw std::invalid_argument("invalid finger name");
}

int parse_strict_int(const char* text, const char* label) {
    if (!text || *text == '\0') throw std::invalid_argument(label);
    char* end = nullptr;
    long v = std::strtol(text, &end, 10);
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
            throw std::runtime_error("turbo mode is enabled; refusing motion test");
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
};

struct MotorStopGuard {
    DeviceHandler* bus{nullptr};
    uint8_t id{0};
    StarkFingerId finger{STARK_FINGER_ID_INDEX};
    bool armed{false};

    void stop_now() noexcept {
        if (armed && bus) {
            stark_set_finger_speed(bus, id, finger, 0);
            armed = false;
        }
    }
    ~MotorStopGuard() { stop_now(); }
};

void append_sample(std::ostream& os, const Sample& s) {
    os << ',' << s.us;
    for (int i = 0; i < 6; ++i) {
        os << ',' << s.pos[i] << ',' << s.speed[i] << ',' << s.current[i] << ',' << s.state[i];
    }
}

void check_common_safety(const Sample hands[2]) {
    for (int s = 0; s < 2; ++s) {
        for (int i = 0; i < 6; ++i) {
            if (std::abs(hands[s].current[i]) > kMaxCurrentRaw) {
                throw std::runtime_error("current limit exceeded");
            }
            if (hands[s].state[i] == int(MOTOR_STATE_STALL) ||
                hands[s].state[i] == int(MOTOR_STATE_TURBO)) {
                throw std::runtime_error("motor stall or turbo state detected");
            }
        }
    }
}

}  // namespace

int main(int argc, char** argv) try {
    g_stop_requested.store(false);
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    if (argc < 5 || argc > 6) {
        std::cerr << "Usage: revo_nudge <dry|execute> <left|right> "
                     "<thumb|thumb_aux|index|middle|ring|pinky> <delta> [speed]\n";
        return 2;
    }

    const std::string mode = argv[1];
    if (mode != "dry" && mode != "execute") {
        throw std::invalid_argument("mode must be dry or execute");
    }
    const bool execute = (mode == "execute");
    const int side_idx = parse_side(argv[2]);
    StarkFingerId finger_enum = STARK_FINGER_ID_INDEX;
    const int finger_idx = parse_finger(argv[3], finger_enum);
    const int delta = parse_strict_int(argv[4], "invalid delta");
    const int speed = (argc == 6) ? parse_strict_int(argv[5], "invalid speed") : kDefaultSpeed;

    if (std::abs(delta) < kMinAbsDelta || std::abs(delta) > kMaxAbsDelta) {
        throw std::invalid_argument("delta out of safe bounds (|delta| must be 10..100)");
    }
    if (speed < kMinSpeed || speed > kMaxSpeed) {
        throw std::invalid_argument("speed out of safe bounds (speed must be 100..300)");
    }

    init_logging(LogLevel::LOG_LEVEL_ERROR);
    Hand left("/dev/ttyUN0", 126, 2);
    Hand right("/dev/ttyUN1", 127, 1);
    Hand* target_hand = (side_idx == 0) ? &left : &right;

    MotorStopGuard guard{target_hand->bus.get(), target_hand->id, finger_enum, false};

    const auto start = Clock::now();
    int min_pos[2][6]{};
    int max_pos[2][6]{};
    int base_all[2][6]{};

    // Phase 0: 10 frames (0.5 s) stationary baseline check (zero commands).
    for (int frame = 0; frame < 10; ++frame) {
        if (g_stop_requested.load()) throw std::runtime_error("interrupted during baseline");
        const auto tick = Clock::now();
        Sample cur[2] = {left.read(start), right.read(start)};
        check_common_safety(cur);

        for (int s = 0; s < 2; ++s) {
            for (int i = 0; i < 6; ++i) {
                if (std::abs(cur[s].speed[i]) > kMaxBaselineSpeed) {
                    throw std::runtime_error("hand not stationary during baseline");
                }
                if (frame == 0) {
                    min_pos[s][i] = max_pos[s][i] = cur[s].pos[i];
                } else {
                    min_pos[s][i] = std::min(min_pos[s][i], cur[s].pos[i]);
                    max_pos[s][i] = std::max(max_pos[s][i], cur[s].pos[i]);
                    if (max_pos[s][i] - min_pos[s][i] > kMaxBaselineJitter) {
                        throw std::runtime_error("baseline position jitter exceeded 5 raw units");
                    }
                }
                base_all[s][i] = cur[s].pos[i];
            }
        }

        std::ostringstream row;
        row << frame << ",0," << side_idx << ',' << finger_idx << ",-1";
        append_sample(row, cur[0]);
        append_sample(row, cur[1]);
        std::cout << row.str() << std::endl;
        if (!std::cout) return 1;
        if (frame < 9 || execute) {
            std::this_thread::sleep_until(tick + milliseconds(kFrameIntervalMs));
        }
    }

    const int base_pos = base_all[side_idx][finger_idx];
    const int target_pos = base_pos + delta;
    const int upper_limit = (finger_idx <= 1) ? kMaxThumbSafePos : kMaxSafePos;
    if (target_pos < kMinSafePos || target_pos > upper_limit) {
        throw std::runtime_error("target position outside safe margin");
    }

    if (!execute) {
        return 0;
    }

    const int low_bound = std::min(base_pos, target_pos) - kMaxReverseDrift;
    const int high_bound = std::max(base_pos, target_pos) + kMaxOvershoot;

    // Phases 1..3: nudge (10..29), return (30..49), settle (50..59).
    for (int frame = 10; frame < 60; ++frame) {
        if (g_stop_requested.load()) {
            guard.stop_now();
            throw std::runtime_error("interrupted by signal; motor stopped");
        }
        const auto tick = Clock::now();
        int phase = 1;
        int cmd_pos = target_pos;
        if (frame == 10) {
            guard.armed = true;
            stark_set_finger_position_with_speed(
                target_hand->bus.get(), target_hand->id, finger_enum,
                static_cast<uint16_t>(target_pos), static_cast<uint16_t>(speed));
        } else if (frame == 30) {
            phase = 2;
            cmd_pos = base_pos;
            stark_set_finger_position_with_speed(
                target_hand->bus.get(), target_hand->id, finger_enum,
                static_cast<uint16_t>(base_pos), static_cast<uint16_t>(speed));
        } else if (frame == 50) {
            phase = 3;
            cmd_pos = base_pos;
            guard.stop_now();
        } else if (frame > 30 && frame < 50) {
            phase = 2;
            cmd_pos = base_pos;
        } else if (frame > 50) {
            phase = 3;
            cmd_pos = base_pos;
        }

        Sample cur[2] = {left.read(start), right.read(start)};
        check_common_safety(cur);

        for (int s = 0; s < 2; ++s) {
            for (int i = 0; i < 6; ++i) {
                if (s == side_idx && i == finger_idx) {
                    if (cur[s].pos[i] < low_bound || cur[s].pos[i] > high_bound) {
                        guard.stop_now();
                        throw std::runtime_error("target finger exceeded trajectory envelope");
                    }
                } else if (std::abs(cur[s].pos[i] - base_all[s][i]) > kMaxOtherDrift) {
                    guard.stop_now();
                    throw std::runtime_error("non-target channel moved beyond isolation threshold");
                }
            }
        }

        std::ostringstream row;
        row << frame << ',' << phase << ',' << side_idx << ',' << finger_idx << ',' << cmd_pos;
        append_sample(row, cur[0]);
        append_sample(row, cur[1]);
        std::cout << row.str() << std::endl;
        if (!std::cout) {
            guard.stop_now();
            return 1;
        }
        if (frame < 59) {
            std::this_thread::sleep_until(tick + milliseconds(kFrameIntervalMs));
        }
    }

    guard.stop_now();
    return 0;
} catch (const std::exception& e) {
    std::cerr << "RevoNudge: " << e.what() << std::endl;
    return 1;
}
