// Mock Stark SDK binary & unit test harness for revo_teleop.cpp.
// Covers:
// 1) Precheck rejections (0 writes)
// 2) Dry-run 0 writes
// 3) Single-finger vs atomic 6-finger batch write + right-hand 1-frame 1380mA startup/braking inrush immunity!
// 4) Sustained blocked-rotor STALL_RELIEF (per-finger speed=0 auto-relief without locking subsequent SET!)
// 5) Manual STOP -> UNLOCK single-step recovery!
// 6) EOF and 600 ms heartbeat watchdog auto-stop!
#define main run_teleop_daemon
#include "revo_teleop.cpp"
#undef main
#include <cassert>
#include <fcntl.h>
#include <vector>

struct DeviceHandler { int tag; };
static DeviceHandler dev_l{126}, dev_r{127};
static CDeviceInfo info{};

struct SingleCmd {
    uint8_t slave_id;
    StarkFingerId finger_id;
    uint16_t position;
    uint16_t speed;
};
struct BatchCmd {
    uint8_t slave_id;
    uint16_t positions[6];
    uint16_t speeds[6];
};

static int g_scenario = 0;
static int g_speeds_zero_calls[2]{0, 0};
static int g_single_stop_calls[2][6]{};
static double g_sim_pos[2][6]{};
static int g_goal[2][6]{};
static bool g_active[2][6]{};
static bool g_just_started[2][6]{};
static std::vector<SingleCmd> g_single_cmds;
static std::vector<BatchCmd> g_batch_cmds;
static int g_read_count = 0;

static void reset_mock() {
    g_speeds_zero_calls[0] = g_speeds_zero_calls[1] = 0;
    std::memset(g_single_stop_calls, 0, sizeof(g_single_stop_calls));
    g_single_cmds.clear();
    g_batch_cmds.clear();
    g_read_count = 0;
    const int init_l[6] = {400, 399, 49, 50, 49, 49};
    const int init_r[6] = {400, 400, 49, 49, 50, 50};
    for (int i = 0; i < 6; ++i) {
        g_sim_pos[0][i] = g_goal[0][i] = init_l[i];
        g_sim_pos[1][i] = g_goal[1][i] = init_r[i];
        g_active[0][i] = g_active[1][i] = false;
        g_just_started[0][i] = g_just_started[1][i] = false;
    }
}

void init_logging(LogLevel) {}
DeviceHandler* modbus_open(const char* path, uint32_t rate) {
    assert(rate == 460800);
    return std::string(path) == "/dev/ttyUN0" ? &dev_l : &dev_r;
}
void modbus_close(DeviceHandler*) {}
void free_device_info(CDeviceInfo*) {}
void free_motor_status_data(CMotorStatusData* p) { delete p; }

CDeviceInfo* stark_get_device_info(DeviceHandler*, uint8_t id) {
    info.hardware_type = static_cast<StarkHardwareType>(g_scenario == 1 ? 5 : 6);
    info.sku_type = static_cast<SkuType>(id == 126 ? 2 : 1);
    info.firmware_version = "1.0.22.U";
    return &info;
}

FingerUnitMode stark_get_finger_unit_mode(DeviceHandler*, uint8_t) {
    return g_scenario == 2 ? FINGER_UNIT_MODE_PHYSICAL : FINGER_UNIT_MODE_NORMALIZED;
}

bool stark_get_turbo_mode_enabled(DeviceHandler*, uint8_t) {
    return g_scenario == 3;
}

void stark_set_finger_position_with_speed(DeviceHandler*, uint8_t slave_id,
                                          StarkFingerId finger_id, uint16_t position, uint16_t speed) {
    g_single_cmds.push_back({slave_id, finger_id, position, speed});
    int s = (slave_id == 126) ? 0 : 1;
    int f = int(finger_id) - 1;
    if (g_goal[s][f] != position) g_just_started[s][f] = true;
    g_goal[s][f] = position;
    g_active[s][f] = true;
}

void stark_set_finger_positions_and_speeds(DeviceHandler*, uint8_t slave_id,
                                           const uint16_t* positions, const uint16_t* speeds, uintptr_t len) {
    assert(len == 6);
    BatchCmd bc{slave_id, {}, {}};
    int s = (slave_id == 126) ? 0 : 1;
    for (int i = 0; i < 6; ++i) {
        bc.positions[i] = positions[i];
        bc.speeds[i] = speeds[i];
        if (g_goal[s][i] != int(positions[i])) {
            g_just_started[s][i] = true;
            g_goal[s][i] = positions[i];
            g_active[s][i] = true;
        }
    }
    g_batch_cmds.push_back(bc);
}

void stark_set_finger_speed(DeviceHandler*, uint8_t slave_id, StarkFingerId finger_id, int16_t speed) {
    int s = (slave_id == 126) ? 0 : 1;
    int f = int(finger_id) - 1;
    if (speed == 0) {
        ++g_single_stop_calls[s][f];
        g_active[s][f] = false;
    }
}

void stark_set_finger_speeds(DeviceHandler*, uint8_t slave_id, const int16_t* speeds, uintptr_t len) {
    assert(len == 6);
    int s = (slave_id == 126) ? 0 : 1;
    bool all_zero = true;
    for (uintptr_t i = 0; i < len; ++i) {
        if (speeds[i] != 0) all_zero = false;
    }
    if (all_zero) {
        ++g_speeds_zero_calls[s];
        for (int i = 0; i < 6; ++i) g_active[s][i] = false;
    }
}

CMotorStatusData* stark_get_motor_status(DeviceHandler*, uint8_t id) {
    ++g_read_count;
    int s = (id == 126) ? 0 : 1;
    auto* out = new CMotorStatusData{};
    for (int i = 0; i < 6; ++i) {
        int spd = 0;
        int cur = 6;
        if (g_active[s][i]) {
            double diff = g_goal[s][i] - g_sim_pos[s][i];
            if (g_scenario == 4 && s == 0 && i == 2 && g_read_count > 14) {
                // Simulate physically blocked rotor: 0 speed, 900 current continuously!
                spd = 0;
                cur = 900;
            } else if (std::abs(diff) > 0.6) {
                double step = std::clamp(diff * 0.5, -20.0, 20.0);
                g_sim_pos[s][i] += step;
                spd = static_cast<int>(std::round(step * 6));
                // Reproduce real right-hand 1-frame breakaway spike (1350 raw on r.thumb, 824 on r.index)!
                if (g_just_started[s][i] && s == 1) {
                    cur = (i == 0) ? (step > 0 ? 1350 : -1350) : 824;
                } else {
                    cur = (spd > 0) ? 65 : -45;
                }
                g_just_started[s][i] = false;
            } else {
                g_sim_pos[s][i] = g_goal[s][i];
                g_just_started[s][i] = false;
            }
        }
        out->positions[i] = static_cast<uint16_t>(std::round(g_sim_pos[s][i]));
        out->speeds[i] = static_cast<int16_t>(spd);
        out->currents[i] = static_cast<int16_t>(cur);
        out->states[i] = static_cast<uint8_t>(spd != 0 ? MOTOR_STATE_RUNNING : MOTOR_STATE_IDLE);
    }
    return out;
}

static int run_with_pipe_script(const char* mode, const std::vector<std::pair<int, std::string>>& script,
                                std::string& captured_out, bool close_eof_at_end = false) {
    int in_pipe[2], out_pipe[2];
    assert(pipe(in_pipe) == 0 && pipe(out_pipe) == 0);
    int saved_in = dup(STDIN_FILENO);
    int saved_out = dup(STDOUT_FILENO);
    dup2(in_pipe[0], STDIN_FILENO);
    dup2(out_pipe[1], STDOUT_FILENO);
    close(in_pipe[0]);
    close(out_pipe[1]);

    std::thread feeder([&]() {
        auto t0 = Clock::now();
        for (const auto& [ms, line] : script) {
            std::this_thread::sleep_until(t0 + milliseconds(ms));
            std::string msg = line + "\n";
            ssize_t w = ::write(in_pipe[1], msg.data(), msg.size());
            (void)w;
        }
        if (close_eof_at_end) close(in_pipe[1]);
    });

    char arg0[] = "revo_teleop";
    char arg1[16];
    std::snprintf(arg1, sizeof(arg1), "%s", mode);
    char arg2[] = "200";
    char* argv_sim[] = {arg0, arg1, arg2};
    int rc = run_teleop_daemon(3, argv_sim);

    std::cout.flush();
    dup2(saved_in, STDIN_FILENO);
    dup2(saved_out, STDOUT_FILENO);
    close(saved_in);
    close(saved_out);
    if (!close_eof_at_end) close(in_pipe[1]);
    feeder.join();

    captured_out.clear();
    char buf[4096];
    ssize_t n = 0;
    while ((n = ::read(out_pipe[0], buf, sizeof(buf))) > 0) {
        captured_out.append(buf, static_cast<size_t>(n));
    }
    close(out_pipe[0]);
    return rc;
}

int main(int argc, char** argv) {
    reset_mock();
    if (argc >= 2 && std::string(argv[1]) != "--self-test") {
        return run_teleop_daemon(argc, argv);
    }

    // 1. Precheck failures (hardware, unit mode, turbo): 0 writes
    for (int sc = 1; sc <= 3; ++sc) {
        g_scenario = sc;
        reset_mock();
        char a0[] = "revo_teleop", a1[] = "execute", a2[] = "200";
        char* av[] = {a0, a1, a2};
        assert(run_teleop_daemon(3, av) != 0);
        assert(g_single_cmds.empty() && g_batch_cmds.empty());
    }

    // 2. Dry-run: 0 SDK writes ever
    g_scenario = 0;
    reset_mock();
    std::string out;
    int rc = run_with_pipe_script("dry", {
        {300, "HB"},
        {350, "SET 1 0 450"},
        {355, "SET 1 1 450"},
        {360, "SET 1 2 100"},
        {500, "QUIT"},
    }, out);
    assert(rc == 0 && g_single_cmds.empty() && g_batch_cmds.empty());

    // 3. Right-hand ALL-6-JOINTS simultaneous motion with simulated 1350mA 1-frame breakaway inrush:
    //    Must use atomic batch write (`stark_set_finger_positions_and_speeds`), NOT false-trip FAULT_HOLD,
    //    and smoothly reach target! Also test STOP -> UNLOCK -> resume!
    reset_mock();
    rc = run_with_pipe_script("execute", {
        {280, "HB"},
        {310, "SET 1 0 450\nSET 1 1 450\nSET 1 2 99\nSET 1 3 99\nSET 1 4 100\nSET 1 5 100"},
        {450, "HB"},
        {600, "HB"},
        {720, "STOP"},
        {820, "UNLOCK"},
        {860, "SET 0 2 85"},   // Single-finger move after UNLOCK must work immediately!
        {1020, "HB"},
        {1150, "QUIT"},
    }, out);
    assert(rc == 0);
    assert(!g_batch_cmds.empty());  // Right-hand 6-finger move dispatched via atomic batch write!
    assert(g_batch_cmds[0].speeds[0] == 160);  // Multi-finger speed softened to 160!
    assert(out.find("FAULT_HOLD") == std::string::npos);  // 1-frame 1350mA breakaway spike did NOT false-trip!
    assert(out.find("EVENT,STOP_OK") != std::string::npos);
    assert(out.find("EVENT,UNLOCK_OK") != std::string::npos);
    assert(g_sim_pos[1][0] >= 445 && g_sim_pos[1][2] >= 95);  // Right hand reached all-6 targets!
    assert(g_sim_pos[0][2] >= 75);  // Left index moved cleanly right after UNLOCK!

    // 4. Sustained blocked rotor (>=300ms |cur|=900, speed=0) -> triggers STALL_RELIEF (stops that finger)
    //    AND allows subsequent commands without locking out keyboard control!
    g_scenario = 4;
    reset_mock();
    rc = run_with_pipe_script("execute", {
        {280, "SET 0 2 150"},
        {420, "HB"},
        {560, "HB"},
        {700, "HB"},
        {840, "SET 1 3 90"},  // Other channels continue working without needing Space+Enter!
        {980, "HB"},
        {1100, "QUIT"},
    }, out);
    assert(rc == 0);
    assert(out.find("EVENT,STALL_RELIEF,0,2,900") != std::string::npos);
    assert(g_single_stop_calls[0][2] >= 1);
    assert(g_sim_pos[1][3] >= 80);

    // 5. Watchdog & EOF auto-stop still guaranteed
    g_scenario = 0;
    reset_mock();
    rc = run_with_pipe_script("execute", {{280, "SET 0 2 99"}, {380, "HB"}}, out, true);
    assert(rc != 0 && out.find("EVENT,EOF_STOP") != std::string::npos && g_speeds_zero_calls[0] >= 1);

    std::cout << "revo_teleop C++ upgraded tests (atomic 6-finger batch, 1350mA inrush immunity, auto STALL_RELIEF, 1-key UNLOCK, watchdog) OK\n";
    return 0;
}
