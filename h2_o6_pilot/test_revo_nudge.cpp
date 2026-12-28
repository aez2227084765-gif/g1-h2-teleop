#define main run_nudge
#include "revo_nudge.cpp"
#undef main
#include <cassert>
#include <vector>

struct DeviceHandler { int tag; };
static DeviceHandler dev_l{126}, dev_r{127};
static CDeviceInfo info{};

struct PosCmd {
    uint8_t slave_id;
    StarkFingerId finger_id;
    uint16_t position;
    uint16_t speed;
};
struct SpdCmd {
    uint8_t slave_id;
    StarkFingerId finger_id;
    int16_t speed;
};

static int scenario = 0;
static int read_calls = 0;
static double sim_pos[2][6]{};
static int target_goal[2][6]{};
static bool has_goal[2][6]{};
static std::vector<PosCmd> pos_cmds;
static std::vector<SpdCmd> spd_cmds;

static void reset_sim() {
    read_calls = 0;
    pos_cmds.clear();
    spd_cmds.clear();
    const int init_l[6] = {400, 399, 49, 50, 49, 49};
    const int init_r[6] = {400, 400, 49, 49, 50, 50};
    for (int i = 0; i < 6; ++i) {
        sim_pos[0][i] = init_l[i];
        sim_pos[1][i] = init_r[i];
        target_goal[0][i] = init_l[i];
        target_goal[1][i] = init_r[i];
        has_goal[0][i] = false;
        has_goal[1][i] = false;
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
    info.hardware_type = static_cast<StarkHardwareType>(scenario == 1 ? 5 : 6);
    info.sku_type = static_cast<SkuType>(scenario == 2 ? 3 : (id == 126 ? 2 : 1));
    info.firmware_version = "1.0.22.U";
    return &info;
}

FingerUnitMode stark_get_finger_unit_mode(DeviceHandler*, uint8_t) {
    return scenario == 3 ? FINGER_UNIT_MODE_PHYSICAL : FINGER_UNIT_MODE_NORMALIZED;
}

bool stark_get_turbo_mode_enabled(DeviceHandler*, uint8_t) {
    return scenario == 4;
}

void stark_set_finger_position_with_speed(DeviceHandler*, uint8_t slave_id,
                                          StarkFingerId finger_id, uint16_t position, uint16_t speed) {
    pos_cmds.push_back({slave_id, finger_id, position, speed});
    int s = (slave_id == 126) ? 0 : 1;
    int f = int(finger_id) - 1;
    target_goal[s][f] = position;
    has_goal[s][f] = true;
}

void stark_set_finger_speed(DeviceHandler*, uint8_t slave_id, StarkFingerId finger_id, int16_t speed) {
    spd_cmds.push_back({slave_id, finger_id, speed});
    int s = (slave_id == 126) ? 0 : 1;
    int f = int(finger_id) - 1;
    if (speed == 0) has_goal[s][f] = false;
}

CMotorStatusData* stark_get_motor_status(DeviceHandler*, uint8_t id) {
    ++read_calls;
    int s = (id == 126) ? 0 : 1;
    auto* out = new CMotorStatusData{};
    for (int i = 0; i < 6; ++i) {
        int spd = 0;
        if (has_goal[s][i]) {
            double diff = target_goal[s][i] - sim_pos[s][i];
            if (std::abs(diff) > 0.6) {
                double step = std::clamp(diff * 0.45, -18.0, 18.0);
                sim_pos[s][i] += step;
                spd = static_cast<int>(std::round(step * 6));
            } else {
                sim_pos[s][i] = target_goal[s][i];
            }
        }
        out->positions[i] = static_cast<uint16_t>(std::round(sim_pos[s][i]));
        out->speeds[i] = static_cast<int16_t>(spd);
        out->currents[i] = static_cast<int16_t>(spd != 0 ? (spd > 0 ? 45 : -45) : 8);
        out->states[i] = static_cast<uint8_t>(spd != 0 ? MOTOR_STATE_RUNNING : MOTOR_STATE_IDLE);
    }
    // Fault injections during Phase 1 (after 20 baseline reads = 10 frames * 2 hands)
    if (read_calls > 22) {
        if (scenario == 5 && s == 0) out->currents[2] = 560;                 // Over-current
        if (scenario == 6 && s == 0) out->states[2] = MOTOR_STATE_STALL;     // Motor stall
        if (scenario == 7 && s == 0) out->positions[3] = 75;                 // Neighbor finger crosstalk (+25)
        if (scenario == 8 && s == 0) out->positions[2] = 10;                 // Wrong-way runaway (< 49-20)
    }
    return out;
}

static int invoke(std::vector<const char*> args) {
    std::ostringstream sink;
    auto* old_buf = std::cout.rdbuf(sink.rdbuf());
    int rc = run_nudge(static_cast<int>(args.size()), const_cast<char**>(args.data()));
    std::cout.rdbuf(old_buf);
    return rc;
}

int main() {
    // 1. Dry-run precheck: 0 setter calls, 20 status reads (10 frames * 2 hands)
    scenario = 0;
    reset_sim();
    assert(invoke({"revo_nudge", "dry", "left", "index", "50", "150"}) == 0);
    assert(read_calls == 20 && pos_cmds.empty() && spd_cmds.empty());

    // 2. CLI & safety bound rejections (0 setter calls)
    for (auto bad_delta : {"5", "-9", "101", "-120", "abc"}) {
        reset_sim();
        assert(invoke({"revo_nudge", "execute", "left", "index", bad_delta, "150"}) != 0);
        assert(pos_cmds.empty() && spd_cmds.empty());
    }
    for (auto bad_speed : {"99", "301", "0"}) {
        reset_sim();
        assert(invoke({"revo_nudge", "execute", "left", "index", "50", bad_speed}) != 0);
        assert(pos_cmds.empty() && spd_cmds.empty());
    }
    // Safe position floor rejection: index base=49, delta=-35 -> target=14 < 20
    reset_sim();
    assert(invoke({"revo_nudge", "execute", "left", "index", "-35", "150"}) != 0);
    assert(pos_cmds.empty() && spd_cmds.empty());
    // Thumb safe ceiling rejection: thumb base=400, delta=+160 rejected by delta, and if base=480, +80 -> 560 > 550
    reset_sim();
    sim_pos[0][0] = 480;
    assert(invoke({"revo_nudge", "execute", "left", "thumb", "80", "150"}) != 0);
    assert(pos_cmds.empty() && spd_cmds.empty());

    // 3. Hardware, SKU, unit-mode, turbo-mode precheck rejections (0 setter calls)
    for (int sc = 1; sc <= 4; ++sc) {
        scenario = sc;
        reset_sim();
        assert(invoke({"revo_nudge", "execute", "left", "index", "50", "150"}) != 0);
        assert(pos_cmds.empty() && spd_cmds.empty());
    }

    // 4. Normal closed-loop execute (left index +50, speed 150)
    scenario = 0;
    reset_sim();
    assert(invoke({"revo_nudge", "execute", "left", "index", "50", "150"}) == 0);
    assert(read_calls == 120);  // 60 frames * 2 hands
    assert(pos_cmds.size() == 2);
    assert(pos_cmds[0].slave_id == 126 && pos_cmds[0].finger_id == STARK_FINGER_ID_INDEX &&
           pos_cmds[0].position == 99 && pos_cmds[0].speed == 150);
    assert(pos_cmds[1].slave_id == 126 && pos_cmds[1].finger_id == STARK_FINGER_ID_INDEX &&
           pos_cmds[1].position == 49 && pos_cmds[1].speed == 150);
    assert(spd_cmds.size() == 1 && spd_cmds[0].slave_id == 126 &&
           spd_cmds[0].finger_id == STARK_FINGER_ID_INDEX && spd_cmds[0].speed == 0);

    // 5. Normal closed-loop execute on right hand negative delta (right thumb -40 from 400 -> 360 -> 400)
    reset_sim();
    assert(invoke({"revo_nudge", "execute", "right", "thumb", "-40", "180"}) == 0);
    assert(pos_cmds.size() == 2 && pos_cmds[0].slave_id == 127 &&
           pos_cmds[0].finger_id == STARK_FINGER_ID_THUMB && pos_cmds[0].position == 360);
    assert(pos_cmds[1].position == 400 && spd_cmds.size() == 1 && spd_cmds[0].speed == 0);

    // 6. Real-time fault aborts (over-current, stall, crosstalk, runaway) must issue immediate speed=0 stop!
    for (int sc = 5; sc <= 8; ++sc) {
        scenario = sc;
        reset_sim();
        assert(invoke({"revo_nudge", "execute", "left", "index", "50", "150"}) != 0);
        assert(pos_cmds.size() == 1);
        assert(!spd_cmds.empty() && spd_cmds.back().slave_id == 126 &&
               spd_cmds.back().finger_id == STARK_FINGER_ID_INDEX && spd_cmds.back().speed == 0);
    }

    std::cout << "revo_nudge C++ mock tests (dry-run, bounds, prechecks, closed-loop, emergency stop) OK\n";
    return 0;
}
