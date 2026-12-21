// Control core, core 1: sensors, actuators, homing, Follow load and the session
// (op state, safety, disturbance, 100 Hz telemetry samples). Used by BOTH builds:
// env:bench (page only) and env:release (page + game server, src/net). See bench.h.
#include <Arduino.h>
#include <Wire.h>
#include <atomic>
#include <esp_random.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <math.h>
#include <new>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app/event_builder.h"
#include "app/events.h"
#include "app/ipc.h"
#include "bench/bench.h"
#include "build_config.h"
#include "control/attitude_estimator.h"
#include "control/balance_algo/adrc_balance.h"
#include "control/disturbance.h"
#include "control/motion_pattern.h"
#include "control/safety_monitor.h"
#include "hal/actuators.h"
#include "hal/estop.h"
#include "hal/imu.h"
#include "hal/load_cells.h"
#include "net/clock_sync.h"
#include "pins.h"
#include "protocol/wire_format.h"
#include "storage/config_store.h"
#include "telemetry/sample.h"
#include "util/log.h"
#include "util/rng.h"
#if PIVOT_SIM
#include "sim/sim_world.h"
#endif

namespace bench_io {
namespace {

constexpr const char* TAG = "bench";
constexpr uint32_t kTickMs = 1000U / BENCH_RATE_HZ;   // 10 ms: control tick and sensor pass
static_assert(kTickMs * BENCH_RATE_HZ == 1000U, "BENCH_RATE_HZ must divide 1000");
constexpr float kTickS = static_cast<float>(kTickMs) / 1000.0F;   // AHRS period and ADRC step
constexpr uint32_t kAhrsSettleTicks = BENCH_RATE_HZ;               // 1 s of AHRS before its angle is used
constexpr uint32_t kImuStaleMs = 50U;        // no IMU sample for this long -> no tilt (5 periods at 100 Hz)
// IMU gone this long -> restart the AHRS (and wait AHRS_SETTLE_TICKS) when it is back.
// Shorter gaps just continue: the attitude barely moves in that time, and a restart
// would turn every short hiccup into a 1 s outage.
constexpr uint32_t kAhrsResetMs = 1000U;
constexpr uint32_t kImuDeadMs = 1000U;       // no IMU data this long -> re-initialise the IMU
constexpr float kDegToRad = 0.0174532925F;
constexpr uint32_t kSampleEveryTicks = 2U;   // 50 Hz into the graph buffer
constexpr size_t kRingLen = 128U;            // ~2.5 s of graph samples (the page polls every 200 ms)
constexpr size_t kMaxSamplesPerReply = 40U;
constexpr uint32_t kReinitEveryMs = 5000U;   // retry a missing IMU
constexpr uint32_t kCellReinitEveryMs = 2000U;   // retry one missing / stuck load cell
constexpr uint32_t kLcStaleReinitMs = 1000U; // a load cell stopped converting this long -> re-init
constexpr float kLcAlpha = 0.05F;            // EMA per new load cell conversion (100/s: ~0.2 s): display, tare
constexpr float kLcFastAlpha = 0.3F;         // lighter EMA for Follow load (~30 ms)
constexpr float kRadToDeg = 57.2957795F;
// A missing device NAKs in ~0.1 ms, but a bus without pull-ups hits the timeout on
// every transfer (Arduino default 50 ms): keep it short so a dead bus cannot stall the loop.
constexpr uint16_t kI2cTimeoutMs = 5U;

struct Sample {
    uint32_t seq;
    uint32_t t_ms;
    float roll, pitch;          // deg, level offsets removed, low-passed
    float acc[3];               // m/s^2, body frame, gravity vector (level: 0, 0, +9.81)
    float kg[4];
    int32_t counts[2];
    float volts[2];
};

struct Shared {
    // Status (latest)
    bool imu_ok;
    uint32_t imu_errs;
    uint32_t imu_gaps, imu_gap_max, imu_resets;   // sensor task: see SensorFrame
    float imu_rep_hz, imu_pkt_per_pass;
    float imu_hz;
    // Control task (100 Hz, no I2C) and sensor task (all I2C) timing, last second
    float loop_hz;                 // control ticks per second (100 = on time)
    float work_us, max_us;         // control tick: average / longest work time
    float sens_hz;                 // sensor task passes per second
    float lc_us, imu_us;           // sensor task: average time of one load cell batch / one IMU read
    bool ahrs_ok;                  // AHRS settled and fed
    float roll_acc, pitch_acc;     // accelerometer-only tilt (deg, level offsets removed): sanity check
    float acc[3];
    float gyro[3];
    float mag[3];
    bool mag_ok;
    float roll_raw, pitch_raw, roll, pitch;
    float imu_off[2];
    LoadCellReading lc;
    float lc_filt[4];
    float lc_tare[4];
    float lc_scale[4];
    float lc_sps[4];
    ActuatorStatus act;
    bool stall_check;
    uint8_t enc_pins;    // live levels: bit0 A1, bit1 B1, bit2 A2, bit3 B2
    uint8_t i2c_pins;    // live levels: bit0 SDA, bit1 SCL (idle bus must be 1, 1)
    int8_t jog_target;   // -1 none
    float jog_v;
    // Homing sequence (copied from g_home each tick, read by the web task)
    bool home_done;
    bool home_active;
    const char* home_step;
    int32_t home_lim[2][2];
    float home_max_deg;
    float home_cap[2][2];
    bool home_custom;
    // Follow load (computed while it runs, read by the web task)
    float fol_gain;      // deg per mm
    float fol_x, fol_y;  // CoP mm, + = right / front
    float fol_kg;        // total load
    float fol_t[2];      // target tilt deg: [0] right side down, [1] back down
    float fol_sp[2];     // ADRC setpoints, deg, [roll, pitch] axis (0 when not following)
    float fol_u[2];      // ADRC outputs [-1, 1], [roll, pitch]
    // Session (op state, safety, disturbance): see the control task.
    uint8_t op_state;    // OpState
    uint16_t fault;      // FaultCode latched (0 = none)
    uint16_t fault_now;  // FaultCode present this tick
    bool stream_on;
    uint8_t mode, difficulty;
    float dist[2];       // disturbance vector, mm (x right, y front)
    float dist_off[4];   // disturbance offsets, % body weight, FL FR BL BR
    float sess_t[2];     // session target, deg: [0] right side down, [1] back down
    bool sess_drive;
    uint8_t sess_ctl;     // SessCtl
    uint8_t sess_level;   // page active-mode level 1..5
    bool sess_held;       // ADRC hold zone active     // the session is driving the actuators
    uint8_t pat_type;     // pre-programmed sequence (motion_pattern::Type), 0 = off
    bool pat_run;         // it is driving right now
    uint8_t pat_step;
    uint32_t pat_laps;
    float pat_t[2];       // its target, deg: right side down, back down
    const char* sess_why;// why it is not (or what it does)
    uint32_t wire_seq;   // telemetry sample seq
    uint32_t sample_drops, overruns;
    float wire_roll, wire_pitch;   // deg, wire convention (+ right side down, + front down)
    char msg[96];        // last command result
    char scan[256];      // last I2C scan
    // Graph samples
    Sample* ring;        // graph samples (kRingLen), heap, allocated by the first page request:
                         // BLE provisioning needs that RAM at boot
    uint32_t next_seq;   // seq of the next sample to be written (first sample is 1)
};

Shared g_s{};
SemaphoreHandle_t g_mutex = nullptr;
QueueHandle_t g_cmds = nullptr;
StaticTask_t g_tcb;
StackType_t g_stack[12288];   // the generated AHRS keeps its matrices on the stack
StaticTask_t g_sens_tcb;
StackType_t g_sens_stack[6144];

struct QueuedCmd {
    Cmd c;
    int arg_i;
    float arg_f;
};

// Jog keep-alive from the web task.
std::atomic<int> g_jog_target{-1};
std::atomic<int> g_jog_permille{0};
std::atomic<uint32_t> g_jog_ms{0U};
// Id of the last press that was released: its late keep-alives are ignored.
std::atomic<uint32_t> g_jog_released{0U};
// Follow-load gain from the page, in micro-degrees per mm.
// Page session control (SessCtl) and the local active-mode level. STOP sets kSessOff.
std::atomic<uint8_t> g_sess_ctl{kSessServer};
std::atomic<uint8_t> g_sess_level{1U};
std::atomic<int> g_follow_gain_udeg{static_cast<int>(PASSIVE_TILT_DEG_PER_MM * 1e6F)};

LoadCells g_cells(Wire);

// Appends to buf; false once it no longer fits.
class Out {
public:
    Out(char* b, size_t cap) : b_(b), cap_(cap) {}
    bool add(const char* fmt, ...) __attribute__((format(printf, 2, 3))) {
        if (n_ >= cap_) { return false; }
        va_list ap;
        va_start(ap, fmt);
        const int w = vsnprintf(b_ + n_, cap_ - n_, fmt, ap);
        va_end(ap);
        if ((w < 0) || (static_cast<size_t>(w) >= (cap_ - n_))) {
            n_ = cap_;
            return false;
        }
        n_ += static_cast<size_t>(w);
        return true;
    }
    bool full() const { return n_ >= cap_; }
    size_t room() const { return full() ? 0U : (cap_ - n_); }
    size_t len() const { return full() ? 0U : n_; }
private:
    char* b_;
    size_t cap_;
    size_t n_ = 0U;
};

// JSON-safe float (NaN / inf -> 0).
float jf(float v) { return isfinite(v) ? v : 0.0F; }


class Lock {
public:
    Lock() { xSemaphoreTake(g_mutex, portMAX_DELAY); }
    ~Lock() { xSemaphoreGive(g_mutex); }
};

void setMsg(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
void setMsg(const char* fmt, ...) {
    char tmp[sizeof(g_s.msg)];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);
    LOGI(TAG, "%s", tmp);
    Lock l;
    memcpy(g_s.msg, tmp, sizeof(tmp));
}

void selectMux(int ch) {
    Wire.beginTransmission(TCA9548A_ADDR);
    Wire.write((ch < 0) ? 0U : static_cast<uint8_t>(1U << ch));
    (void)Wire.endTransmission();
}

// Idle I2C lines must read high (pull-ups on the Qwiic boards). Checked with the
// I2C peripheral detached, so it also works when nothing answers.
const char* busLineProblem() {
    Wire.end();
    // 1) as wired (external pull-ups only), 2) with the ESP32's weak internal pull-up.
    pinMode(pins::kI2cSda, INPUT);
    pinMode(pins::kI2cScl, INPUT);
    delayMicroseconds(100);
    const bool sda = digitalRead(pins::kI2cSda) == HIGH;
    const bool scl = digitalRead(pins::kI2cScl) == HIGH;
    pinMode(pins::kI2cSda, INPUT_PULLUP);
    pinMode(pins::kI2cScl, INPUT_PULLUP);
    delayMicroseconds(100);
    const bool sda_pu = digitalRead(pins::kI2cSda) == HIGH;
    const bool scl_pu = digitalRead(pins::kI2cScl) == HIGH;
    pinMode(pins::kI2cSda, INPUT);
    pinMode(pins::kI2cScl, INPUT);
    (void)Wire.begin(pins::kI2cSda, pins::kI2cScl, I2C_FREQ_HZ);
    Wire.setTimeOut(kI2cTimeoutMs);
    if (sda && scl) { return nullptr; }
    static char why[160];
    snprintf(why, sizeof(why), "I2C lines: SDA(21) %s, SCL(22) %s",
             sda ? "OK" : (sda_pu ? "LOW without pull-up = wire/mux not connected or mux unpowered"
                                  : "LOW even with pull-up = shorted to GND or held by a device"),
             scl ? "OK" : (scl_pu ? "LOW without pull-up = wire/mux not connected or mux unpowered"
                                  : "LOW even with pull-up = shorted to GND or held by a device"));
    return why;
}

void scanI2c() {
    char out[sizeof(g_s.scan)];
    out[0] = '\0';
    Out o(out, sizeof(out));
    const char* line = busLineProblem();
    if (line != nullptr) { o.add("%s. ", line); }
    // Main bus with every mux channel off (the mux itself answers at 0x70).
    selectMux(-1);
    o.add("bus:");
    bool mux = false;
    for (uint8_t a = 1U; a < 127U; ++a) {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0) {
            o.add(" %02X", a);
            mux = mux || (a == TCA9548A_ADDR);
        }
    }
    if (!mux) { o.add(" | mux 0x%02X not found: channels not scanned", TCA9548A_ADDR); }
    for (int ch = 0; mux && (ch < 8); ++ch) {
        selectMux(ch);
        bool any = false;
        for (uint8_t a = 1U; a < 127U; ++a) {
            if (a == TCA9548A_ADDR) { continue; }
            Wire.beginTransmission(a);
            if (Wire.endTransmission() == 0) {
                if (!any) { o.add(" | ch%d:", ch); }
                any = true;
                o.add(" %02X", a);
            }
        }
    }
    selectMux(-1);
    if (o.full()) { strcpy(&out[sizeof(out) - 4U], "..."); }
    LOGI(TAG, "I2C scan: %s", out);
    Lock l;
    memcpy(g_s.scan, out, sizeof(out));
}

// ---------------------------------------------------------------- homing sequence
// Starts from a platform levelled by hand (jog actuators 1/2 to level first):
//   settle   1 s still, then zero: load cell tare, IMU level, encoder counts = 0
//   sweeps   pitch + (left), pitch - (right), back to 0; roll - (up), roll + (down),
//            back to 0. Each stops when the IMU reaches +/- max tilt; the encoder
//            count there is that side's limit. Both axes back at 0 -> homed.
// Default (page Home, server CALIBRATE): the same steps, kSweepsCustom (HOMING_CUSTOM_DEG),
// its own tilt per side; Follow / sessions are then capped per side at those tilts
// (Homing::cap). Page "Home +/- max tilt": kSweeps, +/- the page's max tilt.
// From the moment both axes are measured, the driver refuses any move past the
// limits (IActuators::setLimits). Tilt-by-axis jog needs homed; raw actuator jog
// works before (it is how the platform is levelled).
enum class HStep : uint8_t { kIdle, kSettle, kSweep, kCentre, kFinalCentre };

struct Sweep {
    Axis axis;
    int8_t sign;    // axis direction
    float deg;      // stops at this tilt; 0 = the page's max tilt
    const char* what;
};
// Sweeps 0/1 and 2/3: the same axis, opposite ways (homingTick centres after 1 and 3).
constexpr Sweep kSweeps[4] = {
    {Axis::kPitch, +1, 0.0F, "pitch + (left)"},
    {Axis::kPitch, -1, 0.0F, "pitch - (right)"},
    {Axis::kRoll, -1, 0.0F, "roll - (up)"},
    {Axis::kRoll, +1, 0.0F, "roll + (down)"},
};
// Actuator channel (0 = actuator 1) driven "+"/"-" on the page -> axis and axis direction
// (axis = ACT_*_DIR * channel).
constexpr Axis axisOfCh(uint8_t ch) { return (ch == (ACT_ROLL_CHANNEL - 1U)) ? Axis::kRoll : Axis::kPitch; }
constexpr int8_t axisSignOf(uint8_t ch, int8_t s) {
    return static_cast<int8_t>(s * ((axisOfCh(ch) == Axis::kRoll) ? ACT_ROLL_DIR : ACT_PITCH_DIR));
}
static_assert(axisOfCh(0U) != axisOfCh(1U), "actuators 1 and 2 must drive different axes");
constexpr Sweep kSweepsCustom[4] = {
    {axisOfCh(0U), axisSignOf(0U, +1), HOMING_CUSTOM_DEG[0], "actuator 1 +"},
    {axisOfCh(0U), axisSignOf(0U, -1), HOMING_CUSTOM_DEG[1], "actuator 1 -"},
    {axisOfCh(1U), axisSignOf(1U, -1), HOMING_CUSTOM_DEG[2], "actuator 2 -"},
    {axisOfCh(1U), axisSignOf(1U, +1), HOMING_CUSTOM_DEG[3], "actuator 2 +"},
};

struct Homing {
    HStep step = HStep::kIdle;
    bool homed = false;
    uint8_t idx = 0U;          // kSweeps index
    uint32_t t0 = 0U;          // step start
    uint32_t imu_lost_ms = 0U; // 0 = IMU fine
    float max_deg = HOMING_MAX_TILT_DEG;   // largest tilt of the sequence (Follow's first cap)
    float speed = 0.6F;        // |u| while tilting, from the page's speed slider
    float tilt0 = 0.0F;        // tilt at the start of a sweep
    int32_t lim[2][2] = {{0, 0}, {0, 0}};   // [axis][0 = negative, 1 = positive], axis counts
    const Sweep* sweeps = kSweeps;          // kSweeps or kSweepsCustom
    bool custom = false;
    float cap[2][2] = {{HOMING_MAX_TILT_DEG, HOMING_MAX_TILT_DEG}, {HOMING_MAX_TILT_DEG, HOMING_MAX_TILT_DEG}};   // deg, like lim
};
Homing g_home;
// Pre-programmed sequence (page). Control task only.
motion_pattern::Pattern g_pat;
float g_pat_umax = 0.6F;   // |u| cap, the page's speed slider when it started
float sweepDeg(const Sweep& s) { return (s.deg > 0.0F) ? s.deg : g_home.max_deg; }
std::atomic<uint32_t> g_last_imu_ms{0U};   // last good IMU read (bench_io task)

bool homingActive() { return g_home.step != HStep::kIdle; }

const char* homingStepName() {
    switch (g_home.step) {
        case HStep::kSettle: return "zeroing";
        case HStep::kSweep: return g_home.sweeps[g_home.idx].what;
        case HStep::kCentre: return "back to centre";
        case HStep::kFinalCentre: return "back to centre";
        case HStep::kIdle: break;
    }
    return g_home.homed ? "homed" : "not homed";
}

void homingFail(IActuators& act, const char* fmt, ...) __attribute__((format(printf, 2, 3)));
void homingFail(IActuators& act, const char* fmt, ...) {
    char tmp[sizeof(g_s.msg)];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);
    g_home.step = HStep::kIdle;
    g_home.homed = false;
    g_pat.stop();
    act.clearLimits();
    LOGE(TAG, "homing failed: %s", tmp);
    setMsg("homing failed: %s", tmp);
}

void homingInvalidate(IActuators& act) {
    g_home.step = HStep::kIdle;
    g_home.homed = false;
    g_pat.stop();   // its targets are fractions of the homed range
    act.clearLimits();
}

// Encoder position loop: |u| between HOMING_MIN_CMD (to move at all) and speed.
float posCmdAt(int32_t err, float sp) {
    if ((err <= HOMING_POS_TOL_COUNTS) && (err >= -HOMING_POS_TOL_COUNTS)) { return 0.0F; }
    float mag = sp * fminf(1.0F, fabsf(static_cast<float>(err)) / static_cast<float>(HOMING_FULL_ERR_COUNTS));
    mag = fminf(sp, fmaxf(HOMING_MIN_CMD, mag));
    return (err > 0) ? mag : -mag;
}
float posCmd(int32_t err) { return posCmdAt(err, g_home.speed); }

uint8_t chOf(Axis a) { return (a == Axis::kRoll) ? (ACT_ROLL_CHANNEL - 1U) : static_cast<uint8_t>(2U - ACT_ROLL_CHANNEL); }
int dirOf(Axis a) { return (a == Axis::kRoll) ? ACT_ROLL_DIR : ACT_PITCH_DIR; }

// Axis limits -> physical channel limits (axis counts = dir * channel counts).
void channelLimits(int32_t mn[2], int32_t mx[2]) {
    for (int ax = 0; ax < 2; ++ax) {
        const Axis a = static_cast<Axis>(ax);
        const uint8_t ch = chOf(a);
        if (dirOf(a) > 0) {
            mn[ch] = g_home.lim[ax][0];
            mx[ch] = g_home.lim[ax][1];
        } else {
            mn[ch] = -g_home.lim[ax][1];
            mx[ch] = -g_home.lim[ax][0];
        }
    }
}
void applyLimits(IActuators& act) {
    int32_t mn[2] = {0, 0}, mx[2] = {0, 0};
    channelLimits(mn, mx);
    act.setLimits(mn, mx);
}

// ---------------------------------------------------------------- follow load
// The release PASSIVE law (adrc_balance.cpp, follow_cop) without disruptions:
// CoP from the four cells, tilt toward it = gain * CoP, capped at the homed max tilt,
// level below FOLLOW_MIN_TOTAL_KG. The release ADRC (AdrcBalanceAlgo, setpoint
// override) holds that tilt on the AHRS angle; the driver keeps it inside the
// homing limits. out = {x mm, y mm, total kg, right-down deg, back-down deg}.
// offsets (ACTIVE): fractions of body weight per cell, FL FR BL BR; each cell then
// reads kg + offset * body weight (body weight = the measured total). nullptr = none.
// "Someone is on" with hysteresis (FOLLOW_MIN/OFF_TOTAL_KG, FOLLOW_OFF_MS). Updated once
// per control tick by the base followTargets() call (offsets == nullptr).
bool g_loaded = false;
uint32_t g_unload_ticks = 0U;
constexpr uint32_t kUnloadTicks = static_cast<uint32_t>((static_cast<float>(FOLLOW_OFF_MS) * 1e-3F / kTickS) + 0.5F);

void followTargets(const float lc_raw[4], float out[5], const float* offsets = nullptr) {
    float kg[4];
    float total = 0.0F;
    for (int i = 0; i < 4; ++i) {
        const float sc = (fabsf(g_s.lc_scale[i]) > 1e-6F) ? g_s.lc_scale[i] : DEFAULT_LC_SCALE[i];
        kg[i] = fmaxf(0.0F, (lc_raw[i] - g_s.lc_tare[i]) / sc);   // no negative load
        total += kg[i];
    }
    if (offsets == nullptr) {
        if (total >= FOLLOW_MIN_TOTAL_KG) {
            g_loaded = true;
            g_unload_ticks = 0U;
        } else if (total < FOLLOW_OFF_TOTAL_KG) {
            if (g_loaded && (++g_unload_ticks >= kUnloadTicks)) { g_loaded = false; }
        } else {
            g_unload_ticks = 0U;
        }
    }
    if ((offsets != nullptr) && g_loaded && (total > 1e-3F)) {   // nobody on: no disturbance
        const float body = total;
        total = 0.0F;
        for (int i = 0; i < 4; ++i) {
            kg[i] = fmaxf(0.0F, kg[i] + (offsets[i] * body));
            total += kg[i];
        }
        if (total < 1e-3F) { total = 1e-3F; }
    }
    const float gain = static_cast<float>(g_follow_gain_udeg.load()) * 1e-6F;
    float x = 0.0F, y = 0.0F;   // FL, FR, BL, BR; x + = right, y + = front
    if (g_loaded && (total > 1e-3F)) {
        x = HALF_SPAN_MM * ((kg[1] + kg[3]) - (kg[0] + kg[2])) / total;
        y = HALF_SPAN_MM * ((kg[0] + kg[1]) - (kg[2] + kg[3])) / total;
    }
    const float maxd = g_home.max_deg;
    out[0] = x;
    out[1] = y;
    out[2] = total;
    out[3] = fmaxf(-maxd, fminf(maxd, gain * x));    // right side down
    out[4] = fmaxf(-maxd, fminf(maxd, -gain * y));   // back down
}

// Physical target -> axis setpoint (deg). Physical channel ch moves "right side down"
// (ch 0) / "back down" (ch 1) when driven FOLLOW_CH_SIGN[ch]; an axis is ch * dir.
float followAxisSp(Axis a, const float fol[5]) {
    const uint8_t ch = chOf(a);
    const float t = (ch == 0U) ? fol[3] : fol[4];
    const float sp = static_cast<float>(dirOf(a)) * static_cast<float>(FOLLOW_CH_SIGN[ch]) * t;
    const int ax = static_cast<int>(a);
    return fmaxf(-g_home.cap[ax][0], fminf(g_home.cap[ax][1], sp));   // the homed tilt per side
}

// Pre-programmed sequence: fraction of the homed range (-1..1) on physical channel ch
// (0 = right side down, 1 = back down, as fol[3] / fol[4]) -> physical deg, using the
// homed tilt of the side it goes to.
float patternDeg(uint8_t ch, float frac) {
    const Axis a = (chOf(Axis::kRoll) == ch) ? Axis::kRoll : Axis::kPitch;
    const int s = dirOf(a) * static_cast<int>(FOLLOW_CH_SIGN[ch]);   // physical -> axis sign
    const int ax = static_cast<int>(a);
    const float cap = ((static_cast<float>(s) * frac) > 0.0F) ? g_home.cap[ax][1] : g_home.cap[ax][0];
    return frac * cap * SEQ_AMPLITUDE;
}

// Returns false (and says why on the page) when homing cannot start.
// custom: the kSweepsCustom sequence (max_deg unused).
bool homingStart(IActuators& act, int speed_permille, float max_deg, bool* old_homing_req, bool custom = false) {
    *old_homing_req = false;
    act.stopHoming();
    g_jog_target.store(-1);
    if ((millis() - g_last_imu_ms.load()) > HOMING_IMU_LOST_MS) {
        setMsg("cannot home: IMU not connected (no IMU data)");
        return false;
    }
    if (act.fault() != kActOk) {
        setMsg("cannot home: actuator fault, clear it first");
        return false;
    }
    if (custom) {
        max_deg = 0.0F;
        for (const float d : HOMING_CUSTOM_DEG) { max_deg = fmaxf(max_deg, d); }
    }
    if (!(max_deg >= 0.5F) || (max_deg > HOMING_MAX_TILT_LIMIT_DEG)) {
        setMsg("cannot home: max tilt must be 0.5 to %.0f deg", HOMING_MAX_TILT_LIMIT_DEG);
        return false;
    }
    homingInvalidate(act);
    g_home.max_deg = max_deg;
    g_home.custom = custom;
    g_home.sweeps = custom ? kSweepsCustom : kSweeps;
    for (auto& c : g_home.cap) { c[0] = c[1] = max_deg; }
    g_home.speed = fminf(1.0F, fmaxf(0.05F, static_cast<float>(speed_permille) / 1000.0F));
    g_home.step = HStep::kSettle;
    g_home.t0 = millis();
    g_home.imu_lost_ms = 0U;
    if (custom) {
        setMsg("homing (custom %.1f/%.1f/%.1f/%.1f deg): hold still, zeroing (speed %.0f%%)", HOMING_CUSTOM_DEG[0],
               HOMING_CUSTOM_DEG[1], HOMING_CUSTOM_DEG[2], HOMING_CUSTOM_DEG[3], g_home.speed * 100.0F);
    } else {
        setMsg("homing: hold still, zeroing (max tilt %.1f deg, speed %.0f%%)", max_deg, g_home.speed * 100.0F);
    }
    return true;
}

// One tick. imu_got: a fresh IMU reading this tick; roll/pitch: level offsets removed.
// Fills u[axis]; the caller writes them. Returns false when idle.
bool homingTick(uint32_t now, bool imu_got, float roll, float pitch, IActuators& act, float u[2]) {
    u[0] = 0.0F;
    u[1] = 0.0F;
    Homing& h = g_home;
    if (h.step == HStep::kIdle) { return false; }
    if (imu_got) {
        h.imu_lost_ms = 0U;
    } else if (h.imu_lost_ms == 0U) {
        h.imu_lost_ms = now;
    } else if ((now - h.imu_lost_ms) > HOMING_IMU_LOST_MS) {
        homingFail(act, "IMU lost");
        return true;
    }
    if (act.fault() != kActOk) {
        homingFail(act, "actuator fault %u (stall?): clear it and home again", act.fault());
        return true;
    }
    const float tilt[2] = {roll, pitch};
    const int32_t c[2] = {act.encoderCounts(Axis::kRoll), act.encoderCounts(Axis::kPitch)};
    const uint32_t el = now - h.t0;
    auto next = [&](HStep s) {
        h.step = s;
        h.t0 = now;
    };
    switch (h.step) {
        case HStep::kSettle:
            if (el < HOMING_SETTLE_MS) { break; }
            {
                Lock l;
                for (int i = 0; i < 4; ++i) { g_s.lc_tare[i] = g_s.lc_filt[i]; }
                g_cells.setCalibration(g_s.lc_tare, g_s.lc_scale);
                // The IMU level is not touched here: it comes from NVS ("Set level here").
            }
            act.zeroHere();
            act.clearLimits();
            LOGI(TAG, "homing: load cells tared, IMU level set, encoders zeroed");
            h.idx = 0U;
            h.tilt0 = 0.0F;
            next(HStep::kSweep);
            break;
        case HStep::kSweep: {
            const Sweep& sw = h.sweeps[h.idx];
            const int ax = static_cast<int>(sw.axis);
            const float deg = sweepDeg(sw);
            if ((tilt[ax] * static_cast<float>(sw.sign)) >= deg) {
                if ((c[ax] * sw.sign) < HOMING_MIN_TRAVEL_COUNTS) {
                    homingFail(act, "%s reached %.1f deg but the encoder read %ld: wrong ACT_ENC_SIGN or no counts", sw.what,
                               deg, static_cast<long>(c[ax]));
                    return true;
                }
                h.lim[ax][(sw.sign > 0) ? 1 : 0] = c[ax];
                h.cap[ax][(sw.sign > 0) ? 1 : 0] = deg;
                LOGI(TAG, "homing: %s limit %ld counts at %.1f deg", sw.what, static_cast<long>(c[ax]), deg);
                if ((h.idx == 1U) || (h.idx == 3U)) {
                    next(HStep::kCentre);
                } else {
                    ++h.idx;
                    h.tilt0 = tilt[static_cast<int>(h.sweeps[h.idx].axis)];
                    next(HStep::kSweep);
                }
                break;
            }
            if ((el > 1000U) && (((tilt[ax] - h.tilt0) * static_cast<float>(sw.sign)) < -0.5F)) {
                homingFail(act, "%s tilts the wrong way: check ACT_%s_DIR", sw.what, (sw.axis == Axis::kRoll) ? "ROLL" : "PITCH");
                return true;
            }
            if (el > HOMING_MOVE_TIMEOUT_MS) {
                homingFail(act, "%s did not reach %.1f deg in %lu s (at %.2f deg, %ld counts)", sw.what, deg,
                           static_cast<unsigned long>(HOMING_MOVE_TIMEOUT_MS / 1000U), tilt[ax], static_cast<long>(c[ax]));
                return true;
            }
            u[ax] = static_cast<float>(sw.sign) * h.speed;
            break;
        }
        case HStep::kCentre: {
            const int ax = static_cast<int>(h.sweeps[h.idx].axis);
            u[ax] = posCmd(-c[ax]);
            if (u[ax] == 0.0F) {
                if (h.idx == 1U) {
                    h.idx = 2U;
                    h.tilt0 = tilt[static_cast<int>(h.sweeps[2].axis)];
                    next(HStep::kSweep);
                } else {
                    applyLimits(act);
                    next(HStep::kFinalCentre);
                }
            } else if (el > HOMING_MOVE_TIMEOUT_MS) {
                homingFail(act, "could not return to the centre (%ld counts)", static_cast<long>(c[ax]));
                return true;
            }
            break;
        }
        case HStep::kFinalCentre:
            u[0] = posCmd(-c[0]);
            u[1] = posCmd(-c[1]);
            if ((u[0] == 0.0F) && (u[1] == 0.0F)) {
                h.step = HStep::kIdle;
                h.homed = true;
                setMsg("homed%s: roll %ld..%ld counts (-%.1f..+%.1f deg), pitch %ld..%ld counts (-%.1f..+%.1f deg)",
                       h.custom ? " (custom)" : "", static_cast<long>(h.lim[0][0]), static_cast<long>(h.lim[0][1]),
                       h.cap[0][0], h.cap[0][1], static_cast<long>(h.lim[1][0]), static_cast<long>(h.lim[1][1]),
                       h.cap[1][0], h.cap[1][1]);
            } else if (el > HOMING_MOVE_TIMEOUT_MS) {
                homingFail(act, "could not return to the centre");
                return true;
            }
            break;
        case HStep::kIdle:
            break;
    }
    return true;
}

void initSensors(IImu& imu, bool* imu_ok, uint8_t* lc_mask) {
    if (*lc_mask != 0x0FU) { *lc_mask = g_cells.begin(); }
    if (!*imu_ok) { *imu_ok = imu.begin(); }
}

// Requests for the sensor task (it owns the I2C bus).
std::atomic<bool> g_req_scan{false};
std::atomic<bool> g_req_reinit{false};
std::atomic<bool> g_allow_autoinit{true};   // control: nothing moves (init blocks the bus)
std::atomic<bool> g_clear_fault_req{false}; // page "Clear fault": also the session's latched fault

// Starts (type 1..3) or stops (type 0) a pre-programmed sequence: the page's buttons and
// the server's CMD PATTERN. umax: speed 0..1 (|u| cap). Returns a wire reason code
// (kReasonOk when it started / stopped); says what happened on the page.
uint8_t patternCommand(int type, float umax, IActuators& act, const char* who) {
    if (type <= 0) {
        g_pat.stop();
        setMsg("sequence off (%s)", who);
        return wire::kReasonOk;
    }
    if (type >= motion_pattern::kTypeCount) {
        setMsg("unknown sequence %d (%s)", type, who);
        return wire::kReasonBadArgs;
    }
    if (homingActive()) {
        setMsg("cannot start the sequence: homing runs");
        return wire::kReasonBusy;
    }
    if (!g_home.homed) {
        setMsg("cannot start the sequence: not homed (Home / CALIBRATE first)");
        return wire::kReasonInvalidState;
    }
    if (act.fault() != kActOk) {
        setMsg("cannot start the sequence: actuator fault, clear it first");
        return wire::kReasonInvalidState;
    }
    g_jog_target.store(-1);
    g_pat_umax = fminf(1.0F, fmaxf(0.05F, umax));
    g_pat.configure(SEQ_MOVE_S, SEQ_DWELL_S, SEQ_CIRCLE_S);
    g_pat.start(static_cast<uint8_t>(type));
    LOGI(TAG, "sequence %s, speed %.0f%% (%s)", motion_pattern::name(g_pat.type()), g_pat_umax * 100.0F, who);
    setMsg("sequence: %s (%s, speed %.0f%%, %.0f%% of the homed range): STOP or Off ends it",
           motion_pattern::name(g_pat.type()), who, g_pat_umax * 100.0F, SEQ_AMPLITUDE * 100.0F);
    return wire::kReasonOk;
}

void handleCmd(const QueuedCmd& q, IActuators& act, bool* homing_req) {
    Shared& s = g_s;
    if (homingActive() && (q.c != kCmdStop) && (q.c != kCmdScanI2c)) {
        setMsg("busy homing: Stop first");
        return;
    }
    switch (q.c) {
        case kCmdStop:
            *homing_req = false;
            act.stopHoming();
            g_jog_target.store(-1);
            if (g_sess_ctl.load() != kSessOff) {
                g_sess_ctl.store(kSessOff);   // the session stays off until Server / Passive / Active
                LOGI(TAG, "STOP: session held off");
            }
            g_pat.stop();
            if (homingActive()) {
                homingInvalidate(act);
                setMsg("homing stopped: not homed");
                return;
            }
            setMsg("stopped (session held off: pick Server, Passive or Active to resume)");
            break;
        case kCmdHome:
            (void)homingStart(act, q.arg_i, q.arg_f, homing_req);
            return;
        case kCmdHomeCustom:
            (void)homingStart(act, q.arg_i, 0.0F, homing_req, true);
            return;
        case kCmdZero:
            act.zeroHere();
            homingInvalidate(act);
            setMsg("centre set here (counts = 0): not homed, run Home");
            break;
        case kCmdClearFault:
            act.clearFault();
            g_clear_fault_req.store(true);   // the session's latched fault too (control task)
            setMsg("faults cleared");
            break;
        case kCmdTare: {
            Lock l;
            for (int i = 0; i < 4; ++i) { s.lc_tare[i] = s.lc_filt[i]; }
            g_cells.setCalibration(s.lc_tare, s.lc_scale);
            break;
        }
        case kCmdScaleCell: {
            const int i = q.arg_i;
            bool ok = false;
            float sc = 0.0F;
            {
                Lock l;
                if ((i >= 0) && (i < 4) && (q.arg_f > 0.0F)) {
                    sc = (s.lc_filt[i] - s.lc_tare[i]) / q.arg_f;
                    if (fabsf(sc) > 1.0F) {
                        s.lc_scale[i] = sc;
                        g_cells.setCalibration(s.lc_tare, s.lc_scale);
                        ok = true;
                    }
                }
            }
            if (ok) {
                setMsg("cell %d: %.1f counts/kg", i + 1, sc);
            } else {
                setMsg("cell scale failed: tare first, then put the weight on that cell");
            }
            return;
        }
        case kCmdScaleTotal: {
            bool ok = false;
            float sc = 0.0F;
            {
                Lock l;
                float sum = 0.0F;
                for (int i = 0; i < 4; ++i) { sum += s.lc_filt[i] - s.lc_tare[i]; }
                if (q.arg_f > 0.0F) {
                    sc = sum / q.arg_f;
                    if (fabsf(sc) > 1.0F) {
                        for (float& v : s.lc_scale) { v = sc; }
                        g_cells.setCalibration(s.lc_tare, s.lc_scale);
                        ok = true;
                    }
                }
            }
            if (ok) {
                setMsg("all cells: %.1f counts/kg", sc);
            } else {
                setMsg("scale failed: tare first, then put the known weight on the platform");
            }
            return;
        }
        case kCmdLevel: {   // the only place the IMU level is set; kept in NVS, loaded at boot
            float off[2];
            {
                Lock l;
                s.imu_off[0] = s.roll_raw;
                s.imu_off[1] = s.pitch_raw;
                memcpy(off, s.imu_off, sizeof(off));
            }
            config_store::saveImuLevel(off[0], off[1]);
            setMsg("IMU level set here and saved (NVS, used at every boot)");
            return;
        }
        case kCmdSave: {
            float tare[4], scale[4];
            {
                Lock l;
                memcpy(tare, s.lc_tare, sizeof(tare));
                memcpy(scale, s.lc_scale, sizeof(scale));
            }
            config_store::saveLoadCal(tare, scale);
            setMsg("saved to the board (NVS): tare, scale (the IMU level is saved by Set level here)");
            return;
        }
        case kCmdScanI2c:
            g_req_scan.store(true);
            setMsg("I2C scan requested");
            return;
        case kCmdReinit:
            g_req_reinit.store(true);
            setMsg("re-initialising sensors");
            return;
        case kCmdPattern:
            (void)patternCommand(q.arg_i, q.arg_f, act, "page");
            return;
        case kCmdStallCheck:
            act.setStallCheck(q.arg_i != 0);
            if (q.arg_i == 0) { act.clearFault(); }
            setMsg(q.arg_i != 0 ? "stall detection ON" : "stall detection OFF: watch the actuators, nothing stops them at an end stop");
            return;
    }
    if (q.c == kCmdTare) { setMsg("load cells tared"); }
}


// ---------------------------------------------------------------- session (wire v2)
// Op state, safety and the server's session. Runs inside the control task.
//   BOOT -> SELF_TEST -> IDLE, then the state follows what is going on:
//     FAULT        a safety fault is latched (until CLEAR_FAULT or the page's Clear)
//     CALIBRATING  homing runs (server CALIBRATE, or Home on the page)
//     PASSIVE      STATE stream_on, mode passive: the platform follows the CoP (Follow load)
//     ACTIVE       STATE stream_on, mode active: the platform tilts by the disturbance vector
//     IDLE         otherwise
// The page always wins: while a page jog / Follow / homing runs, the session does not drive.
// Telemetry: one 28 B sample per tick (100 Hz) to the network task (release build).
struct Session {
    OpState op = OpState::kBoot;
    FaultCode fault = FaultCode::kNone;      // latched
    FaultCode fault_now = FaultCode::kNone;  // present this tick
    uint32_t boot_ms = 0U;
    bool selftest_done = false;
    bool lc_checked = false;                 // load cells were all up once: check them from now on
    bool cal_from_server = false;            // the running homing is a server CALIBRATE
    uint32_t cal_cmd_id = 0U;
    bool homing_was_active = false;
    uint32_t imu_ok_ms = 0U;                 // last tick with a good AHRS angle
    uint32_t lc_ok_ms = 0U;                  // last tick with all four cells fresh
    Disturbance dist;
    XorShift32 rng;
    uint32_t seq = 0U;
    bool drop_flag = false;
    uint32_t drops = 0U;
    uint32_t overruns = 0U;
};
Session g_sess;
SafetyMonitor g_safety(SafetyLimits{SAFETY_TILT_FAULT_DEG, SAFETY_MAX_TOTAL_KG, SAFETY_MIN_TOTAL_KG, SAFETY_MAX_OVERRUNS});

uint64_t nowUs() { return clock_sync::nowUs(); }

void setOp(OpState to) {
    if (to == g_sess.op) { return; }
    const OpState from = g_sess.op;
    g_sess.op = to;
    LOGI(TAG, "op %s -> %s", opStateName(from), opStateName(to));
    (void)ipc::postEvent(evt::stateChanged(nowUs(), g_sess.seq, static_cast<uint8_t>(from), static_cast<uint8_t>(to)));
    ipc::g_op_state.store(static_cast<uint8_t>(to));
}

// Axis angles -> physical tilt, deg: [0] right side down, [1] back down. The inverse
// of followAxisSp (physical tilt of channel ch = axis angle * dir * FOLLOW_CH_SIGN[ch]).
void physicalTilt(float roll, float pitch, float out[2]) {
    for (int ax = 0; ax < 2; ++ax) {
        const Axis a = static_cast<Axis>(ax);
        const uint8_t ch = chOf(a);
        const float ang = (a == Axis::kRoll) ? roll : pitch;
        out[ch] = ang * static_cast<float>(dirOf(a)) * static_cast<float>(FOLLOW_CH_SIGN[ch]);
    }
}

// Wire convention: roll + = right side down, pitch + = front down.
void wireTilt(float roll, float pitch, float* w_roll, float* w_pitch) {
    float ph[2];
    physicalTilt(roll, pitch, ph);
    *w_roll = ph[0];
    *w_pitch = -ph[1];
}

void latchFault(FaultCode code, IActuators& act) {
    g_sess.fault = code;
    ipc::g_fault.store(static_cast<uint16_t>(code));
    LOGE(TAG, "FAULT %u (%s)", static_cast<unsigned>(code), faultName(code));
    setMsg("FAULT: %s. Clear it on the page or with CLEAR_FAULT", faultName(code));
    (void)ipc::postEvent(evt::fault(nowUs(), g_sess.seq, static_cast<uint16_t>(code)));
    if (homingActive()) {   // a running homing (CALIBRATE) stops: CALIBRATION_RESULT failed
        act.stopHoming();
        homingInvalidate(act);
    }
}

// Clears the latched fault unless something other than the E-stop latch / an actuator
// fault (both just cleared) is still wrong. Returns whether it cleared.
bool clearSessionFault() {
    const FaultCode n = g_sess.fault_now;
    if ((n != FaultCode::kNone) && (n != FaultCode::kEstop) && (n != FaultCode::kActuatorFault)) { return false; }
    if (!g_sess.selftest_done) { return false; }
    g_sess.fault = FaultCode::kNone;
    ipc::g_fault.store(0U);
    return true;
}

// Server CMD (CALIBRATE, CLEAR_FAULT, PATTERN): exactly one CMD_RESULT each.
void serverCommand(const Command& c, IActuators& act, bool* homing_req) {
    bool ok = false;
    uint8_t reason = wire::kReasonOk;
    if (c.cmd == wire::kCmdCalibrate) {
        if (homingActive()) {
            reason = wire::kReasonBusy;
        } else if (!g_sess.selftest_done || (g_sess.fault != FaultCode::kNone)) {
            reason = wire::kReasonInvalidState;
        } else if (!homingStart(act, static_cast<int>(SESSION_HOME_SPEED * 1000.0F), HOMING_MAX_TILT_DEG, homing_req, true)) {
            reason = wire::kReasonInvalidState;   // no IMU / actuator fault (message on the page)
        } else {
            ok = true;
            g_sess.cal_from_server = true;
            g_sess.cal_cmd_id = c.cmd_id;
        }
    } else if (c.cmd == wire::kCmdClearFault) {
        estop::clearLatch();
        act.clearFault();
        ok = clearSessionFault();
        reason = ok ? wire::kReasonOk : wire::kReasonInvalidState;
        if (ok) { setMsg("fault cleared by the server"); }
    } else if (c.cmd == wire::kCmdPattern) {
        // args: pattern u8, speed u8 (% 5..100, 0 or missing = SEQ_SERVER_SPEED)
        if (c.args_len < 1U) {
            reason = wire::kReasonBadArgs;
        } else if (g_sess.fault != FaultCode::kNone) {
            reason = wire::kReasonInvalidState;
        } else {
            const uint8_t pct = (c.args_len >= 2U) ? c.args[1] : 0U;
            const float umax = (pct == 0U) ? SEQ_SERVER_SPEED : (static_cast<float>(pct) / 100.0F);
            if (pct > 100U) {
                reason = wire::kReasonBadArgs;
            } else {
                reason = patternCommand(c.args[0], umax, act, "server");
                ok = (reason == wire::kReasonOk);
            }
        }
    } else {
        reason = wire::kReasonUnknownCmd;
    }
    LOGI(TAG, "server CMD %u id %lu -> %s (reason %u)", c.cmd, static_cast<unsigned long>(c.cmd_id), ok ? "ok" : "refused",
         reason);
    (void)ipc::postEvent(evt::cmdResult(nowUs(), g_sess.seq, c.cmd_id, ok, reason));
}

// Homing just ended: a server CALIBRATE gets its CALIBRATION_RESULT, and a good one is
// kept (tare and scale saved to NVS, as the page's Save; the IMU level is not changed).
void homingEnded() {
    if (!g_sess.cal_from_server) { return; }
    g_sess.cal_from_server = false;
    const bool ok = g_home.homed;
    float tare[4], scale[4], off[2];
    {
        Lock l;
        memcpy(tare, g_s.lc_tare, sizeof(tare));
        memcpy(scale, g_s.lc_scale, sizeof(scale));
        memcpy(off, g_s.imu_off, sizeof(off));
    }
    float wr = 0.0F, wp = 0.0F;
    wireTilt(off[0], off[1], &wr, &wp);
    if (ok) { config_store::saveLoadCal(tare, scale); }   // the IMU level stays as saved
    LOGI(TAG, "CALIBRATE %s (level offset %+.2f / %+.2f deg)", ok ? "done" : "failed", wr, wp);
    (void)ipc::postEvent(evt::calibrationResult(nowUs(), g_sess.seq, ok, ok ? wire::kReasonOk : wire::kReasonFailed,
                                                angleToWire(wr), angleToWire(wp)));
}

// ---------------------------------------------------------------- sensor task
// Owns the I2C bus. One pass every kTickMs (100 Hz): the IMU, then all four load
// cells, so every sensor is sampled at the same 100 Hz. Publishes the newest values; the control task
// never waits on the bus.
struct SensorFrame {
    LoadCellReading lc;        // newest poll (kg with tare / scale applied)
    uint32_t lc_count[4];      // conversions read so far, per cell
    ImuReading imu;            // newest good IMU sample
    float mag[3];
    bool mag_ok;
    uint32_t imu_count;        // good IMU reads so far
    uint32_t imu_ms;           // millis() of the newest good IMU read
    bool imu_ok;               // IMU driver up
    uint8_t lc_mask;           // load cells up
    float hz, lc_us, imu_us;   // passes / s, average µs per cell batch / IMU read
    uint32_t imu_gaps;         // IMU gaps > kImuStaleMs since boot
    uint32_t imu_gap_max;      // longest IMU gap in the last 1 s window, ms
    uint32_t imu_resets;       // BNO08x self-resets since boot
    float imu_rep_hz;          // sensor reports received per second (accel + gyro + ...)
    float imu_pkt_per_pass;    // SHTP packet reads per IMU read
};
SensorFrame g_frame{};
portMUX_TYPE g_frame_mux = portMUX_INITIALIZER_UNLOCKED;

void sensorTask(void*) {
    if (!Wire.begin(pins::kI2cSda, pins::kI2cScl, I2C_FREQ_HZ)) { LOGE(TAG, "I2C init failed"); }
    Wire.setTimeOut(kI2cTimeoutMs);
    IImu& imu = boardImu();
    bool imu_ok = false;
    uint8_t lc_mask = 0U;
    initSensors(imu, &imu_ok, &lc_mask);
    Wire.setClock(I2C_FREQ_HZ);
    {
        float tare[4], scale[4];
        {
            Lock l;
            memcpy(tare, g_s.lc_tare, sizeof(tare));
            memcpy(scale, g_s.lc_scale, sizeof(scale));
        }
        g_cells.setCalibration(tare, scale);
    }
    scanI2c();
    {   // Bus speed check (boot log): clock setting and the real time of small transfers.
        selectMux(LOAD_CELL_MUX_CHANNEL[0]);
        uint32_t t0 = micros();
        for (int i = 0; i < 20; ++i) { selectMux(LOAD_CELL_MUX_CHANNEL[0]); }
        const uint32_t mux_us = (micros() - t0) / 20U;
        t0 = micros();
        for (int i = 0; i < 20; ++i) {
            Wire.beginTransmission(NAU7802_ADDR);
            Wire.write(0x00U);
            (void)Wire.endTransmission(false);
            (void)Wire.requestFrom(static_cast<uint16_t>(NAU7802_ADDR), static_cast<uint8_t>(1U));
            while (Wire.available() > 0) { (void)Wire.read(); }
        }
        const uint32_t reg_us = (micros() - t0) / 20U;
        selectMux(-1);
        LOGI(TAG, "I2C clock %lu Hz: mux write (2 bytes) %lu us, register read (1+1 bytes) %lu us",
             static_cast<unsigned long>(Wire.getClock()), static_cast<unsigned long>(mux_us), static_cast<unsigned long>(reg_us));
    }

    uint32_t imu_init_ms = millis();
    uint32_t cell_init_ms[4] = {millis(), millis(), millis(), millis()};
    uint32_t window_ms = millis();
    uint32_t passes = 0U, lc_us_sum = 0U, imu_us_sum = 0U;
    uint32_t imu_good_ms = millis();   // last good IMU read
    uint32_t imu_gaps = 0U;            // IMU gaps longer than kImuStaleMs, since boot
    uint32_t imu_gap_max = 0U;         // longest gap in the current 1 s window, ms
    uint8_t next_cell = 0U;
    TickType_t wake = xTaskGetTickCount();
    bool did_init = false;
    uint32_t rep0 = 0U, pkt0 = 0U;
    for (;;) {
        const uint32_t now = millis();
        if (g_req_scan.exchange(false)) {
            scanI2c();
            setMsg("I2C scan done");
        }
        if (g_req_reinit.exchange(false)) {   // page button: everything, blocks the bus (~1 s)
            portENTER_CRITICAL(&g_frame_mux);
            g_frame.imu_ok = false;
            portEXIT_CRITICAL(&g_frame_mux);
            imu_ok = false;
            lc_mask = 0U;
            initSensors(imu, &imu_ok, &lc_mask);
            Wire.setClock(I2C_FREQ_HZ);
            Wire.setTimeOut(kI2cTimeoutMs);
            imu_init_ms = millis();
            for (uint32_t& t : cell_init_ms) { t = imu_init_ms; }
            did_init = true;
        } else if (g_allow_autoinit.load()) {
            // Automatic recovery, the broken part only. The IMU (begin ~1 s) only if it
            // is down; a load cell one at a time (tens of ms), so the IMU keeps being read.
            if (!imu_ok && ((now - imu_init_ms) > kReinitEveryMs)) {
                portENTER_CRITICAL(&g_frame_mux);
                g_frame.imu_ok = false;
                portEXIT_CRITICAL(&g_frame_mux);
                imu_ok = imu.begin();
                imu_init_ms = millis();
            } else {
                const uint8_t i = next_cell;
                next_cell = static_cast<uint8_t>((next_cell + 1U) & 3U);
                const bool down = ((lc_mask >> i) & 1U) == 0U;
                const bool stale = !down && ((now - g_cells.lastConversionMs(i)) > kLcStaleReinitMs);
                if ((down || stale) && ((now - cell_init_ms[i]) > kCellReinitEveryMs)) {
                    if (stale) { LOGW(TAG, "load cell %u stopped converting: re-initialising it", i); }
                    lc_mask = g_cells.beginCell(i);
                    cell_init_ms[i] = millis();
                    did_init = true;
                }
            }
        }
        if (did_init) {
            did_init = false;
            float tare[4], scale[4];
            {
                Lock l;
                memcpy(tare, g_s.lc_tare, sizeof(tare));
                memcpy(scale, g_s.lc_scale, sizeof(scale));
            }
            g_cells.setCalibration(tare, scale);
        }

        const uint32_t t0 = micros();
        ImuReading ir{};
        const bool got = imu_ok && imu.read(&ir);
        float mag[3] = {0.0F, 0.0F, 0.0F};
        const bool mag_ok = got && imu.rawMag(mag);
        const uint32_t t1 = micros();
        LoadCellReading lc{};
        g_cells.poll(millis(), &lc);   // all four (320 SPS each: a new conversion every pass)
        const uint32_t t2 = micros();

        // IMU gap statistics (page) and a dead IMU -> re-init.
        const uint32_t tnow = millis();
        if (got) {
            const uint32_t gap = tnow - imu_good_ms;
            if (gap > kImuStaleMs) { ++imu_gaps; }
            if (gap > 100U) {
                LOGW(TAG, "IMU gap %lu ms (BNO08x self-resets so far: %lu)", static_cast<unsigned long>(gap),
                     static_cast<unsigned long>(imu.selfResets()));
            }
            if (gap > imu_gap_max) { imu_gap_max = gap; }
            imu_good_ms = tnow;
        } else if (imu_ok && ((tnow - imu_good_ms) > kImuDeadMs)) {
            LOGW(TAG, "IMU: no data for %lu ms, re-initialising it", static_cast<unsigned long>(tnow - imu_good_ms));
            imu_ok = false;
            imu_init_ms = tnow - kReinitEveryMs - 1U;   // right away (when allowed)
        }

        portENTER_CRITICAL(&g_frame_mux);
        g_frame.lc = lc;
        for (int i = 0; i < 4; ++i) {
            if (lc.new_data[i]) { ++g_frame.lc_count[i]; }
        }
        if (got) {
            g_frame.imu = ir;
            memcpy(g_frame.mag, mag, sizeof(mag));
            g_frame.mag_ok = mag_ok;
            ++g_frame.imu_count;
            g_frame.imu_ms = millis();
        }
        g_frame.imu_ok = imu_ok;
        g_frame.lc_mask = lc_mask;
        portEXIT_CRITICAL(&g_frame_mux);

        ++passes;
        imu_us_sum += t1 - t0;
        lc_us_sum += t2 - t1;
        if ((now - window_ms) >= 1000U) {
            const float w = static_cast<float>(now - window_ms) / 1000.0F;
            const float n = static_cast<float>((passes > 0U) ? passes : 1U);
            portENTER_CRITICAL(&g_frame_mux);
            g_frame.hz = static_cast<float>(passes) / w;
            g_frame.imu_us = static_cast<float>(imu_us_sum) / n;
            g_frame.lc_us = static_cast<float>(lc_us_sum) / n;
            g_frame.imu_gaps = imu_gaps;
            g_frame.imu_gap_max = imu_gap_max;
            g_frame.imu_resets = imu.selfResets();
            g_frame.imu_rep_hz = static_cast<float>(imu.reportCount() - rep0) / w;
            g_frame.imu_pkt_per_pass = static_cast<float>(imu.packetReads() - pkt0) / n;
            rep0 = imu.reportCount();
            pkt0 = imu.packetReads();
            portEXIT_CRITICAL(&g_frame_mux);
            imu_gap_max = 0U;
            passes = imu_us_sum = lc_us_sum = 0U;
            window_ms = now;
        }
        // Next pass on the 10 ms grid. Late (a re-init held the bus): start a new grid
        // instead of running the missed passes back to back.
        if (xTaskDelayUntil(&wake, pdMS_TO_TICKS(kTickMs)) == pdFALSE) { wake = xTaskGetTickCount(); }
    }
}

// ---------------------------------------------------------------- control task
// Exactly BENCH_RATE_HZ (100 Hz), never touches I2C: newest sensor values -> release
// AHRS (stepped every tick, period set to 10 ms) -> homing / jog / Follow load
// (release ADRC, 10 ms step) -> actuators.
AttitudeEstimator g_ahrs;
AdrcBalanceAlgo* g_adrc = nullptr;
bool g_hold = false;   // ADRC hold zone (control task)
alignas(AdrcBalanceAlgo) uint8_t g_adrc_storage[sizeof(AdrcBalanceAlgo)];

void taskMain(void*) {
    IActuators& act = boardActuators();
    (void)act.begin();
    {
        const PivotConfig cfg = config_store::get();
        Lock l;
        memcpy(g_s.lc_tare, cfg.lc_tare, sizeof(g_s.lc_tare));
        memcpy(g_s.lc_scale, cfg.lc_scale, sizeof(g_s.lc_scale));
        g_s.imu_off[0] = cfg.imu_off_roll;
        g_s.imu_off[1] = cfg.imu_off_pitch;
    }
    g_ahrs.init();
    g_ahrs.setPeriod(kTickS);
    const float dt = kTickS;
    g_adrc = new (g_adrc_storage) AdrcBalanceAlgo(AdrcTuning{ADRC_B0, ADRC_WC, ADRC_WO, ADRC_UMAX},
                                                  AdrcTuning{ADRC_B0, ADRC_WC, ADRC_WO, ADRC_UMAX}, dt);
    estop::begin();
#if PIVOT_SIM
    sim::begin();
#endif
    g_sess.boot_ms = millis();
    g_sess.rng.reseed(esp_random());
    setOp(OpState::kSelfTest);
    // The sensor task: same core, just below this one (it is preempted every tick,
    // mid-transfer is fine: nothing here uses the bus).
    (void)xTaskCreateStaticPinnedToCore(sensorTask, "bench_i2c", sizeof(g_sens_stack) / sizeof(g_sens_stack[0]), nullptr,
                                        CONTROL_TASK_PRIO - 1U, g_sens_stack, &g_sens_tcb, CORE_CONTROL);

    bool homing_req = false;
    float roll_f = 0.0F, pitch_f = 0.0F;   // AHRS, deg (level offsets not removed)
    uint32_t tick = 0U;
    uint32_t ahrs_ticks = 0U;              // ticks fed since the last AHRS restart
    uint32_t imu_seen_ms = millis();
    bool adrc_was_on = false;   // page Follow or the session drove the ADRC last tick
    uint32_t window_ms = millis();
    uint32_t imu_count0 = 0U;
    uint32_t lc_count0[4] = {0U, 0U, 0U, 0U};
    uint32_t lc_seen[4] = {0U, 0U, 0U, 0U};
    uint32_t loops = 0U, work_us_sum = 0U, max_us = 0U;
    float lc_fast[4] = {0.0F, 0.0F, 0.0F, 0.0F};
    float lc_filt[4] = {0.0F, 0.0F, 0.0F, 0.0F};
    bool lc_seeded[4] = {false, false, false, false};

    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        bool overrun = false;
        if (xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(kTickMs)) == pdFALSE) {
            // Late: re-anchor instead of running the missed ticks back to back.
            overrun = true;
            ++g_sess.overruns;
            last_wake = xTaskGetTickCount();
        }
        const uint32_t t_work0 = micros();
        const uint32_t now = millis();
        ++tick;
#if PIVOT_SIM
        sim::step(kTickS);   // advance the platform model with the last actuator command
#endif

        QueuedCmd q{};
        while (xQueueReceive(g_cmds, &q, 0) == pdTRUE) { handleCmd(q, act, &homing_req); }
        if (g_clear_fault_req.exchange(false)) {
            estop::clearLatch();
            if (!clearSessionFault() && (g_sess.fault != FaultCode::kNone)) {
                setMsg("fault NOT cleared: %s is still present", faultName(g_sess.fault_now));
            }
        }
        if (ipc::commandQueue() != nullptr) {
            Command sc{};
            while (xQueueReceive(ipc::commandQueue(), &sc, 0) == pdTRUE) { serverCommand(sc, act, &homing_req); }
        }

        // ---- newest sensor values
        SensorFrame f;
        portENTER_CRITICAL(&g_frame_mux);
        f = g_frame;
        portEXIT_CRITICAL(&g_frame_mux);
        const LoadCellReading& lc = f.lc;
        for (int i = 0; i < 4; ++i) {
            if (f.lc_count[i] == lc_seen[i]) { continue; }   // no new conversion of this cell
            lc_seen[i] = f.lc_count[i];
            const float r = static_cast<float>(lc.raw[i]);
            lc_filt[i] = lc_seeded[i] ? (lc_filt[i] + (kLcAlpha * (r - lc_filt[i]))) : r;
            lc_fast[i] = lc_seeded[i] ? (lc_fast[i] + (kLcFastAlpha * (r - lc_fast[i]))) : r;
            lc_seeded[i] = true;
        }

        // ---- attitude: the AHRS is stepped every tick with the newest sample (its
        // gyro integration uses kTickS per step, so the step count must be BENCH_RATE_HZ).
        const bool imu_fresh = f.imu_ok && (f.imu_count > 0U) && ((now - f.imu_ms) <= kImuStaleMs);
        if (imu_fresh) {
            if ((now - imu_seen_ms) > kAhrsResetMs) {   // back after a gap: start over
                g_ahrs.reset();
                ahrs_ticks = 0U;
            }
            imu_seen_ms = now;
            const Attitude att = g_ahrs.step(f.imu);
            roll_f = att.roll_rad * kRadToDeg;
            pitch_f = att.pitch_rad * kRadToDeg;
            if (ahrs_ticks < kAhrsSettleTicks) { ++ahrs_ticks; }
        }
        const bool got = imu_fresh && (ahrs_ticks >= kAhrsSettleTicks);
        if (got) { g_last_imu_ms.store(now); }
        const float roll = roll_f - g_s.imu_off[0];     // imu_off: written by this task only
        const float pitch = pitch_f - g_s.imu_off[1];

        // ---- session: self-test, safety, op state (see "session" above)
        const bool lc_ok = lc.fresh && (lc.ok_mask == 0x0FU);
        if (got) { g_sess.imu_ok_ms = now; }
        if (lc_ok) {
            g_sess.lc_ok_ms = now;
            g_sess.lc_checked = true;
        }
        if (!g_sess.selftest_done) {
            if (got && lc_ok) {
                g_sess.selftest_done = true;
                setOp(OpState::kIdle);
            } else if ((now - g_sess.boot_ms) > SELF_TEST_TIMEOUT_MS) {
                g_sess.selftest_done = true;
                LOGE(TAG, "self-test failed: IMU %s, load cells 0x%X", got ? "ok" : "no data", lc.ok_mask);
                latchFault(FaultCode::kSelfTestFailed, act);
                setOp(OpState::kFault);
            }
        }
        {
            SafetyInputs si{};
            si.estop = estop::active();
            memcpy(si.loads_kg, lc.kg, sizeof(si.loads_kg));
            si.loads_fresh = (now - g_sess.lc_ok_ms) <= SAFETY_LC_TIMEOUT_MS;
            si.cell_saturated = lc.saturated;
            si.roll_deg = roll;
            si.pitch_deg = pitch;
            si.imu_fresh = (now - g_sess.imu_ok_ms) <= SAFETY_IMU_TIMEOUT_MS;
            si.loop_overrun = overrun;
            si.check_loads = g_sess.lc_checked;
            si.check_load_range = g_sess.lc_checked && ((g_sess.op == OpState::kPassive) || (g_sess.op == OpState::kActive));
            si.skip_tilt = homingActive() || homing_req;
            si.actuator_fault = act.fault() != kActOk;
            g_sess.fault_now = g_sess.selftest_done ? g_safety.check(si) : FaultCode::kNone;
            if ((g_sess.fault_now != FaultCode::kNone) && (g_sess.fault == FaultCode::kNone)) {
                latchFault(g_sess.fault_now, act);
            }
        }
        // What drives the session: the server's STATE, or the page (SessCtl).
        bool stream_on = ipc::g_stream_on.load();
        uint8_t sess_mode = ipc::g_mode.load();
        uint8_t difficulty = ipc::g_difficulty.load();
        const uint8_t sess_ctl = g_sess_ctl.load();
        if (sess_ctl == kSessOff) {
            stream_on = false;
        } else if ((sess_ctl == kSessPassive) || (sess_ctl == kSessActive)) {
            stream_on = true;
            sess_mode = (sess_ctl == kSessActive) ? wire::kModeActive : wire::kModePassive;
            difficulty = g_sess_level.load();
        }

        // ---- actuators: homing, else jog / follow (deadman), else the session, else stop.
        // Written every tick (feeds the driver watchdog).
        if (homing_req) {
            if (act.home() || (act.fault() != kActOk)) {
                homing_req = false;
                act.stopHoming();
                setMsg(act.fault() == kActOk ? "homed: centre = 0 counts" : "homing failed: see the fault next to Home (details in the serial log)");
            }
        }
        float hu[2] = {0.0F, 0.0F};
        const bool seq = homingTick(now, got, roll, pitch, act, hu);
        if (g_sess.homing_was_active && !homingActive()) { homingEnded(); }
        g_sess.homing_was_active = homingActive();
        float fol[5] = {0.0F, 0.0F, 0.0F, 0.0F, 0.0F};   // x, y, kg, right down, back down
        followTargets(lc_fast, fol);
        int jt = g_jog_target.load();
        float jv = static_cast<float>(g_jog_permille.load()) / 1000.0F;
        if ((jt >= 0) && ((now - g_jog_ms.load()) > ACT_JOG_DEADMAN_MS)) {
            g_jog_target.store(-1);
            jt = -1;
        }
        // Tilt-by-axis and Follow load need homed; raw actuator jog works before.
        if (seq || (((jt == kJogRoll) || (jt == kJogPitch) || (jt == kJogFollow)) && !g_home.homed)) { jt = -1; }
        if (jt < 0) { jv = 0.0F; }

        // Op state follows what is going on (after self-test).
        if (g_sess.selftest_done) {
            OpState want = OpState::kIdle;
            if (g_sess.fault != FaultCode::kNone) {
                want = OpState::kFault;
            } else if (homingActive() || homing_req) {
                want = OpState::kCalibrating;
            } else if (stream_on) {
                want = (sess_mode == wire::kModeActive) ? OpState::kActive : OpState::kPassive;
            }
            setOp(want);
        }

        // Disturbance (ACTIVE only; eases back to 0 otherwise) and its vector.
        g_sess.dist.step(kTickS, g_sess.op == OpState::kActive, difficulty, g_sess.rng);
        float dist_x = 0.0F, dist_y = 0.0F;
        g_sess.dist.vector(HALF_SPAN_MM, &dist_x, &dist_y);

        // Session drive: PASSIVE follows the CoP, ACTIVE tilts by the disturbance vector.
        // Needs homed (CALIBRATE) and a good IMU; PASSIVE also the load cells.
        float st[2] = {0.0F, 0.0F};   // [0] right side down, [1] back down, deg
        bool sess_drive = false;
        const char* sess_why = "idle";
        if ((g_sess.op == OpState::kPassive) || (g_sess.op == OpState::kActive)) {
            const float maxd = g_home.max_deg;
            if (g_sess.op == OpState::kPassive) {
                st[0] = fol[3];
                st[1] = fol[4];
            } else {
                // ACTIVE: PASSIVE on the disturbed loads (see SESSION_UMAX_BY_LEVEL notes).
                float afol[5];
                followTargets(lc_fast, afol, g_sess.dist.offsets());
                st[0] = afol[3];
                st[1] = afol[4];
            }
            (void)maxd;
            if ((jt >= 0) || g_pat.active()) {
                sess_why = "page control has priority";
            } else if (!g_home.homed) {
                sess_why = "not homed: CALIBRATE (or Home) first";
            } else if (!got) {
                sess_why = "holding: no IMU";
            } else if ((g_sess.op == OpState::kPassive) && !lc_ok) {
                sess_why = "holding: load cells";
            } else {
                sess_drive = true;
                sess_why = (g_sess.op == OpState::kPassive) ? "following the CoP" : "following the CoP + disturbance";
            }
        } else if (sess_ctl == kSessOff) {
            sess_why = "session off (STOP): pick Server, Passive or Active";
        } else if (g_sess.op == OpState::kFault) {
            sess_why = "FAULT: session stopped";
        } else if (g_sess.op == OpState::kCalibrating) {
            sess_why = "homing";
        }

        // Pre-programmed sequence (page): ends on a fault or lost homing; pauses (no
        // time passes) while a page jog / Follow runs or the IMU is out.
        float pt[2] = {0.0F, 0.0F};   // [0] right side down, [1] back down, deg
        bool pat_run = false;
        if (g_pat.active()) {
            if (!g_home.homed || (g_sess.fault != FaultCode::kNone) || (act.fault() != kActOk)) {
                g_pat.stop();
                setMsg("sequence stopped: %s", !g_home.homed ? "not homed" : "fault");
            } else if ((jt < 0) && got && !homing_req) {
                const motion_pattern::Point p = g_pat.update(kTickS);
                pt[0] = patternDeg(0U, p.x);
                pt[1] = patternDeg(1U, p.y);
                pat_run = true;
            }
        }
        // Tell the server whenever the sequence starts, stops or changes (any cause).
        {
            static uint8_t last_type = motion_pattern::kOff;
            static float last_umax = 0.0F;
            if ((g_pat.type() != last_type) || (g_pat.active() && (g_pat_umax != last_umax))) {
                last_type = g_pat.type();
                last_umax = g_pat_umax;
                (void)ipc::postEvent(evt::pattern(nowUs(), g_sess.seq, last_type,
                                                  last_type ? static_cast<uint8_t>(lroundf(g_pat_umax * 100.0F)) : 0U));
            }
        }

        float fsp[2] = {0.0F, 0.0F}, fu[2] = {0.0F, 0.0F};
        const bool fol_run = (jt == kJogFollow) && got && lc_ok;
        const bool adrc_on = fol_run || sess_drive || pat_run;
        bool held = false;
        if (adrc_on) {
            const float tgt[5] = {0.0F, 0.0F, 0.0F, fol_run ? fol[3] : (pat_run ? pt[0] : st[0]),
                                  fol_run ? fol[4] : (pat_run ? pt[1] : st[1])};
            fsp[0] = followAxisSp(Axis::kRoll, tgt);
            fsp[1] = followAxisSp(Axis::kPitch, tgt);
            if (!adrc_was_on) { g_adrc->reset(roll * kDegToRad, pitch * kDegToRad); }   // no kick at start
            BalanceInputs bi{};
            bi.roll_rad = roll * kDegToRad;
            bi.pitch_rad = pitch * kDegToRad;
            bi.dt_s = dt;
            bi.follow_cop = false;
            bi.sp_override = true;
            bi.sp_roll_rad = fsp[0] * kDegToRad;
            bi.sp_pitch_rad = fsp[1] * kDegToRad;
            // Hold zone: the actuators do not move below ~12 V, so near the target the
            // ADRC's disturbance estimate winds up until they jump and overshoot (a
            // back-and-forth hunt seen with nobody on the board). Inside the zone the
            // output is 0 and the observer restarts from the measured angle; leave it
            // only past the larger threshold (hysteresis).
            const float err = fmaxf(fabsf(roll - fsp[0]), fabsf(pitch - fsp[1]));
            g_hold = g_hold ? (err < ADRC_HOLD_EXIT_DEG) : (err < ADRC_HOLD_ENTER_DEG);
            held = g_hold;
            if (held) {
                g_adrc->reset(roll * kDegToRad, pitch * kDegToRad);
            } else {
                const BalanceOutputs bo = g_adrc->step(bi);
                // Page Follow: the page's speed slider caps |u|; the session: by difficulty.
                const float cap = fol_run ? fabsf(jv)
                                  : (pat_run ? g_pat_umax : SESSION_UMAX_BY_LEVEL[(difficulty <= 5U) ? difficulty : 5U]);
                fu[0] = fmaxf(-cap, fminf(cap, bo.u_roll));
                fu[1] = fmaxf(-cap, fminf(cap, bo.u_pitch));
            }
        } else {
            g_hold = false;
        }
        adrc_was_on = adrc_on;
        if (seq) {
            act.write(Axis::kRoll, hu[0]);
            act.write(Axis::kPitch, hu[1]);
        } else if (!homing_req) {
            // Exactly one write per channel per tick (the stall timer and the reversal
            // dead time look at consecutive writes).
            if ((jt == kJogFollow) || ((jt < 0) && (sess_drive || pat_run))) {   // holds still (0) while the IMU or a load cell is out
                act.write(Axis::kRoll, fu[0]);
                act.write(Axis::kPitch, fu[1]);
            } else if ((jt == kJogRoll) || (jt == kJogPitch)) {
                act.write(Axis::kRoll, (jt == kJogRoll) ? jv : 0.0F);
                act.write(Axis::kPitch, (jt == kJogPitch) ? jv : 0.0F);
            } else {
                act.writeChannel(0U, (jt == kJogAct1) ? jv : 0.0F);
                act.writeChannel(1U, (jt == kJogAct2) ? jv : 0.0F);
            }
        }
        // Sensor re-init blocks the bus for a while: only when nothing moves, or when
        // Follow load is holding still because the load cells stopped.
        g_allow_autoinit.store((((jt < 0) && !homing_req && !sess_drive && !g_pat.active()) || ((jt == kJogFollow) && !lc_ok) ||
                                (sess_drive && !lc_ok)) && !homingActive());
        ActuatorStatus as{};
        act.status(&as);

        // ---- telemetry sample (100 Hz, wire v2) for the network task
        float w_roll = 0.0F, w_pitch = 0.0F;
        wireTilt(roll, pitch, &w_roll, &w_pitch);
        {
            wire::Sample w{};
            w.t_us = nowUs();
            w.seq = g_sess.seq;
            w.cop_x = mmToWire(fol[0]);
            w.cop_y = mmToWire(fol[1]);
            w.roll = angleToWire(w_roll);
            w.pitch = angleToWire(w_pitch);
            w.dist_x = mmToWire(dist_x);
            w.dist_y = mmToWire(dist_y);
            w.op_state = static_cast<uint8_t>(g_sess.op);
            w.difficulty = difficulty;
            uint16_t fl = 0U;
            if ((g_sess.fault != FaultCode::kNone) || !got || (g_sess.lc_checked && !lc_ok)) { fl |= wire::kFlagSensorFault; }
            if (lc.saturated) { fl |= wire::kFlagCellSaturated; }
            if (!clock_sync::synced()) { fl |= wire::kFlagClockUnsynced; }
            if (g_sess.drop_flag) { fl |= wire::kFlagQueueDropped; }
            if (g_sess.dist.nonZero()) { fl |= wire::kFlagDisturbance; }
            if (g_sess.op == OpState::kCalibrating) { fl |= wire::kFlagCalibrating; }
            if (g_pat.active()) { fl |= wire::kFlagPattern; }
            w.flags = fl;
            if (ipc::ready()) {
                if (ipc::postSample(w)) {
                    g_sess.drop_flag = false;
                } else {
                    g_sess.drop_flag = true;
                    ++g_sess.drops;
                }
            }
            ipc::g_last_seq.store(g_sess.seq);
            ++g_sess.seq;
        }

        // ---- publish
        Lock l;
        Shared& s = g_s;
        s.imu_ok = got;
        if (imu_fresh) {
            for (int i = 0; i < 3; ++i) {
                s.acc[i] = f.imu.accel[i];
                s.gyro[i] = f.imu.gyro[i];
                s.mag[i] = f.mag[i];
            }
            s.mag_ok = f.mag_ok;
            s.roll_raw = roll_f;
            s.pitch_raw = pitch_f;
            s.roll = roll;
            s.pitch = pitch;
            const float* a = f.imu.accel;
            s.roll_acc = (atan2f(a[1], a[2]) * kRadToDeg) - s.imu_off[0];
            s.pitch_acc = (atan2f(-a[0], sqrtf((a[1] * a[1]) + (a[2] * a[2]))) * kRadToDeg) - s.imu_off[1];
        }
        if (!got) { ++s.imu_errs; }
        s.ahrs_ok = got;
        s.imu_gaps = f.imu_gaps;
        s.imu_gap_max = f.imu_gap_max;
        s.imu_resets = f.imu_resets;
        s.imu_rep_hz = f.imu_rep_hz;
        s.imu_pkt_per_pass = f.imu_pkt_per_pass;
        s.lc = lc;
        memcpy(s.lc_filt, lc_filt, sizeof(lc_filt));
        s.act = as;
        s.stall_check = act.stallCheck();
        // The I2C pins are open-drain with the input enabled: readable while attached.
        s.i2c_pins = static_cast<uint8_t>((digitalRead(pins::kI2cSda) ? 1U : 0U) | (digitalRead(pins::kI2cScl) ? 2U : 0U));
        s.enc_pins = static_cast<uint8_t>((digitalRead(pins::kAct1EncA) ? 1U : 0U) | (digitalRead(pins::kAct1EncB) ? 2U : 0U) |
                                          (digitalRead(pins::kAct2EncA) ? 4U : 0U) | (digitalRead(pins::kAct2EncB) ? 8U : 0U));
        s.jog_target = static_cast<int8_t>(jt);
        s.jog_v = jv;
        s.home_done = g_home.homed;
        s.home_active = homingActive();
        s.home_step = homingStepName();
        memcpy(s.home_lim, g_home.lim, sizeof(s.home_lim));
        s.home_max_deg = g_home.max_deg;
        memcpy(s.home_cap, g_home.cap, sizeof(s.home_cap));
        s.home_custom = g_home.custom;
        s.fol_gain = static_cast<float>(g_follow_gain_udeg.load()) * 1e-6F;
        s.fol_x = fol[0];
        s.fol_y = fol[1];
        s.fol_kg = fol[2];
        s.fol_t[0] = fol[3];
        s.fol_t[1] = fol[4];
        memcpy(s.fol_sp, fsp, sizeof(fsp));
        memcpy(s.fol_u, fu, sizeof(fu));
        s.op_state = static_cast<uint8_t>(g_sess.op);
        s.fault = static_cast<uint16_t>(g_sess.fault);
        s.fault_now = static_cast<uint16_t>(g_sess.fault_now);
        s.stream_on = stream_on;
        s.mode = sess_mode;
        s.difficulty = difficulty;
        s.dist[0] = dist_x;
        s.dist[1] = dist_y;
        for (int i = 0; i < 4; ++i) { s.dist_off[i] = g_sess.dist.offsets()[i] * 100.0F; }
        s.sess_t[0] = st[0];
        s.sess_t[1] = st[1];
        s.sess_drive = sess_drive;
        s.sess_ctl = sess_ctl;
        s.sess_level = g_sess_level.load();
        s.sess_held = held;
        s.sess_why = sess_why;
        s.pat_type = g_pat.type();
        s.pat_run = pat_run;
        s.pat_step = g_pat.step();
        s.pat_laps = g_pat.laps();
        s.pat_t[0] = pt[0];
        s.pat_t[1] = pt[1];
        s.wire_seq = g_sess.seq;
        s.sample_drops = g_sess.drops;
        s.overruns = g_sess.overruns;
        s.wire_roll = w_roll;
        s.wire_pitch = w_pitch;
        {
            const uint32_t dt_us = micros() - t_work0;
            work_us_sum += dt_us;
            if (dt_us > max_us) { max_us = dt_us; }
            ++loops;
        }
        if ((now - window_ms) >= 1000U) {
            const float w = static_cast<float>(now - window_ms) / 1000.0F;
            const float n = static_cast<float>((loops > 0U) ? loops : 1U);
            s.loop_hz = static_cast<float>(loops) / w;
            s.work_us = static_cast<float>(work_us_sum) / n;
            s.max_us = static_cast<float>(max_us);
            s.sens_hz = f.hz;
            s.lc_us = f.lc_us;
            s.imu_us = f.imu_us;
            s.imu_hz = static_cast<float>(f.imu_count - imu_count0) / w;
            imu_count0 = f.imu_count;
            for (int i = 0; i < 4; ++i) {
                s.lc_sps[i] = static_cast<float>(f.lc_count[i] - lc_count0[i]) / w;
                lc_count0[i] = f.lc_count[i];
            }
            loops = work_us_sum = max_us = 0U;
            window_ms = now;
        }
        if (((tick % kSampleEveryTicks) == 0U) && (s.ring != nullptr)) {
            if (s.next_seq == 0U) { s.next_seq = 1U; }
            Sample& o = s.ring[s.next_seq % kRingLen];
            o.seq = s.next_seq++;
            o.t_ms = now;
            o.roll = s.roll;
            o.pitch = s.pitch;
            memcpy(o.acc, s.acc, sizeof(o.acc));
            memcpy(o.kg, lc.kg, sizeof(o.kg));
            memcpy(o.counts, as.counts, sizeof(o.counts));
            memcpy(o.volts, as.volts, sizeof(o.volts));
        }
    }
}

}  // namespace

void start() {
    g_mutex = xSemaphoreCreateMutex();
    g_cmds = xQueueCreate(8, sizeof(QueuedCmd));
    (void)xTaskCreateStaticPinnedToCore(taskMain, "bench_io", sizeof(g_stack) / sizeof(g_stack[0]), nullptr,
                                        CONTROL_TASK_PRIO, g_stack, &g_tcb, CORE_CONTROL);
}

void jog(JogTarget t, float v, uint32_t press) {
    if (v > 1.0F) { v = 1.0F; }
    if (v < -1.0F) { v = -1.0F; }
    if (isnan(v)) { v = 0.0F; }
    if (v == 0.0F) {
        if (press != 0U) { g_jog_released.store(press); }
        g_jog_target.store(-1);
        return;
    }
    if ((press != 0U) && (press == g_jog_released.load())) { return; }   // arrived after the release
    g_jog_permille.store(static_cast<int>(lroundf(v * 1000.0F)));
    g_jog_ms.store(millis());
    g_jog_target.store(static_cast<int>(t));
}

void setSession(SessCtl ctl, uint8_t level) {
    if (level >= 1U && level <= 5U) { g_sess_level.store(level); }
    if (ctl <= kSessActive) { g_sess_ctl.store(ctl); }
}

void setFollowGain(float deg_per_mm) {
    if (isnan(deg_per_mm)) { return; }
    const float g = fmaxf(0.0F, fminf(FOLLOW_GAIN_MAX_DEG_PER_MM, deg_per_mm));
    g_follow_gain_udeg.store(static_cast<int>(lroundf(g * 1e6F)));
}

bool command(Cmd c, int arg_i, float arg_f) {
    if (c == kCmdStop) { g_jog_target.store(-1); }   // immediate, before the queue
    const QueuedCmd q{c, arg_i, arg_f};
    return xQueueSend(g_cmds, &q, 0) == pdTRUE;
}

size_t json(char* buf, size_t cap, uint32_t since_seq) {
    // Copy under the lock, format without it: formatting takes milliseconds and the
    // 100 Hz control task must never wait that long for the lock. Web task only.
    static Shared* snap = static_cast<Shared*>(malloc(sizeof(Shared)));
    static Sample* reply = static_cast<Sample*>(malloc(kMaxSamplesPerReply * sizeof(Sample)));
    if ((snap == nullptr) || (reply == nullptr)) { return 0U; }
    uint32_t first = 0U, end = 0U;   // reply holds samples [first, end)
    {
        Lock l;
        if (g_s.ring == nullptr) { g_s.ring = static_cast<Sample*>(calloc(kRingLen, sizeof(Sample))); }
        memcpy(snap, &g_s, sizeof(Shared));
        // Samples newer than since_seq (at most kMaxSamplesPerReply, oldest first).
        end = g_s.next_seq;   // exclusive
        first = since_seq + 1U;
        const uint32_t oldest = (end > kRingLen) ? (end - kRingLen + 1U) : 1U;
        if (first < oldest) { first = oldest; }
        if ((end > first) && ((end - first) > kMaxSamplesPerReply)) { first = end - kMaxSamplesPerReply; }
        if (g_s.ring == nullptr) { first = end; }
        for (uint32_t q = first; q < end; ++q) { reply[q - first] = g_s.ring[q % kRingLen]; }
    }
    Out o(buf, cap);
    const Shared& s = *snap;
    const ActuatorStatus& a = s.act;
    o.add("{\"t\":%lu,\"msg\":\"%s\",\"scan\":\"%s\",\"i2c\":%u,", static_cast<unsigned long>(millis()), s.msg, s.scan,
          s.i2c_pins);
    o.add("\"loop\":{\"hz\":%.0f,\"work\":%.0f,\"max\":%.0f,\"shz\":%.0f,\"lc\":%.0f,\"imu\":%.0f,\"ahrs\":%d,"
          "\"racc\":%.2f,\"pacc\":%.2f,\"gaps\":%lu,\"gapmax\":%lu,\"rst\":%lu,\"rep\":%.0f,\"ppp\":%.1f},",
          jf(s.loop_hz), jf(s.work_us), jf(s.max_us), jf(s.sens_hz), jf(s.lc_us), jf(s.imu_us), s.ahrs_ok ? 1 : 0,
          jf(s.roll_acc), jf(s.pitch_acc), static_cast<unsigned long>(s.imu_gaps),
          static_cast<unsigned long>(s.imu_gap_max), static_cast<unsigned long>(s.imu_resets), jf(s.imu_rep_hz), jf(s.imu_pkt_per_pass));
    o.add("\"imu\":{\"ok\":%d,\"name\":\"%s\",\"hz\":%.0f,\"errs\":%lu,\"a\":[%.3f,%.3f,%.3f],"
          "\"g\":[%.2f,%.2f,%.2f],\"m\":[%.1f,%.1f,%.1f],\"mok\":%d,\"roll\":%.2f,\"pitch\":%.2f,\"off\":[%.2f,%.2f],\"mux\":%d,\"addr\":%u,\"mount\":[%d,%d,%d]},",
          s.imu_ok ? 1 : 0, boardImu().name(), jf(s.imu_hz), static_cast<unsigned long>(s.imu_errs), jf(s.acc[0]),
          jf(s.acc[1]), jf(s.acc[2]), jf(s.gyro[0] * kRadToDeg), jf(s.gyro[1] * kRadToDeg), jf(s.gyro[2] * kRadToDeg),
          jf(s.mag[0]), jf(s.mag[1]), jf(s.mag[2]), s.mag_ok ? 1 : 0, jf(s.roll), jf(s.pitch), jf(s.imu_off[0]), jf(s.imu_off[1]), IMU_MUX_CHANNEL,
          IMU_I2C_ADDR, IMU_BODY_FROM_CHIP[0], IMU_BODY_FROM_CHIP[1], IMU_BODY_FROM_CHIP[2]);
    o.add("\"lc\":{\"mask\":%u,\"fresh\":%d,\"sat\":%d,\"total\":%.2f,\"mux\":[%u,%u,%u,%u],\"cells\":[",
          s.lc.ok_mask, s.lc.fresh ? 1 : 0, s.lc.saturated ? 1 : 0, jf(s.lc.total_kg), LOAD_CELL_MUX_CHANNEL[0],
          LOAD_CELL_MUX_CHANNEL[1], LOAD_CELL_MUX_CHANNEL[2], LOAD_CELL_MUX_CHANNEL[3]);
    for (int i = 0; i < 4; ++i) {
        o.add("%s{\"raw\":%ld,\"f\":%.0f,\"tare\":%.0f,\"scale\":%.2f,\"kg\":%.3f,\"sps\":%.0f}", (i == 0) ? "" : ",",
              static_cast<long>(s.lc.raw[i]), jf(s.lc_filt[i]), jf(s.lc_tare[i]), jf(s.lc_scale[i]), jf(s.lc.kg[i]),
              jf(s.lc_sps[i]));
    }
    o.add("]},");
    o.add("\"act\":{\"c\":[%ld,%ld],\"v\":[%.2f,%.2f],\"h\":%d,\"hm\":%d,\"f\":%u,\"jt\":%d,\"jv\":%.2f,\"sc\":%d,\"enc\":%u,"
          "\"cfg\":{\"drv\":\"%s\",\"rc\":%u,\"rd\":%d,\"pd\":%d,\"es\":[%d,%d],\"cpd\":[%.1f,%.1f],\"cap\":%.1f,"
          "\"lim\":%ld,\"mmpc\":%.5f,\"rev\":[%d,%d]},"
          "\"hd\":%d,\"ha\":%d,\"hs\":\"%s\",\"hl\":[[%ld,%ld],[%ld,%ld]],\"hmax\":%.1f,\"hdef\":%.1f,\"hlim\":%.1f,\"hcap\":[[%.1f,%.1f],[%.1f,%.1f]],\"hc\":%d,"
          "\"fl\":{\"g\":%.4f,\"gdef\":%.4f,\"gmax\":%.3f,\"min\":%.1f,\"x\":%.1f,\"y\":%.1f,\"kg\":%.2f,\"t\":[%.2f,%.2f],\"sp\":[%.2f,%.2f],\"u\":[%.2f,%.2f]}},",
          static_cast<long>(a.counts[0]), static_cast<long>(a.counts[1]), jf(a.volts[0]), jf(a.volts[1]),
          a.homed ? 1 : 0, a.homing ? 1 : 0, a.fault, s.jog_target, jf(s.jog_v), s.stall_check ? 1 : 0, s.enc_pins,
          (ACT_DRIVER == ACT_DRIVER_DFR0601) ? "DFR0601" : "IBT-2", static_cast<unsigned>(ACT_ROLL_CHANNEL),
          ACT_ROLL_DIR, ACT_PITCH_DIR, ACT_ENC_SIGN[0], ACT_ENC_SIGN[1], ACT_ROLL_COUNTS_PER_DEG,
          ACT_PITCH_COUNTS_PER_DEG, ACT_VOLT_CAP, static_cast<long>(ACT_SOFT_LIMIT_COUNTS), ACT_MM_PER_COUNT,
#if ACT_DRIVER == ACT_DRIVER_DFR0601
          (pins::kAct1InB >= 0) ? 1 : 0, (pins::kAct2InB >= 0) ? 1 : 0
#else
          1, 1
#endif
          , s.home_done ? 1 : 0, s.home_active ? 1 : 0, (s.home_step != nullptr) ? s.home_step : "",
          static_cast<long>(s.home_lim[0][0]), static_cast<long>(s.home_lim[0][1]), static_cast<long>(s.home_lim[1][0]),
          static_cast<long>(s.home_lim[1][1]), jf(s.home_max_deg), HOMING_MAX_TILT_DEG, HOMING_MAX_TILT_LIMIT_DEG,
          jf(s.home_cap[0][0]), jf(s.home_cap[0][1]), jf(s.home_cap[1][0]), jf(s.home_cap[1][1]), s.home_custom ? 1 : 0,
          jf(s.fol_gain), PASSIVE_TILT_DEG_PER_MM, FOLLOW_GAIN_MAX_DEG_PER_MM, FOLLOW_MIN_TOTAL_KG, jf(s.fol_x), jf(s.fol_y),
          jf(s.fol_kg), jf(s.fol_t[0]), jf(s.fol_t[1]), jf(s.fol_sp[0]), jf(s.fol_sp[1]), jf(s.fol_u[0]),
          jf(s.fol_u[1]));
    o.add("\"sess\":{\"op\":\"%s\",\"fault\":%u,\"fname\":\"%s\",\"fnow\":\"%s\",\"stream\":%d,\"mode\":%u,"
          "\"diff\":%u,\"dist\":[%.1f,%.1f],\"off\":[%.2f,%.2f,%.2f,%.2f],\"t\":[%.2f,%.2f],\"drive\":%d,"
          "\"why\":\"%s\",\"ctl\":%u,\"lvl\":%u,\"held\":%d,\"seq\":%lu,\"drops\":%lu,\"ovr\":%lu,\"wr\":%.2f,\"wp\":%.2f,\"sync\":%d},",
          opStateName(static_cast<OpState>(s.op_state)), s.fault, faultName(static_cast<FaultCode>(s.fault)),
          faultName(static_cast<FaultCode>(s.fault_now)), s.stream_on ? 1 : 0, s.mode, s.difficulty, jf(s.dist[0]),
          jf(s.dist[1]), jf(s.dist_off[0]), jf(s.dist_off[1]), jf(s.dist_off[2]), jf(s.dist_off[3]), jf(s.sess_t[0]),
          jf(s.sess_t[1]), s.sess_drive ? 1 : 0, (s.sess_why != nullptr) ? s.sess_why : "", s.sess_ctl, s.sess_level,
          s.sess_held ? 1 : 0,
          static_cast<unsigned long>(s.wire_seq), static_cast<unsigned long>(s.sample_drops),
          static_cast<unsigned long>(s.overruns), jf(s.wire_roll), jf(s.wire_pitch), clock_sync::synced() ? 1 : 0);
    o.add("\"pat\":{\"type\":%u,\"name\":\"%s\",\"run\":%d,\"step\":%u,\"laps\":%lu,\"t\":[%.2f,%.2f],\"amp\":%.2f},",
          s.pat_type, motion_pattern::name(s.pat_type), s.pat_run ? 1 : 0, s.pat_step, static_cast<unsigned long>(s.pat_laps),
          jf(s.pat_t[0]), jf(s.pat_t[1]), SEQ_AMPLITUDE);
    {
        const ipc::NetStatus n = ipc::readNetStatus();
        o.add("\"net\":{\"on\":%d,\"secure\":%d,\"creds\":%d,\"wifi\":%d,\"reg\":%d,\"stream\":%d,\"key\":%d,"
              "\"sync\":%d,\"time\":%d,\"mode\":%u,\"diff\":%u,\"batch\":%u,\"rssi\":%d,\"host\":\"%s\",\"err\":\"%s\","
              "\"conn\":\"%s\",\"rc\":%lu,\"unacked\":%lu,\"cap\":%lu,\"ack\":%lld,\"pps\":%lu,\"batches\":%lu,"
              "\"cmds\":%lu,\"status\":%lu,\"pings\":%lu,\"heap\":%lu},",
              n.present ? 1 : 0, n.secure ? 1 : 0, n.has_creds ? 1 : 0, n.wifi_up ? 1 : 0, n.registered ? 1 : 0,
              n.stream_on ? 1 : 0, n.key_set ? 1 : 0, n.clock_synced ? 1 : 0, n.time_valid ? 1 : 0, n.mode, n.difficulty,
              n.batch_ms, n.rssi, n.host, n.last_err, connStateName(static_cast<ConnState>(ipc::g_conn_state.load())),
              static_cast<unsigned long>(n.reconnects), static_cast<unsigned long>(n.unacked),
              static_cast<unsigned long>(n.ring_cap), static_cast<long long>(n.last_ack),
              static_cast<unsigned long>(n.udp_pps), static_cast<unsigned long>(n.batches),
              static_cast<unsigned long>(n.cmds), static_cast<unsigned long>(n.status_replies),
              static_cast<unsigned long>(n.pings), static_cast<unsigned long>(n.free_heap));
    }
    // "seq" (after the list) = the last sample in this reply: the page asks from there next.
    uint32_t last_seq = (end > 0U) ? (end - 1U) : 0U;
    if (first < end) { last_seq = first - 1U; }   // advanced per sample sent below
    o.add("\"s\":[");
    bool comma = false;
    // Stop early when the buffer is nearly full: the page asks again from the last
    // sample it got, so it catches up over the next replies.
    constexpr size_t kSampleReserve = 200U;   // one sample (~120 B) + closing brackets
    for (uint32_t q = first; (q < end) && (o.room() > kSampleReserve); ++q) {
        const Sample& x = reply[q - first];
        o.add("%s[%lu,%lu,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%ld,%ld,%.1f,%.1f]", comma ? "," : "",
              static_cast<unsigned long>(x.seq), static_cast<unsigned long>(x.t_ms), jf(x.roll), jf(x.pitch),
              jf(x.acc[0]), jf(x.acc[1]), jf(x.acc[2]), jf(x.kg[0]), jf(x.kg[1]), jf(x.kg[2]), jf(x.kg[3]),
              static_cast<long>(x.counts[0]), static_cast<long>(x.counts[1]), jf(x.volts[0]), jf(x.volts[1]));
        comma = true;
        last_seq = x.seq;
    }
    o.add("],\"seq\":%lu}", static_cast<unsigned long>(last_seq));
    return o.len();
}

}  // namespace bench_io
