// Bench I/O task: sensors + actuators on core 1. See bench.h.
#include <Arduino.h>
#include <Wire.h>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "bench/bench.h"
#include "build_config.h"
#include "hal/actuators.h"
#include "hal/imu.h"
#include "hal/load_cells.h"
#include "pins.h"
#include "storage/config_store.h"
#include "util/log.h"

namespace bench_io {
namespace {

constexpr const char* TAG = "bench";
constexpr uint32_t kTickMs = 5U;             // 200 Hz
constexpr uint32_t kSampleEveryTicks = 4U;   // 50 Hz into the graph buffer
constexpr size_t kRingLen = 256U;            // ~5 s of graph samples
constexpr size_t kMaxSamplesPerReply = 60U;
constexpr uint32_t kReinitEveryMs = 5000U;   // retry missing sensors
constexpr float kLcAlpha = 0.05F;            // EMA on each new load cell conversion (~0.1 s)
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
    float imu_hz;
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
    char msg[96];        // last command result
    char scan[256];      // last I2C scan
    // Graph samples
    Sample ring[kRingLen];
    uint32_t next_seq;   // seq of the next sample to be written (first sample is 1)
};

Shared g_s{};
SemaphoreHandle_t g_mutex = nullptr;
QueueHandle_t g_cmds = nullptr;
StaticTask_t g_tcb;
StackType_t g_stack[6144];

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

void initSensors(IImu& imu, bool* imu_ok, uint8_t* lc_mask) {
    if (*lc_mask != 0x0FU) { *lc_mask = g_cells.begin(); }
    if (!*imu_ok) { *imu_ok = imu.begin(); }
}

void handleCmd(const QueuedCmd& q, IActuators& act, bool* homing_req, bool* reinit) {
    Shared& s = g_s;
    switch (q.c) {
        case kCmdStop:
            *homing_req = false;
            act.stopHoming();
            g_jog_target.store(-1);
            setMsg("stopped");
            break;
        case kCmdHome:
            act.clearFault();
            *homing_req = true;
            setMsg("homing: to the end stops, then half a stroke");
            break;
        case kCmdZero:
            act.zeroHere();
            setMsg("centre set here (counts = 0)");
            break;
        case kCmdClearFault:
            act.clearFault();
            setMsg("actuator fault cleared");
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
        case kCmdLevel: {
            Lock l;
            s.imu_off[0] = s.roll_raw;
            s.imu_off[1] = s.pitch_raw;
            break;
        }
        case kCmdSave: {
            float tare[4], scale[4], off[2];
            {
                Lock l;
                memcpy(tare, s.lc_tare, sizeof(tare));
                memcpy(scale, s.lc_scale, sizeof(scale));
                memcpy(off, s.imu_off, sizeof(off));
            }
            config_store::saveSensorCal(tare, scale, off[0], off[1]);
            setMsg("saved to the board (NVS): tare, scale, IMU level");
            return;
        }
        case kCmdScanI2c:
            scanI2c();
            setMsg("I2C scan done");
            return;
        case kCmdReinit:
            *reinit = true;
            setMsg("re-initialising sensors");
            return;
        case kCmdStallCheck:
            act.setStallCheck(q.arg_i != 0);
            if (q.arg_i == 0) { act.clearFault(); }
            setMsg(q.arg_i != 0 ? "stall detection ON" : "stall detection OFF: watch the actuators, nothing stops them at an end stop");
            return;
    }
    if (q.c == kCmdTare) { setMsg("load cells tared"); }
    if (q.c == kCmdLevel) { setMsg("IMU level set here"); }
}

void taskMain(void*) {
    if (!Wire.begin(pins::kI2cSda, pins::kI2cScl, I2C_FREQ_HZ)) { LOGE(TAG, "I2C init failed"); }
    Wire.setTimeOut(kI2cTimeoutMs);
    IImu& imu = boardImu();
    IActuators& act = boardActuators();
    bool imu_ok = false;
    uint8_t lc_mask = 0U;
    initSensors(imu, &imu_ok, &lc_mask);
    Wire.setClock(I2C_FREQ_HZ);
    (void)act.begin();
    scanI2c();

    {
        const PivotConfig cfg = config_store::get();
        Lock l;
        memcpy(g_s.lc_tare, cfg.lc_tare, sizeof(g_s.lc_tare));
        memcpy(g_s.lc_scale, cfg.lc_scale, sizeof(g_s.lc_scale));
        g_s.imu_off[0] = cfg.imu_off_roll;
        g_s.imu_off[1] = cfg.imu_off_pitch;
        g_cells.setCalibration(g_s.lc_tare, g_s.lc_scale);
    }

    const float dt = static_cast<float>(kTickMs) / 1000.0F;
    // Complementary filter: k = weight of the gyro-propagated angle.
    const float tilt_k = IMU_TILT_TAU_S / (IMU_TILT_TAU_S + dt);
    bool homing_req = false;
    bool reinit = false;
    bool tilt_init = false;
    float roll_f = 0.0F, pitch_f = 0.0F;
    uint32_t tick = 0U;
    uint32_t last_init_ms = millis();
    uint32_t rate_window_ms = millis();
    uint32_t imu_reads = 0U;
    uint32_t lc_new[4] = {0U, 0U, 0U, 0U};
    float lc_filt[4] = {0.0F, 0.0F, 0.0F, 0.0F};
    bool lc_seeded[4] = {false, false, false, false};

    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(kTickMs));
        const uint32_t now = millis();
        ++tick;

        QueuedCmd q{};
        while (xQueueReceive(g_cmds, &q, 0) == pdTRUE) { handleCmd(q, act, &homing_req, &reinit); }

        // Auto-retry missing sensors, but never while something moves (init blocks the loop).
        const bool idle = (g_jog_target.load() < 0) && !homing_req;
        if (reinit || (idle && ((lc_mask != 0x0FU) || !imu_ok) && ((now - last_init_ms) > kReinitEveryMs))) {
            if (reinit) {
                imu_ok = false;
                lc_mask = 0U;
            }
            reinit = false;
            last_init_ms = now;
            initSensors(imu, &imu_ok, &lc_mask);
            Wire.setClock(I2C_FREQ_HZ);
            Wire.setTimeOut(kI2cTimeoutMs);
            g_cells.setCalibration(g_s.lc_tare, g_s.lc_scale);
        }

        // ---- sensors
        LoadCellReading lc{};
        g_cells.poll(now, &lc);
        for (int i = 0; i < 4; ++i) {
            if (!lc.new_data[i]) { continue; }
            ++lc_new[i];
            const float r = static_cast<float>(lc.raw[i]);
            lc_filt[i] = lc_seeded[i] ? (lc_filt[i] + (kLcAlpha * (r - lc_filt[i]))) : r;
            lc_seeded[i] = true;
        }

        ImuReading ir{};
        const bool got = imu_ok && imu.read(&ir);
        float roll_raw = 0.0F, pitch_raw = 0.0F;
        if (got) {
            ++imu_reads;
            roll_raw = atan2f(ir.accel[1], ir.accel[2]) * kRadToDeg;
            pitch_raw = atan2f(-ir.accel[0], sqrtf((ir.accel[1] * ir.accel[1]) + (ir.accel[2] * ir.accel[2]))) * kRadToDeg;
            if (!tilt_init) {
                roll_f = roll_raw;
                pitch_f = pitch_raw;
                tilt_init = true;
            }
            // Small-angle body rates: roll rate = gyro x, pitch rate = gyro y (NED).
            roll_f = (tilt_k * (roll_f + (ir.gyro[0] * kRadToDeg * dt))) + ((1.0F - tilt_k) * roll_raw);
            pitch_f = (tilt_k * (pitch_f + (ir.gyro[1] * kRadToDeg * dt))) + ((1.0F - tilt_k) * pitch_raw);
        }

        // ---- actuators: homing, else jog (deadman), else stop. Written every tick
        // (feeds the driver watchdog).
        if (homing_req) {
            if (act.home() || (act.fault() != kActOk)) {
                homing_req = false;
                act.stopHoming();
                setMsg(act.fault() == kActOk ? "homed: centre = 0 counts" : "homing failed: see the fault next to Home (details in the serial log)");
            }
        }
        int jt = g_jog_target.load();
        float jv = static_cast<float>(g_jog_permille.load()) / 1000.0F;
        if ((jt >= 0) && ((now - g_jog_ms.load()) > ACT_JOG_DEADMAN_MS)) {
            g_jog_target.store(-1);
            jt = -1;
        }
        if (jt < 0) { jv = 0.0F; }
        if (!homing_req) {
            // Exactly one write per channel per tick (the stall timer and the reversal
            // dead time look at consecutive writes).
            if ((jt == kJogRoll) || (jt == kJogPitch)) {
                act.write(Axis::kRoll, (jt == kJogRoll) ? jv : 0.0F);
                act.write(Axis::kPitch, (jt == kJogPitch) ? jv : 0.0F);
            } else {
                act.writeChannel(0U, (jt == kJogAct1) ? jv : 0.0F);
                act.writeChannel(1U, (jt == kJogAct2) ? jv : 0.0F);
            }
        }
        ActuatorStatus as{};
        act.status(&as);

        // ---- publish
        Lock l;
        Shared& s = g_s;
        if (got) {
            s.imu_ok = true;
            for (int i = 0; i < 3; ++i) {
                s.acc[i] = ir.accel[i];
                s.gyro[i] = ir.gyro[i];
            }
            s.mag_ok = imu.rawMag(s.mag);
            s.roll_raw = roll_f;
            s.pitch_raw = pitch_f;
            s.roll = roll_f - s.imu_off[0];
            s.pitch = pitch_f - s.imu_off[1];
        } else {
            s.imu_ok = false;
            ++s.imu_errs;
        }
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
        if ((now - rate_window_ms) >= 1000U) {
            const float w = static_cast<float>(now - rate_window_ms) / 1000.0F;
            s.imu_hz = static_cast<float>(imu_reads) / w;
            for (int i = 0; i < 4; ++i) {
                s.lc_sps[i] = static_cast<float>(lc_new[i]) / w;
                lc_new[i] = 0U;
            }
            imu_reads = 0U;
            rate_window_ms = now;
        }
        if ((tick % kSampleEveryTicks) == 0U) {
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

bool command(Cmd c, int arg_i, float arg_f) {
    if (c == kCmdStop) { g_jog_target.store(-1); }   // immediate, before the queue
    const QueuedCmd q{c, arg_i, arg_f};
    return xQueueSend(g_cmds, &q, 0) == pdTRUE;
}

size_t json(char* buf, size_t cap, uint32_t since_seq) {
    Out o(buf, cap);
    Lock l;
    const Shared& s = g_s;
    const ActuatorStatus& a = s.act;
    o.add("{\"t\":%lu,\"msg\":\"%s\",\"scan\":\"%s\",\"i2c\":%u,", static_cast<unsigned long>(millis()), s.msg, s.scan,
          s.i2c_pins);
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
          "\"lim\":%ld,\"mmpc\":%.5f,\"rev\":[%d,%d]}},",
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
    );
    // Samples newer than since_seq (at most kMaxSamplesPerReply, oldest first).
    uint32_t first = since_seq + 1U;
    const uint32_t end = s.next_seq;   // exclusive
    const uint32_t oldest = (end > kRingLen) ? (end - kRingLen + 1U) : 1U;
    if (first < oldest) { first = oldest; }
    if ((end > first) && ((end - first) > kMaxSamplesPerReply)) { first = end - kMaxSamplesPerReply; }
    o.add("\"seq\":%lu,\"s\":[", static_cast<unsigned long>((end > 0U) ? (end - 1U) : 0U));
    bool comma = false;
    for (uint32_t q = first; q < end; ++q) {
        const Sample& x = s.ring[q % kRingLen];
        o.add("%s[%lu,%lu,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%ld,%ld,%.1f,%.1f]", comma ? "," : "",
              static_cast<unsigned long>(x.seq), static_cast<unsigned long>(x.t_ms), jf(x.roll), jf(x.pitch),
              jf(x.acc[0]), jf(x.acc[1]), jf(x.acc[2]), jf(x.kg[0]), jf(x.kg[1]), jf(x.kg[2]), jf(x.kg[3]),
              static_cast<long>(x.counts[0]), static_cast<long>(x.counts[1]), jf(x.volts[0]), jf(x.volts[1]));
        comma = true;
    }
    o.add("]}");
    return o.len();
}

}  // namespace bench_io
