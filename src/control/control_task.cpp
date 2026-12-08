#include "control/control_task.h"

#include <Arduino.h>
#include <Wire.h>
#include <esp_random.h>
#include <math.h>
#include <new>
#include <string.h>

#include "app/event_builder.h"
#include "app/ipc.h"
#include "app/op_state_machine.h"
#include "build_config.h"
#include "calibration/calibration.h"
#include "control/attitude_estimator.h"
#include "control/balance_algo/adrc_balance.h"
#include "control/cop.h"
#include "control/disruption_gen.h"
#include "control/safety_monitor.h"
#include "hal/actuators.h"
#include "hal/estop.h"
#include "hal/imu.h"
#include "hal/load_cells.h"
#include "net/clock_sync.h"
#include "pins.h"
#include "protocol/wire_format.h"
#include "storage/config_store.h"
#include "util/log.h"
#include "util/rng.h"
#if PIVOT_SIM
#include "sim/sim_world.h"
#endif

namespace control_task {
namespace {

constexpr const char* TAG = "ctl";
constexpr float kDegPerRad = 57.29577951308232F;
constexpr float kRadPerDeg = 0.017453292519943295F;
constexpr float kControlDtS = 1.0F / static_cast<float>(CONTROL_RATE_HZ);
constexpr uint32_t kSampleDtMs = 1000U / SAMPLE_RATE_HZ;
constexpr uint32_t kControlPeriodUs = 1000000U / CONTROL_RATE_HZ;

// ---------------------------------------------------------------- calibration adapter
class CalActuation final : public ICalActuation {
public:
    explicit CalActuation(IActuators& a) : act_(a) {}
    bool home() override { return act_.home(); }
    bool canSweep() const override { return act_.available(); }
    void commandTilt(float roll_deg, float pitch_deg) override {
        active_ = true;
        roll_raw_deg_ = roll_deg;
        pitch_raw_deg_ = pitch_deg;
    }
    void clear() { active_ = false; roll_raw_deg_ = 0.0F; pitch_raw_deg_ = 0.0F; }
    bool active_ = false;
    float roll_raw_deg_ = 0.0F;     // raw AHRS frame; converted with the stored offsets
    float pitch_raw_deg_ = 0.0F;
private:
    IActuators& act_;
};

// ---------------------------------------------------------------- body weight
class BodyWeight {
public:
    void reset() { sum_ = 0.0F; ms_ = 0U; ready_ = false; kg_ = 0.0F; }
    // Averages total load over BODY_WEIGHT_AVG_MS once someone is on the board.
    void tick(float total_kg, uint32_t dt_ms) {
        if (ready_) { return; }
        if (total_kg < PRESENCE_THRESHOLD_KG) { sum_ = 0.0F; ms_ = 0U; return; }
        sum_ += total_kg * static_cast<float>(dt_ms);
        ms_ += dt_ms;
        if (ms_ >= BODY_WEIGHT_AVG_MS) { kg_ = sum_ / static_cast<float>(ms_); ready_ = true; }
    }
    bool ready() const { return ready_; }
    float kg() const { return kg_; }
private:
    float sum_ = 0.0F;
    uint32_t ms_ = 0U;
    bool ready_ = false;
    float kg_ = 0.0F;
};

// ---------------------------------------------------------------- task state (static, no heap)
StaticTask_t g_tcb;
StackType_t g_stack[CONTROL_TASK_STACK];

LoadCells g_lc(Wire);
AttitudeEstimator g_ahrs;
AdrcBalanceAlgo* g_balance = nullptr;
alignas(AdrcBalanceAlgo) uint8_t g_balance_storage[sizeof(AdrcBalanceAlgo)];
ActuatorOutput* g_out = nullptr;
alignas(ActuatorOutput) uint8_t g_out_storage[sizeof(ActuatorOutput)];
CalActuation* g_cal_act = nullptr;
alignas(CalActuation) uint8_t g_cal_act_storage[sizeof(CalActuation)];

OpStateMachine g_op;
SafetyMonitor g_safety(SafetyLimits{SAFETY_TILT_FAULT_DEG, SAFETY_MAX_TOTAL_KG, SAFETY_MIN_TOTAL_KG,
                                    SAFETY_MAX_OVERRUNS});
DisruptionGenerator g_gen;
XorShift32 g_rng;
uint32_t g_seed = 0U;
bool g_seed_sent = false;
BodyWeight g_bw;
CalibrationSequencer g_cal;

float g_imu_off_roll = 0.0F;
float g_imu_off_pitch = 0.0F;
uint32_t g_seq = 0U;
bool g_drop_flag = false;
uint32_t g_sample_drops = 0U;
uint32_t g_event_drops = 0U;
FaultCode g_fault_now = FaultCode::kNone;
FaultCode g_fault_latched = FaultCode::kNone;
uint32_t g_last_imu_ms = 0U;
uint32_t g_settle_ticks = 0U;
bool g_ahrs_settled = false;
bool g_lc_checked = false;

LoadCellReading g_lcr = {};
DisruptionGenerator::TickOut g_dist = {};
uint8_t g_dist_state = 0U;   // see ipc::DebugSnapshot::dist_state
BalanceOutputs g_bal = {};
bool g_bal_enabled = false;
Attitude g_att = {};
ImuReading g_imu_last = {};   // last reading fed to the AHRS (web page)
bool g_jogging = false;       // a web jog is driving the actuators this tick
float g_roll_deg = 0.0F;
float g_pitch_deg = 0.0F;

uint32_t g_loop_us_last = 0U;
uint32_t g_loop_us_max = 0U;
uint32_t g_overruns = 0U;

// ---------------------------------------------------------------- helpers
uint64_t nowUs() { return clock_sync::nowUs(); }

void emit(const EventRecord& e) {
    if (!ipc::postEvent(e)) { ++g_event_drops; }
}

void publishState() { ipc::g_op_state.store(static_cast<uint8_t>(g_op.state())); }

void onEnter(OpState from, OpState to) {
    LOGI(TAG, "op %s -> %s", opStateName(from), opStateName(to));
    emit(evt::stateChanged(nowUs(), g_seq, static_cast<uint8_t>(from), static_cast<uint8_t>(to)));
    publishState();

    if ((from == OpState::kCalibrating) && (to != OpState::kReady)) {
        if (g_cal.step() != CalibrationSequencer::Step::kDone) {
            g_cal.abort();
            emit(evt::calibrationResult(nowUs(), g_seq, false, kCalAborted, g_cal.result().flags));
        }
        g_cal_act->clear();
        // Aborted or failed: back to the stored level offsets.
        const PivotConfig cfg = config_store::get();
        g_imu_off_roll = cfg.imu_off_roll;
        g_imu_off_pitch = cfg.imu_off_pitch;
    }

    switch (to) {
        case OpState::kCalibrating:
            g_cal.start();
            g_cal_act->clear();
            // Calibrate in the raw AHRS frame: a stale offset (e.g. measured on a tilted
            // platform) would shift the sweep and trip the tilt limit early. A pass
            // installs the new offsets, a fail or abort restores the stored ones.
            g_imu_off_roll = 0.0F;
            g_imu_off_pitch = 0.0F;
            break;
        case OpState::kActive:
            if (from != OpState::kPaused) {
                g_bw.reset();
                g_seed = esp_random();
                g_rng.reseed(g_seed);
                g_gen.reset(g_rng);
                g_seed_sent = false;
            }
            break;
        case OpState::kPaused:
            break;  // generator keeps its state, ramps to 0 (paused input)
        case OpState::kFault:
            g_out->stopNow();
            break;
        default:
            g_gen.reset(g_rng);
            break;
    }
    if ((to != OpState::kCalibrating) && (to != OpState::kActive) && (to != OpState::kPassive)) {
        g_out->stopNow();
    }
}

void applyResult(const OpResult& r) {
    if (r.changed) { onEnter(r.from, r.to); }
}

void enterFault(FaultCode code) {
    g_fault_latched = code;
    emit(evt::fault(nowUs(), g_seq, static_cast<uint16_t>(code)));
    LOGE(TAG, "FAULT code %u", static_cast<unsigned>(code));
    g_out->stopNow();
    applyResult(g_op.handleEvent(OpEvent::kFault));
}

void handleCommand(const Command& c) {
    if (c.cmd == ipc::kInternalOtaFailed) {
        applyResult(g_op.handleEvent(OpEvent::kOtaFailed));
        return;
    }
    if (c.cmd == wire::kCmdClearFault) {
        estop::clearLatch();
        boardActuators().clearFault();
    }
    // g_fault_now is from the previous tick, when the E-stop latch was still set:
    // for CLEAR_FAULT, judge the E-stop by its fresh state only, or the first
    // CLEAR_FAULT after any E-stop press would always be rejected.
    const bool other_fault = (g_fault_now != FaultCode::kNone) && (g_fault_now != FaultCode::kEstop);
    const bool fault_active = (c.cmd == wire::kCmdClearFault) ? (estop::active() || other_fault)
                                                              : (g_fault_now != FaultCode::kNone);
    const OpResult r = g_op.handleCommand(c, fault_active);
    if (r.ok && (c.cmd == wire::kCmdSetDisruption)) {
        g_gen.setProfile(c.profile);
        ipc::requestSaveDisruption(c.profile);
    }
    if (r.ok && (c.cmd == wire::kCmdClearFault)) { g_fault_latched = FaultCode::kNone; }
    // CMD_RESULT before STATE_CHANGED so the server sees the answer first.
    emit(evt::cmdResult(nowUs(), g_seq, c.cmd_id, r.ok, r.reason));
    applyResult(r);
}

uint8_t sampleMode() {
    OpState s = g_op.state();
    if (s == OpState::kPaused) { s = g_op.pausedFrom(); }
    if (s == OpState::kActive) { return wire::kModeActive; }
    if (s == OpState::kCalibrating) { return wire::kModeCalibrating; }
    return wire::kModePassive;
}

uint8_t actuatorCode(bool enabled) {
    if (!boardActuators().available()) { return wire::kActStub; }
    if (g_fault_latched != FaultCode::kNone) { return wire::kActFault; }
    if (!enabled) { return wire::kActDisabled; }
    return g_out->moving() ? wire::kActMoving : wire::kActHolding;
}

// ---------------------------------------------------------------- self-test (blocking, before the loop)
bool g_imu_ok = false;
uint8_t g_lc_mask = 0U;

void selfTestInit() {
    g_op.setPassiveActuation(PASSIVE_FOLLOW_COP != 0);   // PASSIVE: platform follows the CoP
    applyResult(g_op.handleEvent(OpEvent::kBootDone));  // BOOT -> SELF_TEST
    g_lc_mask = g_lc.begin();
    g_imu_ok = boardImu().begin();
    if (boardImu().isStub()) { LOGW(TAG, "IMU is a STUB (%s): tilt is not measured", boardImu().name()); }
    if (!boardActuators().available()) { LOGW(TAG, "actuators are STUBS (drivers DEFERRED)"); }
    (void)boardActuators().begin();
}

void selfTestFinish() {
    const bool ok = (g_lc_mask == 0x0FU) && g_imu_ok && !estop::active();
    if (ok) {
        g_lc_checked = true;
        applyResult(g_op.handleEvent(OpEvent::kSelfTestPass));
    } else {
        LOGE(TAG, "self-test failed: lc_mask=0x%X imu=%d estop=%d", g_lc_mask, g_imu_ok, estop::active());
        g_fault_latched = estop::active() ? FaultCode::kEstop : FaultCode::kSelfTestFailed;
        emit(evt::fault(nowUs(), g_seq, static_cast<uint16_t>(g_fault_latched)));
        applyResult(g_op.handleEvent(OpEvent::kSelfTestFail));
    }
}

// ---------------------------------------------------------------- per-tick work
void sampleTick(uint32_t now_ms, bool actuators_enabled) {
    g_lc.poll(now_ms, &g_lcr);
    const OpState s = g_op.state();

    // Disruption (ACTIVE / PAUSED only).
    if ((s == OpState::kActive) || (s == OpState::kPaused)) {
        if (s == OpState::kActive) { g_bw.tick(g_lcr.total_kg, kSampleDtMs); }
        if (g_bw.ready() && !g_seed_sent) {
            emit(evt::sessionSeed(nowUs(), g_seq, g_seed, g_bw.kg()));
            g_seed_sent = true;
        }
        const bool paused = (s != OpState::kActive) || !g_bw.ready() ||
                            (g_lcr.total_kg < PRESENCE_THRESHOLD_KG) || (g_fault_latched != FaultCode::kNone);
        g_gen.tick(kSampleDtMs, g_rng, paused, &g_dist);
        if (!g_bw.ready() && (s == OpState::kActive)) {
            g_dist_state = (g_lcr.total_kg >= PRESENCE_THRESHOLD_KG) ? 1U : 2U;
        } else if (g_gen.active()) {
            g_dist_state = 4U;   // also while ramping out after a pause
        } else {
            g_dist_state = paused ? 2U : 3U;
        }
        if (g_dist.started) {
            emit(evt::disturbanceStart(nowUs(), g_seq, g_dist.id, g_dist.target_x100, g_dist.duration_ms));
        }
        if (g_dist.ended) { emit(evt::disturbanceEnd(nowUs(), g_seq, g_dist.id)); }
    } else {
        memset(&g_dist, 0, sizeof(g_dist));
        g_dist_state = 0U;
    }

    const Cop cop = computeCop(g_lcr.kg, HALF_SPAN_MM);

    // Calibration sequencer.
    if (s == OpState::kCalibrating) {
        CalInputs ci{};
        memcpy(ci.raw_counts, g_lcr.raw, sizeof(ci.raw_counts));
        ci.fresh = g_lcr.new_data[0] && g_lcr.new_data[1] && g_lcr.new_data[2] && g_lcr.new_data[3];
        ci.saturated = g_lcr.saturated;
        ci.roll_deg = g_roll_deg + g_imu_off_roll;    // raw AHRS angle, offsets not applied
        ci.pitch_deg = g_pitch_deg + g_imu_off_pitch;
        ci.cop_x_mm = cop.x_mm;
        ci.cop_y_mm = cop.y_mm;
        if (g_cal.tick(ci, kSampleDtMs, *g_cal_act)) {
            const CalResult& r = g_cal.result();
            emit(evt::calibrationResult(nowUs(), g_seq, r.ok, r.reason, r.flags));
            if (r.ok) {
                PivotConfig cfg = config_store::get();
                g_lc.setCalibration(r.lc_tare, cfg.lc_scale);
                // Re-read at once: the safety check runs on g_lcr, and READY checks the
                // load range, so loads computed with the old tare would fault right away.
                g_lc.poll(now_ms, &g_lcr);
                g_imu_off_roll = r.imu_off_roll;
                g_imu_off_pitch = r.imu_off_pitch;
                ipc::requestSaveCalibration(r);
                applyResult(g_op.handleEvent(OpEvent::kCalibrationPass));
            } else {
                LOGW(TAG, "calibration failed, reason %u", r.reason);
                applyResult(g_op.handleEvent(OpEvent::kCalibrationFail));
            }
            g_cal_act->clear();
        }
    }

    // Build and hand off the sample.
    Sample smp{};
    smp.t_us = nowUs();
    smp.seq = g_seq;
    for (int i = 0; i < 4; ++i) { smp.lc[i] = g_lcr.kg[i]; }  // measured loads (no offsets)
    smp.roll = angleToWire(g_roll_deg);
    smp.pitch = angleToWire(g_pitch_deg);
    smp.actuator = actuatorCode(actuators_enabled);
    smp.mode = sampleMode();
    uint16_t flags = 0U;
    if ((g_fault_latched != FaultCode::kNone) || (g_lc_checked && !g_lcr.fresh)) { flags |= wire::kFlagSensorFault; }
    if (g_lcr.saturated) { flags |= wire::kFlagCellSaturated; }
    if (!clock_sync::synced()) { flags |= wire::kFlagClockUnsynced; }
    if (g_drop_flag) { flags |= wire::kFlagQueueDropped; }
    if (g_gen.active()) { flags |= wire::kFlagDisturbance; }
    smp.flags = flags;
    if (ipc::postSample(smp)) {
        g_drop_flag = false;
    } else {
        g_drop_flag = true;
        ++g_sample_drops;
    }
    ipc::g_last_seq.store(g_seq);
    ++g_seq;

    ipc::DebugSnapshot snap{};
    snap.sample = smp;
    memcpy(snap.raw, g_lcr.raw, sizeof(snap.raw));
    memcpy(snap.offsets_pct, g_dist.offset_pct, sizeof(snap.offsets_pct));
    snap.u_roll = g_bal.u_roll;
    snap.u_pitch = g_bal.u_pitch;
    snap.sp_roll_deg = g_bal.sp_roll_rad * kDegPerRad;
    snap.sp_pitch_deg = g_bal.sp_pitch_rad * kDegPerRad;
    snap.cop_x_mm = cop.x_mm;
    snap.cop_y_mm = cop.y_mm;
    snap.cop_valid = cop.valid;
    snap.fault = static_cast<uint16_t>(g_fault_latched);
    snap.loop_us_last = g_loop_us_last;
    snap.loop_us_max = g_loop_us_max;
    snap.overruns = g_overruns;
    snap.sample_drops = g_sample_drops;
    snap.ahrs_euler_deg[0] = g_att.roll_rad * kDegPerRad;
    snap.ahrs_euler_deg[1] = g_att.pitch_rad * kDegPerRad;
    snap.ahrs_euler_deg[2] = g_att.yaw_rad * kDegPerRad;
    for (int i = 0; i < 3; ++i) { snap.ahrs_rate_dps[i] = g_att.rate[i] * kDegPerRad; }
    snap.bal_enabled = g_bal_enabled;
    snap.dist_state = g_dist_state;
    snap.body_kg = g_bw.ready() ? g_bw.kg() : 0.0F;
    snap.dist_max_pct = g_gen.profile().max_pct;
    ActuatorStatus as{};
    boardActuators().status(&as);
    for (int i = 0; i < 2; ++i) {
        snap.act_counts[i] = as.counts[i];
        snap.act_volts[i] = as.volts[i];
    }
    snap.act_homed = as.homed;
    snap.act_homing = as.homing;
    snap.act_fault = as.fault;
    snap.jog_active = g_jogging;
    memcpy(snap.imu_accel, g_imu_last.accel, sizeof(snap.imu_accel));
    memcpy(snap.imu_gyro, g_imu_last.gyro, sizeof(snap.imu_gyro));
    memcpy(snap.imu_mag, g_imu_last.mag, sizeof(snap.imu_mag));
    snap.imu_mag_raw_ok = boardImu().rawMag(snap.imu_mag_raw);
    snap.bal_meas_deg[0] = g_roll_deg;
    snap.bal_meas_deg[1] = g_pitch_deg;
    for (int i = 0; i < 2; ++i) {
        snap.bal_est_deg[i] = g_bal.est_angle_rad[i] * kDegPerRad;
        snap.bal_dist_dps[i] = g_bal.est_dist[i] * kDegPerRad;
    }
    ipc::writeSnapshot(snap);
}

void controlTick(uint32_t tick, bool overrun) {
    const uint32_t now_ms = millis();
#if PIVOT_SIM
    sim::step(kControlDtS);   // advance the platform model with the last actuator command
#endif

    // 1. Attitude (every tick: the AHRS needs 200 Hz).
    ImuReading imu{};
    if (boardImu().read(&imu)) {
        g_last_imu_ms = now_ms;
        g_imu_last = imu;
        g_att = g_ahrs.step(imu);
        g_roll_deg = (g_att.roll_rad * kDegPerRad) - g_imu_off_roll;
        g_pitch_deg = (g_att.pitch_rad * kDegPerRad) - g_imu_off_pitch;
    }
    if (!g_ahrs_settled) {
        ++g_settle_ticks;
        if (g_settle_ticks >= AHRS_SETTLE_TICKS) {
            g_ahrs_settled = true;
            selfTestFinish();
        }
    }

    // 2. Commands from core 0.
    Command c{};
    while (xQueueReceive(ipc::commandQueue(), &c, 0) == pdTRUE) {
        if (g_ahrs_settled) {
            handleCommand(c);
        } else {
            emit(evt::cmdResult(nowUs(), g_seq, c.cmd_id, false, wire::kReasonBusy));
        }
    }

    // 3. Safety.
    const OpState s = g_op.state();
    SafetyInputs si{};
    si.estop = estop::active();
    memcpy(si.loads_kg, g_lcr.kg, sizeof(si.loads_kg));
    si.loads_fresh = g_lcr.fresh;
    si.cell_saturated = g_lcr.saturated;
    si.roll_deg = g_roll_deg;
    si.pitch_deg = g_pitch_deg;
    si.imu_fresh = (now_ms - g_last_imu_ms) <= IMU_TIMEOUT_MS;
    si.loop_overrun = overrun;
    si.check_loads = g_lc_checked && (s != OpState::kMaintenance);
    si.check_load_range = si.check_loads && ((s == OpState::kReady) || (s == OpState::kPassive) ||
                                             (s == OpState::kActive) || (s == OpState::kPaused));
    si.skip_tilt = boardActuators().homing();
    si.actuator_fault = boardActuators().fault() != kActOk;
    g_fault_now = g_ahrs_settled ? g_safety.check(si) : (si.estop ? FaultCode::kEstop : FaultCode::kNone);
    if ((g_fault_now != FaultCode::kNone) && (s != OpState::kFault) &&
        (s != OpState::kBoot) && (s != OpState::kSelfTest)) {
        enterFault(g_fault_now);
    }

    // 4. Balance + actuators.
    // While calibrating, the actuators move only when the sequencer commands a tilt
    // (sweep, return to level); during tare, homing and IMU level they hold still.
    const bool cal_hold = (s == OpState::kCalibrating) && !g_cal_act->active_;
    const bool enabled = g_ahrs_settled && g_op.actuatorsAllowed() && (g_fault_now == FaultCode::kNone) && !cal_hold;
    g_bal_enabled = enabled;
    const float roll_rad = g_roll_deg * kRadPerDeg;
    const float pitch_rad = g_pitch_deg * kRadPerDeg;
    // Calibration sweep in encoder mode (CAL_SWEEP_USE_ADRC 0): a position loop on
    // the actuator encoders follows the sequencer's tilt targets, so the sweep runs
    // before ADRC_B0 is known. Encoder 0 = homed centre, where IMU level was taken.
    const bool cal_encoder = (CAL_SWEEP_USE_ADRC == 0) && enabled && (s == OpState::kCalibrating) && g_cal_act->active_;
    if (cal_encoder) {
        auto clamp1 = [](float v) { return (v > 1.0F) ? 1.0F : ((v < -1.0F) ? -1.0F : v); };
        const CalResult& cr = g_cal.result();
        const float t_roll = g_cal_act->roll_raw_deg_ - cr.imu_off_roll;     // target relative to level
        const float t_pitch = g_cal_act->pitch_raw_deg_ - cr.imu_off_pitch;
        g_bal = BalanceOutputs{};
        g_bal.sp_roll_rad = t_roll * kRadPerDeg;
        g_bal.sp_pitch_rad = t_pitch * kRadPerDeg;
        // Error in degrees (counts / counts-per-degree), so the gain is the same on any encoder.
        const float e_roll = t_roll - (static_cast<float>(boardActuators().encoderCounts(Axis::kRoll)) / ACT_ROLL_COUNTS_PER_DEG);
        const float e_pitch = t_pitch - (static_cast<float>(boardActuators().encoderCounts(Axis::kPitch)) / ACT_PITCH_COUNTS_PER_DEG);
        g_bal.u_roll = clamp1(e_roll / CAL_POS_FULL_SPEED_DEG);
        g_bal.u_pitch = clamp1(e_pitch / CAL_POS_FULL_SPEED_DEG);
        g_bal.est_angle_rad[0] = roll_rad;
        g_bal.est_angle_rad[1] = pitch_rad;
        g_balance->reset(roll_rad, pitch_rad);   // ADRC idle: keep its observer seeded
    } else if (enabled) {
        BalanceInputs bi{};
        bi.roll_rad = roll_rad;
        bi.pitch_rad = pitch_rad;
        float bw = g_bw.ready() ? g_bw.kg() : 0.0F;
        for (int i = 0; i < 4; ++i) {
            bi.raw_loads_kg[i] = g_lcr.kg[i];
            bi.loads_kg[i] = g_lcr.kg[i] + ((g_dist.offset_pct[i] / 100.0F) * bw);
        }
        bi.dt_s = kControlDtS;
        bi.follow_cop = (s == OpState::kPassive);
        bi.sp_override = g_cal_act->active_;
        // The sequencer's target is in the raw frame; the ADRC sees angles with the
        // stored offsets removed, so convert (the stored offsets may be stale).
        bi.sp_roll_rad = (g_cal_act->roll_raw_deg_ - g_imu_off_roll) * kRadPerDeg;
        bi.sp_pitch_rad = (g_cal_act->pitch_raw_deg_ - g_imu_off_pitch) * kRadPerDeg;
        g_bal = g_balance->step(bi);
    } else {
        // Keep the observers seeded at the measured angle: no kick on enable.
        g_balance->reset(roll_rad, pitch_rad);
        g_bal = BalanceOutputs{};
    }
    // Jog from the web page (bring-up): only while the control loop is not driving.
    float jog[2] = {0.0F, 0.0F};
    const bool jog_state = (s == OpState::kIdle) || (s == OpState::kReady) || (s == OpState::kFault) ||
                           (s == OpState::kMaintenance);
    g_jogging = jog_state && !boardActuators().homing() && ipc::readJog(now_ms, jog);
    if (ipc::takeZeroRequest() && jog_state) { boardActuators().zeroHere(); }
    if (g_jogging) {
        boardActuators().writeChannel(0U, jog[0]);
        boardActuators().writeChannel(1U, jog[1]);
    } else {
        g_out->apply(enabled, g_bal.u_roll, g_bal.u_pitch, kControlDtS);
    }

    // 5. 100 Hz work.
    if ((tick % CONTROL_TICKS_PER_SAMPLE) == 0U) { sampleTick(now_ms, enabled); }
}

void taskMain(void*) {
    LOGI(TAG, "control task on core %d, %u Hz control / %u Hz samples", xPortGetCoreID(),
         static_cast<unsigned>(CONTROL_RATE_HZ), static_cast<unsigned>(SAMPLE_RATE_HZ));
    selfTestInit();

    const TickType_t period = pdMS_TO_TICKS(1000U / CONTROL_RATE_HZ);
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t tick = 0U;
    for (;;) {
        bool overrun = false;
        if (xTaskDelayUntil(&last_wake, period) == pdFALSE) {
            // We are late (loop body or a flash-cache stall). Re-anchor instead of
            // bursting through the missed ticks, and count one overrun.
            overrun = true;
            ++g_overruns;
            last_wake = xTaskGetTickCount();
        }
        const uint32_t t0 = micros();
        controlTick(tick, overrun);
        ++tick;
        g_loop_us_last = micros() - t0;
        if (g_loop_us_last > g_loop_us_max) { g_loop_us_max = g_loop_us_last; }
        if (g_loop_us_last > kControlPeriodUs) { ++g_overruns; }
    }
}

}  // namespace

void start() {
    const PivotConfig cfg = config_store::get();

#if PIVOT_SIM
    LOGW(TAG, "SIMULATION BUILD: IMU, load cells, actuators and E-stop are simulated (src/sim)");
    sim::begin();
#endif
    if (!Wire.begin(pins::kI2cSda, pins::kI2cScl, I2C_FREQ_HZ)) { LOGE(TAG, "I2C init failed"); }
    estop::begin();
    g_ahrs.init();

    g_balance = new (g_balance_storage) AdrcBalanceAlgo(AdrcTuning{ADRC_B0, ADRC_WC, ADRC_WO, ADRC_UMAX},
                                                         AdrcTuning{ADRC_B0, ADRC_WC, ADRC_WO, ADRC_UMAX},
                                                         kControlDtS);
    g_out = new (g_out_storage) ActuatorOutput(boardActuators());
    g_cal_act = new (g_cal_act_storage) CalActuation(boardActuators());

    g_lc.setCalibration(cfg.lc_tare, cfg.lc_scale);
    g_imu_off_roll = cfg.imu_off_roll;
    g_imu_off_pitch = cfg.imu_off_pitch;
    g_gen.setProfile(cfg.disrupt_profile);
    g_gen.setTiltModel(BALANCE_TILT_DEG_PER_MM, HALF_SPAN_MM, MAX_TILT_DEG);
    g_rng.reseed(esp_random());
    publishState();

    (void)xTaskCreateStaticPinnedToCore(taskMain, "control", CONTROL_TASK_STACK, nullptr, CONTROL_TASK_PRIO,
                                        g_stack, &g_tcb, CORE_CONTROL);
}

}  // namespace control_task
