// Inter-core plumbing. All queues are statically allocated at boot.
//   core 1 -> core 0 : samples (36 B), events (EVENT payloads)
//   core 0 -> core 1 : commands
// The control task never blocks on these: full queue -> drop + flag.
#pragma once

#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "app/events.h"
#include "calibration/calibration.h"
#include "telemetry/event_buffer.h"
#include "telemetry/sample.h"

namespace ipc {

void init();

QueueHandle_t sampleQueue();
QueueHandle_t commandQueue();
QueueHandle_t eventQueue();

// Non-blocking post from core 1. Returns false if the queue was full.
bool postSample(const Sample& s);
bool postEvent(const EventRecord& e);
// From core 0 (may block briefly).
bool postCommand(const Command& c);

// Shared state readable from both cores.
extern std::atomic<uint8_t> g_op_state;     // OpState
extern std::atomic<uint8_t> g_conn_state;   // ConnState
extern std::atomic<uint32_t> g_last_seq;    // seq of the newest sample produced
extern std::atomic<bool> g_streaming;       // STATE.stream_on

// Snapshot for the web debug page (written by core 1 at 100 Hz).
struct DebugSnapshot {
    Sample sample;
    int32_t raw[4];
    float offsets_pct[4];
    float u_roll;
    float u_pitch;
    float sp_roll_deg;
    float sp_pitch_deg;
    float cop_x_mm;
    float cop_y_mm;
    bool cop_valid;
    uint16_t fault;
    uint32_t loop_us_last;
    uint32_t loop_us_max;
    uint32_t overruns;
    uint32_t sample_drops;
    // AHRS output as the filter gives it (before the calibrated level offsets).
    float ahrs_euler_deg[3];   // roll, pitch, yaw
    float ahrs_rate_dps[3];    // bias-corrected body rates
    // ADRC, roll / pitch. Meaningful only while bal_enabled.
    bool bal_enabled;
    float bal_meas_deg[2];     // y: measured tilt fed to the controller (offsets removed)
    float bal_est_deg[2];      // ESO x1
    float bal_dist_dps[2];     // ESO x2
    // Disruption generator: 0 off (not ACTIVE/PAUSED), 1 measuring body weight,
    // 2 paused (nobody on the board, fault or PAUSED), 3 resting, 4 pushing.
    uint8_t dist_state;
    float body_kg;             // averaged body weight (0 until measured)
    float dist_max_pct;        // profile limit per cell
    // Actuators by physical channel (actuator 1, 2): bring-up / jog page.
    int32_t act_counts[2];
    float act_volts[2];
    bool act_homed;
    bool act_homing;
    uint8_t act_fault;         // ActFault
    bool jog_active;
    // IMU as fed to the AHRS (body frame, AHRS conventions) + raw chip-frame mag.
    float imu_accel[3];
    float imu_gyro[3];
    float imu_mag[3];
    float imu_mag_raw[3];
    bool imu_mag_raw_ok;
};
void writeSnapshot(const DebugSnapshot& s);
DebugSnapshot readSnapshot();

// NVS writes requested by core 1 are performed by net_task on core 0 so the
// control loop never waits on flash.
void requestSaveCalibration(const CalResult& cal);
void requestSaveDisruption(const DisruptionProfile& p);
// Called by net_task: performs pending writes.
void servicePersist();

// Jog (web page, core 0 -> control task). Per physical actuator (0 = actuator 1),
// normalised -1..1. A jog lasts ACT_JOG_DEADMAN_MS after the last setJog(): the
// page repeats it while the button is held.
void setJog(uint8_t ch, float cmd);
// Live jog commands; false when neither actuator has a live, non-zero jog.
bool readJog(uint32_t now_ms, float out[2]);
// "Set centre here": zero the actuator encoders (control task does it).
void requestZeroActuators();
bool takeZeroRequest();

// Internal (non-wire) command codes, core 0 -> core 1. cmd_id 0, no CMD_RESULT.
constexpr uint8_t kInternalOtaFailed = 0xF0U;

}  // namespace ipc
