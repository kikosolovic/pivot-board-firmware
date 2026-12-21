// Compile-time tunables. Anything a user may change at runtime lives in NVS
// (src/storage/config_schema.h) instead. No magic numbers elsewhere.
#pragma once

#include <stdint.h>

// --------------------------------------------------------------------------
// Feature flags
// --------------------------------------------------------------------------
#ifndef PIVOT_WEB_DEBUG_FORCED
#define PIVOT_WEB_DEBUG_FORCED 0   // 1 in env:debug -> web debug always on
#endif

// OTA is REMOVED for now: the partition table is huge_app.csv (one 3 MB app
// slot, no second slot to update into). The code is kept. To reconnect it:
// switch board_build.partitions back to min_spiffs.csv (two 1.9 MB slots),
// then set PIVOT_OTA=1 (server START_OTA) and/or PIVOT_WEB_OTA=1 (/ota page).
#ifndef PIVOT_OTA
#define PIVOT_OTA 0                // 1 -> server-triggered OTA (CMD START_OTA); needs 2 OTA slots
#endif

#ifndef PIVOT_WEB_OTA
#define PIVOT_WEB_OTA 0            // 1 -> firmware upload page at /ota; needs 2 OTA slots
#endif

#ifndef PIVOT_BENCH
#define PIVOT_BENCH 0              // 1 in env:bench -> drivers + web page only (src/bench)
#endif
#ifndef PIVOT_SIM
#define PIVOT_SIM 0                // 1 in env:sim -> IMU, load cells, actuators, E-stop simulated
#endif

#ifndef PIVOT_WEB_CONTROL
#define PIVOT_WEB_CONTROL 0        // 1 in env:web/env:debug -> mode buttons on the debug page
#endif

#ifndef PIVOT_LOG_LEVEL
#define PIVOT_LOG_LEVEL 3          // 0 off, 1 error, 2 warn, 3 info, 4 debug
#endif

// --------------------------------------------------------------------------
// Rates
// --------------------------------------------------------------------------
// CONFLICT (spec vs. delivered algorithm): the spec fixes the control/sample
// rate at 100 Hz, but lib/control/pivot_ahrs was generated with
// pSensorPeriod = 0.005 s, i.e. it MUST be stepped at 200 Hz. Until the AHRS is
// regenerated at 0.01 s (or the team accepts 200 Hz control), the control task
// runs at 200 Hz (IMU + AHRS + ADRC + actuators + safety) and everything that
// the spec ties to "100 Hz" (load-cell read, telemetry samples, disruption, op
// SM) runs every CONTROL_TICKS_PER_SAMPLE-th tick, so the wire stays 100 Hz.
constexpr uint32_t CONTROL_RATE_HZ        = 200U;
constexpr uint32_t SAMPLE_RATE_HZ         = 100U;
constexpr uint32_t CONTROL_TICKS_PER_SAMPLE = CONTROL_RATE_HZ / SAMPLE_RATE_HZ;
constexpr float    AHRS_GENERATED_PERIOD_S = 0.005F;  // from pivot_ahrs.c
static_assert(CONTROL_RATE_HZ % SAMPLE_RATE_HZ == 0U, "sample rate must divide control rate");
static_assert(CONTROL_RATE_HZ == 200U,
              "pivot_ahrs is generated for 200 Hz; regenerate it before changing CONTROL_RATE_HZ");
// Bench build (src/bench): everything at one rate, 100 Hz: sensor task (IMU + all four
// load cells per pass), control tick, AHRS, ADRC. The AHRS runs at 10 ms through
// AttitudeEstimator::setPeriod (its period fields are read every step); the ADRC
// takes its step time as an input.
constexpr uint32_t BENCH_RATE_HZ          = 100U;

constexpr uint32_t NET_TICK_MS            = 10U;   // net_task wake-up (drains sample queue)
constexpr uint32_t WEB_PUSH_HZ_IDLE       = 20U;
constexpr uint32_t WEB_PUSH_HZ_STREAMING  = 5U;

// --------------------------------------------------------------------------
// Telemetry / buffers
// --------------------------------------------------------------------------
// Wire v2 (networking simulator): 5 samples per UDP LIVE packet, 20 packets/s.
#ifndef LIVE_SAMPLES_PER_PACKET
#define LIVE_SAMPLES_PER_PACKET 5
#endif
// Spec 8 asks for 3000 (30 s, ~108 KB). Classic ESP32, no PSRAM: with Wi-Fi up
// and all BT memory released, ~155 KB of internal heap is free before the
// buffer (measured). 3000 would leave ~47 KB for TCP, OTA and the debug server;
// 2000 leaves ~83 KB. The buffer is allocated only once BLE provisioning is off
// (see net_task.cpp), never while BLE runs.
// 3 quick power cycles forget Wi-Fi (main.cpp). 0 = off (development: USB resets count).
// Re-enabled 2026-12-15.
#ifndef PIVOT_POWER_CYCLE_RESET
#define PIVOT_POWER_CYCLE_RESET 1
#endif

constexpr uint32_t RING_BUFFER_SAMPLES    = 1000U;  // 10 s at 100 Hz, 28 KB (simulator: 2000; TLS needs the heap)
constexpr uint32_t RING_BUFFER_BLOCKS     = 4U;     // heap blocks allocated once (7 KB each)
static_assert(RING_BUFFER_SAMPLES % RING_BUFFER_BLOCKS == 0U, "ring blocks must divide evenly");
// core1 -> core0. Covers a blocking TLS connect / handshake on the net task (~3 s).
constexpr uint32_t SAMPLE_QUEUE_DEPTH     = 200U;
constexpr uint32_t COMMAND_QUEUE_DEPTH    = 8U;     // core0 -> core1
constexpr uint32_t EVENT_QUEUE_DEPTH      = 16U;    // core1 -> core0 (raw events)
constexpr uint32_t EVENT_MAX_PAYLOAD      = 32U;
constexpr uint32_t MAX_BATCH_SAMPLES      = 500U;   // per BATCH frame (14 KB)
constexpr uint16_t DEFAULT_BATCH_INTERVAL_MS = 2000U;
constexpr uint32_t CMD_DEDUP_ENTRIES      = 64U;    // cmd_id -> result, answers a resent CMD

// --------------------------------------------------------------------------
// Network
// --------------------------------------------------------------------------
constexpr uint16_t DEFAULT_UDP_PORT       = 9000U;
constexpr uint16_t DEFAULT_TCP_PORT       = 9001U;
// Wire v2 timing, as the networking simulator (esp32_sim.py):
constexpr uint32_t GATEWAY_IDLE_TIMEOUT_MS = 15000U;  // no frame from the server this long -> reconnect
constexpr uint32_t GATEWAY_HELLO_TIMEOUT_MS = 10000U; // no STATE this long after HELLO -> reconnect
constexpr uint32_t RECONNECT_BACKOFF_MIN_MS = 500U;   // doubles per failure ...
constexpr uint32_t RECONNECT_BACKOFF_MAX_MS = 5000U;  // ... up to this
constexpr uint32_t GATEWAY_CONNECT_TIMEOUT_MS = 10000U;  // TCP connect + TLS handshake
constexpr uint32_t GATEWAY_RX_BUFFER      = 600U;     // the board drops any S->B frame bigger than this
// Secure mode (default): TCP inside TLS, checked against the public CA roots built
// into ESP-IDF, for this name (SNI + certificate hostname), whatever address the
// provisioned server_host resolves to. UDP LIVE is AES-256-GCM with STATE's live key.
// Plain ("bench") mode: TCP without TLS, UDP LIVE signed with the token (HMAC), HELLO
// flag BENCH. Switch on the web page (saved in NVS, key "net_secure").
constexpr const char* TLS_SERVER_NAME    = "pivot.donatotvos.com";
constexpr bool     NET_SECURE_DEFAULT    = true;
// Certificate dates need a wall clock before TLS: SNTP at Wi-Fi up.
constexpr const char* SNTP_SERVER_1      = "pool.ntp.org";
constexpr const char* SNTP_SERVER_2      = "time.google.com";
constexpr uint32_t SNTP_WAIT_MS          = 15000U;   // no time by then: try TLS anyway (it fails, retried)
constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 20000U;
constexpr const char* MDNS_HOSTNAME     = "pivot";   // board answers at pivot.local
constexpr uint32_t OTA_URL_MAX            = 256U;
constexpr uint32_t POWER_CYCLE_RESET_COUNT = 3U;      // quick power cycles -> forget Wi-Fi
constexpr uint32_t POWER_CYCLE_WINDOW_MS  = 10000U;
constexpr const char* BLE_PROV_POP        = "pivot-pop";  // TODO: per-device PoP (label/QR)
constexpr const char* BLE_PROV_ENDPOINT   = "pivot-config";
constexpr uint32_t BLE_PROV_LINGER_MS     = 15000U; // BLE kept up after Wi-Fi success so the app reads it
constexpr uint32_t BLE_START_RETRY_MS     = 5000U; // wait after a failed provisioning start (init error)

// --------------------------------------------------------------------------
// Sensors
// --------------------------------------------------------------------------
constexpr uint32_t I2C_FREQ_HZ            = 400000U;
constexpr uint8_t  TCA9548A_ADDR          = 0x70U;
constexpr uint8_t  NAU7802_ADDR           = 0x2AU;
// Index order FL, FR, BL, BR (F = front, B = back). On the board (2026-12-15):
// FL = ch3, FR = ch1, BL = ch2, BR = ch0.
constexpr uint8_t  LOAD_CELL_MUX_CHANNEL[4] = {3U, 1U, 2U, 0U};  // FL, FR, BL, BR
// Raw-count sign per cell (same order), so that more load reads as more counts.
// Only BR (ch0) counts down under load (1 kg / 2 kg per cell, tools/loadcell_offsets.py).
constexpr int8_t   LOAD_CELL_SIGN[4] = {1, 1, 1, -1};           // FL, FR, BL, BR
constexpr int32_t  NAU7802_SATURATION_COUNTS = 8300000;          // ~99% of 2^23
constexpr uint32_t LOAD_CELL_TIMEOUT_MS   = 100U;  // no fresh conversion for this long -> fault
constexpr float    DEFAULT_LC_SCALE_COUNTS_PER_KG = 20000.0F;   // fallback for a zero scale; the simulator's cells
// Default scale (counts per kg over that cell), FL FR BL BR: fitted gains of the
// 2026-12-15 afternoon calibration (raw = m * kg + b; +/- 1.0, 1.2, 0.3, 1.4 %).
// The earlier run1.csv fit was {42846, 40565, 44832, 43996}. Used until a scale is saved.
constexpr float    DEFAULT_LC_SCALE[4] = {43809.0F, 42096.0F, 44131.0F, 46007.0F};
// Default tare (raw counts with the board empty), FL FR BL BR: measured 2026-12-15 with
// the channel mapping above (run1.csv, tools/loadcell_offsets.py). Used until a tare is
// saved (page Save, Home, CALIBRATE).
constexpr float    DEFAULT_LC_TARE[4] = {-40731.0F, -124009.0F, -96770.0F, -153814.0F};
// Bump when the load-cell channels or signs change: tare / scale saved in NVS under an
// older version are ignored at boot (they belong to other cells).
constexpr uint8_t  LC_CAL_VERSION = 4U;   // 4 = scale defaults of the 2026-12-15 afternoon calibration

// ---- IMU (src/hal/imu.cpp). Guide: docs/hardware_bringup.md.
// The board has a BNO08x (BNO080/085/086: accel + gyro + mag), at 0x4A on mux
// channel 4 (load cells on 0-3). The ICM-20948 driver is kept for the earlier part; the KiCad sheet's
// MMA8451 (U4) is out of date, its accelerometer-only driver is kept as well.
#define IMU_TYPE_MMA8451  1
#define IMU_TYPE_ICM20948 2
#define IMU_TYPE_BNO08X   3
#ifndef IMU_TYPE
#define IMU_TYPE IMU_TYPE_BNO08X
#endif
#if IMU_TYPE == IMU_TYPE_MMA8451
constexpr uint8_t  IMU_I2C_ADDR           = 0x1DU;   // Adafruit breakout default; 0x1C with A tied to GND
#elif IMU_TYPE == IMU_TYPE_ICM20948
constexpr uint8_t  IMU_I2C_ADDR           = 0x69U;   // ICM-20948 AD0 high; 0x68 if AD0 is tied low
#else
constexpr uint8_t  IMU_I2C_ADDR           = 0x4AU;   // BNO08x; 0x4B with the ADR/DI pin high
#endif
constexpr int8_t   IMU_MUX_CHANNEL        = 4;       // -1: directly on the bus; 0..7: behind that TCA9548A channel
// Bench page tilt: complementary filter, gyro short term + accelerometer long term.
// Time constant: how long the gyro is trusted before gravity pulls it back. With the
// MMA8451 (gyro 0) it is a plain low-pass, so it is shorter there.
#if IMU_TYPE == IMU_TYPE_MMA8451
constexpr float    IMU_TILT_TAU_S         = 0.03F;
#else
constexpr float    IMU_TILT_TAU_S         = 0.5F;
#endif
// BNO08x only: report interval of accelerometer and gyro and of the magnetometer
// (only used for IMU_USE_MAG / the page).
// Bench: 100 Hz. Accel and gyro come as separate SHTP packets of ~1.5 ms each on this
// bus, so 200 Hz (400 packets/s) took ~60 % of the bus and the bench only ever read
// ~90 samples/s: the hub's queue backed up and it reset itself whenever the bus was
// busy (IMU drop-outs). 100 Hz is what the bus can carry with room to spare; the AHRS
// still steps at 200 Hz with the newest sample.
#if PIVOT_BENCH
constexpr uint32_t IMU_BNO_REPORT_US      = 10000U;
#else
constexpr uint32_t IMU_BNO_REPORT_US      = 5000U;
#endif
constexpr uint32_t IMU_BNO_MAG_REPORT_US  = 50000U;
constexpr uint32_t IMU_BNO_BATCH_US       = 0U;   // no batching (tried 5 ms: it did not merge packets)
// Mounting: body axis i (NED: x forward, y right, z down) = sign * chip axis |k| (1 = X, 2 = Y, 3 = Z).
// Default: chip X toward the front, component side UP (so chip Y points left, chip Z up).
// Check with the tilt tests in the guide; change only these three numbers.
constexpr int8_t   IMU_BODY_FROM_CHIP[3]  = {+1, -2, -3};
// ICM-20948 only (gyro / mag):
constexpr uint8_t  IMU_GYRO_RATE_DIV      = 4U;
constexpr uint16_t IMU_ACCEL_RATE_DIV     = 4U;
// Magnetometer. 0: not used, the AHRS gets a synthetic field computed from the
// accelerometer (roll/pitch unaffected, yaw only drifts). 1: use the real mag with
// the calibration below. Start with 0; switch to 1 only after calibrating it on the
// assembled board (motors, steel and wiring bend the field).
#ifndef IMU_USE_MAG
#define IMU_USE_MAG 0
#endif
// Calibration in the CHIP frame (uT), from the web page's "Magnetometer calibration":
//   m_cal = MAG_SOFT_IRON * (m_raw - MAG_HARD_IRON)
constexpr float    MAG_HARD_IRON[3]       = {0.0F, 0.0F, 0.0F};
constexpr float    MAG_SOFT_IRON[3][3]    = {{1.0F, 0.0F, 0.0F}, {0.0F, 1.0F, 0.0F}, {0.0F, 0.0F, 1.0F}};

// --------------------------------------------------------------------------
// Control / safety / mechanics
// --------------------------------------------------------------------------
constexpr float    MAX_TILT_DEG           = 3.0F;    // actuated range (report requirement)
constexpr float    HALF_SPAN_MM           = 200.0F;  // same as server HALF_SPAN_MM, placeholder
constexpr float    PRESENCE_THRESHOLD_KG  = 15.0F;
constexpr uint32_t BODY_WEIGHT_AVG_MS     = 2000U;
constexpr uint32_t AHRS_SETTLE_TICKS      = 200U;    // ~1 s at 200 Hz before closing the loop
// Actuator speed limit (report: movement must be electronically speed-limited).
// How fast the command u may change: normalised units per second (full scale is
// 1.0), i.e. 0 -> full speed takes 1/ACTUATOR_MAX_SLEW_PER_S s. TODO(mechatronics).
constexpr float    ACTUATOR_MAX_SLEW_PER_S = 2.0F;

// ---- Actuator driver (pins in include/pins.h). The board uses a DFRobot DFR0601
// (KiCad wiring diagram); the IBT-2 driver is kept for the old bench wiring.
#define ACT_DRIVER_DFR0601 1
#define ACT_DRIVER_IBT2    2
#ifndef ACT_DRIVER
#define ACT_DRIVER ACT_DRIVER_DFR0601
#endif
// ---- Actuators: 2x linear actuator on DFR0601 (or IBT-2) (src/hal/actuators.cpp). Values from
// the bench identification code (main1-3.c). Guide: docs/hardware_bringup.md.
constexpr float    ACT_SUPPLY_V           = 24.0F;   // measured actuator supply; duty = V / ACT_SUPPLY_V
constexpr float    ACT_VOLT_CAP           = 24.0F;   // |u| = 1 -> this many volts. The actuators need more than 12 V to move
constexpr float    ACT_DEADBAND_V         = 0.0F;    // added to |V| whenever |u| > 0: smallest voltage that moves it (measure with jog)
constexpr uint32_t ACT_PWM_HZ             = 20000U;
constexpr uint8_t  ACT_PWM_BITS           = 10U;
constexpr float    ACT_MM_PER_COUNT       = 99.94F / 3228.0F;   // 30.96 um: caliper stroke / measured counts
constexpr int32_t  ACT_STROKE_COUNTS      = 3228;
constexpr int32_t  ACT_SOFT_LIMIT_COUNTS  = 1300;    // +/- from centre (about 40 mm), enforced once homed
constexpr uint32_t ACT_ENC_GLITCH_NS      = 10000U;  // slow Hall signals: a wide glitch filter is safe
constexpr float    ACT_STALL_V            = 6.0F;    // |V| above this ...
constexpr uint32_t ACT_STALL_MS           = 500U;    // ... with no count for this long -> actuator fault
constexpr uint32_t ACT_WATCHDOG_MS        = 100U;    // no command for this long -> coast (control task hung)
constexpr uint32_t ACT_REVERSE_DEAD_MS    = 50U;     // coast this long before reversing (limits the reversal current)
constexpr float    ACT_HOME_V             = 24.0F;   // homing: to the "-" end stop, then half a stroke (12 V does not move them)
constexpr uint32_t ACT_HOME_STILL_MS      = 500U;    // end stop reached = no count for this long
constexpr uint32_t ACT_HOME_TIMEOUT_MS    = 20000U;  // homing not done -> actuator fault

// Axis mapping. FILL IN after the jog test on the web page (it prints these lines).
// Wanted: actuator 1 "+" = right side down, actuator 2 "+" = front down.
// ACT_MOTOR_SIGN flips which H-bridge pin a "+" drive uses (-1 = swapped, same as
// swapping the motor wires). Flipping it also needs ACT_ENC_SIGN and ACT_*_DIR flipped
// for that actuator, so "+" still counts up and the closed loop keeps its sign.
// Measured: actuator 1 "+" -> pitch -, actuator 2 "+" -> roll -. As mounted, IMU
// pitch + = LEFT side down and roll + = BACK down (2026-12-12 Follow log: pressing
// left read pitch + before the motors moved, pressing the back read roll +).
constexpr int8_t   ACT_MOTOR_SIGN[2]      = {+1, +1};   // actuator 1, 2
constexpr uint8_t  ACT_ROLL_CHANNEL       = 2U;      // actuator (1 or 2) that tilts ROLL; the other one is PITCH
constexpr int8_t   ACT_ROLL_DIR           = -1;      // +1: "+" drive tilts roll + (back down), else -1
constexpr int8_t   ACT_PITCH_DIR          = -1;      // +1: "+" drive tilts pitch + (left side down), else -1
constexpr int8_t   ACT_ENC_SIGN[2]        = {+1, +1};   // actuator 1, 2: +1 if "+" drive makes the count go up
// Encoder counts per degree of tilt (jog test: |delta counts / delta angle|). Placeholder:
// a 200 mm lever arm gives 3.49 mm/deg = 113 counts/deg.
#if PIVOT_SIM
constexpr float    ACT_ROLL_COUNTS_PER_DEG  = 1000.0F;   // simulator encoder
constexpr float    ACT_PITCH_COUNTS_PER_DEG = 1000.0F;
#else
constexpr float    ACT_ROLL_COUNTS_PER_DEG  = 113.0F;
constexpr float    ACT_PITCH_COUNTS_PER_DEG = 113.0F;
#endif
constexpr uint32_t ACT_JOG_DEADMAN_MS     = 300U;    // jog stops if the page's keep-alive stops for this long

// ---- Bench homing sequence (src/bench/bench_io.cpp, docs/bench_build.md). Starts from a
// platform levelled by hand: zero load cells + IMU + encoders, tilt each axis to
// +/- max tilt (IMU) and record the encoder counts there as the limits, back to
// the centre. Max tilt and speed come from the page.
constexpr float    HOMING_MAX_TILT_DEG    = 3.0F;    // default on the page
constexpr float    HOMING_MAX_TILT_LIMIT_DEG = 10.0F; // largest value the page may ask for
constexpr float    HOMING_MIN_CMD         = 0.55F;   // smallest |u| used when positioning (13.2 V; they need > 12 V)
constexpr uint32_t HOMING_SETTLE_MS       = 1000U;   // still, before zeroing
constexpr uint32_t HOMING_MOVE_TIMEOUT_MS = 15000U;  // each tilt / return move
constexpr int32_t  HOMING_POS_TOL_COUNTS  = 10;      // "at the target" when positioning
constexpr int32_t  HOMING_FULL_ERR_COUNTS = 100;     // full speed when this far from the target
constexpr int32_t  HOMING_MIN_TRAVEL_COUNTS = 20;    // the encoder must count at least this much per tilt
constexpr uint32_t HOMING_IMU_LOST_MS     = 100U;    // no IMU data for this long -> sequence aborted
// Default homing (page "Home" and the server's CALIBRATE): the same sequence with its own
// tilt per move, in the page's actuator terms (actuator 1 = M1, "+" = its + button):
// actuator 1 + to 4 deg, actuator 1 - to 2 deg, back to the centre, actuator 2 - to 4 deg,
// actuator 2 + to 3.5 deg, back to the centre. Follow / sessions then stay inside these
// per-side tilts. The page's "Home +/- max tilt" still runs the old symmetric sequence.
constexpr float    HOMING_CUSTOM_DEG[4]   = {4.0F, 2.0F, 4.0F, 3.5F};   // a1 +, a1 -, a2 -, a2 +

// ---- Pre-programmed sequences (page; src/control/motion_pattern.h). Need homed; repeat
// until Off / STOP. Targets are fractions of the homed tilt on each side, held by the
// same ADRC as Follow load; the page's speed slider (at start) caps the output.
constexpr float    SEQ_AMPLITUDE          = 0.8F;    // fraction of the homed tilt used (margin to the encoder limits)
constexpr float    SEQ_MOVE_S             = 3.0F;    // one waypoint move (left -> right, corner -> corner)
constexpr float    SEQ_DWELL_S            = 1.5F;    // pause at each waypoint
constexpr float    SEQ_CIRCLE_S           = 16.0F;   // one lap of the circle
constexpr float    SEQ_SERVER_SPEED       = 0.6F;    // server CMD PATTERN without a speed arg (0..1)

// ADRC tuning per axis (example numbers from main_loop_example.c). TODO: tune on rig.
// ADRC_B0 = tilt rate at full command [rad/s] = actuator speed at ACT_VOLT_CAP [mm/s] / lever arm [mm].
constexpr float    ADRC_B0                = 20.0F;
constexpr float    ADRC_WC                = 8.0F;
constexpr float    ADRC_WO                = 40.0F;
constexpr float    ADRC_UMAX              = 1.0F;

// OPEN: mapping from (disturbed) loads to the ADRC tilt setpoint. Mechatronics
// owns the real signature. Placeholder: setpoint tilt = gain * CoP shift caused
// by the disruption offsets, clamped to +/-MAX_TILT_DEG.
constexpr float    BALANCE_TILT_DEG_PER_MM = 0.05F;
// Sign convention for both modes: the board tilts TOWARD the CoP (right of centre
// -> right side down = roll +; front of centre -> front down = pitch -).

// PASSIVE: the platform follows the person's own CoP (no disruptions):
// setpoint tilt = gain * CoP, clamped to +/-MAX_TILT_DEG; level when nobody is on.
// 0.02 deg/mm -> full 3 deg at 150 mm from centre. Set PASSIVE_FOLLOW_COP 0 to make
// PASSIVE hold still again (actuators off).
#ifndef PASSIVE_FOLLOW_COP
#define PASSIVE_FOLLOW_COP 1
#endif
constexpr float    PASSIVE_TILT_DEG_PER_MM = 0.02F;

// Bench "Follow load" (src/bench/bench_io.cpp): the PASSIVE law above, tilt = gain * CoP
// (gain set on the page), capped at the homed max tilt, level below FOLLOW_MIN_TOTAL_KG,
// held by the release ADRC (ADRC_*) on the release AHRS angle. Needs homed; stays
// inside the homing limits.
constexpr float    FOLLOW_MIN_TOTAL_KG    = 4.0F;    // someone is on from this total
// ...and off again only below FOLLOW_OFF_TOTAL_KG for FOLLOW_OFF_MS without a break, so
// a short dip under 4 kg does not drop the target to level.
constexpr float    FOLLOW_OFF_TOTAL_KG    = 2.0F;
constexpr uint32_t FOLLOW_OFF_MS          = 300U;
constexpr float    FOLLOW_GAIN_MAX_DEG_PER_MM = 0.2F; // largest gain the page may set
// Physical channel sign: actuator 1 "+" = right side down, actuator 2 "+" = FRONT down
// (measured: the first guess, back down, was reversed).
// Checked 2026-12-12 from a Follow log: pressing a side sets a "that side down" target.
// (If the pressed side still rises, the homed max tilt is below the platform's own
// sag under the load; see docs/bench_build.md.)
// 2026-12-15: [1] flipped to +1 after the load cells were remapped (front and back had
// been swapped, so the old -1 was tuned against reversed cells): pressing FL + FR must
// drive actuator 2 "+".
constexpr int8_t   FOLLOW_CH_SIGN[2]      = {1, 1};   // [0] right down, [1] back down

// Session (wire v2, src/bench/bench_io.cpp "session"): what the server's STATE / CMD drive.
// Session speed cap (fraction of the 24 V supply) per difficulty 0..5: level 1 = 60 %,
// level 5 = 100 %. Used for PASSIVE and ACTIVE; 0 (no level sent) = 60 %.
constexpr float    SESSION_UMAX_BY_LEVEL[6] = {0.6F, 0.6F, 0.7F, 0.8F, 0.9F, 1.0F};
// ACTIVE = PASSIVE with the disturbance added to the load cells: each cell reads
// measured kg + offset * body weight (offsets up to wire::kDifficultyMaxBw per level,
// 8..40 %). The board follows that disturbed CoP, so the person fights the offsets
// with their own weight: leaning the other way by as much levels the board, leaning
// further tilts it toward them as in PASSIVE.
// ADRC hold zone (Follow and session): within ENTER deg of the setpoint on both axes the
// actuators get 0 V and the observer restarts, until the error passes EXIT deg. Stops
// the stick-slip hunt (the actuators do not move below ~12 V).
constexpr float    ADRC_HOLD_ENTER_DEG    = 0.3F;
constexpr float    ADRC_HOLD_EXIT_DEG     = 0.6F;    // |u| cap while PASSIVE / ACTIVE drive the platform
constexpr float    SESSION_HOME_SPEED     = 0.6F;    // homing speed for a server CALIBRATE
constexpr uint32_t SELF_TEST_TIMEOUT_MS   = 8000U;   // IMU + all load cells up by then, else FAULT
// Bench lesson: the BNO08x has short hiccups (and the AHRS takes 1 s to settle after
// a long one); only a real outage is a fault.
constexpr uint32_t SAFETY_IMU_TIMEOUT_MS  = 1500U;   // no good AHRS angle this long -> FAULT
constexpr uint32_t SAFETY_LC_TIMEOUT_MS   = 500U;    // not all four cells fresh this long -> FAULT

// DEFERRED safety thresholds: placeholders so the skeleton can check them.
constexpr float    SAFETY_TILT_FAULT_DEG  = 6.0F;     // TODO(safety)
constexpr float    SAFETY_MAX_TOTAL_KG    = 250.0F;   // TODO(safety)
constexpr float    SAFETY_MIN_TOTAL_KG    = -10.0F;   // TODO(safety)
constexpr uint32_t SAFETY_MAX_OVERRUNS    = 10U;      // consecutive loop overruns -> fault
constexpr uint32_t IMU_TIMEOUT_MS         = 50U;

// --------------------------------------------------------------------------
// Calibration
// --------------------------------------------------------------------------
constexpr uint32_t CAL_TARE_SAMPLES       = 200U;   // 2 s at 100 Hz
constexpr uint32_t CAL_IMU_SAMPLES        = 200U;
constexpr float    CAL_MIN_CELL_SPAN_COUNTS = 2.0F;  // a live ADC always shows some noise; stuck = dead
constexpr float    CAL_IMU_MAX_LEVEL_DEG  = 5.0F;    // at-rest |roll|,|pitch| above this -> fail
constexpr uint32_t CAL_HOME_SETTLE_MS     = 500U;    // after homing, before IMU_LEVEL averages
constexpr uint32_t CAL_SWEEP_DURATION_MS  = 20000U;  // one full circle at MAX_TILT_DEG
constexpr uint32_t CAL_SIDE_HOLD_MS       = 2500U;   // then right, left, level, front up, front down, level: this long each
// Who drives the sweep: 0 = encoder position loop (works before B0 is known, needs
// ACT_*_COUNTS_PER_DEG), 1 = IMU + ADRC tilt loop (the final system, needs a real ADRC_B0).
#ifndef CAL_SWEEP_USE_ADRC
#define CAL_SWEEP_USE_ADRC 0
#endif
constexpr float    CAL_POS_FULL_SPEED_DEG = 1.5F;   // encoder loop: u = error / this (full speed when 1.5 deg from target)
constexpr uint32_t CAL_SWEEP_BINS         = 36U;     // 10 degree direction bins
constexpr float    CAL_RETURN_TOL_DEG     = 0.2F;    // after the sweep: level again within this
constexpr uint32_t CAL_RETURN_TIMEOUT_MS  = 5000U;   // ... or give up waiting and finish

// --------------------------------------------------------------------------
// Task layout
// --------------------------------------------------------------------------
constexpr int      CORE_NET               = 0;
constexpr int      CORE_CONTROL           = 1;
constexpr uint32_t CONTROL_TASK_STACK     = 8192U;
constexpr uint32_t NET_TASK_STACK         = 10240U;  // TLS handshake (mbedTLS) runs on this task; BLE needs the heap
constexpr uint32_t OTA_TASK_STACK         = 8192U;
constexpr uint32_t CONTROL_TASK_PRIO      = 20U;   // highest app priority
constexpr uint32_t NET_TASK_PRIO          = 10U;
constexpr uint32_t OTA_TASK_PRIO          = 5U;
