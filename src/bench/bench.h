// Bench test build (env:bench, PIVOT_BENCH=1): the real drivers, no control loop.
//
//   bench_io   core 1, 200 Hz: load cells, IMU, actuators (jog / home / zero only).
//              Nothing moves unless a button on the page is held.
//   bench_net  core 0: Wi-Fi + BLE provisioning (same as release, mobile app works),
//              then the web server.
//   bench_web  one page at http://pivot.local (web_src/bench.html) + a small JSON API.
//
// Guide: docs/bench_build.md.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace bench {

// Called from setup(). forget_wifi: erase Wi-Fi credentials (power-cycle reset).
void start(bool forget_wifi);

}  // namespace bench

namespace bench_io {

// Jog targets: physical channels (unmapped) or tilt axes (through the
// ACT_ROLL_CHANNEL / ACT_*_DIR mapping, to check it).
// kJogFollow: the platform tilts toward the load (CoP); v = speed, kept alive like a jog.
enum JogTarget : uint8_t { kJogAct1 = 0, kJogAct2 = 1, kJogRoll = 2, kJogPitch = 3, kJogFollow = 4 };

enum Cmd : uint8_t {
    kCmdStop = 0,      // stop jog and homing
    kCmdHome,          // start homing (runs until done, a fault or kCmdStop)
    kCmdZero,          // current actuator positions = centre
    kCmdClearFault,
    kCmdTare,          // all load cells: tare = current reading
    kCmdScaleCell,     // arg_i = cell 0..3, arg_f = known kg on that cell
    kCmdScaleTotal,    // arg_f = known kg on the platform: one scale for all four cells
    kCmdLevel,         // IMU roll/pitch offsets = current reading
    kCmdSave,          // write tare, scale, IMU offsets to NVS (the release build uses them)
    kCmdScanI2c,       // list I2C devices on the bus and on every mux channel
    kCmdReinit,        // re-run sensor init (after re-plugging)
    kCmdStallCheck,    // arg_i = 1 on, 0 off
    kCmdHomeCustom,    // homing with HOMING_CUSTOM_DEG (a1 +, a1 -, a2 -, a2 +); arg_i = speed permille
    kCmdPattern,       // pre-programmed sequence: arg_i = motion_pattern::Type (0 = off), arg_f = speed 0..1
};

void start();
// v in [-1, 1]; must be repeated faster than ACT_JOG_DEADMAN_MS or it stops.
// press: id of the button press (0 = none). v = 0 with that id releases it, and any
// keep-alive of the same press arriving later is ignored.
void jog(JogTarget t, float v, uint32_t press);
// Follow-load gain, deg of tilt per mm of CoP (clamped to 0..FOLLOW_GAIN_MAX_DEG_PER_MM).
void setFollowGain(float deg_per_mm);
// Session control from the page (what drives PASSIVE / ACTIVE):
//   kSessServer  follow the game server's STATE (stream_on, mode, difficulty)
//   kSessOff     no session drive (STOP sets this; it holds until changed)
//   kSessPassive / kSessActive  run that mode locally at `level` (1..5), server or not
enum SessCtl : uint8_t { kSessServer = 0, kSessOff, kSessPassive, kSessActive };
void setSession(SessCtl ctl, uint8_t level);
// Returns false when the queue is full.
bool command(Cmd c, int arg_i = 0, float arg_f = 0.0F);
// JSON status + samples newer than since_seq. Returns the length (0 if it did not fit).
size_t json(char* buf, size_t cap, uint32_t since_seq);

}  // namespace bench_io

namespace bench_web {
void begin();
}  // namespace bench_web
