// Control task, core 1, highest app priority, fixed rate (vTaskDelayUntil).
//
// Every control tick (200 Hz, see build_config.h CONFLICT note):
//   E-stop, IMU read + AHRS, safety check, commands -> op SM, balance step,
//   actuator output.
// Every sample tick (100 Hz = every 2nd control tick):
//   load cells, disruption generator, calibration sequencer, build sample,
//   push it to the core-0 queue (never blocks: full -> drop + flag).
#pragma once

namespace control_task {

void start();

}  // namespace control_task
