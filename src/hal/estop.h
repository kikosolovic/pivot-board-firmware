// Physical E-stop input. The ISR latches an atomic flag; the control task polls
// it every tick. It is the highest-priority fault.
#pragma once

namespace estop {

void begin();
// True while pressed, or if it was pressed since the last clearLatch().
bool active();
// Called on CLEAR_FAULT: drops the latch (stays active if still pressed).
void clearLatch();
bool configured();

}  // namespace estop
