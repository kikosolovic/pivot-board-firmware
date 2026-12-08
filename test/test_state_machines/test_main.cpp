// Operation SM, connectivity SM, BLE policy, command handler, safety monitor.
#include <string.h>
#include <unity.h>

#include "app/command_handler.h"
#include "app/conn_state_machine.h"
#include "app/op_state_machine.h"
#include "control/safety_monitor.h"
#include "protocol/wire_format.h"
#include "telemetry/packet_codec.h"

namespace {
Command cmd(uint8_t code, uint8_t mode = 0) {
    Command c{};
    c.cmd_id = 1;
    c.cmd = code;
    c.mode = mode;
    return c;
}

OpStateMachine toIdle() {
    OpStateMachine sm;
    sm.handleEvent(OpEvent::kBootDone);
    sm.handleEvent(OpEvent::kSelfTestPass);
    return sm;
}
}  // namespace

void setUp() {}
void tearDown() {}

void test_op_happy_path() {
    OpStateMachine sm = toIdle();
    TEST_ASSERT_TRUE(sm.state() == OpState::kIdle);
    TEST_ASSERT_TRUE(sm.handleCommand(cmd(wire::kCmdStartCalibration), false).changed);
    TEST_ASSERT_TRUE(sm.actuatorsAllowed());
    sm.handleEvent(OpEvent::kCalibrationPass);
    TEST_ASSERT_TRUE(sm.state() == OpState::kReady);
    TEST_ASSERT_FALSE(sm.actuatorsAllowed());
    TEST_ASSERT_TRUE(sm.handleCommand(cmd(wire::kCmdSetMode, wire::kModeActive), false).ok);
    TEST_ASSERT_TRUE(sm.state() == OpState::kActive);
    TEST_ASSERT_TRUE(sm.actuatorsAllowed());
    sm.handleCommand(cmd(wire::kCmdPause), false);
    TEST_ASSERT_TRUE(sm.state() == OpState::kPaused);
    TEST_ASSERT_FALSE(sm.actuatorsAllowed());
    sm.handleCommand(cmd(wire::kCmdResume), false);
    TEST_ASSERT_TRUE(sm.state() == OpState::kActive);
    sm.handleCommand(cmd(wire::kCmdStop), false);
    TEST_ASSERT_TRUE(sm.state() == OpState::kReady);
}

void test_op_rejects_invalid_state() {
    OpStateMachine sm = toIdle();
    const OpResult r = sm.handleCommand(cmd(wire::kCmdSetMode, wire::kModePassive), false);
    TEST_ASSERT_FALSE(r.ok);
    TEST_ASSERT_EQUAL_UINT8(wire::kReasonInvalidState, r.reason);
    TEST_ASSERT_TRUE(sm.state() == OpState::kIdle);
    TEST_ASSERT_FALSE(sm.handleCommand(cmd(wire::kCmdResume), false).ok);
    TEST_ASSERT_EQUAL_UINT8(wire::kReasonUnknownCmd, sm.handleCommand(cmd(0x77), false).reason);
}

void test_op_fault_needs_clear_and_condition_gone() {
    OpStateMachine sm = toIdle();
    sm.handleCommand(cmd(wire::kCmdStartCalibration), false);
    sm.handleEvent(OpEvent::kFault);
    TEST_ASSERT_TRUE(sm.state() == OpState::kFault);
    TEST_ASSERT_FALSE(sm.actuatorsAllowed());
    TEST_ASSERT_FALSE(sm.handleCommand(cmd(wire::kCmdClearFault), true).ok);   // still present
    TEST_ASSERT_TRUE(sm.state() == OpState::kFault);
    TEST_ASSERT_TRUE(sm.handleCommand(cmd(wire::kCmdClearFault), false).ok);
    TEST_ASSERT_TRUE(sm.state() == OpState::kIdle);
}

void test_op_ota_only_from_idle() {
    OpStateMachine sm = toIdle();
    sm.handleCommand(cmd(wire::kCmdStartCalibration), false);
    TEST_ASSERT_FALSE(sm.handleCommand(cmd(wire::kCmdStartOta), false).ok);
    sm.handleCommand(cmd(wire::kCmdStop), false);   // aborts calibration -> IDLE
    TEST_ASSERT_TRUE(sm.state() == OpState::kIdle);
    TEST_ASSERT_TRUE(sm.handleCommand(cmd(wire::kCmdStartOta), false).ok);
    TEST_ASSERT_TRUE(sm.state() == OpState::kOtaUpdating);
    sm.handleEvent(OpEvent::kOtaFailed);
    TEST_ASSERT_TRUE(sm.state() == OpState::kIdle);
}

void test_conn_sm() {
    ConnStateMachine c;
    c.update(ConnInputs{false, false, false, false});
    TEST_ASSERT_TRUE(c.state() == ConnState::kUnprovisioned);
    c.update(ConnInputs{false, true, false, false});
    TEST_ASSERT_TRUE(c.state() == ConnState::kProvisioning);
    c.update(ConnInputs{true, false, false, false});
    TEST_ASSERT_TRUE(c.state() == ConnState::kWifiConnecting);
    c.update(ConnInputs{true, false, true, false});
    TEST_ASSERT_TRUE(c.state() == ConnState::kRegistering);
    c.update(ConnInputs{true, false, true, true});
    TEST_ASSERT_TRUE(c.state() == ConnState::kOnline);
    c.update(ConnInputs{true, false, false, false});
    TEST_ASSERT_TRUE(c.state() == ConnState::kOffline);
    c.update(ConnInputs{true, false, true, true});
    TEST_ASSERT_TRUE(c.state() == ConnState::kOnline);
}

void test_ble_policy() {
    BlePolicyInputs in{true, 0, 60000U, OpState::kIdle, 5, 3, false};
    TEST_ASSERT_FALSE(blePolicyWantsOn(in));                  // provisioned, normal boot: no BLE window
    in.prov_boot = true;
    TEST_ASSERT_TRUE(blePolicyWantsOn(in));                   // provisioning boot, inside window
    in.op_state = OpState::kFault;
    TEST_ASSERT_TRUE(blePolicyWantsOn(in));                   // FAULT does not block it
    in.op_state = OpState::kIdle;
    in.uptime_ms = 10U * 60000U;
    TEST_ASSERT_FALSE(blePolicyWantsOn(in));                  // provisioning boot, window over
    in.prov_boot = false;
    in.wifi_fail_ms = 3U * 60000U;
    TEST_ASSERT_TRUE(blePolicyWantsOn(in));                   // Wi-Fi failing N min
    in.has_credentials = false;
    in.wifi_fail_ms = 0;
    TEST_ASSERT_TRUE(blePolicyWantsOn(in));                   // unprovisioned
    const OpState never[] = {OpState::kCalibrating, OpState::kReady, OpState::kPassive, OpState::kActive,
                             OpState::kPaused, OpState::kOtaUpdating};
    for (OpState s : never) {
        in.op_state = s;
        TEST_ASSERT_FALSE(blePolicyWantsOn(in));              // never, even unprovisioned
    }
}

void test_command_dedupe_and_args() {
    CommandHandler h;
    uint8_t f[6];
    codec::putU32(f, 77);
    f[4] = wire::kCmdSetMode;
    f[5] = wire::kModeActive;
    Command c{};
    bool ok = false;
    uint8_t reason = 0;
    TEST_ASSERT_TRUE(h.onFrame(f, 6, &c, &ok, &reason) == CmdParse::kNew);
    TEST_ASSERT_EQUAL_UINT8(wire::kModeActive, c.mode);
    TEST_ASSERT_TRUE(h.onFrame(f, 6, &c, &ok, &reason) == CmdParse::kDuplicatePending);
    h.recordResult(77, true, wire::kReasonOk);
    TEST_ASSERT_TRUE(h.onFrame(f, 6, &c, &ok, &reason) == CmdParse::kDuplicateDone);
    TEST_ASSERT_TRUE(ok);
    TEST_ASSERT_EQUAL_INT(wire::kCmdSetMode, h.cmdOf(77));

    codec::putU32(f, 78);   // SET_MODE without its arg
    TEST_ASSERT_TRUE(h.onFrame(f, 5, &c, &ok, &reason) == CmdParse::kBadArgs);
    TEST_ASSERT_EQUAL_UINT8(wire::kReasonBadArgs, reason);
    TEST_ASSERT_TRUE(h.onFrame(f, 3, &c, &ok, &reason) == CmdParse::kMalformed);
}

void test_command_start_ota_args() {
    CommandHandler h;
    const char* url = "http://10.0.0.2/fw.bin";
    const size_t ul = strlen(url);
    uint8_t f[5 + 2 + 64 + 32];
    codec::putU32(f, 5);
    f[4] = wire::kCmdStartOta;
    codec::putU16(&f[5], static_cast<uint16_t>(ul));
    memcpy(&f[7], url, ul);
    memset(&f[7 + ul], 0xAB, 32);
    Command c{};
    bool ok = false;
    uint8_t reason = 0;
    TEST_ASSERT_TRUE(h.onFrame(f, 7 + ul + 32, &c, &ok, &reason) == CmdParse::kNew);
    TEST_ASSERT_TRUE(h.otaPending(5));
    TEST_ASSERT_EQUAL_STRING(url, h.ota().url);
    TEST_ASSERT_EQUAL_HEX8(0xAB, h.ota().sha256[31]);
}

void test_safety_priorities() {
    SafetyMonitor m(SafetyLimits{6.0F, 250.0F, -10.0F, 3});
    SafetyInputs in{};
    in.loads_fresh = true;
    in.imu_fresh = true;
    in.check_loads = true;
    in.check_load_range = true;
    for (int i = 0; i < 4; ++i) { in.loads_kg[i] = 10.0F; }
    TEST_ASSERT_TRUE(m.check(in) == FaultCode::kNone);
    for (int i = 0; i < 4; ++i) { in.loads_kg[i] = -20.0F; }  // bad tare: total -80 kg
    TEST_ASSERT_TRUE(m.check(in) == FaultCode::kLoadSanity);
    in.check_load_range = false;                               // IDLE / FAULT / CALIBRATING
    TEST_ASSERT_TRUE(m.check(in) == FaultCode::kNone);
    in.check_load_range = true;
    for (int i = 0; i < 4; ++i) { in.loads_kg[i] = 10.0F; }
    in.roll_deg = 7.0F;
    TEST_ASSERT_TRUE(m.check(in) == FaultCode::kTiltLimit);
    in.estop = true;
    TEST_ASSERT_TRUE(m.check(in) == FaultCode::kEstop);       // E-stop wins
    in.estop = false;
    in.roll_deg = 0.0F;
    in.loads_fresh = false;
    TEST_ASSERT_TRUE(m.check(in) == FaultCode::kLoadCellTimeout);
    in.loads_fresh = true;
    in.loop_overrun = true;
    TEST_ASSERT_TRUE(m.check(in) == FaultCode::kNone);
    TEST_ASSERT_TRUE(m.check(in) == FaultCode::kNone);
    TEST_ASSERT_TRUE(m.check(in) == FaultCode::kLoopOverrun); // 3 in a row
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_op_happy_path);
    RUN_TEST(test_op_rejects_invalid_state);
    RUN_TEST(test_op_fault_needs_clear_and_condition_gone);
    RUN_TEST(test_op_ota_only_from_idle);
    RUN_TEST(test_conn_sm);
    RUN_TEST(test_ble_policy);
    RUN_TEST(test_command_dedupe_and_args);
    RUN_TEST(test_command_start_ota_args);
    RUN_TEST(test_safety_priorities);
    return UNITY_END();
}
