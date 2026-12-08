#include "app/command_handler.h"

#include <string.h>

#include "protocol/wire_format.h"
#include "telemetry/packet_codec.h"

CommandHandler::Entry* CommandHandler::find(uint32_t cmd_id) {
    for (Entry& e : seen_) {
        if (e.used && (e.cmd_id == cmd_id)) { return &e; }
    }
    return nullptr;
}

const CommandHandler::Entry* CommandHandler::find(uint32_t cmd_id) const {
    for (const Entry& e : seen_) {
        if (e.used && (e.cmd_id == cmd_id)) { return &e; }
    }
    return nullptr;
}

int CommandHandler::cmdOf(uint32_t cmd_id) const {
    const Entry* e = find(cmd_id);
    return (e == nullptr) ? -1 : static_cast<int>(e->cmd);
}

void CommandHandler::remember(uint32_t cmd_id, uint8_t cmd) {
    Entry& e = seen_[next_];
    next_ = (next_ + 1U) % CMD_DEDUP_ENTRIES;
    e = Entry{cmd_id, cmd, true, false, false, 0U};
}

void CommandHandler::recordResult(uint32_t cmd_id, bool ok, uint8_t reason) {
    Entry* e = find(cmd_id);
    if (e == nullptr) {
        remember(cmd_id, 0U);
        e = find(cmd_id);
    }
    e->done = true;
    e->ok = ok;
    e->reason = reason;
}

CmdParse CommandHandler::onFrame(const uint8_t* p, size_t len, Command* cmd, bool* ok, uint8_t* reason) {
    if (len < 5U) { return CmdParse::kMalformed; }
    const uint32_t id = codec::getU32(p);
    const uint8_t code = p[4];
    const uint8_t* args = &p[5];
    const size_t alen = len - 5U;

    if (Entry* e = find(id)) {
        if (!e->done) { return CmdParse::kDuplicatePending; }
        *ok = e->ok;
        *reason = e->reason;
        return CmdParse::kDuplicateDone;
    }

    memset(cmd, 0, sizeof(*cmd));
    cmd->cmd_id = id;
    cmd->cmd = code;
    bool valid = true;

    switch (code) {
        case wire::kCmdSetMode:
            valid = (alen == 1U);
            if (valid) { cmd->mode = args[0]; }
            break;
        case wire::kCmdSetDisruption: {
            valid = (alen == sizeof(wire::DisruptionProfileWire));
            if (valid) {
                DisruptionProfile& d = cmd->profile;
                d.max_pct = static_cast<float>(codec::getU16(&args[0])) / 100.0F;
                d.min_ms = codec::getU16(&args[2]);
                d.max_ms = codec::getU16(&args[4]);
                d.rest_min_ms = codec::getU16(&args[6]);
                d.rest_max_ms = codec::getU16(&args[8]);
                d.ramp_ms = codec::getU16(&args[10]);
                valid = disruptionProfileValid(d);
            }
            break;
        }
        case wire::kCmdStartOta: {
            valid = (alen >= 2U);
            if (valid) {
                const size_t url_len = codec::getU16(args);
                valid = (url_len > 0U) && (url_len <= OTA_URL_MAX) && (alen == (2U + url_len + 32U));
                if (valid) {
                    ota_.cmd_id = id;
                    memcpy(ota_.url, &args[2], url_len);
                    ota_.url[url_len] = '\0';
                    memcpy(ota_.sha256, &args[2U + url_len], 32U);
                    ota_valid_ = true;
                }
            }
            break;
        }
        case wire::kCmdStartCalibration:
        case wire::kCmdStop:
        case wire::kCmdPause:
        case wire::kCmdResume:
        case wire::kCmdClearFault:
        case wire::kCmdForgetWifi:
        case wire::kCmdEnterMaintenance:
        case wire::kCmdExitMaintenance:
        case wire::kCmdSetConfig:
            break;  // no args (SET_CONFIG: rejected by the op SM as not implemented)
        default:
            break;  // unknown: op SM answers kReasonUnknownCmd
    }

    remember(id, code);
    if (!valid) {
        recordResult(id, false, wire::kReasonBadArgs);
        *ok = false;
        *reason = wire::kReasonBadArgs;
        return CmdParse::kBadArgs;
    }
    return CmdParse::kNew;
}
