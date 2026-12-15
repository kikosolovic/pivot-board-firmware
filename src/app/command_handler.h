// Parses CMD frames and de-duplicates them by cmd_id (wire v2). Pure logic, used by
// the network task. Each command gets exactly one CMD_RESULT: the control core
// answers new ones; a resent cmd_id is answered again from this table without
// running twice (the simulator keeps the last 64).
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "app/events.h"
#include "build_config.h"

enum class CmdParse : uint8_t {
    kNew,               // forward `cmd` to the control core
    kDuplicatePending,  // seen, result not known yet: ignore
    kDuplicateDone,     // seen and answered: resend the result (ok / reason out-params)
    kMalformed,         // shorter than cmd_id + cmd: protocol error
};

class CommandHandler {
public:
    CmdParse onFrame(const uint8_t* payload, size_t len, Command* cmd, bool* ok, uint8_t* reason);
    // Called for every CMD_RESULT the control core produced.
    void recordResult(uint32_t cmd_id, bool ok, uint8_t reason);

private:
    struct Entry {
        uint32_t cmd_id;
        bool used;
        bool done;
        bool ok;
        uint8_t reason;
    };
    Entry* find(uint32_t cmd_id);

    Entry seen_[CMD_DEDUP_ENTRIES] = {};
    size_t next_ = 0U;
};
