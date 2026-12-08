// Parses and validates CMD frames, dedupes by cmd_id (spec 7.6). Pure logic,
// used by net_task on core 0. State validation happens in the op SM on core 1,
// which answers with CMD_RESULT; that result is recorded here so a repeated
// cmd_id is acknowledged again without running twice.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "app/events.h"
#include "build_config.h"

enum class CmdParse : uint8_t {
    kNew,               // forward `cmd` to core 1
    kDuplicatePending,  // seen, result not known yet: ignore
    kDuplicateDone,     // seen and answered: resend result (ok/reason out-params)
    kBadArgs,           // parsable id but malformed: answer CMD_RESULT(bad args)
    kMalformed,         // not even a cmd_id: drop
};

struct OtaRequest {
    uint32_t cmd_id;
    char url[OTA_URL_MAX + 1U];
    uint8_t sha256[32];
};

class CommandHandler {
public:
    CmdParse onFrame(const uint8_t* payload, size_t len, Command* cmd, bool* ok, uint8_t* reason);

    // Called for every CMD_RESULT core 1 produced.
    void recordResult(uint32_t cmd_id, bool ok, uint8_t reason);

    // Command code remembered for cmd_id, or -1 if unknown.
    int cmdOf(uint32_t cmd_id) const;

    // START_OTA args are kept here (too big for the command queue).
    bool otaPending(uint32_t cmd_id) const { return ota_valid_ && (ota_.cmd_id == cmd_id); }
    const OtaRequest& ota() const { return ota_; }
    void clearOta() { ota_valid_ = false; }

private:
    struct Entry {
        uint32_t cmd_id;
        uint8_t cmd;
        bool used;
        bool done;
        bool ok;
        uint8_t reason;
    };
    Entry* find(uint32_t cmd_id);
    const Entry* find(uint32_t cmd_id) const;
    void remember(uint32_t cmd_id, uint8_t cmd);

    Entry seen_[CMD_DEDUP_ENTRIES] = {};
    size_t next_ = 0U;
    OtaRequest ota_ = {};
    bool ota_valid_ = false;
};
