#pragma once

#include <stdint.h>

// Sent in HELLO (u16). Bump on every release that goes out over OTA.
constexpr uint16_t FW_VERSION = 1;
#define FW_VERSION_STRING "0.1.0"
