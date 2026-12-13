#pragma once

#include <stdint.h>

// Wi-Fi MAC addresses of the two boards. Each board sends only to the other
// and ignores ESP-NOW packets from any other address. After replacing a board,
// put its MAC here and re-flash both boards.

static const uint8_t DISPLAY_MAC[6]    = {0xE8, 0x31, 0xCD, 0x18, 0xDF, 0x98}; // WT32-SC01
static const uint8_t BASEDRIVER_MAC[6] = {0x58, 0xCF, 0x79, 0xA5, 0xE3, 0xD8}; // QT Py ESP32-S2
