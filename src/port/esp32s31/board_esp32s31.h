#pragma once

// ESP32-S31 board pin map.
//
// Target: Maple ESP32S31 Alef (AnalogLamb / XPU Labs), an ESP32-S31-WROOM-3
// module (16MB flash / 16MB PSRAM). A board that differs here needs its own header.
//
// Source: the Alef schematic excerpts in its user guide (github.com/xpulabs/
// docs_en, maple_esp32/src/maple_esp32s31).

// Addressable RGB LED (WS2812-style, driven over RMT).
// Alef: D2, an SK6805-2427 on 3.3 V, DIN straight from IO60 (not inverted).
#define BOARD_STATUS_LED_GPIO 60

// BOOT button, active low. GPIO61, NOT GPIO0 -- 61 is the S31's boot-mode
// strapping pin; GPIO0 is an ordinary header pin with no button, so reading it
// would float. Alef: BOOT1 from IO61 to GND.
#define BOARD_BOOT_BUTTON_GPIO 61

// USB: nothing to configure here; see ports/esp32s31/README.md for cabling.
//
// The UTMI PHY's D+/D- reach the Type-C marked HOST, which also powers the
// board, so one cable to the PC is the whole setup; device vs host is a
// software choice.
