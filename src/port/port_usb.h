#pragma once

#include <cstdint>

// The bits of USB bring-up that are board-provided rather than TinyUSB-generic.
//
// On Pico these come from TinyUSB's example BSP (bsp/board_api.h), which ships
// inside the pico-sdk. ESP-IDF has no equivalent BSP, so the ESP32-S31 backend
// supplies them directly.

namespace port {

// Root-hub port the device stack runs on.
extern const uint8_t kUsbRhPort;

// Bus speed to request in tusb_rhport_init_t.
//
// RP2350 is full-speed only. ESP32-S31 has a high-speed OTG with a UTMI PHY and
// no FS/LS PHY at all (soc_caps: SOC_USB_UTMI_PHY_NUM 1, SOC_USB_FSLS_PHY_NUM 0),
// so the descriptors' isochronous sizing assumptions need revisiting there --
// see ports/esp32s31/README.md.
extern const uint8_t kUsbSpeed;

// Board init before tusb_init(), and the follow-up some BSPs need afterwards.
void board_init();
void board_init_after_tusb();

// Puts the device back on the bus after tud_disconnect() by a full USB restart.
// Used by usb_reconnect_task() (main loop) only in builds with DS5_USB_REATTACH
// (off by default) and by the trace build's fallback. Never call it from inside
// tud_task(): on ESP32-S31 it tears the device stack down and starts it again.
//
// ESP32-S31: replays the boot bring-up (PHY and controller reset, tusb_init()).
// Whether a plain tud_connect() fails on this board was not established: the
// failing reports had "Wake host on PS press" saved. A device that is not
// soft-disconnected is left alone.
// BL616: tud_connect().
void usb_reattach();

#if defined(DS5_USB_RECONNECT_TRACE)
// Trace builds, ESP32-S31: one line with the controller registers that show
// whether the device is attached, suspended or being reset, and the core's
// endpoint and TX FIFO set-up.
void usb_trace_regs(const char *what);
void usb_trace_endpoints(const char *what);
#endif

// Fill `desc_str` with up to `max_chars` UTF-16 characters of a unique serial
// number; returns the number of characters written.
size_t usb_get_serial(uint16_t *desc_str, size_t max_chars);

} // namespace port
