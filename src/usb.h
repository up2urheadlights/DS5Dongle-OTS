//
// Created by awalol on 2026/3/4.
//

#ifndef DS5_BRIDGE_USB_H
#define DS5_BRIDGE_USB_H

#include <cstdint>
#include "port/port_platform.h"

extern uint8_t mute[2]; // 0: SPEAKER(0x02) 1: MIC(0x05)
extern float volume[2]; // 0: SPEAKER(0x02) 1: MIC(0x05)

#if defined(PORT_ONDIE_BT_CONTROLLER)
// Puts the device back on the bus `delay_ms` from now, from the main loop
// (usb_attach_task()) through port::usb_reattach(): on ESP32-S31 a plain
// tud_connect() did not bring back a device that had enumerated, and the
// reattach must not run inside tud_task(), where the config tool's Reconnect
// USB arrives.
void usb_attach_later(uint32_t delay_ms);
void usb_attach_task();
#endif

#endif //DS5_BRIDGE_USB_H
