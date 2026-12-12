//
// Created by awalol on 2026/3/5.
//

#ifndef DS5_BRIDGE_AUDIO_H
#define DS5_BRIDGE_AUDIO_H

#include <cstdint>
#include "port/port_platform.h"

void audio_init();
void audio_loop();
void core1_entry();
void set_headset(bool state);
void set_mic_active(bool active);
bool audio_mic_active();
void mic_add_queue(uint8_t *data, uint16_t len);
void update_mic_status();
#if defined(PORT_ONDIE_BT_CONTROLLER)
// Restart the 0x32/0x36 report sequence number for a new link.
void audio_reset_report_seq();
#endif

#endif //DS5_BRIDGE_AUDIO_H