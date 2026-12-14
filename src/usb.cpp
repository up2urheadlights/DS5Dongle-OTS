//
// Created by awalol on 2026/3/4.
//

#include "port/port.h"
#include <cstdio>

#include "bt.h"
#include "tusb.h"
#include "config.h"
#include "utils.h"
#include "usb.h"
#include "wake.h"
#include "audio.h"

// USB descriptor mode: true exposes only the wake keyboard; false exposes the full device.
bool usb_keyboard_only = false;
// True when re-enumerated into keyboard + System Control mode to send a host sleep pulse.
bool usb_sleep_mode = false;
// True from deliberate USB disconnect until remount, preventing reports to stale HID interfaces.
bool usb_reconfiguring = false;
#if defined(PORT_ONDIE_BT_CONTROLLER)
static uint32_t usb_reconnect_at_ms = 0; // pending port::usb_reattach(); 0 = none
#endif

#if defined(DS5_USB_RECONNECT_TRACE)
// Trace builds (ESP32-S31): the reconnect first tries the plain tud_connect()
// the firmware used before, logging the controller registers while it waits;
// if the device has not re-mounted 2.5 s later it falls back to
// port::usb_reattach() and logs that too. So one run shows both whether the
// plain connect fails and whether the reattach recovers. Production builds go
// straight to port::usb_reattach().
static uint8_t trace_stage = 0;  // 0 idle, 1 plain tud_connect(), 2 after usb_reattach()
static uint32_t trace_t0 = 0;
static uint8_t trace_sample = 0;
static constexpr uint32_t kTraceSampleMs[] = {5, 20, 50, 100, 250, 500, 1000, 2000, 4000};
static constexpr uint32_t kTracePlainGiveUpMs = 2500;
static constexpr uint32_t kTraceReattachGiveUpMs = 5000;

static void trace_begin(uint8_t stage) {
    trace_stage = stage;
    trace_t0 = port::now_ms();
    trace_sample = 0;
}

static void usb_reconnect_trace_task() {
    if (trace_stage == 0) return;
    const uint32_t dt = port::now_ms() - trace_t0;
    const char *what = trace_stage == 1 ? "plain tud_connect" : "usb_reattach";
    if (!usb_reconfiguring) {
        printf("[%lu] [USBRC] mounted %lu ms after %s\n", (unsigned long) port::now_ms(), (unsigned long) dt, what);
        port::usb_trace_regs("mounted");
        port::usb_trace_endpoints("mounted");
        trace_stage = 0;
        return;
    }
    if (trace_sample < sizeof(kTraceSampleMs) / sizeof(kTraceSampleMs[0]) && dt >= kTraceSampleMs[trace_sample]) {
        char label[48];
        snprintf(label, sizeof(label), "+%lu ms after %s", (unsigned long) kTraceSampleMs[trace_sample], what);
        port::usb_trace_regs(label);
        trace_sample++;
    }
    if (trace_stage == 1 && dt >= kTracePlainGiveUpMs) {
        printf("[%lu] [USBRC] not mounted %lu ms after plain tud_connect -> usb_reattach()\n",
               (unsigned long) port::now_ms(), (unsigned long) dt);
        tud_disconnect(); // usb_reattach() only acts on a soft-disconnected device
        port::usb_reattach();
        port::usb_trace_regs("right after usb_reattach");
        trace_begin(2);
    } else if (trace_stage == 2 && dt >= kTraceReattachGiveUpMs) {
        printf("[%lu] [USBRC] not mounted %lu ms after usb_reattach; giving up the trace\n",
               (unsigned long) port::now_ms(), (unsigned long) dt);
        port::usb_trace_regs("gave up");
        port::usb_trace_endpoints("gave up");
        trace_stage = 0;
    }
}
#endif

uint8_t usb_keyboard_instance() { return usb_keyboard_only ? 0 : 1; }

static void reconnect_usb(bool keyboard_only, bool sleep_mode) {
#if defined(DS5_USB_RECONNECT_TRACE)
    printf("[%lu] [USBRC] reconnect_usb(keyboard_only %d, sleep_mode %d): was keyboard_only %d, mounted %d, "
           "suspended %d\n",
           (unsigned long) port::now_ms(), keyboard_only ? 1 : 0, sleep_mode ? 1 : 0, usb_keyboard_only ? 1 : 0,
           tud_mounted() ? 1 : 0, tud_suspended() ? 1 : 0);
    port::usb_trace_regs("before tud_disconnect");
    trace_stage = 0;
#endif
    wake_note_usb_reconnect();
    tud_disconnect();
    usb_keyboard_only = keyboard_only;
    usb_sleep_mode = sleep_mode;
    usb_reconfiguring = true;
    extern bool spk_active;
    spk_active = false;
    set_mic_active(false);
#if defined(PORT_ONDIE_BT_CONTROLLER)
    // Reconnect from the main loop instead of sleeping here. This runs from the
    // Bluetooth event handler (the 0x20 feature reply), and blocking there
    // stalled the BT pump long enough to overflow the HCI receive ring --
    // ~50 inbound packets dropped on every connect (at the old 150 ms gap).
    usb_reconnect_at_ms = port::now_ms() + 300;
    if (usb_reconnect_at_ms == 0) usb_reconnect_at_ms = 1;
#else
    port::watchdog_update();
    port::delay_ms(300);
    port::watchdog_update();
    tud_connect();
#endif
}

#if defined(PORT_ONDIE_BT_CONTROLLER)
void usb_reconnect_task() {
#if defined(DS5_USB_RECONNECT_TRACE)
    usb_reconnect_trace_task();
#endif
    if (usb_reconnect_at_ms == 0 || port::now_ms() < usb_reconnect_at_ms) return;
    usb_reconnect_at_ms = 0;
#if defined(DS5_USB_RECONNECT_TRACE)
    port::usb_trace_regs("reconnect gap over");
    tud_connect();
    trace_begin(1);
#elif defined(DS5_USB_REATTACH)
    port::usb_reattach(); // port_usb.h; off by default (ports/esp32s31/main/CMakeLists.txt)
#else
    tud_connect();
#endif
}
#endif

void usb_reconnect(bool keyboard_only) {
    reconnect_usb(keyboard_only, false);
}

void usb_reconnect_sleep() {
    reconnect_usb(true, true);
}

uint8_t mute[2] = {}; // 0: SPEAKER(0x02) 1: MIC(0x05)
float volume[2] = {0.0f,48.0f}; // 0: SPEAKER(0x02) 1: MIC(0x05)

#define UAC1_ENTITY_SPK_FEATURE_UNIT    0x02
#define UAC1_ENTITY_MIC_FEATURE_UNIT    0x05

/*int main() {
    board_init();

    tusb_rhport_init_t dev_init = {
        .role = TUSB_ROLE_DEVICE,
        .speed = TUSB_SPEED_AUTO
    };
    tusb_init(BOARD_TUD_RHPORT, &dev_init);

    board_init_after_tusb();

    while (1) {
        tud_task();
    }
}*/

//--------------------------------------------------------------------+
// Audio Callback Functions
//--------------------------------------------------------------------+

//--------------------------------------------------------------------+
// UAC1 Helper Functions
//--------------------------------------------------------------------+

static bool audio10_set_req_entity(tusb_control_request_t const *p_request, uint8_t *pBuff) {
    uint8_t channelNum = TU_U16_LOW(p_request->wValue);
    uint8_t ctrlSel = TU_U16_HIGH(p_request->wValue);
    uint8_t entityID = TU_U16_HIGH(p_request->wIndex);
    uint8_t index = entityID == UAC1_ENTITY_SPK_FEATURE_UNIT ? 0 : 1;

    // If request is for our speaker feature unit
    if (entityID == UAC1_ENTITY_SPK_FEATURE_UNIT || entityID == UAC1_ENTITY_MIC_FEATURE_UNIT) {
        switch (ctrlSel) {
            case AUDIO10_FU_CTRL_MUTE:
                switch (p_request->bRequest) {
                    case AUDIO10_CS_REQ_SET_CUR: {
                        // Only 1st form is supported
                        TU_VERIFY(p_request->wLength == 1);

                        // Acknowledge host controls while locked, but preserve both
                        // the reported USB state and the controller's mute state.
                        if (get_config().lock_volume == 2) {
                            return true;
                        }

                        mute[index] = pBuff[0];

                        SetStateData state = {
                            .AllowAudioMute = 1,
                            .MicMute = mute[1],
                            .SpeakerMute = mute[0],
                            .HeadphoneMute = mute[0],
                        };
                        update_state(state);

                        TU_LOG2("    Set Mute: %d of entity: %u\r\n", mute[index], entityID);
                        return true;
                    }

                    default:
                        return false; // not supported
                }

            case AUDIO10_FU_CTRL_VOLUME:
                switch (p_request->bRequest) {
                    case AUDIO10_CS_REQ_SET_CUR:
                        // Only 1st form is supported
                        TU_VERIFY(p_request->wLength == 2);

                        // Windows device volume uses UAC SET_CUR rather than the
                        // HID output report filtered in forward_output_report().
                        if (get_config().lock_volume == 2) {
                            return true;
                        }

                        volume[index] = static_cast<float>(*reinterpret_cast<int16_t const *>(pBuff)) / 256;
                        if (entityID == UAC1_ENTITY_SPK_FEATURE_UNIT) {
                            SetStateData state = {
                                .AllowHeadphoneVolume = 1,
                                .AllowSpeakerVolume = 1,
                                .VolumeHeadphones = static_cast<uint8_t>(100.0f + volume[index]),
                                .VolumeSpeaker = static_cast<uint8_t>(100.0f + volume[index]),
                            };
                            update_state(state);
                        }
                        if (entityID == UAC1_ENTITY_MIC_FEATURE_UNIT) {
                            SetStateData state = {
                                .AllowMicVolume = 1,
                                .VolumeMic = static_cast<uint8_t>(volume[index]),
                            };
                            update_state(state);
                        }

                        TU_LOG2("    Set Volume: %d dB of entity: %u\r\n", volume[index], entityID);
                        return true;

                    default:
                        return false; // not supported
                }

            // Unknown/Unsupported control
            default:
                TU_BREAKPOINT();
                return false;
        }
    }

    return false;
}

static bool audio10_get_req_entity(uint8_t rhport, tusb_control_request_t const *p_request) {
    uint8_t channelNum = TU_U16_LOW(p_request->wValue);
    uint8_t ctrlSel = TU_U16_HIGH(p_request->wValue);
    uint8_t entityID = TU_U16_HIGH(p_request->wIndex);
    uint8_t index = entityID == UAC1_ENTITY_SPK_FEATURE_UNIT ? 0 : 1;

    // If request is for our speaker feature unit
    if (entityID == UAC1_ENTITY_SPK_FEATURE_UNIT || entityID == UAC1_ENTITY_MIC_FEATURE_UNIT) {
        switch (ctrlSel) {
            case AUDIO10_FU_CTRL_MUTE:
                // Audio control mute cur parameter block consists of only one byte - we thus can send it right away
                // There does not exist a range parameter block for mute
                TU_LOG2("    Get Mute of entity: %u\r\n", entityID);
                return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &mute[index], 1);

            case AUDIO10_FU_CTRL_VOLUME:
                switch (p_request->bRequest) {
                    case AUDIO10_CS_REQ_GET_CUR:
                        TU_LOG2("    Get Volume of entity: %u\r\n", entityID); {
                            // Report the last accepted value, including while
                            // locked; a read must not change the held volume.
                            int16_t vol = volume[index] * 256; // convert to 1/256 dB units
                            return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &vol, sizeof(vol));
                        }

                    case AUDIO10_CS_REQ_GET_MIN:
                        TU_LOG2("    Get Volume min of entity: %u\r\n", entityID); {
                            uint8_t min[2];
                            if (entityID == UAC1_ENTITY_SPK_FEATURE_UNIT) {
                                min[0] = 0x00;
                                min[1] = 0x9c;
                            }else {
                                min[0] = 0x00;
                                min[1] = 0x00;
                            }
                            return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &min, sizeof(min));
                        }

                    case AUDIO10_CS_REQ_GET_MAX:
                        TU_LOG2("    Get Volume max of entity: %u\r\n", entityID); {
                            uint8_t max[2];
                            if (entityID == UAC1_ENTITY_SPK_FEATURE_UNIT) {
                                max[0] = 0x00;
                                max[1] = 0x00;
                            }else {
                                max[0] = 0x00;
                                max[1] = 0x30;
                            }
                            return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &max, sizeof(max));
                        }

                    case AUDIO10_CS_REQ_GET_RES:
                        TU_LOG2("    Get Volume res of entity: %u\r\n", entityID); {
                            uint8_t res[2];
                            if (entityID == UAC1_ENTITY_SPK_FEATURE_UNIT) {
                                res[0] = 0x00;
                                res[1] = 0x01;
                            }else {
                                res[0] = 0x7a;
                                res[1] = 0x00;
                            }
                            return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &res, sizeof(res));
                        }
                    // Unknown/Unsupported control
                    default:
                        TU_BREAKPOINT();
                        return false;
                }
                break;

            // Unknown/Unsupported control
            default:
                TU_BREAKPOINT();
                return false;
        }
    }

    return false;
}

// Invoked when audio class specific get request received for an entity
bool tud_audio_get_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request) {
    (void) rhport;

    return audio10_get_req_entity(rhport, p_request);
}

// Invoked when audio class specific set request received for an entity
bool tud_audio_set_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request, uint8_t *buf) {
    (void) rhport;

    return audio10_set_req_entity(p_request, buf);
}

void tud_hid_report_complete_cb(uint8_t instance, uint8_t const *report, uint16_t len) {
    (void) instance;
    (void) len;
}

#ifndef ENABLE_WAKE_HID

void tud_suspend_cb(bool remote_wakeup_en) {
    printf("[USB PM] invoke tud_suspend_cb\n");
    if (!get_config().enable_wake) return;   // wake off: leave the controller's BT alone on a USB suspend (see wake.cpp)
    bt_disconnect();
}

#endif
