//
// Created by awalol on 2026/3/4.
//

#include "port/port.h"
#include "tusb.h"
#include <cstdio>
#include <cstring>
#include "bt.h"
#include <queue>
#include <unordered_map>
#include <vector>
#include "btstack_event.h"
#include "gap.h"
#include "l2cap.h"
#include "utils.h"
#include "classic/sdp_server.h"
#include "config.h"
#include "state_mgr.h"
#if defined(DS5_HCI_DUMP)
#include "hci_dump.h"
#include "hci_dump_embedded_stdout.h"
#endif

#define MTU_CONTROL 672
#define MTU_INTERRUPT 672

using std::unordered_map;
using std::vector;
using std::queue;

static void hci_packet_handler(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size);

static void l2cap_packet_handler(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size);

static btstack_packet_callback_registration_t hci_event_callback_registration, l2cap_event_callback_registration;
static bd_addr_t current_device_addr;
static bool device_found = false;
static bool new_pair = false; // 只有新匹配的设备才用创建channel，自动重连走的是service

// Inquiry scheduling, on-die controllers only (ESP32-S31, BL616). Inquiry and
// page scan share one radio and inquiry wins, so a long inquiry starves the
// page scan a bonded controller's reconnect needs. This base inquires without
// end while no controller is connected, so where a pairing is stored the
// inquiry runs in short bursts with page-scan-only gaps between them instead.
// With no pairing stored there is nothing to reconnect, and the continuous
// inquiry stays, so first-time PS+Create pairing is not slowed.
#if defined(PORT_ONDIE_BT_CONTROLLER)
#define BT_INQUIRY_BURSTS 1
#else
#define BT_INQUIRY_BURSTS 0
#endif

#if BT_INQUIRY_BURSTS
// Burst length, not duty cycle, bounds how long a page train can go unheard,
// so interleaving faster beats holding a quiet window at boot. Not cut below
// two units: an inquiry must stay open long enough to collect responses, which
// arrive after a random backoff.
static constexpr uint8_t kInquiryBurstUnits = 2;      // x1.28s = 2.56s of inquiry
static constexpr uint32_t kInquiryGapMs = 1500;       // page-scan-only between bursts

static uint32_t inquiry_next_at_ms = 0;   // 0 = nothing scheduled
static bool inquiring = false;

// Set from the moment a connection is accepted or paged until Connection
// Complete resolves it. acl_handle alone is not enough -- it stays invalid for
// the whole of link setup, so the scheduler would start a burst mid-setup and
// compete with the link it just agreed to bring up.
static bool connection_pending = false;

// Whether connection_pending came from a page we accepted rather than one we
// sent. A device that just paged us plainly does not need discovering.
static bool connection_pending_incoming = false;

static void bt_schedule_inquiry(uint32_t delay_ms) {
    inquiry_next_at_ms = port::now_ms() + delay_ms;
    if (inquiry_next_at_ms == 0) inquiry_next_at_ms = 1; // 0 means "not scheduled"
}

static bool bt_has_stored_link_key() {
    btstack_link_key_iterator_t it;
    if (!gap_link_key_iterator_init(&it)) return false;
    bd_addr_t addr;
    link_key_t key;
    link_key_type_t type;
    const bool any = gap_link_key_iterator_get_next(&it, addr, key, &type);
    gap_link_key_iterator_done(&it);
    return any;
}
#else
static constexpr uint32_t kInquiryGapMs = 0;
#endif

// Start looking for a controller: on the on-die controllers, a burst after
// `gap_ms` when a pairing is stored, otherwise (and always on the Pico) the
// continuous 30-unit inquiry this firmware has always used.
static void bt_start_inquiry(uint32_t gap_ms) {
#if BT_INQUIRY_BURSTS
    if (bt_has_stored_link_key()) {
        bt_schedule_inquiry(gap_ms);
        return;
    }
    inquiry_next_at_ms = 0;
    inquiring = true;
#else
    (void) gap_ms;
#endif
    gap_inquiry_start(30);
}

#if defined(PORT_ONDIE_BT_CONTROLLER)
// The output report sequence number (main.cpp). On these targets it is one
// counter for every output report on the link and starts again at 0 on each
// link: as a plain global it kept counting across links, so a second
// connection began mid-sequence and the DualSense rejected it -- which is why
// replugging the dongle (a reboot) worked while a PS-hold power-cycle did not.
extern int reportSeqCounter;

// Lightbar handover, sent on every link. A DualSense that reconnects WITHOUT
// having rebooted (PS-hold after a fresh pairing, or the dongle resetting under a
// running pad) keeps its blue connect pulse and ignores every colour, including
// after a ResetLights pulse. DS4Windows (DualSenseDevice.cs) documents why: the
// fade-out is "scheduled after fade-in completion", and "only a fade-out can
// cancel the pulse (neither [ResetLights] nor turning this off will cancel it!)".
// So: fade-in alone, then fade-out with the host colour. The controller queues
// the fade-out behind its own fade-in, so the two go out on consecutive main-loop
// passes. The colour and player lights are the ones state_mgr holds: the
// firmware's default until the host sets its own.
static constexpr uint32_t kHandoverFallbackMs = 3000; // if no 0x31 input arrives
static constexpr uint32_t kRepaintAfterMs = 150;
static uint32_t release_lights_at_ms = 0;
// SDL's gate for the pad's own connect animation: wait for the input report's
// sensor timestamp to reach 10200000 (it is already past it on a pad that did not
// reboot, so there the handover starts on the first 0x31 input).
static constexpr uint32_t kConnectAnimationDoneTs = 10200000;
static bool release_wait_input = false;
static uint8_t release_lights_stage = 0;
// Set once the handover is done, from when the dongle's own RGB LED mirrors the
// controller's lightbar colour.
static bool lights_handed_over = false;
#endif
static hci_con_handle_t acl_handle = HCI_CON_HANDLE_INVALID;
static uint16_t hid_control_cid;
static uint16_t hid_interrupt_cid;
static bt_data_callback_t bt_data_callback = nullptr;
static bool check_dse = false;
static int8_t bt_rssi = 0;
unordered_map<uint8_t, vector<uint8_t> > feature_data;
port::Queue send_fifo;

struct send_element {
    uint8_t data[512];
    size_t len;
};

// Set when hci_create_connection is refused because no command credit is
// available, and retried as soon as one comes back. See the INQUIRY_COMPLETE
// handler for why that happens.
static bool pending_connect = false;

uint64_t inactive_time = 0; // 手柄长时间静默 (microseconds since boot)

void bt_register_data_callback(bt_data_callback_t callback) {
    bt_data_callback = callback;
}

void bt_send_packet(uint8_t *data, uint16_t len) {
    if (hid_interrupt_cid != 0) {
        l2cap_send(hid_interrupt_cid, data, len);
    }
}

void bt_send_control(uint8_t *data, uint16_t len) {
    if (hid_control_cid != 0) {
        l2cap_send(hid_control_cid, data, len);
    }
}

bool bt_disconnect() {
    if (acl_handle == HCI_CON_HANDLE_INVALID) {
        return false;
    }

    // 0x13 = remote user terminated connection
    hci_send_cmd(&hci_disconnect, acl_handle, 0x13);
    return true;
}

void bt_get_signal_strength(int8_t *rssi) {
    // gap_read_rssi() completes asynchronously, so this function can only
    // return the last cached RSSI value. Trigger a refresh afterwards so a
    // subsequent call can observe the updated value once the RSSI event arrives.
    if (rssi != nullptr) {
        *rssi = bt_rssi;
    }
    if (acl_handle != HCI_CON_HANDLE_INVALID) {
        gap_read_rssi(acl_handle);
    }
}

void bt_l2cap_init() {
    l2cap_event_callback_registration.callback = &l2cap_packet_handler;
    l2cap_add_event_handler(&l2cap_event_callback_registration);
    // 修复重连后自动断开的关键点
    sdp_init();
    l2cap_register_service(l2cap_packet_handler, PSM_HID_CONTROL, MTU_CONTROL, LEVEL_2);
    l2cap_register_service(l2cap_packet_handler, PSM_HID_INTERRUPT, MTU_INTERRUPT, LEVEL_2);

    l2cap_init();
}

int bt_init() {
    send_fifo.init(sizeof(send_element), 10);

    bt_l2cap_init();

    // SSP (Secure Simple Pairing)
    gap_ssp_set_enable(true);
    gap_secure_connections_enable(true);
    gap_ssp_set_io_capability(SSP_IO_CAPABILITY_DISPLAY_YES_NO);
    gap_ssp_set_authentication_requirement(SSP_IO_AUTHREQ_MITM_PROTECTION_NOT_REQUIRED_GENERAL_BONDING);

    gap_connectable_control(1);
    gap_discoverable_control(1);

    hci_event_callback_registration.callback = &hci_packet_handler;
    hci_add_event_handler(&hci_event_callback_registration);

    hci_power_control(HCI_POWER_ON);
    return 0;
}

/*int main() {
    stdio_init_all();

    /*while (!stdio_usb_connected()) {
        port::delay_ms(100);
    }
    printf("USB Serial connected!\n");#1#

    bt_init();

    while (1) {
        port::delay_ms(10);
    }
}*/

// hci_send_cmd() does NOT queue: if hci_can_send_command_packet_now() is false
// it logs and returns ERROR_CODE_COMMAND_DISALLOWED, dropping the command
// entirely. Callers therefore have to handle refusal themselves.
static bool bt_try_create_connection() {
    if (!hci_can_send_command_packet_now()) return false;
#if BT_INQUIRY_BURSTS
    connection_pending = true;
    connection_pending_incoming = false;
    inquiry_next_at_ms = 0;
#endif
    const uint8_t rc = hci_send_cmd(&hci_create_connection, current_device_addr,
                                    hci_usable_acl_packet_types(), 0, 0, 0, 1);
    return rc == ERROR_CODE_SUCCESS;
}

#if defined(PORT_ONDIE_BT_CONTROLLER)
// The handover reports go out as 0x31, the DualSense's plain Bluetooth output
// report -- the one main.cpp sends for the host's own reports.
static void send_state_0x31(const SetStateData &state) {
    uint8_t pkt[78]{};
    pkt[0] = 0x31;
    pkt[1] = reportSeqCounter << 4;
    reportSeqCounter = (reportSeqCounter + 1) & 0x0F;
    pkt[2] = 0x10;
    memcpy(pkt + 3, &state, sizeof(SetStateData));
    bt_write(pkt, sizeof(pkt));
}

// The host's lightbar colour and player lights, as state_mgr holds them.
static SetStateData host_lights() {
    SetStateData current{};
    state_set(reinterpret_cast<uint8_t *>(&current), sizeof(SetStateData));
    SetStateData state{};
    state.AllowLedColor = 1;
    state.LedRed = current.LedRed;
    state.LedGreen = current.LedGreen;
    state.LedBlue = current.LedBlue;
    state.AllowPlayerIndicators = 1;
    state.PlayerLight1 = current.PlayerLight1;
    state.PlayerLight2 = current.PlayerLight2;
    state.PlayerLight3 = current.PlayerLight3;
    state.PlayerLight4 = current.PlayerLight4;
    state.PlayerLight5 = current.PlayerLight5;
    state.PlayerLightFade = current.PlayerLightFade;
    return state;
}
#endif

void bt_note_host_state() {
#if defined(PORT_ONDIE_BT_CONTROLLER)
    if (!lights_handed_over) return;
    const SetStateData lights = host_lights();
    port::led_set_on_color(lights.LedRed, lights.LedGreen, lights.LedBlue);
#endif
}

// Retry work that could not be issued from an event handler. Called from the
// main loop, where BTstack has finished processing whatever it was doing and
// the command credit is actually available again -- retrying from inside the
// CommandComplete handler is too early, as the credit is restored after app
// callbacks have run.
void bt_task() {
#if defined(PORT_ONDIE_BT_CONTROLLER)
    if (release_lights_at_ms != 0 && port::now_ms() >= release_lights_at_ms) {
        release_lights_at_ms = 0;
        if (hid_interrupt_cid == 0) {
            release_wait_input = false;
            release_lights_stage = 0;
        } else if (release_lights_stage == 0) {
            // Fade-in alone: no colour, and no ResetLights (it cannot cancel the pulse).
            SetStateData state{};
            state.AllowColorLightFadeAnimation = 1;
            state.LightFadeAnimation = LightFadeAnimation::FadeIn;
            send_state_0x31(state);
            release_lights_stage = 1;
            release_lights_at_ms = port::now_ms(); // next main-loop pass
        } else if (release_lights_stage == 1) {
            // Fade-out with the host colour and player lights; the controller runs it
            // once its fade-in completes.
            SetStateData state = host_lights();
            state.AllowColorLightFadeAnimation = 1;
            state.LightFadeAnimation = LightFadeAnimation::FadeOut;
            send_state_0x31(state);
            release_lights_stage = 2;
            release_lights_at_ms = port::now_ms() + kRepaintAfterMs;
        } else {
            // Plain repaint, in case the host changed colour while the pad held the bar.
            const SetStateData state = host_lights();
            send_state_0x31(state);
            lights_handed_over = true;
            port::led_set_on_color(state.LedRed, state.LedGreen, state.LedBlue);
            printf("[%lu] [LED] lightbar handed over: %02X%02X%02X\n",
                   (unsigned long) port::now_ms(), state.LedRed, state.LedGreen, state.LedBlue);
            release_lights_stage = 0;
        }
        if (release_lights_at_ms == 0 && release_lights_stage != 0) release_lights_at_ms = 1;
    }
#endif
#if BT_INQUIRY_BURSTS
    if (inquiry_next_at_ms != 0 && port::now_ms() >= inquiry_next_at_ms) {
        inquiry_next_at_ms = 0;
        // Never inquire over a live link -- that is what made the report rate
        // collapse on reconnect, and it is why the connection-request handler
        // calls gap_inquiry_stop().
        if (acl_handle == HCI_CON_HANDLE_INVALID && !connection_pending && !inquiring) {
            // gap_inquiry_start() returns ERROR_CODE_COMMAND_DISALLOWED when
            // no command credit is available; a burst schedule that loses one
            // start would stop looking entirely.
            if (gap_inquiry_start(kInquiryBurstUnits) == ERROR_CODE_SUCCESS) {
                inquiring = true;
            } else {
                bt_schedule_inquiry(250);
            }
        }
    }
#endif

    if (!pending_connect) return;
    if (bt_try_create_connection()) {
        printf("[HCI] Deferred connect sent\n");
        pending_connect = false;
    }
}

static void hci_packet_handler(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size) {
    (void) channel;

    const uint8_t event_type = hci_event_packet_get_type(packet);

    switch (event_type) {
        case BTSTACK_EVENT_STATE: {
            const uint8_t state = btstack_event_state_get_state(packet);
            printf("[BT] State: %u\n", state);
            if (state == HCI_STATE_WORKING) {
#if defined(PORT_ONDIE_BT_CONTROLLER)
                // interval 50ms, window 11.25ms. Core Spec 5.4 Vol 2 Part B
                // 8.3.1 requires interval >= 2x window for interlaced scan.
                // Neither HCI command validates the pair, so equal values
                // return success and misconfigure the controller -- and leave
                // no slots for a forming link's LMP exchanges.
                gap_set_page_scan_activity(0x0050, 0x0012);
                gap_set_page_scan_type(PAGE_SCAN_MODE_INTERLACED);
#endif
                printf("[BT] Stack ready, start inquiry\n");
                bt_start_inquiry(0);
            }
            break;
        }
        case HCI_EVENT_INQUIRY_RESULT:
        case HCI_EVENT_INQUIRY_RESULT_WITH_RSSI:
        case HCI_EVENT_EXTENDED_INQUIRY_RESPONSE: {
            bd_addr_t addr;
            uint32_t cod;

            if (event_type == HCI_EVENT_INQUIRY_RESULT) {
                cod = hci_event_inquiry_result_get_class_of_device(packet);
                hci_event_inquiry_result_get_bd_addr(packet, addr);
            } else if (event_type == HCI_EVENT_INQUIRY_RESULT_WITH_RSSI) {
                cod = hci_event_inquiry_result_with_rssi_get_class_of_device(packet);
                hci_event_inquiry_result_with_rssi_get_bd_addr(packet, addr);
            } else {
                cod = hci_event_extended_inquiry_response_get_class_of_device(packet);
                hci_event_extended_inquiry_response_get_bd_addr(packet, addr);
            }

            // CoD 0x002508 = Gamepad (Major: Peripheral, Minor: Gamepad)
            if ((cod & 0x000F00) == 0x000500) {
                printf("[HCI] Gamepad found: %s (CoD: 0x%06x)\n", bd_addr_to_str(addr), (unsigned int) cod);
                bd_addr_copy(current_device_addr, addr);
                device_found = true;
                gap_inquiry_stop();
            }
            break;
        }

        case GAP_EVENT_INQUIRY_COMPLETE:
        case HCI_EVENT_INQUIRY_COMPLETE: {
            printf("[HCI] Inquiry complete.\n");
#if BT_INQUIRY_BURSTS
            inquiring = false;
#endif
            if (device_found) {
                printf("[HCI] Connecting to %s...\n", bd_addr_to_str(current_device_addr));
                new_pair = true;
                // A DualSense answers inquiry only in pairing mode (PS+Create),
                // and a pad in pairing mode has already discarded its old key.
                // Offering ours anyway gets AuthComplete 0x06 (PIN or Key
                // Missing) on every attempt when the pad was last paired to
                // another firmware on this same adapter. Drop the key for THIS
                // address only -- other pads' keys and the config record are
                // untouched -- so the connect goes straight to fresh pairing.
                gap_drop_link_key_for_bd_addr(current_device_addr);
                printf("[HCI] Pairing-mode pad: no stored key offered to %s\n",
                       bd_addr_to_str(current_device_addr));
                // gap_inquiry_stop() above sent HCI_INQUIRY_CANCEL, and BTstack
                // raises GAP_EVENT_INQUIRY_COMPLETE while that command is still
                // outstanding -- so there is often no command credit left here
                // and the connect would be silently discarded. Retry when a
                // credit returns.
                if (!bt_try_create_connection()) {
                    printf("[HCI] Connect deferred (no command credit)\n");
                    pending_connect = true;
                }
                break;
            }
            if (event_type == HCI_EVENT_INQUIRY_COMPLETE) {
#if BT_INQUIRY_BURSTS
                if (acl_handle != HCI_CON_HANDLE_INVALID || connection_pending) {
                    // A link is up or forming: never inquire over it.
                    gap_connectable_control(1);
                    gap_discoverable_control(1);
                    break;
                }
#endif
                printf("[HCI] Restart inquiry\n");
                bt_start_inquiry(kInquiryGapMs);
                gap_connectable_control(1);
                gap_discoverable_control(1);
            }
            break;
        }
        case HCI_EVENT_COMMAND_STATUS: {
            const uint8_t status = hci_event_command_status_get_status(packet);
            const uint16_t opcode = hci_event_command_status_get_command_opcode(packet);
            printf("[HCI] CmdStatus %s(0x%04X) status=0x%02X\n", opcode_to_str(opcode), opcode, status);
            if (opcode == HCI_OPCODE_HCI_CREATE_CONNECTION && status != ERROR_CODE_SUCCESS) {
                device_found = false;
                new_pair = false;
                printf("[HCI] Create connection rejected, restart inquiry\n");
                // gap_inquiry_start(30);
            }
            break;
        }

        case HCI_EVENT_COMMAND_COMPLETE: {
            const uint8_t status = hci_event_command_complete_get_return_parameters(packet)[0];
            const uint16_t opcode = hci_event_command_complete_get_command_opcode(packet);
            if (opcode != HCI_OPCODE_HCI_READ_RSSI) {
                printf("[HCI] CmdComplete %s(0x%04X) status=0x%02X\n", opcode_to_str(opcode), opcode, status);
            }
            if (opcode == HCI_OPCODE_HCI_READ_RSSI) {
                if (status != ERROR_CODE_SUCCESS || packet[1] < 7) {
                    printf("[HCI] RSSI complete failed status=0x%02X param_len=%u\n", status, packet[1]);
                }
            }
            break;
        }

        case HCI_EVENT_CONNECTION_COMPLETE: {
            // Whatever the outcome, the attempt is over -- do not let a stale
            // deferred connect fire again on the next command credit.
            pending_connect = false;
#if BT_INQUIRY_BURSTS
            connection_pending = false;
#endif
            const uint8_t status = hci_event_connection_complete_get_status(packet);
            if (status == 0) {
                const hci_con_handle_t handle = hci_event_connection_complete_get_connection_handle(packet);
                acl_handle = handle;
                bt_rssi = 0;
#if BT_INQUIRY_BURSTS
                inquiry_next_at_ms = 0; // do not inquire over a live link
#endif
                hci_event_connection_complete_get_bd_addr(packet, current_device_addr);
                printf("[HCI] ACL connected handle=0x%04X\n", handle);
#if defined(DS5_HCI_DUMP)
                // Diagnostic build only. Enabled here rather than at startup so
                // the trace begins at the interesting part -- SSP and the L2CAP
                // signalling -- instead of burying it under boot and inquiry.
                hci_dump_init(hci_dump_embedded_stdout_get_instance());
#endif
                printf("[HCI] Request authentication on handle=0x%04X\n", handle);
                hci_send_cmd(&hci_authentication_requested, handle);
            } else {
                device_found = false;
                new_pair = false;
                bd_addr_t fail_addr;
                hci_event_connection_complete_get_bd_addr(packet, fail_addr);
                printf("[%lu] [HCI] ACL connect failed status=0x%02X addr=%s, restart inquiry\n",
                       (unsigned long) port::now_ms(), status, bd_addr_to_str(fail_addr));
                if (status == 0x0B) {
                    // ACL Connection Already Exists. Seen after the controller
                    // asserted mid-pairing: one side still believes a link is
                    // up. Resetting the controller clears our half; the
                    // DualSense may need its own reset button.
                    printf("[HCI] (link already exists -- reset the controller if this repeats)\n");
                }
#if BT_INQUIRY_BURSTS
                // The remote paged us and the attempt failed, so it is nearby
                // and still trying. Inquiry cannot find something already
                // knocking, and takes the radio from the page scan that would
                // hear the next knock.
                if (connection_pending_incoming) {
                    connection_pending_incoming = false;
                    printf("[HCI] Incoming attempt failed; page scanning rather than inquiring\n");
                    bt_start_inquiry(kInquiryGapMs);
                    break;
                }
#endif
                // Go back to inquiry instead of sitting idle. Without this a
                // single failed connect leaves the dongle dead until a power
                // cycle, which is what made this look like a hang.
                bt_start_inquiry(kInquiryGapMs);
            }
            break;
        }

        case HCI_EVENT_LINK_KEY_REQUEST: {
            bd_addr_t addr;
            hci_event_link_key_request_get_bd_addr(packet, addr);
            link_key_t link_key;
            link_key_type_t link_key_type;
            bool link = gap_get_link_key_for_bd_addr(addr, link_key, &link_key_type);
            if (link) {
                printf("[HCI] Link key: ");
                for (int i = 0; i < sizeof(link_key_t); i++) {
                    printf("%02X", link_key[i]);
                }
                printf("\n");
            }
            if (link) {
                printf("[HCI] Link key request from %s, reply stored key type=%u\n", bd_addr_to_str(addr),
                       (unsigned int) link_key_type);
#if defined(PORT_ONDIE_BT_CONTROLLER)
                // As in the no-key branch below: BTstack answers link key
                // requests itself (hci.c, AUTH_FLAG_HANDLE_LINK_KEY_REQUEST),
                // reading the same TLV database this printf just read, so the
                // key is identical and ours is purely a duplicate.
                break;
#endif
                hci_send_cmd(&hci_link_key_request_reply, addr, link_key);
            } else {
                printf("[HCI] Link key request from %s, no key, force re-pair\n", bd_addr_to_str(addr));
#if defined(PORT_ONDIE_BT_CONTROLLER)
                // Deliberately do NOT reply: BTstack already sends the negative
                // reply (hci.c, hci_link_key_request_negative_reply). Replying
                // again puts two responses on the wire for one request, the
                // second rejected with 0x0C Command Disallowed.
                break;
#endif
                hci_send_cmd(&hci_link_key_request_negative_reply, addr);
            }
            break;
        }

        case HCI_EVENT_USER_CONFIRMATION_REQUEST: {
            bd_addr_t addr;
            hci_event_user_confirmation_request_get_bd_addr(packet, addr);
            printf("[%lu] [HCI] User confirmation request from %s, accept\n",
                   (unsigned long) port::now_ms(), bd_addr_to_str(addr));
#if defined(PORT_ONDIE_BT_CONTROLLER)
            // Same duplicate-response hazard as the link key request above, and
            // the one that crashed the ESP32-S31 controller (assert in
            // olm_lmp_ssp.c:1820). BTstack auto-accepts user confirmation
            // (hci_stack->ssp_auto_accept) and replies from hci_run(); ours put a
            // second reply on the wire, arriving after the SSP state machine had
            // moved on.
            break;
#endif
            hci_send_cmd(&hci_user_confirmation_request_reply, addr);
            break;
        }

        case HCI_EVENT_PIN_CODE_REQUEST: {
            bd_addr_t addr;
            hci_event_pin_code_request_get_bd_addr(packet, addr);
            printf("[HCI] Legacy pin request from %s, reply 0000\n", bd_addr_to_str(addr));
            gap_pin_code_response(addr, "0000");
            break;
        }

        case HCI_EVENT_AUTHENTICATION_COMPLETE: {
            const uint8_t status = hci_event_authentication_complete_get_status(packet);
            const hci_con_handle_t handle = hci_event_authentication_complete_get_connection_handle(packet);
            printf("[HCI] Authentication complete handle=0x%04X status=0x%02X\n", handle, status);
            if (status != ERROR_CODE_SUCCESS) {
                printf("[HCI] Authentication failed, drop stored key for %s\n", bd_addr_to_str(current_device_addr));
                gap_drop_link_key_for_bd_addr(current_device_addr);
                // gap_inquiry_start(30);
            } else {
#if defined(PORT_ONDIE_BT_CONTROLLER)
                // BTstack requests encryption itself from hci_run() once
                // authentication completes (BONDING_SEND_ENCRYPTION_REQUEST), so
                // ours is a duplicate -- observed on the wire 1ms later, answered
                // 0x0C Command Disallowed.
                (void) handle;
#else
                hci_send_cmd(&hci_set_connection_encryption, handle, 1);
#endif
            }
            break;
        }

        // 0x59 is the Bluetooth 5.4 v2 form of this event, which adds a key
        // size field. The ESP32-S31 controller emits ONLY v2; CYW43439 on the
        // Pico emits only v1, so matching just v1 silently skipped this whole
        // branch on ESP32 and the HID channels never opened. The first three
        // fields are identical in both, so the v1 getters read v2 correctly.
        case HCI_EVENT_ENCRYPTION_CHANGE_V2:
        case HCI_EVENT_ENCRYPTION_CHANGE: {
            const uint8_t status = hci_event_encryption_change_get_status(packet);
            const hci_con_handle_t handle = hci_event_encryption_change_get_connection_handle(packet);
            const uint8_t enabled = hci_event_encryption_change_get_encryption_enabled(packet);
            printf("[HCI] Encryption change handle=0x%04X status=0x%02X enabled=%u\n", handle, status, enabled);
            if (status == ERROR_CODE_SUCCESS && enabled) {
                printf("[L2CAP] Open HID channels\n");
                if (new_pair) {
                    if (hid_control_cid == 0) {
                        l2cap_create_channel(l2cap_packet_handler, current_device_addr, PSM_HID_CONTROL, MTU_CONTROL,
                                             &hid_control_cid);
                    } else if (hid_interrupt_cid == 0) {
                        l2cap_create_channel(l2cap_packet_handler, current_device_addr, PSM_HID_INTERRUPT,
                                             MTU_INTERRUPT,
                                             &hid_interrupt_cid);
                    }
                }
            }
            break;
        }

        case HCI_EVENT_CONNECTION_REQUEST: {
            bd_addr_t addr;
            hci_event_connection_request_get_bd_addr(packet, addr);
            const uint32_t cod = hci_event_connection_request_get_class_of_device(packet);
            printf("[HCI] Incoming ACL request from %s cod=0x%06x\n", bd_addr_to_str(addr), (unsigned int) cod);
            if ((cod & 0x000F00) == 0x000500) {
                bd_addr_copy(current_device_addr, addr);
                gap_inquiry_stop();
#if BT_INQUIRY_BURSTS
                connection_pending = true;
                connection_pending_incoming = true;
                inquiry_next_at_ms = 0; // drop any burst already scheduled
#endif
#if defined(PORT_ONDIE_BT_CONTROLLER)
                // Left to BTstack, which accepts from hci_run() with the same
                // "remain slave" policy. Accepting here put a second
                // Accept_Connection_Request ahead of gap_inquiry_stop()'s
                // deferred Inquiry_Cancel, asking the controller to accept
                // while still inquiring.
#else
                hci_send_cmd(&hci_accept_connection_request, addr, 0x01);
#endif
            }
            break;
        }

        case HCI_EVENT_DISCONNECTION_COMPLETE: {
#if !ENABLE_SERIAL
            tud_disconnect();
#endif
            gap_connectable_control(1);
            gap_discoverable_control(1);
            const uint8_t reason = hci_event_disconnection_complete_get_reason(packet);
            device_found = false;
            new_pair = false;
            acl_handle = HCI_CON_HANDLE_INVALID;
            bt_rssi = 0;
            hid_control_cid = 0;
            hid_interrupt_cid = 0;
            feature_data.clear();
#if defined(PORT_ONDIE_BT_CONTROLLER)
            release_lights_at_ms = 0;
            release_wait_input = false;
            release_lights_stage = 0;
            lights_handed_over = false;
            port::led_reset_on_color();
#endif
            port::led_set(false);
            printf("[HCI] Disconnected reason=0x%02X, start inquiry\n", reason);
            // On the on-die controllers with a pairing stored, page scan first:
            // the pad that just left is the likeliest to come back by paging.
            bt_start_inquiry(kInquiryGapMs);
            break;
        }

        case GAP_EVENT_RSSI_MEASUREMENT: {
            const hci_con_handle_t handle = gap_event_rssi_measurement_get_con_handle(packet);
            if (handle == acl_handle) {
                bt_rssi = static_cast<int8_t>(gap_event_rssi_measurement_get_rssi(packet));
            }
            break;
        }
    }
}

static void l2cap_packet_handler(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size) {
    (void) channel;

    if (packet_type == L2CAP_DATA_PACKET) {
        if (channel == hid_interrupt_cid) {
            // printf("[L2CAP] HID Interrupt data len=%u\n", size);
            // printf_hexdump(packet, size);
#if defined(PORT_ONDIE_BT_CONTROLLER)
            if (release_wait_input && size >= 34 && packet[1] == 0x31) {
                const uint32_t ts = packet[30] | packet[31] << 8 | packet[32] << 16 |
                                    static_cast<uint32_t>(packet[33]) << 24;
                if (ts >= kConnectAnimationDoneTs) {
                    release_wait_input = false;
                    if (release_lights_stage == 0 && release_lights_at_ms != 0) {
                        release_lights_at_ms = port::now_ms();
                        if (release_lights_at_ms == 0) release_lights_at_ms = 1;
                    }
                }
            }
#endif
            bt_data_callback(INTERRUPT, packet, size);

            // 静默检测
            if (get_config().disable_inactive_disconnect) {
                return;
            }
            if (packet[3] < 120 || packet[3] > 140 ||
                packet[4] < 120 || packet[4] > 140 ||
                packet[5] < 120 || packet[5] > 140 ||
                packet[6] < 120 || packet[6] > 140 ||
                packet[7] > 0 || packet[8] > 0 ||
                packet[10] != 0x08 || packet[11] != 0x00 ||
                packet[12] != 0x00) {
                inactive_time = port::now_us();
            } else if (static_cast<int64_t>(port::now_us() - inactive_time) >
                       static_cast<int64_t>(get_config().inactive_time) * 60 * 1000 * 1000) {
                printf("disconnect when inactive\n");
                inactive_time = port::now_us();
                bt_disconnect();
            }
        } else if (channel == hid_control_cid) {
            if (check_dse) {
                if (packet[0] == 0xA3 && packet[1] == 0x70) {
                    printf("Connected DSE Controller\n");
                    check_dse = false;
                    is_dse = true;
#if !ENABLE_SERIAL
                    tud_connect();
#endif
                } else if (packet[0] == 0x02) {
                    printf("Connected DS5 Controller\n");
                    check_dse = false;
                    is_dse = false;
#if !ENABLE_SERIAL
                    tud_connect();
#endif
                }
            }
            if (packet[0] == 0xA3) {
                uint8_t report_id = packet[1];
                feature_data[report_id].assign(packet + 1, packet + size);
#if ENABLE_VERBOSE
                printf("[L2CAP] Stored Feature Report 0x%02X, len=%u\n", report_id, size - 1);
#endif
            }
#if ENABLE_VERBOSE
            printf("[L2CAP] HID Control data len=%u\n", size);
            printf_hexdump(packet, size);
#endif
            bt_data_callback(CONTROL, packet, size);
        } else {
            printf("[L2CAP] Data on unknown channel 0x%04X (Interrupt: 0x%04X, Control: 0x%04X)\n",
                   channel, hid_interrupt_cid, hid_control_cid);
        }
        return;
    }

    const uint8_t event_type = hci_event_packet_get_type(packet);
    switch (event_type) {
        case L2CAP_EVENT_CHANNEL_OPENED: {
            const uint8_t status = l2cap_event_channel_opened_get_status(packet);
            const uint16_t local_cid = l2cap_event_channel_opened_get_local_cid(packet);
            if (status == 0) {
                const uint16_t psm = l2cap_event_channel_opened_get_psm(packet);
                if (psm == PSM_HID_CONTROL) {
                    printf("[L2CAP] HID Control opened cid=0x%04X\n", local_cid);
                    hid_control_cid = local_cid;

                    const auto mtu = l2cap_get_remote_mtu_for_local_cid(hid_control_cid);
                    printf("[L2CAP] Remote Control MTU: %d\n",mtu);
                } else if (psm == PSM_HID_INTERRUPT) {
                    printf("[L2CAP] HID Interrupt opened cid=0x%04X\n", local_cid);
                    hid_interrupt_cid = local_cid;

                    if (!get_config().disable_pico_led) {
                        port::led_set(true);
                    }
                    inactive_time = port::now_us();

                    printf("Init DualSense\n");

#if defined(PORT_ONDIE_BT_CONTROLLER)
                    reportSeqCounter = 0; // per link, see its declaration above
#endif
                    init_feature();
                    // 初始化手柄状态
                    uint8_t report32[142]{};
                    report32[0] = 0x32;
#if defined(PORT_ONDIE_BT_CONTROLLER)
                    // Byte 1 carries the report sequence number, shared with every
                    // other output report on the link, so take the next one rather
                    // than a constant.
                    report32[1] = reportSeqCounter << 4;
                    reportSeqCounter = (reportSeqCounter + 1) & 0x0F;
#else
                    report32[1] = 0x10; // reportSeqCounter
#endif
                    report32[2] = 0x10 | 0 << 6 | 1 << 7;
                    report32[3] = 0x3f; // 63 bytes
                    state_set(report32 + 4,sizeof(SetStateData));
#if defined(PORT_ONDIE_BT_CONTROLLER)
                    {
                        // The lights go out with the handover below instead, so
                        // this report keeps only the rest of the state (rumble,
                        // audio control, triggers, mute light).
                        SetStateData init_state{};
                        memcpy(&init_state, report32 + 4, sizeof(init_state));
                        init_state.AllowLedColor = 0;
                        init_state.AllowPlayerIndicators = 0;
                        init_state.AllowColorLightFadeAnimation = 0;
                        init_state.AllowLightBrightnessChange = 0;
                        memcpy(report32 + 4, &init_state, sizeof(init_state));
                    }
#endif
                    bt_write(report32, sizeof(report32));
#if defined(PORT_ONDIE_BT_CONTROLLER)
                    // Lightbar handover (see kHandoverFallbackMs). Starts on the first
                    // 0x31 input past SDL's timestamp gate, or after the fallback.
                    release_lights_stage = 0;
                    lights_handed_over = false;
                    release_wait_input = true;
                    release_lights_at_ms = port::now_ms() + kHandoverFallbackMs;
                    if (release_lights_at_ms == 0) release_lights_at_ms = 1;
#endif

                    const auto mtu = l2cap_get_remote_mtu_for_local_cid(hid_interrupt_cid);
                    printf("[L2CAP] Remote Interrupt MTU: %d\n",mtu);

                    gap_connectable_control(false);
                    gap_discoverable_control(false);
                    // tud_connect();
                } else {
                    printf("[L2CAP] Unknown Channel psm: 0x%02X", psm);
                }

                /*if (hid_control_cid != 0 && hid_interrupt_cid != 0) {
                    printf("[L2CAP] HID channels ready, request CAN_SEND_NOW for SET_PROTOCOL\n");
                    l2cap_request_can_send_now_event(hid_control_cid);
                }*/
            } else {
                const uint16_t psm = l2cap_event_channel_opened_get_psm(packet);
                hid_control_cid = 0;
                hid_interrupt_cid = 0;
                device_found = false;
                printf("[L2CAP] Open failed psm=0x%04X status=0x%02X\n", psm, status);
                bt_disconnect();
            }
            break;
        }

        case L2CAP_EVENT_INCOMING_CONNECTION: {
            const uint16_t local_cid = l2cap_event_incoming_connection_get_local_cid(packet);
            const uint16_t psm = l2cap_event_incoming_connection_get_psm(packet);
            printf("[L2CAP] Incoming connection psm=0x%04X cid=0x%04X\n", psm, local_cid);
            l2cap_accept_connection(local_cid);
            break;
        }

        case L2CAP_EVENT_CHANNEL_CLOSED: {
            const uint16_t local_cid = l2cap_event_channel_closed_get_local_cid(packet);
            if (local_cid == hid_control_cid) {
                hid_control_cid = 0;
                printf("[L2CAP] HID Control closed cid=0x%04X\n", local_cid);
            } else if (local_cid == hid_interrupt_cid) {
                hid_interrupt_cid = 0;
                printf("[L2CAP] HID Interrupt closed cid=0x%04X\n", local_cid);
            } else {
                printf("[L2CAP] Channel closed cid=0x%04X\n", local_cid);
            }
            if (hid_control_cid == 0 && hid_interrupt_cid == 0) {
                bt_disconnect();
            }
            break;
        }

        case L2CAP_EVENT_CAN_SEND_NOW: {
            // printf("[L2CAP] L2CAP_EVENT_CAN_SEND_NOW\n");

            send_element send_packet{};
            if (send_fifo.try_remove(&send_packet)) {
                const uint8_t status = l2cap_send(hid_interrupt_cid, send_packet.data, send_packet.len);
                if (status != 0) {
                    printf("[L2CAP] L2CAP Send Error, Status: 0x%02X\n", status);
                }
            }
            if (!send_fifo.is_empty()) {
                l2cap_request_can_send_now_event(hid_interrupt_cid);
            }
            break;
        }
    }
}

void bt_write(const uint8_t *data, const uint16_t len) {
    if (hid_interrupt_cid == 0) return;
    static send_element packet{};
    memset(packet.data, 0, 512);
    packet.len = len + 1;
    packet.data[0] = 0xA2;
    memcpy(packet.data + 1, data, len);
    fill_output_report_checksum(packet.data + 1, len);

    if (!send_fifo.try_add(&packet)) {
        printf("[L2CAP bt_write] Error: Failed to add packet to send FIFO\n");
        return;
    }
    if (send_fifo.level() == 1) {
        l2cap_request_can_send_now_event(hid_interrupt_cid);
    }
}

#if defined(PORT_ONDIE_BT_CONTROLLER)
// l2cap_send() returns BUFFERS_FULL when the controller has no free ACL buffer,
// and init_feature() sends its requests back to back. The on-die controllers
// have fewer buffers than the CYW43439, so requests were lost, 0x20 among
// them, and the USB device never connected. Retry while pumping the stack,
// as DS5Dongle's later control_send_wait() does; the send stays synchronous,
// so the order of the requests is kept.
static void control_send(uint8_t *data, uint16_t len) {
    if (hid_control_cid == 0) return;
    const uint32_t start_ms = port::now_ms();
    do {
        if (l2cap_can_send_packet_now(hid_control_cid) &&
            l2cap_send(hid_control_cid, data, len) == 0) {
            return;
        }
        port::bt_transport_poll();
        port::spin_hint();
    } while (port::now_ms() - start_ms < 100);
    printf("[L2CAP] HID control send of report 0x%02X failed\n", len > 1 ? data[1] : 0);
}
#else
static void control_send(uint8_t *data, uint16_t len) {
    l2cap_send(hid_control_cid, data, len);
}
#endif

vector<uint8_t> get_feature_data(uint8_t reportId, uint16_t len) {
    // 若为0x81则会请求新内容，其他若有旧数据则不进行请求
    auto ret = vector<uint8_t>{};
    if (feature_data.contains(reportId)) {
        ret = feature_data[reportId];
    }
    if (!feature_data.contains(reportId) ||
        // Get Test Command Result
        reportId == 0x81 ||
        // DSE: Set Profile Save?
        reportId == 0x63 ||
        reportId == 0x65 ||
        reportId == 0x64
    ) {
        if (hid_control_cid != 0) {
            uint8_t get_feature[] = {0x43, reportId};
            control_send(get_feature, sizeof(get_feature));
#if ENABLE_VERBOSE
            printf("[L2CAP] Requesting Get Feature Report 0x%02X\n", reportId);
#endif
        }
    }
    return ret;
}

void set_feature_data(uint8_t reportId, uint8_t *data, uint16_t len) {
    if (hid_control_cid != 0) {
        uint8_t get_feature[len + 2];
        get_feature[0] = 0x53;
        get_feature[1] = reportId;
        memcpy(get_feature + 2, data, len);
        fill_feature_report_checksum(get_feature + 1, len + 1);
        control_send(get_feature, len + 2);
#if ENABLE_VERBOSE
        printf("[L2CAP] Requesting Set Feature Report 0x%02X\n", reportId);
        printf_hexdump(get_feature, len + 2);
#endif
    }
}

void init_feature() {
    get_feature_data(0x09, 20);
    get_feature_data(0x20, 64);
    get_feature_data(0x22, 64);
    get_feature_data(0x05, 41);
    // DSE
    // check DSE by request 0x70 feature report. DSE return DEFAULT
    // If len == 1, it's DS5
    check_dse = true;
    get_feature_data(0x70, 64);
}
