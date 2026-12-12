// Host check of the USB descriptors as the two ports serve them on the v0.7.2
// base. Driven by tests/test_usb_layout.py, which builds this file with
// src/usb_descriptors.cpp (the port include swapped for the stub below) and,
// for the BL616 layout, src/port/bl616/usb_hid_bl616.cpp.
//
//   USB_LAYOUT_HS     usb_descriptors.cpp built for high speed (the Alef):
//                     checks the bInterval encoding and the device qualifier.
//   USB_LAYOUT_BL616  full speed plus the BL616 wrappers: checks that the
//                     wake / Game Bar keyboard becomes a collection inside the
//                     DualSense HID interface, and that its reports are routed
//                     there.
// Without either: full speed, bInterval values as the Pico build has them.

#include <cstdio>
#include <cstring>
#include <vector>

#include "tusb.h"
#include "config.h"

static int g_failures = 0;
#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) {                                                           \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);          \
            ++g_failures;                                                        \
        }                                                                        \
    } while (0)

// ---- stubs for what usb_descriptors.cpp links against

static Config_body g_cfg{};
Config_body &get_config() { return g_cfg; }
bool is_dse = false;
namespace port {
size_t usb_get_serial(uint16_t *, size_t) { return 0; }
}
extern "C" bool tud_control_xfer(uint8_t, tusb_control_request_t const *, void *, uint16_t) { return true; }

// ---- helpers

static uint16_t total_length(const uint8_t *cfg) { return static_cast<uint16_t>(cfg[2] | (cfg[3] << 8)); }

// Walks a configuration descriptor; fails if the descriptors do not add up to
// wTotalLength exactly.
static std::vector<const uint8_t *> walk(const uint8_t *cfg) {
    std::vector<const uint8_t *> out;
    const uint16_t total = total_length(cfg);
    uint16_t i = 0;
    while (i < total) {
        if (cfg[i] == 0) break;
        out.push_back(cfg + i);
        i = static_cast<uint16_t>(i + cfg[i]);
    }
    CHECK(i == total);
    return out;
}

static int endpoint_interval(const uint8_t *cfg, uint8_t ep) {
    for (const uint8_t *d : walk(cfg)) {
        if (d[1] == TUSB_DESC_ENDPOINT && d[2] == ep) return d[6];
    }
    return -1;
}

static int count_interfaces(const uint8_t *cfg, uint8_t number) {
    int n = 0;
    for (const uint8_t *d : walk(cfg)) {
        if (d[1] == TUSB_DESC_INTERFACE && d[2] == number) ++n;
    }
    return n;
}

// The HID class descriptor's report-descriptor length for an interface.
static int hid_report_length(const uint8_t *cfg, uint8_t itf) {
    int current = -1;
    for (const uint8_t *d : walk(cfg)) {
        if (d[1] == TUSB_DESC_INTERFACE) current = d[2];
        if (d[1] == HID_DESC_TYPE_HID && current == itf) return d[7] | (d[8] << 8);
    }
    return -1;
}

static void set_mode(uint8_t controller_mode, uint8_t polling, bool wake, bool shortcut) {
    g_cfg = Config_body{};
    g_cfg.controller_mode = controller_mode; // 0: DS5, 1: DS Edge
    g_cfg.polling_rate_mode = polling;
    g_cfg.enable_wake = wake ? 1 : 0;
    g_cfg.ps_shortcut_enabled = shortcut ? 1 : 0;
}

#if defined(USB_LAYOUT_BL616)

extern "C" {
// --wrap redirects this file's own references too, so the shared callbacks
// are reached by their __real_ names here.
uint8_t const *__real_tud_descriptor_configuration_cb(uint8_t index);
uint8_t const *__real_tud_hid_descriptor_report_cb(uint8_t instance);
uint8_t const *__wrap_tud_descriptor_configuration_cb(uint8_t index);
uint8_t const *__wrap_tud_hid_descriptor_report_cb(uint8_t instance);
bool __wrap_tud_hid_n_ready(uint8_t instance);
bool __wrap_tud_hid_n_report(uint8_t instance, uint8_t report_id, void const *report, uint16_t len);
bool __wrap_tud_hid_n_keyboard_report(uint8_t instance, uint8_t report_id, uint8_t modifier,
                                      const uint8_t keycode[6]);
uint16_t __wrap_tud_hid_get_report_cb(uint8_t instance, uint8_t report_id, hid_report_type_t report_type,
                                      uint8_t *buffer, uint16_t reqlen);

// TinyUSB's side of the wrapped calls (reached as __real_*), recording what
// the wrappers pass on.
struct ReportCall {
    uint8_t instance, report_id;
    std::vector<uint8_t> data;
};
static std::vector<ReportCall> g_reports;
static int g_keyboard_report_calls = 0;
static int g_get_report_forwarded = 0;

bool tud_hid_n_ready(uint8_t instance) { return instance == 0; }
bool tud_hid_n_report(uint8_t instance, uint8_t report_id, void const *report, uint16_t len) {
    const auto *p = static_cast<const uint8_t *>(report);
    g_reports.push_back({instance, report_id, std::vector<uint8_t>(p, p + len)});
    return true;
}
bool tud_hid_n_keyboard_report(uint8_t, uint8_t, uint8_t, const uint8_t[6]) {
    ++g_keyboard_report_calls;
    return true;
}
}

// The shared tud_hid_get_report_cb lives in main.cpp, not built here.
uint16_t tud_hid_get_report_cb(uint8_t, uint8_t, hid_report_type_t, uint8_t *, uint16_t) {
    ++g_get_report_forwarded;
    return 0;
}

static void check_bl616(uint8_t controller_mode, bool wake, bool shortcut) {
    set_mode(controller_mode, 2, wake, shortcut);
    const bool keyboard = wake || shortcut;
    const uint16_t ds_len = controller_mode == 1 ? 437 : 321;

    const uint8_t *shared = __real_tud_descriptor_configuration_cb(0);
    const uint16_t shared_total = total_length(shared);
    CHECK(shared[4] == (keyboard ? 5 : 4));
    CHECK(count_interfaces(shared, 4) == (keyboard ? 1 : 0));

    const uint8_t *cfg = __wrap_tud_descriptor_configuration_cb(0);
    CHECK(cfg[4] == 4);
    CHECK(count_interfaces(cfg, 4) == 0);
    CHECK(endpoint_interval(cfg, 0x87) == -1);
    // The keyboard interface, its HID descriptor and its endpoint go.
    CHECK(total_length(cfg) == shared_total - (keyboard ? 9 + 9 + 7 : 0));
    // Endpoints 0x01, 0x82, 0x03 and 0x84 stay, at their full-speed intervals.
    CHECK(endpoint_interval(cfg, 0x01) == 1);
    CHECK(endpoint_interval(cfg, 0x82) == 1);
    CHECK(endpoint_interval(cfg, 0x03) == 1);
    CHECK(endpoint_interval(cfg, 0x84) == 1);

    // Keyboard collection: v0.7.2's desc_hid_report_kbd with Report ID 0x40
    // after its Collection item.
    const uint8_t *kbd = __real_tud_hid_descriptor_report_cb(1);
    std::vector<uint8_t> expected_kbd(kbd, kbd + 6);
    expected_kbd.push_back(0x85);
    expected_kbd.push_back(0x40);
    expected_kbd.insert(expected_kbd.end(), kbd + 6, kbd + 45);
    CHECK(kbd[4] == 0xA1 && kbd[5] == 0x01);

    const int advertised = hid_report_length(cfg, 3);
    CHECK(advertised == ds_len + (keyboard ? static_cast<int>(expected_kbd.size()) : 0));

    const uint8_t *ds = __real_tud_hid_descriptor_report_cb(0);
    const uint8_t *combined = __wrap_tud_hid_descriptor_report_cb(0);
    CHECK(std::memcmp(combined, ds, ds_len) == 0);
    if (keyboard) {
        CHECK(std::memcmp(combined + ds_len, expected_kbd.data(), expected_kbd.size()) == 0);
    }

    // Reports for the keyboard (instance 1, as wake.cpp and ps_shortcut.cpp send
    // them) go out on the DualSense interface with ID 0x40, or not at all.
    g_reports.clear();
    g_keyboard_report_calls = 0;
    CHECK(__wrap_tud_hid_n_ready(1) == keyboard);
    const uint8_t rpt[8] = {0x08, 0, 0x05, 0, 0, 0, 0, 0};
    CHECK(__wrap_tud_hid_n_report(1, 0, rpt, sizeof(rpt)) == keyboard);
    const uint8_t keys[6] = {0x05, 0, 0, 0, 0, 0};
    CHECK(__wrap_tud_hid_n_keyboard_report(1, 0, KEYBOARD_MODIFIER_LEFTGUI, keys) == keyboard);
    CHECK(g_keyboard_report_calls == 0);
    if (keyboard) {
        CHECK(g_reports.size() == 2);
        if (g_reports.size() == 2) {
            CHECK(g_reports[0].instance == 0 && g_reports[0].report_id == 0x40);
            CHECK(g_reports[0].data == std::vector<uint8_t>(rpt, rpt + 8));
            const std::vector<uint8_t> kb = {KEYBOARD_MODIFIER_LEFTGUI, 0, 0x05, 0, 0, 0, 0, 0};
            CHECK(g_reports[1].instance == 0 && g_reports[1].report_id == 0x40);
            CHECK(g_reports[1].data == kb);
        }
    } else {
        CHECK(g_reports.empty());
    }
    // The DualSense's own input report passes through unchanged.
    g_reports.clear();
    const uint8_t input[63] = {0x80};
    CHECK(__wrap_tud_hid_n_report(0, 0x01, input, sizeof(input)));
    CHECK(g_reports.size() == 1 && g_reports[0].instance == 0 && g_reports[0].report_id == 0x01);

    // GET_REPORT for the keyboard's ID is answered here; anything else is the
    // shared callback's.
    uint8_t buf[64];
    std::memset(buf, 0xAA, sizeof(buf));
    g_get_report_forwarded = 0;
    CHECK(__wrap_tud_hid_get_report_cb(0, 0x40, HID_REPORT_TYPE_INPUT, buf, sizeof(buf)) == 8);
    CHECK(buf[0] == 0 && buf[7] == 0 && buf[8] == 0xAA);
    CHECK(g_get_report_forwarded == 0);
    __wrap_tud_hid_get_report_cb(0, 0x05, HID_REPORT_TYPE_FEATURE, buf, sizeof(buf));
    CHECK(g_get_report_forwarded == 1);
}

int main() {
    for (uint8_t mode : {0, 1}) {
        check_bl616(mode, false, false);
        check_bl616(mode, false, true);
        check_bl616(mode, true, false);
        check_bl616(mode, true, true);
    }
    if (g_failures == 0) std::printf("OK: BL616 USB layout\n");
    return g_failures == 0 ? 0 : 1;
}

#else // the shared descriptors alone, full or high speed

uint16_t tud_hid_get_report_cb(uint8_t, uint8_t, hid_report_type_t, uint8_t *, uint16_t) { return 0; }

#if defined(USB_LAYOUT_HS)
// Periods in ms -> high-speed bInterval: 2^(b-1) microframes, rounded down.
static constexpr int kInterval1 = 4, kInterval2 = 5, kInterval4 = 6, kInterval10 = 7;
#else
static constexpr int kInterval1 = 1, kInterval2 = 2, kInterval4 = 4, kInterval10 = 10;
#endif

int main() {
    const int per_mode[3] = {kInterval4, kInterval2, kInterval1};
    for (uint8_t polling = 0; polling < 3; polling++) {
        set_mode(0, polling, true, true);
        const uint8_t *cfg = tud_descriptor_configuration_cb(0);
        walk(cfg);
        CHECK(endpoint_interval(cfg, 0x01) == kInterval1);
        CHECK(endpoint_interval(cfg, 0x82) == kInterval1);
        CHECK(endpoint_interval(cfg, 0x84) == per_mode[polling]);
        CHECK(endpoint_interval(cfg, 0x03) == per_mode[polling]);
        CHECK(endpoint_interval(cfg, 0x87) == kInterval10);
    }
#if defined(USB_LAYOUT_HS)
    for (bool wake : {false, true}) {
        set_mode(0, 2, wake, false);
        const auto *dev = reinterpret_cast<const tusb_desc_device_t *>(tud_descriptor_device_cb());
        const auto *q = reinterpret_cast<const tusb_desc_device_qualifier_t *>(tud_descriptor_device_qualifier_cb());
        CHECK(q != nullptr);
        if (q != nullptr) {
            CHECK(q->bLength == 10 && q->bDescriptorType == TUSB_DESC_DEVICE_QUALIFIER);
            CHECK(q->bcdUSB == dev->bcdUSB);
            CHECK(q->bMaxPacketSize0 == dev->bMaxPacketSize0);
            CHECK(q->bNumConfigurations == dev->bNumConfigurations);
        }
    }
    if (g_failures == 0) std::printf("OK: high-speed descriptors\n");
#else
    if (g_failures == 0) std::printf("OK: full-speed descriptors\n");
#endif
    return g_failures == 0 ? 0 : 1;
}

#endif
