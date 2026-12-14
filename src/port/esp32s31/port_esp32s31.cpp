// ESP32-S31 backend for the platform abstraction layer.
//
// Target board: Maple ESP32S31 Alef (ESP32-S31-WROOM-3, 16MB flash, 16MB PSRAM).
// Pin assignments live in board_esp32s31.h.

#include "../port.h"
#include "board_esp32s31.h"

#include <cstdio>
#include <cstring>

#include "driver/gpio.h"
#include "soc/soc_caps.h"
#include "esp_mac.h"
#include "esp_partition.h"
#include "esp_private/usb_phy.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "led_strip.h"
#include "tusb.h"
#if defined(DS5_USB_RECONNECT_TRACE)
#include "soc/hp_alive_sys_struct.h"
#endif
#include "usb_setup_trace.h"

namespace port {

// ---------------------------------------------------------------- config store

namespace {
const esp_partition_t *g_config_part = nullptr;

// RAM shadow of the config region. ESP-IDF cannot erase a partition while it is
// mmap'd, so unlike the XIP-mapped RP2350 path we read into RAM and hand
// callers a pointer to that. kConfigStoragePageSize is all the caller ever
// writes, but the shadow covers what it may read back.
alignas(4) uint8_t g_config_shadow[kConfigStoragePageSize];
bool g_config_loaded = false;

const esp_partition_t *config_partition() {
    if (!g_config_part) {
        g_config_part = esp_partition_find_first(
            ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "config");
    }
    return g_config_part;
}
} // namespace

const void *config_storage_read() {
    if (!g_config_loaded) {
        const esp_partition_t *part = config_partition();
        if (part && esp_partition_read(part, 0, g_config_shadow, sizeof(g_config_shadow)) == ESP_OK) {
            g_config_loaded = true;
        } else {
            // Present erased flash so the caller's magic/CRC check fails and it
            // falls back to defaults, matching a blank Pico.
            memset(g_config_shadow, 0xff, sizeof(g_config_shadow));
            g_config_loaded = true;
        }
    }
    return g_config_shadow;
}

const void *config_storage_read_legacy() {
    // No legacy location: this port has always used its own "config" partition,
    // so there is nothing to migrate from.
    return nullptr;
}

bool config_storage_write(const void *data, size_t len) {
    if (len > kConfigStoragePageSize) return false;

    const esp_partition_t *part = config_partition();
    if (!part) {
        printf("[Port] config partition not found\n");
        return false;
    }

    alignas(4) uint8_t page[kConfigStoragePageSize];
    memset(page, 0xff, sizeof(page));
    memcpy(page, data, len);

    // esp_partition_erase_range takes the flash-op lock internally, which parks
    // the other core's cache access for the duration -- the equivalent of the
    // Pico build's flash_safe_execute core1 park.
    esp_err_t err = esp_partition_erase_range(part, 0, kConfigStorageSize);
    if (err != ESP_OK) {
        printf("[Port] config erase failed: %d\n", err);
        return false;
    }
    err = esp_partition_write(part, 0, page, sizeof(page));
    if (err != ESP_OK) {
        printf("[Port] config write failed: %d\n", err);
        return false;
    }

    memcpy(g_config_shadow, page, sizeof(page));
    g_config_loaded = true;
    return true;
}

// ----------------------------------------------------------------- one-shot timer

namespace {
constexpr int kMaxTimers = 4;

struct TimerSlot {
    void (*cb)(void *);
    void *ctx;
    // Created on first use and then kept forever. Never deleting the handle is
    // what makes cancel safe: esp_timer_stop() on a stale-but-live handle is
    // merely ESP_ERR_INVALID_STATE, whereas stopping a freed one corrupts the
    // esp_timer list and panics minutes later with an unrelated backtrace.
    esp_timer_handle_t handle;
    // Ownership token. Claimed by an atomic exchange so exactly one context --
    // the arming caller, the cancelling caller, or the trampoline -- ever acts
    // on a given slot. The trampoline runs on the esp_timer task (priority 22)
    // while callers are typically the main task (priority 1) on the same core,
    // so this is a genuine preemption, not a theoretical one.
    volatile bool armed;
};

TimerSlot g_slots[kMaxTimers];

void timer_trampoline(void *arg) {
    auto *slot = static_cast<TimerSlot *>(arg);
    // Release before running so the callback may re-arm, matching the Pico
    // backend. Losing this exchange means a cancel got here first.
    if (!__atomic_exchange_n(&slot->armed, false, __ATOMIC_SEQ_CST)) return;
    slot->cb(slot->ctx);
}
} // namespace

TimerId timer_once_ms(uint32_t delay_ms, void (*cb)(void *), void *ctx) {
    for (int i = 0; i < kMaxTimers; ++i) {
        bool expected = false;
        if (!__atomic_compare_exchange_n(&g_slots[i].armed, &expected, true,
                                         false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) {
            continue; // in use
        }

        // The slot is ours now, so lazily creating the handle here is safe.
        if (g_slots[i].handle == nullptr) {
            const esp_timer_create_args_t args = {
                .callback = timer_trampoline,
                .arg = &g_slots[i],
                .dispatch_method = ESP_TIMER_TASK,
                .name = "port_oneshot",
                .skip_unhandled_events = true,
            };
            if (esp_timer_create(&args, &g_slots[i].handle) != ESP_OK) {
                __atomic_store_n(&g_slots[i].armed, false, __ATOMIC_SEQ_CST);
                return kNoTimer;
            }
        }

        // Published before the timer can possibly fire, since it is not started
        // until the next statement.
        g_slots[i].cb = cb;
        g_slots[i].ctx = ctx;

        if (esp_timer_start_once(g_slots[i].handle,
                                 static_cast<uint64_t>(delay_ms) * 1000) != ESP_OK) {
            __atomic_store_n(&g_slots[i].armed, false, __ATOMIC_SEQ_CST);
            return kNoTimer;
        }
        return static_cast<TimerId>(i + 1); // 0 is reserved for kNoTimer
    }
    return kNoTimer;
}

void timer_cancel(TimerId id) {
    // TimerId is int32_t: reject <= 0, not just == kNoTimer. A negative id
    // passed the old check and indexed g_slots[id - 1] out of bounds.
    if (id <= kNoTimer || id > kMaxTimers) return;
    TimerSlot &slot = g_slots[id - 1];
    // Losing this exchange means it already fired; there is nothing to stop and
    // the trampoline owns the slot.
    if (!__atomic_exchange_n(&slot.armed, false, __ATOMIC_SEQ_CST)) return;
    esp_timer_stop(slot.handle);
}

// ------------------------------------------------------------------ boot button

bool boot_button_pressed() {
    static bool configured = false;
    if (!configured) {
        const gpio_config_t cfg = {
            .pin_bit_mask = 1ULL << BOARD_BOOT_BUTTON_GPIO,
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        gpio_config(&cfg);
        configured = true;
    }
    // BOOT is active-low. Unlike the RP2350 QSPI-CSn trick this is a cheap read
    // with no core parking, so the 10 Hz cadence upstream is conservative here.
    return gpio_get_level(static_cast<gpio_num_t>(BOARD_BOOT_BUTTON_GPIO)) == 0;
}

void worker_flash_safe_init() {
    // No-op: esp_partition_* handles cross-core cache coordination itself, so
    // the worker core needs no registration.
}

// ---------------------------------------------------------------------- system

void clocks_init() {
    // CPU frequency comes from sdkconfig (CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ) and
    // is applied by the bootloader before app_main, so there is nothing to do.
}

void smps_force_pwm() {
    // The board's regulator has no software-controlled mode pin.
}

bool watchdog_caused_reboot() {
    const esp_reset_reason_t reason = esp_reset_reason();
    return reason == ESP_RST_TASK_WDT || reason == ESP_RST_INT_WDT || reason == ESP_RST_WDT;
}

void watchdog_enable(uint32_t timeout_ms) {
    const esp_task_wdt_config_t cfg = {
        .timeout_ms = timeout_ms,
        .idle_core_mask = 0, // the audio worker never idles; do not watch idle tasks
        .trigger_panic = true,
    };
    // Already-initialised is fine: sdkconfig may enable the TWDT at startup.
    esp_err_t err = esp_task_wdt_init(&cfg);
    if (err == ESP_ERR_INVALID_STATE) err = esp_task_wdt_reconfigure(&cfg);
    if (err != ESP_OK) {
        printf("[Port] task wdt init failed: %d\n", err);
        return;
    }
    esp_task_wdt_add(nullptr); // watch the calling (main loop) task
}

void watchdog_update() { esp_task_wdt_reset(); }

[[noreturn]] void reboot() {
    esp_restart();
    __builtin_unreachable();
}

bool has_bootloader_reboot() { return false; }

[[noreturn]] void reboot_to_bootloader() {
    // Unreachable in practice -- button_functions.cpp checks the capability
    // first -- but the port interface requires a definition, so keep it honest
    // rather than silently pretending a plain restart is a flash mode.
    printf("[Port] no software route to download boot on ESP32-S31; hold BOOT "
           "(GPIO61) while resetting, or just let esptool do it\n");
    esp_restart();
    __builtin_unreachable();
}

// bt_transport_init()/bt_transport_poll() live in bt_transport_esp32s31.cpp.

// ------------------------------------------------------------------------ GPIO

const uint32_t kNumGpioPins = SOC_GPIO_PIN_COUNT;

void gpio_init_output(uint32_t pin) {
    const gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << pin,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
    gpio_write(pin, false);
}

void gpio_write(uint32_t pin, bool level) {
    gpio_set_level(static_cast<gpio_num_t>(pin), level ? 1 : 0);
}

// ------------------------------------------------------------------------- LED

namespace {
led_strip_handle_t g_led = nullptr;
// Dim white by default: the board LED is far brighter than the Pico2W's.
constexpr uint8_t kLedDefaultLevel = 4;
// A mirrored colour is scaled so full scale (0xFF) lands here, a little above
// the default white since a single channel looks dimmer than three.
constexpr uint8_t kLedColorMax = 12;
uint8_t g_on_r = kLedDefaultLevel, g_on_g = kLedDefaultLevel, g_on_b = kLedDefaultLevel;
bool g_lit = false;

uint8_t led_scale(uint8_t c) {
    const uint8_t v = static_cast<uint8_t>((c * kLedColorMax + 127) / 255);
    return (c != 0 && v == 0) ? 1 : v; // a dim channel stays visible
}
} // namespace

void led_init() {
    // Do not set invert_out: GPIO60 drives the Alef's SK6805 directly at 3.3 V.
    const led_strip_config_t strip_cfg = {
        .strip_gpio_num = BOARD_STATUS_LED_GPIO,
        .max_leds = 1,
    };
    const led_strip_rmt_config_t rmt_cfg = {
        .resolution_hz = 10 * 1000 * 1000, // 10 MHz
    };
    if (led_strip_new_rmt_device(&strip_cfg, &rmt_cfg, &g_led) != ESP_OK) {
        printf("[Port] status LED init failed\n");
        g_led = nullptr;
        return;
    }
    led_set(false);
}

void led_set(bool on) {
    g_lit = on;
    if (!g_led) return;
    if (on) {
        led_strip_set_pixel(g_led, 0, g_on_r, g_on_g, g_on_b);
        led_strip_refresh(g_led);
    } else {
        led_strip_clear(g_led);
    }
}

void led_set_on_color(uint8_t r, uint8_t g, uint8_t b) {
    g_on_r = led_scale(r);
    g_on_g = led_scale(g);
    g_on_b = led_scale(b);
    if (g_lit) led_set(true);
}

void led_reset_on_color() {
    g_on_r = g_on_g = g_on_b = kLedDefaultLevel;
    if (g_lit) led_set(true);
}

// ---------------------------------------------------------------------------- USB

const uint8_t kUsbRhPort = 0;

// The S31's OTG has a UTMI (high-speed) PHY and no FS/LS transceiver
// (soc_caps.h: SOC_USB_FSLS_PHY_NUM 0). This target enumerates HIGH speed,
// matching the real DualSense, so PHY and requested speed agree. The RP2350 is
// full-speed only; ep_interval() encodes bInterval for whichever is built.
const uint8_t kUsbSpeed = TUSB_SPEED_HIGH;

namespace {
usb_phy_handle_t g_usb_phy = nullptr;
} // namespace

void board_init() {
#if defined(DS5_USB_SETUP_TRACE) && DS5_USB_SETUP_TRACE
    ds5_st_start(); // prints the USB trace ring; once (usb_reattach() calls board_init() again)
#endif
    // Raw TinyUSB, not esp_tinyusb, so nothing else brings the OTG PHY up --
    // do it before tusb_init(). Device mode on the UTMI PHY is purely a
    // software choice; the Alef's "HOST" Type-C does not force host role.
    //
    // otg_io_conf stays null deliberately: unset means drvvbus is never routed
    // and the SoC never drives VBUS.
    // With no VBUS sense the device attaches whenever powered rather than when
    // the host appears; on the Alef, powered from HOST, those coincide.
    const usb_phy_config_t phy_cfg = {
        .controller = USB_PHY_CTRL_OTG,
        .target = USB_PHY_TARGET_UTMI,
        .otg_mode = USB_OTG_MODE_DEVICE,
        .otg_speed = USB_PHY_SPEED_HIGH,
        .ext_io_conf = nullptr,
        .otg_io_conf = nullptr,
    };
    const esp_err_t err = usb_new_phy(&phy_cfg, &g_usb_phy);
    if (err != ESP_OK) {
        printf("[Port] usb_new_phy failed: %d\n", err);
        g_usb_phy = nullptr;
    }
}

namespace {

// Report the speed dcd_init() settled on. Deliberately read-only: the speed is
// settled by BOARD_TUD_MAX_SPEED in ports/esp32s31/CMakeLists.txt, and forcing
// DCFG.DevSpd here instead stopped the host enumerating the device at all.
// Worth logging, since DevSpd decides which speed the descriptors are encoded
// for -- see ep_interval() in src/usb_descriptors.cpp.
void usb_log_speed() {
    // ESP32-S31 OTG_HS base, per TinyUSB's dwc2_esp32.h controller table.
    // DCFG is at 0x800 with DevSpd in bits [1:0]:
    //   0 = high speed, 1 = full speed on HS PHY, 2 = low speed, 3 = full speed
    static const char *const kDevSpdName[] = {"high", "full (HS PHY)", "low", "full (FS PHY)"};
    constexpr uintptr_t kOtgHsBase = 0x20300000UL;
    constexpr uintptr_t kDcfgOffset = 0x800;

    // DSTS at 0x808 reports what the link actually enumerated at, in bits [2:1],
    // using the same encoding. DevSpd is what we asked for; DSTS is what we got,
    // and only the second one is evidence.
    constexpr uintptr_t kDstsOffset = 0x808;
    const uint32_t dcfg = *reinterpret_cast<volatile uint32_t *>(kOtgHsBase + kDcfgOffset);
    const uint32_t dsts = *reinterpret_cast<volatile uint32_t *>(kOtgHsBase + kDstsOffset);
    printf("[USB] DCFG %08lX DevSpd %lu (%s), DSTS %08lX enum %lu (%s)\n",
           (unsigned long) dcfg, (unsigned long) (dcfg & 0x3u), kDevSpdName[dcfg & 0x3u],
           (unsigned long) dsts, (unsigned long) ((dsts >> 1) & 0x3u),
           kDevSpdName[(dsts >> 1) & 0x3u]);
}

} // namespace

void board_init_after_tusb() {
    usb_log_speed();
#if defined(DS5_USB_RECONNECT_TRACE)
    usb_trace_endpoints("boot");
#endif
}

namespace {
// The OTG_HS core (TinyUSB's dwc2_esp32.h table), for the registers the
// reattach and the trace touch directly.
constexpr uintptr_t kOtgHsBase = 0x20300000UL;
volatile uint32_t &otg_reg(uintptr_t offset) {
    return *reinterpret_cast<volatile uint32_t *>(kOtgHsBase + offset);
}
constexpr uintptr_t kGahbcfg = 0x008; // bit 0 GINT: the core's interrupt output
constexpr uintptr_t kDctl = 0x804;    // bit 1 SftDiscon: set by tud_disconnect()
} // namespace

namespace {
// The system-level reset of the UTMI PHY and the OTG controller, as at boot:
// usb_del_phy() turns their clocks off, usb_new_phy() (board_init()) turns them
// on and pulses the PHY and controller resets (usb_utmi_hal_init()). Needs no
// USB clock, unlike the core's own soft reset.
void usb_phy_controller_reset() {
    if (g_usb_phy) {
        usb_del_phy(g_usb_phy);
        g_usb_phy = nullptr;
    }
    board_init();
}
} // namespace

// A full USB restart in place of tud_connect(), for builds with
// DS5_USB_REATTACH (off by default) and the trace build's fallback. Measured
// on the Alef: with "Wake host on PS press" saved the device did not come back
// after a Reconnect USB, with tud_connect() and with this; with Wake off it
// came back with this. Whether tud_connect() alone fails with Wake off was not
// measured, so this is not the default. The trace build
// (DS5_USB_RECONNECT_TRACE, main/CMakeLists.txt) tries tud_connect() first and
// logs the controller registers. Linux's dwc2 gadget resets the core on every
// pull-up (dwc2_hsotg_pullup -> dwc2_hsotg_core_init_disconnected); this goes
// further and replays the bring-up this board boots with.
//
// Order matters:
//  1. Interrupt output off (GAHBCFG.GINT), so the ISR cannot run against a
//     controller that is being reset. tusb_deinit() frees the ISR and
//     tusb_init() allocates it again.
//  2. System reset of PHY and controller. TinyUSB's core soft reset, which
//     tusb_deinit() runs next, spins with no timeout on bits that need the PHY
//     clock; after this reset that clock runs whatever state the PHY was in.
//  3. tusb_deinit(): TinyUSB's device and class state back to nothing. It ends
//     by stopping the PHY clock and gating HCLK (PCGCCTL), and tusb_init()
//     would run its first core reset before clearing those bits.
//  4. System reset again, so tusb_init() finds the controller exactly as at boot.
//  5. tusb_init(): the core init, then dcd_connect() -- the device attaches.
//
// A device that is not soft-disconnected is already on the bus and is left
// alone: there is nothing to put back, and the reset would re-enumerate it.
void usb_reattach() {
    if ((otg_reg(kDctl) & 2u) == 0) return;
    otg_reg(kGahbcfg) &= ~1u;
    usb_phy_controller_reset();
    tusb_deinit(kUsbRhPort);
    usb_phy_controller_reset();
    const tusb_rhport_init_t dev_init = {
        .role = TUSB_ROLE_DEVICE,
        .speed = static_cast<tusb_speed_t>(kUsbSpeed),
    };
    if (!tusb_init(kUsbRhPort, &dev_init)) {
        printf("[USB] reattach: tusb_init failed\n");
    }
}

#if defined(DS5_USB_RECONNECT_TRACE)
void usb_trace_regs(const char *what) {
    // GOTGCTL 0x000, GUSBCFG 0x00C, GRSTCTL 0x010, GINTSTS 0x014 (raw: USBRST
    // bit 12, ENUMDNE 13, USBSUSP 11, ESUSP 10), DCTL 0x804 (SftDiscon bit 1),
    // DSTS 0x808 (SuspSts bit 0, EnumSpd 2:1, frame 21:8), PCGCCTL 0xE00 (bit 0
    // StopPclk, bit 4 PhySuspended). USBCTL/OTGHS are the PHY's pull-down and
    // suspend/PLL force bits in HP_ALIVE_SYS.
    printf("[%lu] [USBRC] %s: GOTGCTL %08lX GUSBCFG %08lX GRSTCTL %08lX GINTSTS %08lX GAHBCFG %08lX "
           "DCTL %08lX DSTS %08lX PCGCCTL %08lX USBCTL %08lX OTGHS %08lX\n",
           (unsigned long) now_ms(), what,
           (unsigned long) otg_reg(0x000), (unsigned long) otg_reg(0x00C), (unsigned long) otg_reg(0x010),
           (unsigned long) otg_reg(0x014), (unsigned long) otg_reg(kGahbcfg),
           (unsigned long) otg_reg(0x804), (unsigned long) otg_reg(0x808), (unsigned long) otg_reg(0xE00),
           (unsigned long) HP_ALIVE_SYS.usb_ctrl.val, (unsigned long) HP_ALIVE_SYS.usb_otghs_ctrl.val);
}

void usb_trace_endpoints(const char *what) {
    // GHWCFG2 0x048 (NumDevEps bits 13:10), GHWCFG4 0x050 (DedFifoMode bit 25,
    // NumInEps bits 29:26): what the core says it has. Then, for IN endpoints
    // 1-8, DIEPCTLn (0x900 + 0x20 n; USBActEP bit 15, TxFNum bits 25:22) and
    // DIEPTXFn (0x104 + 4 (n - 1); 0x120 is past the S31's last one).
    printf("[%lu] [USBRC] %s: GHWCFG1 %08lX GHWCFG2 %08lX GHWCFG3 %08lX GHWCFG4 %08lX DIEPTXF0 %08lX GRXFSIZ %08lX\n",
           (unsigned long) now_ms(), what, (unsigned long) otg_reg(0x044), (unsigned long) otg_reg(0x048),
           (unsigned long) otg_reg(0x04C), (unsigned long) otg_reg(0x050), (unsigned long) otg_reg(0x028),
           (unsigned long) otg_reg(0x024));
    for (uint32_t n = 1; n <= 8; ++n) {
        printf("[USBRC]   IN EP%lu: DIEPCTL %08lX DIEPTXF %08lX\n", (unsigned long) n,
               (unsigned long) otg_reg(0x900 + 0x20 * n), (unsigned long) otg_reg(0x104 + 4 * (n - 1)));
    }
}
#endif

size_t usb_get_serial(uint16_t *desc_str, size_t max_chars) {
    // Derive a stable serial from the factory MAC, mirroring what TinyUSB's BSP
    // does with the RP2350 unique flash ID.
    uint8_t mac[6] = {};
    if (esp_efuse_mac_get_default(mac) != ESP_OK) return 0;

    static const char hex[] = "0123456789ABCDEF";
    size_t n = 0;
    for (size_t i = 0; i < sizeof(mac) && n + 2 <= max_chars; ++i) {
        desc_str[n++] = static_cast<uint16_t>(hex[mac[i] >> 4]);
        desc_str[n++] = static_cast<uint16_t>(hex[mac[i] & 0x0f]);
    }
    return n;
}

// ---------------------------------------------------------------------- worker

namespace {
StaticTask_t g_worker_tcb;
void (*g_worker_entry)() = nullptr;

void worker_thunk(void *) {
    if (g_worker_entry) g_worker_entry();
    vTaskDelete(nullptr); // entry is not expected to return
}
} // namespace

void launch_worker(void (*entry)(), uint32_t *stack, size_t stack_bytes) {
    g_worker_entry = entry;
    // Static allocation from the caller's buffer, pinned to core 1 -- keeps the
    // audio worker's stack where the Pico build had it so the high-water-mark
    // instrumentation still measures the same memory.
    xTaskCreateStaticPinnedToCore(worker_thunk, "audio_core1",
                                  stack_bytes / sizeof(StackType_t),
                                  nullptr, configMAX_PRIORITIES - 2,
                                  reinterpret_cast<StackType_t *>(stack),
                                  &g_worker_tcb, 1);
}

} // namespace port
