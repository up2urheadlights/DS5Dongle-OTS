// USB control-transfer trace for ESP32-S31 DEBUG builds (-DDS5_USB_SETUP_TRACE=ON).
// See usb_setup_trace.h. Measurement only: it records what the host asked and
// what the device answered, and changes nothing about how either is done.
//
// Recording (ds5_st_rec) is lock-free: a slot is reserved with one atomic add
// and published with a sequence number, so the USB ISR and tud_task() can both
// record without masking interrupts, and nothing is printed or allocated there.
//
// Printing: neither core ever idles in this firmware (the main loop and the
// audio worker both spin), so a task below the main loop's priority would
// never run. The drain task therefore runs at the main loop's priority on its
// core, sleeps one tick between turns, and writes a line only when the console
// UART's hardware TX FIFO has room for all of it, so it never busy-waits on the
// UART and takes a few microseconds per tick from the main loop. It writes with
// fputs() so its lines and the firmware's printf() lines do not interleave.
//
// Every line is "[<ms since boot>.<us>] [SETUP] <what>", on the same clock as
// the [USBRC] lines' "[<ms>]". The forms, by record kind:
//
//   RX bm 80 req 06 val 0100 idx 0000 len 0040 | std dev GET_DESCRIPTOR DEVICE[0]
//       a SETUP packet as the ISR received it (all 8 bytes, wValue/wIndex/wLength
//       as numbers), then a decode
//   SKIP queued 1 (newer SETUP pending)   tud_task() dropped this SETUP because a
//       newer one had arrived (only the last is valid); "counter 0" = stale event
//   DONE ok | DONE STALL                  process_setup_received() returned true,
//       or false and TinyUSB stalled EP0 IN and OUT
//   DESC DEVICE[0] ptr 1 len 18           the descriptor callback gave a pointer
//       (ptr 1) or NULL (ptr 0 -> the request is stalled); len is the length the
//       descriptor itself reports (wTotalLength for configuration/BOS);
//       "ptr 2" = a descriptor type TinyUSB does not serve (stalled)
//   DATA IN wLength 64 offered 18 queued 18   data stage queued: what the
//       request allowed, what the handler offered, what goes out
//   STATUS ep 80                          zero-length status stage queued
//   QFAIL ep 80 data|status               queueing on EP0 failed
//   EP0 ep 80 result 0 bytes 18           an EP0 transfer completed (result 0 =
//       success); the bytes the host actually took or sent
//   CB DATA|ACK vendor 1 ret 1            the request's completion callback;
//       "vendor 1" = tud_vendor_control_xfer_cb
//   CB-STALL                              that callback returned false at the
//       DATA stage -> EP0 stalled
//   VENDOR setup ret 1                    tud_vendor_control_xfer_cb at SETUP
//   CLASS drv 0(HID) req 0A ret 1         class driver's control callback at SETUP
//   STD-ITF req 0B answered by usbd       class driver refused a standard
//       GET/SET_INTERFACE, usbd answered it itself
//   SET_CONFIG 1 (was 0)
//   CFG-DESC ptr 1 type 02 itfs 9 total 0x01E3   the descriptor SET_CONFIGURATION parses
//   ITF 3 alt 0 class 03 sub 00 proto 00 eps 2
//   OPEN drv 0(HID) itf 3 ret 25 of 0x0120   driver->open(): 0 = not this
//       driver; >= 9 and <= remaining = it took that many bytes
//   BOUND itf 3 -> drv 0(HID) len 25
//   NO-DRIVER itf 3                       no driver took it: SET_CONFIGURATION fails
//   EP-OPEN ep 84 INT mps 0x0040 bInterval 4 speed HIGH validate 1 dcd 1
//   ISO-ALLOC ep 01 size 392 ok 1 | ISO-ACT ep 01 mps 392 ok 1 (validate 1)
//   FIFO-INIT eps 16 depth 1024 grxfsiz 0x50 top 1008 dma 0 in-eps 8
//   FIFO ep 84 pkt 64 words 16 grxfsiz 0x50 top 1008->992 ok | FAIL(TX FIFO room)
//   FIFO-RX ep 01 need 0x50 grxfsiz 0x50 top 1008 ok
//   FIFO-EPIN ep 84 in-use 2 of 7
//   STALL ep 80 / CLEAR-STALL ep 01
//   ADDR 5
//   RESET-START DSTS 00000000             bus reset began (ISR)
//   ENUM-DONE speed 0 (HS) DSTS 00000000  bus reset ended at this speed (ISR)
//   BUS-RESET HIGH                        the event usbd got
//   SUSPEND (connected 1) | RESUME (connected 1) | UNPLUGGED
//       connected 0 = usbd drops the event (no SETUP seen since reset)
//   MOUNT cfg 1                           tud_mount_cb() is about to run
//   UNMOUNT (SET_CONFIGURATION 0|unplugged|deinit)
//   CONNECT DSTS .. / DISCONNECT DSTS ..  pull-up on / off
//   RWAKE DSTS ..                         remote wakeup signalling started
//   FEATURE REMOTE_WAKEUP set|clear
//   ASSERT at 0x4200ABCD (n 1)            a TU_ASSERT failed or TU_BREAKPOINT()
//       ran; the address is the hook's return address (look it up with
//       riscv32-esp-elf-addr2line -e ds5-bridge-esp32s31.elf); n = how many
//       times so far (logged for n 1-8, then at powers of two)
//   XFER-FAIL ep 81 len 64                DCD refused a transfer
//   DCD-INIT hs_phy 1 dma 0
//   QUEUE-FULL event 6 LOST               usbd's event queue was full; that event is gone
//   LOST 12 records                       the ring overflowed before printing
//   USBD-CFG library built with CFG_TUD_HID 1 CFG_TUD_VENDOR 0 CFG_TUD_AUDIO 1, EP0 64, queue 16, drivers 0=HID 1=AUDIO
//       once per tud_rhport_init(): what the TinyUSB LIBRARY was compiled
//       with (it names the "drv N" in later lines); the banner line
//       "[SETUP] trace on: ... firmware sees CFG_TUD_HID ..." is the
//       firmware's own view, for comparison

#include "usb_setup_trace.h"

#if defined(DS5_USB_SETUP_TRACE) && DS5_USB_SETUP_TRACE

#include <cstdio>
#include <cstring>

#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "soc/soc_caps.h"
#include "soc/uart_struct.h"
#include "tusb.h"

static_assert(CONFIG_ESP_CONSOLE_UART_NUM == 0, "the drain task reads UART0's TX FIFO level");

namespace {

constexpr uint32_t kRingSize = 1024; // records; a power of two
constexpr uint32_t kRingMask = kRingSize - 1;
static_assert((kRingSize & kRingMask) == 0, "kRingSize must be a power of two");

struct Rec {
    uint32_t seq;  // index + 1 once published, 0 while being written
    uint32_t t_us; // esp_timer_get_time(), low 32 bits
    uint8_t kind;
    uint8_t a;
    uint16_t b;
    uint32_t c;
    uint32_t d;
};

Rec g_ring[kRingSize];
uint32_t g_head = 0; // records reserved so far

// TU_ASSERT / TU_BREAKPOINT sites seen, with counts.
constexpr int kAssertSites = 32;
uintptr_t g_assert_pc[kAssertSites];
uint32_t g_assert_n[kAssertSites];
uint32_t g_assert_untracked = 0;

constexpr uint32_t kDrainStackWords = 4096 / sizeof(StackType_t);
StackType_t g_drain_stack[kDrainStackWords];
StaticTask_t g_drain_tcb;
bool g_started = false;

// usbd.c's built-in class drivers in its _usbd_driver[] order, one per bit of
// the USBD-CFG record's mask. The names used for "drv N" come from that record,
// i.e. from what the TinyUSB library was compiled with, not from this file's
// own view of tusb_config.h (the banner prints that view for comparison).
const char *const kAllDrivers[] = {"CDC", "MSC", "HID", "AUDIO", "VIDEO", "MIDI", "MIDI2", "VENDOR",
                                   "TMC", "DFU-RUNTIME", "DFU", "NET", "BTH", "MTP", "PRINTER"};
constexpr unsigned kAllDriverCount = sizeof(kAllDrivers) / sizeof(kAllDrivers[0]);
const char *g_drv_names[kAllDriverCount];
unsigned g_drv_count = 0; // 0 until a USBD-CFG record has been formatted
unsigned g_app_drv_count = 0;

void set_driver_names(uint16_t mask, unsigned app_count) {
    g_drv_count = 0;
    g_app_drv_count = app_count;
    for (unsigned i = 0; i < kAllDriverCount; ++i) {
        if (mask & (1u << i)) g_drv_names[g_drv_count++] = kAllDrivers[i];
    }
}

const char *driver_name(unsigned i) {
    if (i < g_app_drv_count) return "app";
    i -= g_app_drv_count;
    return i < g_drv_count ? g_drv_names[i] : "?";
}

const char *std_request_name(uint8_t r) {
    switch (r) {
        case 0: return "GET_STATUS";
        case 1: return "CLEAR_FEATURE";
        case 3: return "SET_FEATURE";
        case 5: return "SET_ADDRESS";
        case 6: return "GET_DESCRIPTOR";
        case 7: return "SET_DESCRIPTOR";
        case 8: return "GET_CONFIGURATION";
        case 9: return "SET_CONFIGURATION";
        case 10: return "GET_INTERFACE";
        case 11: return "SET_INTERFACE";
        case 12: return "SYNCH_FRAME";
        default: return nullptr;
    }
}

const char *desc_type_name(uint8_t t) {
    switch (t) {
        case 0x01: return "DEVICE";
        case 0x02: return "CONFIGURATION";
        case 0x03: return "STRING";
        case 0x04: return "INTERFACE";
        case 0x05: return "ENDPOINT";
        case 0x06: return "DEVICE_QUALIFIER";
        case 0x07: return "OTHER_SPEED_CONFIG";
        case 0x0B: return "IAD";
        case 0x0F: return "BOS";
        case 0x21: return "HID";
        case 0x22: return "HID_REPORT";
        default: return nullptr;
    }
}

const char *speed_name(uint8_t s) {
    // tusb_speed_t
    switch (s) {
        case TUSB_SPEED_FULL: return "FULL";
        case TUSB_SPEED_LOW: return "LOW";
        case TUSB_SPEED_HIGH: return "HIGH";
        default: return "?";
    }
}

const char *xfer_type_name(uint32_t t) {
    static const char *const k[] = {"CTRL", "ISO", "BULK", "INT"};
    return k[t & 3u];
}

// Free bytes in the console UART's hardware TX FIFO.
uint32_t uart_tx_room() {
    // Whole-register read (the HAL forces 32-bit access to these registers):
    // UART_STATUS_REG txfifo_cnt is bits [23:16].
    const uint32_t used = (UART0.status.val >> 16) & 0xFFu;
    return used >= SOC_UART_FIFO_LEN ? 0 : SOC_UART_FIFO_LEN - used;
}

// Formats one record (after the timestamp prefix) into out. Returns the length.
int format_body(const Rec &r, char *out, size_t n) {
    switch (r.kind) {
        case DS5_ST_SETUP_RX: {
            const uint8_t bm = static_cast<uint8_t>(r.c);
            const uint8_t req = static_cast<uint8_t>(r.c >> 8);
            const uint16_t val = static_cast<uint16_t>(r.c >> 16);
            const uint16_t idx = static_cast<uint16_t>(r.d);
            const uint16_t len = static_cast<uint16_t>(r.d >> 16);
            static const char *const kType[] = {"std", "class", "vendor", "rsvd"};
            static const char *const kRcpt[] = {"dev", "itf", "ep", "other"};
            const uint8_t type = (bm >> 5) & 3u;
            const uint8_t rcpt = bm & 0x1Fu;
            int k = snprintf(out, n, "RX bm %02X req %02X val %04X idx %04X len %04X | %s %s %s ", bm, req, val, idx,
                             len, kType[type], rcpt < 4 ? kRcpt[rcpt] : "rcpt?", (bm & 0x80u) ? "IN" : "OUT");
            if (k < 0 || static_cast<size_t>(k) >= n) return k;
            const char *name = type == 0 ? std_request_name(req) : nullptr;
            if (name) {
                int m;
                if (req == 6 || req == 7) {
                    const char *dn = desc_type_name(static_cast<uint8_t>(val >> 8));
                    if (dn) {
                        m = snprintf(out + k, n - k, "%s %s[%u]", name, dn, val & 0xFFu);
                    } else {
                        m = snprintf(out + k, n - k, "%s type %02X[%u]", name, val >> 8, val & 0xFFu);
                    }
                } else {
                    m = snprintf(out + k, n - k, "%s", name);
                }
                return m < 0 ? k : k + m;
            }
            const int m = snprintf(out + k, n - k, "req %02X", req);
            return m < 0 ? k : k + m;
        }
        case DS5_ST_SETUP_SKIP:
            if (r.b) return snprintf(out, n, "SKIP queued %u (newer SETUP pending)", r.a);
            return snprintf(out, n, "SKIP counter 0 (stale SETUP event)");
        case DS5_ST_SETUP_DONE:
            return snprintf(out, n, r.a ? "DONE ok" : "DONE STALL (EP0 IN+OUT stalled)");
        case DS5_ST_DESC: {
            const char *dn = desc_type_name(r.a);
            char tbuf[12];
            if (!dn) {
                snprintf(tbuf, sizeof(tbuf), "type %02X", r.a);
                dn = tbuf;
            }
            if (r.c == 2) return snprintf(out, n, "DESC %s[%u] not served by usbd -> STALL", dn, r.b);
            if (!r.c) return snprintf(out, n, "DESC %s[%u] ptr 0 (callback returned NULL) -> STALL", dn, r.b);
            return snprintf(out, n, "DESC %s[%u] ptr 1 len %lu", dn, r.b, static_cast<unsigned long>(r.d));
        }
        case DS5_ST_CTRL_DATA:
            return snprintf(out, n, "DATA %s wLength %u offered %lu queued %lu", r.a ? "IN" : "OUT", r.b,
                            static_cast<unsigned long>(r.c), static_cast<unsigned long>(r.d));
        case DS5_ST_CTRL_STATUS:
            return snprintf(out, n, "STATUS ep %02X", r.a);
        case DS5_ST_CTRL_QFAIL:
            return snprintf(out, n, "QFAIL ep %02X %s len %lu", r.a, r.b == 1 ? "data" : "status",
                            static_cast<unsigned long>(r.c));
        case DS5_ST_EP0_DONE:
            return snprintf(out, n, "EP0 ep %02X result %u bytes %lu", r.a, r.b, static_cast<unsigned long>(r.c));
        case DS5_ST_CTRL_CB:
            return snprintf(out, n, "CB %s vendor %u ret %lu", r.a == CONTROL_STAGE_ACK ? "ACK" : "DATA", r.b,
                            static_cast<unsigned long>(r.c));
        case DS5_ST_CTRL_CB_STALL:
            return snprintf(out, n, "CB-STALL (callback returned false at DATA) -> EP0 stalled");
        case DS5_ST_VENDOR:
            return snprintf(out, n, "VENDOR setup ret %lu", static_cast<unsigned long>(r.c));
        case DS5_ST_CLASS:
            return snprintf(out, n, "CLASS drv %u(%s) req %02X ret %lu", r.a, driver_name(r.a), r.b,
                            static_cast<unsigned long>(r.c));
        case DS5_ST_STD_ITF_FALLBACK:
            return snprintf(out, n, "STD-ITF req %02X refused by driver, answered by usbd", r.a);
        case DS5_ST_SET_CONFIG:
            return snprintf(out, n, "SET_CONFIG %u (was %u)", r.a, r.b);
        case DS5_ST_SET_CONFIG_RES:
            return snprintf(out, n, "SET_CONFIG %u %s", r.a, r.c ? "processed ok" : "FAILED -> STALL, cfg back to 0");
        case DS5_ST_CFG_DESC:
            return snprintf(out, n, "CFG-DESC ptr %lu type %02X itfs %u total 0x%04lX", static_cast<unsigned long>(r.c),
                            r.a, r.b, static_cast<unsigned long>(r.d));
        case DS5_ST_ITF:
            return snprintf(out, n, "ITF %u alt %u class %02X sub %02X proto %02X eps %lu", r.a, r.b & 0xFFu, r.b >> 8,
                            static_cast<unsigned>(r.c & 0xFFu), static_cast<unsigned>((r.c >> 8) & 0xFFu),
                            static_cast<unsigned long>(r.c >> 16));
        case DS5_ST_DRV_OPEN:
            return snprintf(out, n, "OPEN drv %u(%s) itf %u ret %lu of 0x%04lX", r.a, driver_name(r.a), r.b,
                            static_cast<unsigned long>(r.c), static_cast<unsigned long>(r.d));
        case DS5_ST_ITF_BOUND:
            return snprintf(out, n, "BOUND itf %u -> drv %u(%s) len %lu", r.b, r.a, driver_name(r.a),
                            static_cast<unsigned long>(r.c));
        case DS5_ST_ITF_NODRV:
            return snprintf(out, n, "NO-DRIVER itf %u -> SET_CONFIGURATION fails", r.a);
        case DS5_ST_EP_OPEN:
            return snprintf(out, n, "EP-OPEN ep %02X %s mps 0x%04X bInterval %lu speed %s validate %lu dcd %lu%s", r.a,
                            xfer_type_name(r.c & 3u), r.b, static_cast<unsigned long>((r.c >> 8) & 0xFFu),
                            speed_name(static_cast<uint8_t>(r.c >> 16)), static_cast<unsigned long>(r.d & 1u),
                            static_cast<unsigned long>((r.d >> 1) & 1u), (r.d & 4u) ? "" : " (endpoint number too high)");
        case DS5_ST_ISO_ALLOC:
            return snprintf(out, n, "ISO-ALLOC ep %02X size %u ok %lu", r.a, r.b, static_cast<unsigned long>(r.c));
        case DS5_ST_ISO_ACT:
            if (!r.d) return snprintf(out, n, "ISO-ACT ep %02X mps %u validate 0 -> FAIL", r.a, r.b);
            return snprintf(out, n, "ISO-ACT ep %02X mps %u ok %lu", r.a, r.b, static_cast<unsigned long>(r.c));
        case DS5_ST_FIFO_INIT:
            return snprintf(out, n, "FIFO-INIT eps %u depth %u grxfsiz 0x%lX top %lu dma %lu in-eps %lu", r.a, r.b,
                            static_cast<unsigned long>(r.c), static_cast<unsigned long>(r.d & 0xFFFFu),
                            static_cast<unsigned long>((r.d >> 16) & 0xFFu), static_cast<unsigned long>(r.d >> 24));
        case DS5_ST_FIFO: {
            const unsigned words = r.c & 0xFFFu;
            const bool ok = (r.c >> 12) & 1u;
            const unsigned fail = (r.c >> 13) & 7u;
            const unsigned grx = r.c >> 16;
            if (fail == 1) {
                return snprintf(out, n, "FIFO ep %02X pkt %u FAIL(endpoint number >= core's endpoint count) grxfsiz 0x%X top %lu",
                                r.a, r.b, grx, static_cast<unsigned long>(r.d));
            }
            return snprintf(out, n, "FIFO ep %02X pkt %u words %u grxfsiz 0x%X top %lu->%lu %s", r.a, r.b, words, grx,
                            static_cast<unsigned long>(r.d & 0xFFFFu), static_cast<unsigned long>(r.d >> 16),
                            ok ? "ok" : "FAIL(TX FIFO room: top < words + grxfsiz)");
        }
        case DS5_ST_FIFO_RX:
            return snprintf(out, n, "FIFO-RX ep %02X need 0x%X grxfsiz 0x%lX top %lu %s", r.a, r.b,
                            static_cast<unsigned long>(r.c & 0xFFFFu), static_cast<unsigned long>(r.d),
                            ((r.c >> 16) & 1u) ? "ok" : "FAIL(RX FIFO would pass top)");
        case DS5_ST_FIFO_EPIN:
            return snprintf(out, n, "FIFO-EPIN ep %02X in-use %u of %lu%s", r.a, r.b, static_cast<unsigned long>(r.c),
                            r.b < r.c ? "" : " FAIL(no IN endpoint left)");
        case DS5_ST_STALL:
            return snprintf(out, n, "STALL ep %02X", r.a);
        case DS5_ST_CLEAR_STALL:
            return snprintf(out, n, "CLEAR-STALL ep %02X", r.a);
        case DS5_ST_ADDR:
            return snprintf(out, n, "ADDR %u", r.a);
        case DS5_ST_RESET_START:
            return snprintf(out, n, "RESET-START DSTS %08lX", static_cast<unsigned long>(r.c));
        case DS5_ST_ENUM_DONE: {
            static const char *const kSpd[] = {"HS", "FS on HS PHY", "LS", "FS"};
            return snprintf(out, n, "ENUM-DONE speed %u (%s) DSTS %08lX", r.a, kSpd[r.a & 3u],
                            static_cast<unsigned long>(r.c));
        }
        case DS5_ST_BUS_RESET:
            return snprintf(out, n, "BUS-RESET %s", speed_name(r.a));
        case DS5_ST_SUSPEND:
            return snprintf(out, n, "SUSPEND (connected %u%s)", r.a, r.a ? "" : ": usbd drops it");
        case DS5_ST_RESUME:
            return snprintf(out, n, "RESUME (connected %u%s)", r.a, r.a ? "" : ": usbd drops it");
        case DS5_ST_UNPLUGGED:
            return snprintf(out, n, "UNPLUGGED");
        case DS5_ST_MOUNT:
            return snprintf(out, n, "MOUNT cfg %u (tud_mount_cb)", r.a);
        case DS5_ST_UNMOUNT: {
            static const char *const kWhy[] = {"?", "SET_CONFIGURATION 0", "unplugged", "deinit"};
            return snprintf(out, n, "UNMOUNT (%s)", kWhy[r.a & 3u]);
        }
        case DS5_ST_CONNECT:
            return snprintf(out, n, "CONNECT (pull-up on) DSTS %08lX", static_cast<unsigned long>(r.c));
        case DS5_ST_DISCONNECT:
            return snprintf(out, n, "DISCONNECT (pull-up off) DSTS %08lX", static_cast<unsigned long>(r.c));
        case DS5_ST_RWAKE:
            return snprintf(out, n, "RWAKE (remote wakeup signalling) DSTS %08lX", static_cast<unsigned long>(r.c));
        case DS5_ST_FEATURE:
            return snprintf(out, n, "FEATURE REMOTE_WAKEUP %s", r.a ? "set" : "clear");
        case DS5_ST_ASSERT:
            return snprintf(out, n, "ASSERT at 0x%08lX (n %lu)", static_cast<unsigned long>(r.c),
                            static_cast<unsigned long>(r.d));
        case DS5_ST_XFER_FAIL:
            return snprintf(out, n, "XFER-FAIL ep %02X len %u", r.a, r.b);
        case DS5_ST_DCD_INIT:
            return snprintf(out, n, "DCD-INIT hs_phy %u dma %u", r.a, r.b);
        case DS5_ST_QUEUE_FULL:
            return snprintf(out, n, "QUEUE-FULL event %u LOST", r.a);
        case DS5_ST_USBD_CFG: {
            set_driver_names(r.b, (r.c >> 24) & 0xFFu);
            int k = snprintf(out, n, "USBD-CFG library built with CFG_TUD_HID %lu CFG_TUD_VENDOR %lu CFG_TUD_AUDIO %lu, "
                             "EP0 %lu, queue %lu, drivers",
                             static_cast<unsigned long>(r.c & 0xFFu), static_cast<unsigned long>((r.c >> 8) & 0xFFu),
                             static_cast<unsigned long>((r.c >> 16) & 0xFFu), static_cast<unsigned long>(r.d & 0xFFFFu),
                             static_cast<unsigned long>(r.d >> 16));
            for (unsigned i = 0; i < g_app_drv_count + g_drv_count && k > 0 && static_cast<size_t>(k) < n; ++i) {
                const int m = snprintf(out + k, n - k, " %u=%s", i, driver_name(i));
                if (m < 0) break;
                k += m;
            }
            if (r.a != g_drv_count && k > 0 && static_cast<size_t>(k) < n) {
                const int m = snprintf(out + k, n - k, " (count %u disagrees with mask)", r.a);
                if (m > 0) k += m;
            }
            return k;
        }
        default:
            return snprintf(out, n, "kind %u a %u b %u c %08lX d %08lX", r.kind, r.a, r.b,
                            static_cast<unsigned long>(r.c), static_cast<unsigned long>(r.d));
    }
}

int format_line(const Rec &r, char *out, size_t n) {
    int k = snprintf(out, n, "[%lu.%03lu] [SETUP] ", static_cast<unsigned long>(r.t_us / 1000u),
                     static_cast<unsigned long>(r.t_us % 1000u));
    if (k < 0 || static_cast<size_t>(k) >= n) return -1;
    int m = format_body(r, out + k, n - k);
    if (m < 0) return -1;
    k += m;
    if (static_cast<size_t>(k) >= n - 1) k = static_cast<int>(n) - 2; // truncated
    out[k++] = '\n';
    out[k] = '\0';
    return k;
}

// Takes the next published record. Returns false if there is none yet.
bool take(uint32_t &tail, uint32_t &lost, Rec &out) {
    const uint32_t head = __atomic_load_n(&g_head, __ATOMIC_ACQUIRE);
    if (head - tail > kRingSize) {
        lost += head - tail - kRingSize;
        tail = head - kRingSize;
    }
    if (tail == head) return false;
    const Rec &slot = g_ring[tail & kRingMask];
    const uint32_t seq = __atomic_load_n(&slot.seq, __ATOMIC_ACQUIRE);
    if (seq != tail + 1) {
        // Not published yet (a writer reserved it and has not finished), or
        // already overwritten by a writer that lapped the reader.
        if (seq != 0 && static_cast<int32_t>(seq - (tail + 1)) > 0) {
            ++lost;
            ++tail;
        }
        return false;
    }
    out.t_us = slot.t_us;
    out.kind = slot.kind;
    out.a = slot.a;
    out.b = slot.b;
    out.c = slot.c;
    out.d = slot.d;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    if (__atomic_load_n(&slot.seq, __ATOMIC_RELAXED) != tail + 1) {
        ++lost; // overwritten while copying
        ++tail;
        return false;
    }
    ++tail;
    return true;
}

void drain_task(void *) {
    char line[192];
    int len = 0;
    uint32_t tail = 0;
    uint32_t lost = 0;

    // Banner, written the same way as any other line. CFG_TUD_* here are this
    // file's (the firmware's) view of tusb_config.h; the USBD-CFG line shows
    // the TinyUSB library's.
    len = snprintf(line, sizeof(line),
                   "[SETUP] trace on: ring %lu records x %u B; firmware sees CFG_TUD_HID %d CFG_TUD_VENDOR %d "
                   "CFG_TUD_AUDIO %d; free internal heap %lu\n",
                   static_cast<unsigned long>(kRingSize), static_cast<unsigned>(sizeof(Rec)), CFG_TUD_HID,
                   CFG_TUD_VENDOR, CFG_TUD_AUDIO,
                   static_cast<unsigned long>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)));
    if (len < 0 || static_cast<size_t>(len) >= sizeof(line)) len = 0;

    for (;;) {
        if (len == 0) {
            if (lost) {
                len = snprintf(line, sizeof(line), "[SETUP] LOST %lu records (ring overflowed before printing)\n",
                               static_cast<unsigned long>(lost));
                lost = 0;
            } else {
                Rec r;
                if (take(tail, lost, r)) {
                    len = format_line(r, line, sizeof(line));
                    if (len < 0) len = 0;
                }
            }
        }
        if (len > 0) {
            // +1: the console turns "\n" into "\r\n". A line longer than the
            // FIFO waits for it to be empty, and then may block for the rest.
            const uint32_t need = static_cast<uint32_t>(len) + 1u;
            const uint32_t room = uart_tx_room();
            if (room >= need || room == SOC_UART_FIFO_LEN) {
                fputs(line, stdout);
                len = 0;
                continue; // try the next record in the same turn
            }
        }
        vTaskDelay(1); // nothing to print, or no room yet: sleep one tick

    }
}

} // namespace

extern "C" {

IRAM_ATTR void ds5_st_rec(uint8_t kind, uint8_t a, uint16_t b, uint32_t c, uint32_t d) {
    const uint32_t i = __atomic_fetch_add(&g_head, 1u, __ATOMIC_RELAXED);
    Rec &r = g_ring[i & kRingMask];
    __atomic_store_n(&r.seq, 0u, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    r.t_us = static_cast<uint32_t>(esp_timer_get_time());
    r.kind = kind;
    r.a = a;
    r.b = b;
    r.c = c;
    r.d = d;
    __atomic_store_n(&r.seq, i + 1u, __ATOMIC_RELEASE);
}

IRAM_ATTR __attribute__((noinline)) void ds5_st_tu_breakpoint(void) {
    const uintptr_t pc = reinterpret_cast<uintptr_t>(__builtin_return_address(0));
    uint32_t n = 0;
    for (int k = 0; k < kAssertSites; ++k) {
        uintptr_t cur = __atomic_load_n(&g_assert_pc[k], __ATOMIC_ACQUIRE);
        if (cur == 0) {
            uintptr_t expected = 0;
            if (__atomic_compare_exchange_n(&g_assert_pc[k], &expected, pc, false, __ATOMIC_ACQ_REL,
                                            __ATOMIC_ACQUIRE)) {
                cur = pc;
            } else {
                cur = expected;
            }
        }
        if (cur == pc) {
            n = __atomic_add_fetch(&g_assert_n[k], 1u, __ATOMIC_RELAXED);
            break;
        }
    }
    if (n == 0) {
        // Table full: log every one, marked n 0.
        __atomic_add_fetch(&g_assert_untracked, 1u, __ATOMIC_RELAXED);
        ds5_st_rec(DS5_ST_ASSERT, 0, 0, static_cast<uint32_t>(pc), 0);
        return;
    }
    if (n <= 8 || (n & (n - 1)) == 0) {
        ds5_st_rec(DS5_ST_ASSERT, 0, 0, static_cast<uint32_t>(pc), n);
    }
}

void ds5_st_start(void) {
    if (g_started) return;
    g_started = true;
    // The caller's (main loop's) priority and core: see the top of this file.
    const UBaseType_t prio = uxTaskPriorityGet(nullptr);
    xTaskCreateStaticPinnedToCore(drain_task, "usb_st_drain", kDrainStackWords, nullptr, prio, g_drain_stack,
                                  &g_drain_tcb, xPortGetCoreID());
}

} // extern "C"

#endif // DS5_USB_SETUP_TRACE
