// USB control-transfer trace (ESP32-S31 DEBUG builds only).
//
// Built with -DDS5_USB_SETUP_TRACE=ON (ports/esp32s31/CMakeLists.txt), which
// defines DS5_USB_SETUP_TRACE=1 for every component, so the hooks patched into
// TinyUSB (ports/esp32s31/patches/tinyusb-setup-trace.patch) and the firmware
// both see it. Without it every DS5_ST() is empty and nothing is compiled in.
//
// A hook only stores five integers and a timestamp into a preallocated RAM
// ring (src/usb_setup_trace.cpp): no printf and no allocation on the USB ISR
// or the tud_task() path. A separate task formats the ring onto the console
// UART as "[<ms>.<us>] [SETUP] ..." lines; see that file for each line's form.

#ifndef DS5_USB_SETUP_TRACE_H
#define DS5_USB_SETUP_TRACE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// What a record is. The meaning of a, b, c and d for each kind is next to it.
enum {
    DS5_ST_SETUP_RX = 1,   // ISR: SETUP packet arrived. c = bytes 0-3, d = bytes 4-7 (wire order)
    DS5_ST_SETUP_SKIP,     // task: SETUP not processed. b = 1: a newer one is queued (a = count left); b = 0: counter already 0
    DS5_ST_SETUP_DONE,     // task: process_setup_received() returned a (1 ok, 0 -> STALL EP0 IN+OUT)
    DS5_ST_DESC,           // GET_DESCRIPTOR resolved. a = type, b = index, c = 1 pointer / 0 NULL / 2 type not served, d = length it reports
    DS5_ST_CTRL_DATA,      // data stage queued. a = direction (1 IN), b = wLength, c = length offered, d = length queued
    DS5_ST_CTRL_STATUS,    // zero-length status queued. a = endpoint address
    DS5_ST_CTRL_QFAIL,     // queueing EP0 failed. a = endpoint, b = 1 data stage / 2 status stage, c = length
    DS5_ST_EP0_DONE,       // EP0 transfer complete (task). a = endpoint, b = result, c = bytes
    DS5_ST_CTRL_CB,        // complete_cb at DATA/ACK. a = stage, b = 1 vendor cb, c = return value
    DS5_ST_CTRL_CB_STALL,  // complete_cb returned false at DATA stage -> STALL EP0
    DS5_ST_VENDOR,         // tud_vendor_control_xfer_cb at SETUP. c = return value
    DS5_ST_CLASS,          // class driver control_xfer_cb at SETUP. a = driver index, b = bRequest, c = return value
    DS5_ST_STD_ITF_FALLBACK, // class driver refused a standard interface request; usbd answered. a = bRequest
    DS5_ST_SET_CONFIG,     // SET_CONFIGURATION. a = new cfg, b = previous cfg
    DS5_ST_SET_CONFIG_RES, // process_set_config() result. a = cfg, c = 1 ok / 0 failed (-> STALL)
    DS5_ST_CFG_DESC,       // config descriptor for SET_CONFIGURATION. a = bDescriptorType, b = bNumInterfaces, c = 1 if pointer, d = wTotalLength
    DS5_ST_ITF,            // interface in the config. a = bInterfaceNumber, b = alt | class << 8, c = subclass | protocol << 8 | numEP << 16
    DS5_ST_DRV_OPEN,       // driver->open(). a = driver index, b = interface, c = returned length, d = remaining length
    DS5_ST_ITF_BOUND,      // interface bound. a = driver index, b = interface, c = length consumed
    DS5_ST_ITF_NODRV,      // no driver claimed the interface -> SET_CONFIGURATION fails. a = interface
    DS5_ST_EP_OPEN,        // usbd_edpt_open(). a = endpoint, b = wMaxPacketSize, c = type | bInterval << 8 | speed << 16, d = validate | dcd << 1 | num_ok << 2
    DS5_ST_ISO_ALLOC,      // usbd_edpt_iso_alloc(). a = endpoint, b = largest packet, c = result
    DS5_ST_ISO_ACT,        // usbd_edpt_iso_activate(). a = endpoint, b = packet size, c = result, d = validate passed
    DS5_ST_FIFO_INIT,      // dfifo_device_init(). a = ep_count, b = otg_dfifo_depth, c = grxfsiz, d = dfifo_top | dma << 16 | ep_in_count << 24
    DS5_ST_FIFO,           // dfifo_alloc() IN. a = endpoint, b = packet size, c = words | ok << 12 | failed check << 13 (1 ep number, 4 room) | grxfsiz << 16, d = top before | top after << 16
    DS5_ST_FIFO_RX,        // dfifo_alloc() OUT. a = endpoint, b = new grxfsiz needed, c = grxfsiz before | ok << 16, d = dfifo_top
    DS5_ST_FIFO_EPIN,      // dfifo_alloc() IN count. a = endpoint, b = allocated before, c = ep_in_count
    DS5_ST_STALL,          // dcd_edpt_stall(). a = endpoint
    DS5_ST_CLEAR_STALL,    // dcd_edpt_clear_stall(). a = endpoint
    DS5_ST_ADDR,           // dcd_set_address(). a = address
    DS5_ST_RESET_START,    // ISR USBRST (start of bus reset). c = DSTS
    DS5_ST_ENUM_DONE,      // ISR ENUMDNE (end of reset). a = DSTS enum speed, c = DSTS
    DS5_ST_BUS_RESET,      // event: bus reset at speed a (tusb_speed_t)
    DS5_ST_SUSPEND,        // event: suspend. a = 1 if usbd treats the device as connected (event delivered)
    DS5_ST_RESUME,         // event: resume. a = connected
    DS5_ST_UNPLUGGED,      // event: unplugged
    DS5_ST_MOUNT,          // tud_mount_cb() about to be called. a = cfg
    DS5_ST_UNMOUNT,        // tud_umount_cb() about to be called. a = reason (1 SET_CONFIGURATION 0, 2 unplugged, 3 deinit)
    DS5_ST_CONNECT,        // dcd_connect() (pull-up on). c = DSTS
    DS5_ST_DISCONNECT,     // dcd_disconnect() (pull-up off). c = DSTS
    DS5_ST_RWAKE,          // dcd_remote_wakeup() (resume signalling). c = DSTS
    DS5_ST_FEATURE,        // SET/CLEAR_FEATURE(DEVICE_REMOTE_WAKEUP). a = 1 set / 0 clear
    DS5_ST_ASSERT,         // TU_ASSERT / TU_BREAKPOINT hit. c = return address, d = occurrences so far at that address
    DS5_ST_XFER_FAIL,      // usbd_edpt_xfer(): DCD refused the transfer. a = endpoint, b = length
    DS5_ST_DCD_INIT,       // dcd_init(). a = 1 if HS PHY, b = 1 if DMA
    DS5_ST_QUEUE_FULL,     // usbd event queue full: the event is LOST. a = dcd event id
    DS5_ST_USBD_CFG,       // tud_rhport_init(): the class drivers the TinyUSB LIBRARY was compiled with. a = built-in driver count,
                           // b = enabled mask in usbd order (bit 0 CDC, 1 MSC, 2 HID, 3 AUDIO, 4 VIDEO, 5 MIDI, 6 MIDI2, 7 VENDOR, ...),
                           // c = CFG_TUD_HID | CFG_TUD_VENDOR << 8 | CFG_TUD_AUDIO << 16 | app drivers << 24, d = EP0 size | queue size << 16
    DS5_ST_KIND_COUNT
};

#if defined(DS5_USB_SETUP_TRACE) && DS5_USB_SETUP_TRACE

void ds5_st_rec(uint8_t kind, uint8_t a, uint16_t b, uint32_t c, uint32_t d);
// TinyUSB's TU_ASSERT / TU_BREAKPOINT hook (CFG_TUSB_DEBUG_BREAKPOINT in tusb_config.h).
void ds5_st_tu_breakpoint(void);
// Starts the task that prints the ring. Safe to call more than once.
void ds5_st_start(void);

#define DS5_ST(kind, a, b, c, d) \
    ds5_st_rec((uint8_t) (kind), (uint8_t) (a), (uint16_t) (b), (uint32_t) (c), (uint32_t) (d))

#else

#define DS5_ST(kind, a, b, c, d) do {} while (0)

#endif

#ifdef __cplusplus
}
#endif

#endif // DS5_USB_SETUP_TRACE_H
