/*
 * TinyUSB device-controller driver (DCD) for the Bouffalo BL616 USB 2.0
 * high-speed device controller.
 *
 * Adapted from the device half of Bouffalo Lab's CherryUSB port,
 * drivers/lhal/src/bflb_usb_v2.c in bouffalo_sdk (bl_mcu_sdk), which is
 * Copyright (c) Bouffalo Lab and licensed under the Apache License, Version 2.0
 * (http://www.apache.org/licenses/LICENSE-2.0). The register sequences (PHY
 * power-up, controller init, FIFO/endpoint mapping, VDMA transfers, interrupt
 * groups) are taken from that file; the CherryUSB event calls are replaced by
 * TinyUSB's dcd_event_* and the API by TinyUSB's dcd_* (src/device/dcd.h).
 * Changes from the original: TinyUSB API, deferred start (below), DMA buffers
 * through the non-cacheable RAM alias, BL616 only.
 *
 * Controller facts this driver relies on (read from the SDK driver):
 *  - Endpoints 1-4 only, besides EP0. Each endpoint NUMBER owns one 512-byte
 *    FIFO (F0-F3), so each number is used in one direction only. The
 *    DualSense descriptor already uses 0x01 OUT, 0x82 IN, 0x03 OUT, 0x84 IN.
 *  - Transfers go through the controller's VDMA, one channel per FIFO plus
 *    one for EP0 (CXF); completion is the VDMA-complete interrupt.
 *
 * Start order: dcd_init() only records state. The controller is powered up by
 * bl616_dcd_start(), called once Bluetooth is up (bt_transport_bl616.cpp), with
 * the USB clock re-applied first: on this board, starting USB before Bluetooth
 * init lost the port during Bluetooth bring-up. GPIO32/33 are never touched
 * (not led out on QFN40); the USB PHY needs no pin mux.
 *
 * Speed: the controller is allowed the speed TinyUSB is initialised for
 * (rh_init->speed, port::kUsbSpeed, high on this port): high speed clears
 * DEV_CTL FORCE_FS and sets the high-speed SOF timer, as the SDK driver does
 * with CONFIG_USB_HS; full speed sets FORCE_FS and the full-speed timer.
 * The bus reset interrupt comes BEFORE the high-speed chirp: the debug log of
 * variant O read "full" (spd_typ 0, hs_en 0) at the reset and "high" (spd_typ
 * 2, hs_en 1) at the first SETUP. So the reset is reported to TinyUSB in two
 * edges: DCD_EVENT_BUS_RESET_START at the interrupt (the stack stops using its
 * endpoints), DCD_EVENT_BUS_RESET_END with the speed once the bus runs again
 * (reset_end_take_due: the SOF frame number has changed twice since the
 * reset, which the host's 10 ms reset recovery always allows before its first
 * SETUP). If a SETUP still arrives first, the END goes out before it and the
 * SETUP is handed to TinyUSB after the END has been processed
 * (reset_end_deliver_setup).
 * The SDK's own stack reads the speed the same way, late: CherryUSB's
 * usbd_core.c takes usbd_get_port_speed() at GET_DESCRIPTOR, "before we get
 * device descriptor, we have known steady port speed". Not run on hardware.
 */

#include "tusb_option.h"

#if CFG_TUD_ENABLED

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "device/dcd.h"
#include "device/usbd_pvt.h" /* usbd_defer_func(), for a SETUP that beats the reset's end */

#include "bflb_core.h"
#include "bflb_clock.h"
#include "bflb_irq.h"
#include "bflb_l1c.h"
#include "bflb_mtimer.h"
#include "bl616_glb.h"
#include "hardware/usb_v2_reg.h"

#ifndef BL616
#error "dcd_bl616.c is for the BL616"
#endif

#define BFLB_USB_BASE           ((uint32_t)0x20072000)
#define BFLB_PDS_BASE           ((uint32_t)0x2000E000)
#define BFLB_USB_IRQ_NUM        37
#define PDS_USB_CTL_OFFSET      (0x500) /* usb_ctl */
#define PDS_USB_PHY_CTRL_OFFSET (0x504) /* usb_phy_ctrl */

/* 0x500 : usb_ctl */
#define PDS_REG_USB_SW_RST_N   (1 << 0U)
#define PDS_REG_USB_EXT_SUSP_N (1 << 1U)
#define PDS_REG_USB_WAKEUP     (1 << 2U)
#define PDS_REG_USB_IDDIG      (1 << 5U)

/* 0x504 : usb_phy_ctrl */
#define PDS_REG_USB_PHY_PONRST       (1 << 0U)
#define PDS_REG_USB_PHY_XTLSEL_SHIFT (2U)
#define PDS_REG_USB_PHY_XTLSEL_MASK  (0x3 << PDS_REG_USB_PHY_XTLSEL_SHIFT)
#define PDS_REG_PU_USB20_PSW         (1 << 6U)

#define USB_SOF_TIMER_MASK_AFTER_RESET_HS (0x44C)
#define USB_SOF_TIMER_MASK_AFTER_RESET_FS (0x2710)

#define USB_FIFO_F0  0
#define USB_FIFO_F1  1
#define USB_FIFO_F2  2
#define USB_FIFO_F3  3
#define USB_FIFO_CXF 0xff

#define USB_FIFO_DIR_BID 2

#define EP_COUNT 5 /* EP0 + EP1-4 */

typedef struct {
    uint16_t mps;
    uint8_t type;
    bool enable;
    volatile bool active;
    uint8_t *buf;
    uint16_t len;
    /* Variant U: an isochronous IN transfer of zero bytes, completed by this
     * driver one frame later instead of by the controller (iso_zlp_service). */
    volatile bool zlp_deferred;
    uint32_t zlp_sfn; /* SOF frame number when it was armed */
    uint32_t zlp_us;  /* machine timer when it was armed */
} ep_state_t;

static ep_state_t ep_in[EP_COUNT];
static ep_state_t ep_out[EP_COUNT];

/* Variant U, production too: isochronous IN zero-length transfers completed by
 * the driver (iso_zlp_service), and zero-length-sent interrupts that arrived
 * for an isochronous IN endpoint and were ignored. */
static volatile uint32_t g_iso_zlp_soft;
static volatile uint32_t g_iso_tx0_ignored;

/* The VDMA writes the SETUP packet here; keep it out of the data cache. */
static __attribute__((section(".noncacheable"), aligned(4))) uint8_t setup_buf[8];

static volatile bool g_started;
/* Full speed forced (DEV_CTL FORCE_FS) unless TinyUSB is initialised for high
 * speed; set by dcd_init(), which runs before bl616_dcd_start(). */
static volatile bool g_force_fs = true;
/* A bus reset whose end (and speed) TinyUSB has not been told yet, and the SOF
 * frame numbers seen since it (reset_end_take_due). */
static volatile bool g_reset_end_pending;
static volatile uint8_t g_reset_sfn_changes;
static volatile uint32_t g_reset_sfn_last;
/* A SETUP that arrived before the reset's end was reported waits here for
 * TinyUSB (reset_end_deliver_setup). */
static uint8_t g_held_setup[8];
static volatile bool g_want_connected;
static volatile bool g_int_enabled;
static volatile bool g_remote_wakeup_pending;

/* Every wait on the controller is bounded (wait_reg_clear below). A wait that
 * times out is counted here, in production too, and in the debug build logged
 * with the register it was polling. */
static volatile uint32_t g_wait_timeouts;
/* A SETUP arrived while a control VDMA was still armed (the host abandoned a
 * control transfer); that VDMA was stopped before the SETUP was read. */
static volatile uint32_t g_cx_vdma_preempted;

/* The SETUP packet is already in the control FIFO when its interrupt fires, so
 * the 8-byte VDMA read completes in microseconds; 1 ms is far beyond that. */
#define DCD_SETUP_READ_TIMEOUT_US 1000u
/* The controller's soft reset, at start-up only. */
#define DCD_SOFT_RESET_TIMEOUT_US 10000u

/* ---------------------------------------------------------------- helpers */

/* Polls until every bit of mask is clear at addr, for at most timeout_us.
 * Returns true if the bits cleared; false on timeout, counted, and in the debug
 * build logged as "[usb] t=T TIMEOUT waiting for <what> (reg=0x...)". Safe in
 * the interrupt: the machine timer is read directly. */
static bool wait_reg_clear(uint32_t addr, uint32_t mask, uint32_t timeout_us, const char *what)
{
    uint64_t const t0 = bflb_mtimer_get_time_us();
    uint32_t regval;
    while ((regval = getreg32(addr)) & mask) {
        if (bflb_mtimer_get_time_us() - t0 >= timeout_us) {
            g_wait_timeouts++;
            (void)what;
            return false;
        }
    }
    return true;
}

/* TinyUSB's endpoint buffers are placed in .noncacheable (bl616_tusb_mem.h).
 * Anything else that reaches the VDMA through the cached RAM alias
 * (0x6xxxxxxx) is cleaned before a transmit and invalidated after a receive. */
static inline bool addr_is_cached(const void *p)
{
    return (((uintptr_t)p) & 0xF0000000u) == 0x60000000u;
}

static void reset_fifo(uint8_t fifo)
{
    uint32_t regval;

    if (fifo == USB_FIFO_CXF) {
        regval = getreg32(BFLB_USB_BASE + USB_DEV_CXCFE_OFFSET);
        regval |= USB_CX_CLR;
        putreg32(regval, BFLB_USB_BASE + USB_DEV_CXCFE_OFFSET);
    } else {
        regval = getreg32(BFLB_USB_BASE + USB_DEV_FIBC0_OFFSET + 4 * fifo);
        regval |= USB_FFRST0_HOV;
        putreg32(regval, BFLB_USB_BASE + USB_DEV_FIBC0_OFFSET + 4 * fifo);
    }
}

static void set_ep_fifomap(uint8_t ep_idx, uint8_t fifo)
{
    uint32_t regaddr = BFLB_USB_BASE + USB_DEV_EPMAP0_OFFSET;
    uint32_t regval = getreg32(regaddr);

    regval &= ~(0xff << ((ep_idx - 1) * 8));
    regval |= (fifo << ((ep_idx - 1) * 8));
    regval |= (fifo << ((ep_idx - 1) * 8 + 4));
    putreg32(regval, regaddr);
}

static void set_fifo_epmap(uint8_t fifo, uint8_t ep_idx, uint8_t dir)
{
    uint32_t regaddr = BFLB_USB_BASE + USB_DEV_FMAP_OFFSET;
    uint32_t regval = getreg32(regaddr);

    regval &= ~(0x3f << (fifo * 8));
    regval |= (ep_idx << (fifo * 8));
    regval |= (dir << (fifo * 8 + 4));
    putreg32(regval, regaddr);
}

static void set_outep_mps(uint8_t ep_idx, uint16_t mps)
{
    uint32_t regval = getreg32(BFLB_USB_BASE + USB_DEV_OUTMPS1_OFFSET + (ep_idx - 1) * 4);
    regval &= ~USB_MAXPS_OEP1_MASK;
    regval |= mps;
    putreg32(regval, BFLB_USB_BASE + USB_DEV_OUTMPS1_OFFSET + (ep_idx - 1) * 4);
}

static void set_inep_mps(uint8_t ep_idx, uint16_t mps)
{
    uint32_t regval = getreg32(BFLB_USB_BASE + USB_DEV_INMPS1_OFFSET + (ep_idx - 1) * 4);
    regval &= ~USB_MAXPS_IEP1_MASK;
    regval |= mps;
    putreg32(regval, BFLB_USB_BASE + USB_DEV_INMPS1_OFFSET + (ep_idx - 1) * 4);
}

static void set_mult(uint8_t ep_idx, uint8_t mult)
{
    uint32_t regval = getreg32(BFLB_USB_BASE + USB_DEV_INMPS1_OFFSET + (ep_idx - 1) * 4);
    regval &= ~USB_TX_NUM_HBW_IEP1_MASK;
    regval |= (mult << USB_TX_NUM_HBW_IEP1_SHIFT);
    putreg32(regval, BFLB_USB_BASE + USB_DEV_INMPS1_OFFSET + (ep_idx - 1) * 4);
}

static uint8_t get_fifo_ep(uint8_t fifo)
{
    uint32_t regval = (getreg32(BFLB_USB_BASE + USB_DEV_FMAP_OFFSET) & (0xf << (fifo * 8)));
    return (uint8_t)(regval >> (fifo * 8));
}

static void fifo_config(uint8_t fifo, uint8_t ep_type, uint16_t block_size, uint8_t block_num, bool fifo_en)
{
    uint32_t regaddr = BFLB_USB_BASE + USB_DEV_FCFG_OFFSET;
    uint32_t regval = getreg32(regaddr);

    regval &= ~(0x3f << (fifo * 8));
    regval |= (ep_type << (fifo * 8 + 0));
    regval |= ((block_num - 1) << (fifo * 8 + 2));
    if (block_size == 1024) {
        regval |= (1 << (fifo * 8 + 4));
    }
    if (fifo_en) {
        regval |= (1 << (fifo * 8 + 5));
    }
    putreg32(regval, regaddr);
}

static void vdma_regs(uint8_t fifo, uint32_t *ctrl, uint32_t *mem)
{
    if (fifo == USB_FIFO_CXF) {
        *ctrl = BFLB_USB_BASE + USB_VDMA_CXFPS1_OFFSET;
        *mem = BFLB_USB_BASE + USB_VDMA_CXFPS2_OFFSET;
    } else {
        *ctrl = BFLB_USB_BASE + USB_VDMA_F0PS1_OFFSET + fifo * 8;
        *mem = BFLB_USB_BASE + USB_VDMA_F0PS2_OFFSET + fifo * 8;
    }
}

static void vdma_start(uint8_t fifo, const uint8_t *data, uint32_t len, bool to_fifo)
{
    uint32_t ctrl, mem;
    vdma_regs(fifo, &ctrl, &mem);

    uint32_t regval = getreg32(ctrl);
    regval &= ~USB_VDMA_LEN_CXF_MASK;
    regval &= ~USB_VDMA_IO_CXF;
    if (to_fifo) {
        regval |= USB_VDMA_TYPE_CXF;
    } else {
        regval &= ~USB_VDMA_TYPE_CXF;
    }
    regval |= (len << USB_VDMA_LEN_CXF_SHIFT);
    putreg32(regval, ctrl);

    putreg32((uint32_t)(uintptr_t)data, mem);

    regval = getreg32(ctrl);
    regval |= USB_VDMA_START_CXF;
    putreg32(regval, ctrl);
}

/* Drop a VDMA transfer still armed on a FIFO (an OUT read the host never
 * filled), before the endpoint is reconfigured on an alternate-setting or
 * configuration change. */
static void vdma_stop(uint8_t fifo)
{
    uint32_t ctrl, mem;
    vdma_regs(fifo, &ctrl, &mem);
    uint32_t regval = getreg32(ctrl);
    if (regval & USB_VDMA_START_CXF) {
        putreg32(regval & ~USB_VDMA_START_CXF, ctrl);
    }
}

static uint32_t vdma_remain(uint8_t fifo)
{
    uint32_t ctrl, mem;
    vdma_regs(fifo, &ctrl, &mem);
    return (getreg32(ctrl) & USB_VDMA_LEN_CXF_MASK) >> USB_VDMA_LEN_CXF_SHIFT;
}

static inline void control_transfer_done(void)
{
    uint32_t regval = getreg32(BFLB_USB_BASE + USB_DEV_CXCFE_OFFSET);
    regval |= USB_CX_DONE;
    putreg32(regval, BFLB_USB_BASE + USB_DEV_CXCFE_OFFSET);
}

static inline void send_zlp(uint8_t ep_idx)
{
    uint32_t regval = getreg32(BFLB_USB_BASE + USB_DEV_INMPS1_OFFSET + (ep_idx - 1) * 4);
    regval |= USB_TX0BYTE_IEP1;
    putreg32(regval, BFLB_USB_BASE + USB_DEV_INMPS1_OFFSET + (ep_idx - 1) * 4);
}

/* Withdraws a zero-length IN request the controller has not sent, and clears
 * its sent-status bit. Variant T's log read INMPS2 = 0x000080c4 at the second
 * and third mic opens (t=122750, 131062): the TX0BYTE bit set at the first
 * open (t=53386) was still pending 69 s later. */
static inline void cancel_zlp(uint8_t ep_idx)
{
    uint32_t regval = getreg32(BFLB_USB_BASE + USB_DEV_INMPS1_OFFSET + (ep_idx - 1) * 4);
    if (regval & USB_TX0BYTE_IEP1) {
        putreg32(regval & ~USB_TX0BYTE_IEP1, BFLB_USB_BASE + USB_DEV_INMPS1_OFFSET + (ep_idx - 1) * 4);
    }
    putreg32(1u << (ep_idx - 1), BFLB_USB_BASE + USB_DEV_TXZ_OFFSET);
}

/* Variant U: isochronous IN with nothing to send.
 *
 * TinyUSB's audio driver arms a zero-length IN transfer when the mic stream
 * opens (audio_device.c, audiod_set_interface: "Schedule first transmit ...
 * a ZLP is loaded"), and again whenever its FIFO is empty, and it moves on to
 * real samples only when that transfer completes. This driver used to send it
 * with the controller's TX0BYTE request and complete it on the TX0BYTE
 * interrupt. Variant T measured the result: ep 0x82 armed 3 times, all
 * len=0, completed 0 times in 3.5 minutes, the TX0BYTE request still pending
 * at the next open; so the mic endpoint never carried a sample.
 *
 * Here the zero-length transfer is not handed to the controller at all. It is
 * completed by the driver once the bus has moved on a frame (the SOF frame
 * number changed, or 1 ms passed), from the USB interrupt and from the main
 * loop (bl616_dcd_poll). TinyUSB then arms the next packet from its FIFO,
 * which audio_loop() fills one 1 ms slice at a time. An IN token that finds
 * the FIFO empty in that one frame gets whatever the controller sends for an
 * empty isochronous FIFO, which isochronous transfers tolerate.
 *
 * Returns a bit per endpoint number whose transfer is now complete; the
 * caller reports them (with the controller interrupt masked or from it). */
static uint8_t iso_zlp_take_due(void)
{
    uint8_t due = 0;
    uint32_t const sfn = getreg32(BFLB_USB_BASE + USB_DEV_SFN_OFFSET) & USB_SOFN_MASK;
    uint32_t const us = (uint32_t)bflb_mtimer_get_time_us();
    for (uint8_t i = 1; i < EP_COUNT; i++) {
        ep_state_t *ep = &ep_in[i];
        if (!ep->zlp_deferred) {
            continue;
        }
        if (sfn == ep->zlp_sfn && (uint32_t)(us - ep->zlp_us) < 1000u) {
            continue;
        }
        ep->zlp_deferred = false;
        ep->active = false;
        g_iso_zlp_soft++;
        due |= (uint8_t)(1u << i);
    }
    return due;
}

static void iso_zlp_report(uint8_t due, bool in_isr)
{
    for (uint8_t i = 1; i < EP_COUNT; i++) {
        if (due & (1u << i)) {
            dcd_event_xfer_complete(0, (uint8_t)(i | TUSB_DIR_IN_MASK), 0, XFER_RESULT_SUCCESS, in_isr);
        }
    }
}

static uint32_t group_intstatus(uint8_t group)
{
    switch (group) {
        case 0:
            return getreg32(BFLB_USB_BASE + USB_DEV_ISG0_OFFSET) & ~getreg32(BFLB_USB_BASE + USB_DEV_MISG0_OFFSET);
        case 2:
            return getreg32(BFLB_USB_BASE + USB_DEV_ISG2_OFFSET) & ~getreg32(BFLB_USB_BASE + USB_DEV_MISG2_OFFSET);
        case 3:
            return getreg32(BFLB_USB_BASE + USB_DEV_ISG3_OFFSET) & ~getreg32(BFLB_USB_BASE + USB_DEV_MISG3_OFFSET);
        default:
            return 0;
    }
}

static void group_int_clear(uint8_t group, uint32_t bits)
{
    switch (group) {
        case 0:
            putreg32(bits, BFLB_USB_BASE + USB_DEV_ISG0_OFFSET);
            break;
        case 2:
            putreg32(bits, BFLB_USB_BASE + USB_DEV_ISG2_OFFSET);
            break;
        case 3:
            putreg32(bits, BFLB_USB_BASE + USB_DEV_ISG3_OFFSET);
            break;
        default:
            break;
    }
}

static tusb_speed_t port_speed(void)
{
    uint32_t speed = (getreg32(BFLB_USB_BASE + USB_OTG_CSR_OFFSET) & USB_SPD_TYP_HOV_POV_MASK) >> USB_SPD_TYP_HOV_POV_SHIFT;
    if (speed == 0) {
        return TUSB_SPEED_FULL;
    } else if (speed == 1) {
        return TUSB_SPEED_LOW;
    }
    return TUSB_SPEED_HIGH;
}

/* ------------------------------------------------------- bus reset, two edges
 *
 * The bus reset interrupt arrives before the high-speed chirp, so the speed is
 * not known there (header comment). TinyUSB is given the reset's START at the
 * interrupt and its END, with the speed, once the bus is running again. */

/* Called with the controller interrupt masked or from it. True once the SOF
 * frame number has changed twice since the reset: by then SOFs are flowing at
 * the negotiated speed. Two changes rather than one, so that a frame number the
 * controller might clear during the reset itself does not count as the bus
 * running. */
static bool reset_end_take_due(void)
{
    if (!g_reset_end_pending) {
        return false;
    }
    uint32_t const sfn = getreg32(BFLB_USB_BASE + USB_DEV_SFN_OFFSET) & USB_SOFN_MASK;
    if (sfn == g_reset_sfn_last) {
        return false;
    }
    g_reset_sfn_last = sfn;
    if (++g_reset_sfn_changes < 2u) {
        return false;
    }
    g_reset_end_pending = false;
    return true;
}

/* Reports the reset's end with the speed the controller now reads. Called
 * with the controller interrupt masked (bl616_dcd_poll, interrupts globally
 * off) or from it; in_isr is true in both, so TinyUSB's queue takes no lock of
 * its own (OPT_OS_NONE). */
static void reset_end_report(void)
{
    dcd_event_bus_reset(0, port_speed(), true); /* DCD_EVENT_BUS_RESET_END */
}

/* Runs in tud_task, after TinyUSB has processed the reset's END: a SETUP that
 * arrived before the END could be reported. Queued behind the END on purpose:
 * TinyUSB's reset handling (usbd_reset) zeroes its count of queued SETUPs, so a
 * SETUP queued with the END, before TinyUSB processed it, would be dropped. */
static void reset_end_deliver_setup(void *param)
{
    (void)param;
    uintptr_t const flags = bflb_irq_save();
    dcd_event_setup_received(0, g_held_setup, true);
    bflb_irq_restore(flags);
}


static void reset_all_fifos(void)
{
    reset_fifo(USB_FIFO_F0);
    reset_fifo(USB_FIFO_F1);
    reset_fifo(USB_FIFO_F2);
    reset_fifo(USB_FIFO_F3);
    reset_fifo(USB_FIFO_CXF);
}

static void ep0_reset_state(void)
{
    memset(ep_in, 0, sizeof(ep_in));
    memset(ep_out, 0, sizeof(ep_out));
    ep_in[0].mps = CFG_TUD_ENDPOINT0_SIZE;
    ep_in[0].enable = true;
    ep_out[0].mps = CFG_TUD_ENDPOINT0_SIZE;
    ep_out[0].enable = true;
}

/* ------------------------------------------------------------- PHY/controller */

static void phy_init(void)
{
    uint32_t regval;

    regval = getreg32(BFLB_PDS_BASE + PDS_USB_PHY_CTRL_OFFSET);
    regval &= ~PDS_REG_USB_PHY_XTLSEL_MASK;
    putreg32(regval, BFLB_PDS_BASE + PDS_USB_PHY_CTRL_OFFSET);

    regval = getreg32(BFLB_PDS_BASE + PDS_USB_PHY_CTRL_OFFSET);
    regval |= PDS_REG_PU_USB20_PSW;
    putreg32(regval, BFLB_PDS_BASE + PDS_USB_PHY_CTRL_OFFSET);

    regval = getreg32(BFLB_PDS_BASE + PDS_USB_PHY_CTRL_OFFSET);
    regval |= PDS_REG_USB_PHY_PONRST;
    putreg32(regval, BFLB_PDS_BASE + PDS_USB_PHY_CTRL_OFFSET);

    bflb_mtimer_delay_us(1);

    regval = getreg32(BFLB_PDS_BASE + PDS_USB_CTL_OFFSET);
    regval &= ~PDS_REG_USB_SW_RST_N;
    putreg32(regval, BFLB_PDS_BASE + PDS_USB_CTL_OFFSET);

    bflb_mtimer_delay_us(1);

    regval = getreg32(BFLB_PDS_BASE + PDS_USB_CTL_OFFSET);
    regval |= PDS_REG_USB_EXT_SUSP_N;
    putreg32(regval, BFLB_PDS_BASE + PDS_USB_CTL_OFFSET);

    bflb_mtimer_delay_ms(3); /* wait UCLK, 1.2 ms */

    regval = getreg32(BFLB_PDS_BASE + PDS_USB_CTL_OFFSET);
    regval |= PDS_REG_USB_SW_RST_N;
    putreg32(regval, BFLB_PDS_BASE + PDS_USB_CTL_OFFSET);

    bflb_mtimer_delay_ms(2);
}

static void apply_connect(bool connected)
{
    uint32_t regval = getreg32(BFLB_USB_BASE + USB_PHY_TST_OFFSET);
    if (connected) {
        regval &= ~USB_UNPLUG;
    } else {
        regval |= USB_UNPLUG;
    }
    putreg32(regval, BFLB_USB_BASE + USB_PHY_TST_OFFSET);
}

static void usb_isr(int irq, void *arg)
{
    (void)irq;
    (void)arg;
    dcd_int_handler(0);
}

static void controller_init(void)
{
    uint32_t regval;

    phy_init();

    bflb_irq_attach(BFLB_USB_IRQ_NUM, usb_isr, NULL);

    /* disable device-A for host */
    regval = getreg32(BFLB_PDS_BASE + PDS_USB_CTL_OFFSET);
    regval |= PDS_REG_USB_IDDIG;
    putreg32(regval, BFLB_PDS_BASE + PDS_USB_CTL_OFFSET);

    /* disable global irq */
    regval = getreg32(BFLB_USB_BASE + USB_DEV_CTL_OFFSET);
    regval &= ~USB_GLINT_EN_HOV;
    putreg32(regval, BFLB_USB_BASE + USB_DEV_CTL_OFFSET);

    apply_connect(false);

    regval = getreg32(BFLB_USB_BASE + USB_DEV_CTL_OFFSET);
    regval &= ~USB_CAP_RMWAKUP;
    regval |= USB_CHIP_EN_HOV;
    putreg32(regval, BFLB_USB_BASE + USB_DEV_CTL_OFFSET);

    regval = getreg32(BFLB_USB_BASE + USB_DEV_CTL_OFFSET);
    if (g_force_fs) {
        regval |= USB_FORCE_FS;
    } else {
        regval &= ~USB_FORCE_FS;
    }
    putreg32(regval, BFLB_USB_BASE + USB_DEV_CTL_OFFSET);

    regval = getreg32(BFLB_USB_BASE + USB_DEV_CTL_OFFSET);
    regval |= USB_SFRST_HOV;
    putreg32(regval, BFLB_USB_BASE + USB_DEV_CTL_OFFSET);
    if (!wait_reg_clear(BFLB_USB_BASE + USB_DEV_CTL_OFFSET, USB_SFRST_HOV, DCD_SOFT_RESET_TIMEOUT_US,
                        "the controller soft reset (DEV_CTL SFRST)")) {
        /* Carry on: the configuration below is still written, and a controller
         * that never leaves reset simply does not enumerate. */
        printf("[USB] controller soft reset did not complete in %u us\r\n", (unsigned)DCD_SOFT_RESET_TIMEOUT_US);
    }

    regval = getreg32(BFLB_USB_BASE + USB_DEV_ADR_OFFSET);
    regval &= ~USB_AFT_CONF;
    putreg32(regval, BFLB_USB_BASE + USB_DEV_ADR_OFFSET);

    regval = getreg32(BFLB_USB_BASE + USB_DEV_SMT_OFFSET);
    regval &= ~USB_SOFMT_MASK;
    regval |= g_force_fs ? USB_SOF_TIMER_MASK_AFTER_RESET_FS : USB_SOF_TIMER_MASK_AFTER_RESET_HS;
    putreg32(regval, BFLB_USB_BASE + USB_DEV_SMT_OFFSET);

    /* group 0: SETUP only (the others masked), as the SDK driver */
    regval = getreg32(BFLB_USB_BASE + USB_DEV_MISG0_OFFSET);
    regval &= ~USB_MCX_SETUP_INT;
    regval |= USB_MCX_IN_INT;
    regval |= (1 << 3);
    regval |= USB_MCX_OUT_INT;
    regval |= USB_MCX_COMFAIL_INT;
    regval |= USB_MCX_COMABORT_INT;
    putreg32(regval, BFLB_USB_BASE + USB_DEV_MISG0_OFFSET);

    /* group 1: every FIFO interrupt masked (completion is VDMA-driven) */
    putreg32(0xffffffff, BFLB_USB_BASE + USB_DEV_MISG1_OFFSET);

    /* group 2: reset, suspend, resume, zero-length IN/OUT */
    regval = 0xffffffff;
    regval &= ~USB_MUSBRST_INT;
    regval &= ~USB_MSUSP_INT;
    regval &= ~USB_MRESM_INT;
    regval &= ~USB_MTX0BYTE_INT;
    regval &= ~USB_MRX0BYTE_INT;
    putreg32(regval, BFLB_USB_BASE + USB_DEV_MISG2_OFFSET);

    /* group 3: VDMA complete, EP0 and F0-F3 */
    regval = 0xffffffff;
    regval &= ~(USB_MVDMA_CMPLT_CXF | USB_MVDMA_CMPLT_F0 | USB_MVDMA_CMPLT_F1 | USB_MVDMA_CMPLT_F2 | USB_MVDMA_CMPLT_F3);
    putreg32(regval, BFLB_USB_BASE + USB_DEV_MISG3_OFFSET);

    regval = getreg32(BFLB_USB_BASE + USB_DEV_MIGR_OFFSET);
    regval &= ~(USB_MINT_G0 | USB_MINT_G1 | USB_MINT_G2 | USB_MINT_G3 | USB_MINT_G4);
    putreg32(regval, BFLB_USB_BASE + USB_DEV_MIGR_OFFSET);

    regval = getreg32(BFLB_USB_BASE + USB_GLB_INT_OFFSET);
    regval |= USB_MHC_INT;
    regval |= USB_MOTG_INT;
    regval &= ~USB_MDEV_INT;
    putreg32(regval, BFLB_USB_BASE + USB_GLB_INT_OFFSET);

    group_int_clear(2, 0x3ff);
    group_int_clear(3, 0xffffffff);

    for (uint8_t i = 1; i < 5; i++) {
        set_ep_fifomap(i, 15);
        set_fifo_epmap(i - 1, 15, 0);
    }

    regval = getreg32(BFLB_USB_BASE + USB_VDMA_CTRL_OFFSET);
    regval |= USB_VDMA_EN;
    putreg32(regval, BFLB_USB_BASE + USB_VDMA_CTRL_OFFSET);

    regval = getreg32(BFLB_USB_BASE + USB_HCMISC_OFFSET);
    regval |= USB_HC_WKP_DET_EN;
    regval |= USB_HC_CONN_DET_EN;
    putreg32(regval, BFLB_USB_BASE + USB_HCMISC_OFFSET);

    regval = getreg32(BFLB_USB_BASE + USB_DEV_CTL_OFFSET);
    regval |= USB_GLINT_EN_HOV;
    putreg32(regval, BFLB_USB_BASE + USB_DEV_CTL_OFFSET);
}

/* Called once Bluetooth is up (or by the fallback in bl616_dcd_poll()). Runs
 * in the main loop's task, never from an interrupt. */
void bl616_dcd_start(void)
{
    if (g_started) {
        return;
    }
    /* USB bus clock gate on and the USB PLL divider fed from the Wi-Fi PLL,
     * immediately before the controller starts: board_init() did both once
     * and Bluetooth init runs in between. */
    PERIPHERAL_CLOCK_USB_ENABLE();
    GLB_Set_USB_CLK_From_WIFIPLL(1);

    ep0_reset_state();
    controller_init();
    g_started = true;
    if (g_int_enabled) {
        bflb_irq_enable(BFLB_USB_IRQ_NUM);
    }
    apply_connect(g_want_connected);
    printf("[USB] controller started, %s\r\n", g_want_connected ? "connected" : "waiting to connect");
}

bool bl616_dcd_started(void)
{
    return g_started;
}

/* Main loop (bt_transport_poll): if Bluetooth has not come up 20 s after
 * boot, start USB anyway so a keyboard-only or unpaired adapter still
 * enumerates. Normally bl616_dcd_start() has already run.
 * Variant U: also completes a deferred isochronous zero-length IN transfer
 * whose frame has passed (iso_zlp_take_due), in case no USB interrupt came.
 * Also reports a bus reset's end to TinyUSB once SOFs flow again
 * (reset_end_take_due). */
void bl616_dcd_poll(void)
{
    if (!g_started) {
        if (bflb_mtimer_get_time_ms() >= 20000u) {
            printf("[USB] Bluetooth not up after 20 s; starting USB anyway\r\n");
            bl616_dcd_start();
        }
        return;
    }
    uintptr_t const flags = bflb_irq_save();
    /* The bus reset's end, normally found here during the host's reset
     * recovery, when no USB interrupt comes. Reported with interrupts still
     * off, so no SETUP can be queued between the decision and the END. */
    if (reset_end_take_due()) {
        reset_end_report();
    }
    uint8_t const due = iso_zlp_take_due();
    bflb_irq_restore(flags);
    if (due != 0) {
        iso_zlp_report(due, false);
    }
}

/* Variant U: totals since boot for the [mic] line and the production record:
 * isochronous zero-length IN transfers the driver completed itself, and
 * TX0BYTE interrupts ignored on an isochronous IN endpoint. */
void bl616_dcd_iso_zlp_counts(uint32_t *soft, uint32_t *tx0_ignored)
{
    *soft = g_iso_zlp_soft;
    *tx0_ignored = g_iso_tx0_ignored;
}

/* ------------------------------------------------------------ controller API */

bool dcd_init(uint8_t rhport, const tusb_rhport_init_t *rh_init)
{
    (void)rhport;
    g_force_fs = !(rh_init != NULL && rh_init->speed == TUSB_SPEED_HIGH);
    ep0_reset_state();
    g_want_connected = true; /* TinyUSB expects a connected device after init */
    return true;
}

void dcd_int_enable(uint8_t rhport)
{
    (void)rhport;
    g_int_enabled = true;
    if (g_started) {
        bflb_irq_enable(BFLB_USB_IRQ_NUM);
    }
}

void dcd_int_disable(uint8_t rhport)
{
    (void)rhport;
    g_int_enabled = false;
    if (g_started) {
        bflb_irq_disable(BFLB_USB_IRQ_NUM);
    }
}

void dcd_set_address(uint8_t rhport, uint8_t dev_addr)
{
    (void)rhport;
    uint32_t regval = getreg32(BFLB_USB_BASE + USB_DEV_ADR_OFFSET);
    regval &= ~USB_DEVADR_MASK;
    regval |= dev_addr;
    putreg32(regval, BFLB_USB_BASE + USB_DEV_ADR_OFFSET);
    /* The DCD sends the status stage of SET_ADDRESS itself (dcd.h). */
    control_transfer_done();
}

void dcd_remote_wakeup(uint8_t rhport)
{
    (void)rhport;
    if (!g_started) {
        return;
    }
    uint32_t regval;

    regval = getreg32(BFLB_USB_BASE + USB_DEV_CTL_OFFSET);
    regval |= USB_CAP_RMWAKUP;
    putreg32(regval, BFLB_USB_BASE + USB_DEV_CTL_OFFSET);

    regval = getreg32(BFLB_PDS_BASE + PDS_USB_CTL_OFFSET);
    regval |= PDS_REG_USB_WAKEUP;
    putreg32(regval, BFLB_PDS_BASE + PDS_USB_CTL_OFFSET);

    bflb_mtimer_delay_ms(10);

    regval = getreg32(BFLB_PDS_BASE + PDS_USB_CTL_OFFSET);
    regval &= ~PDS_REG_USB_WAKEUP;
    putreg32(regval, BFLB_PDS_BASE + PDS_USB_CTL_OFFSET);

    regval = getreg32(BFLB_USB_BASE + USB_DEV_CTL_OFFSET);
    regval &= ~USB_CAP_RMWAKUP;
    putreg32(regval, BFLB_USB_BASE + USB_DEV_CTL_OFFSET);
}

void dcd_connect(uint8_t rhport)
{
    (void)rhport;
    g_want_connected = true;
    if (g_started) {
        apply_connect(true);
    }
}

void dcd_disconnect(uint8_t rhport)
{
    (void)rhport;
    g_want_connected = false;
    if (g_started) {
        apply_connect(false);
    }
}

void dcd_sof_enable(uint8_t rhport, bool en)
{
    /* Nothing here needs SOF (no feedback endpoint). */
    (void)rhport;
    (void)en;
}

/* ------------------------------------------------------------- endpoint API */

static bool ep_configure(tusb_desc_endpoint_t const *desc)
{
    uint8_t const ep_addr = desc->bEndpointAddress;
    uint8_t const ep_idx = tu_edpt_number(ep_addr);
    uint16_t const mps = tu_edpt_packet_size(desc);
    uint8_t const type = desc->bmAttributes.xfer;

    if (ep_idx == 0 || ep_idx >= EP_COUNT || mps > 512) {
        return false; /* this controller has EP1-4 with 512-byte FIFOs */
    }

    ep_state_t *ep = (tu_edpt_dir(ep_addr) == TUSB_DIR_IN) ? &ep_in[ep_idx] : &ep_out[ep_idx];
    ep->mps = mps;
    ep->type = type;
    ep->enable = true;
    ep->active = false;
    ep->zlp_deferred = false;

    if (tu_edpt_dir(ep_addr) == TUSB_DIR_IN) {
        set_inep_mps(ep_idx, mps);
        set_mult(ep_idx, 0);
        /* A zero-length request left from an earlier opening of this
         * endpoint would otherwise go out, and complete, under the new one. */
        cancel_zlp(ep_idx);
    } else {
        set_outep_mps(ep_idx, mps);
    }

    /* One 512-byte FIFO per endpoint number, F0-F3 for EP1-4 (the SDK
     * driver's non-ping-pong layout). */
    set_ep_fifomap(1, USB_FIFO_F0);
    set_ep_fifomap(2, USB_FIFO_F1);
    set_ep_fifomap(3, USB_FIFO_F2);
    set_ep_fifomap(4, USB_FIFO_F3);
    set_fifo_epmap(USB_FIFO_F0, 1, USB_FIFO_DIR_BID);
    set_fifo_epmap(USB_FIFO_F1, 2, USB_FIFO_DIR_BID);
    set_fifo_epmap(USB_FIFO_F2, 3, USB_FIFO_DIR_BID);
    set_fifo_epmap(USB_FIFO_F3, 4, USB_FIFO_DIR_BID);
    vdma_stop((uint8_t)(ep_idx - 1));
    reset_fifo((uint8_t)(ep_idx - 1));
    fifo_config((uint8_t)(ep_idx - 1), type, 512, 1, true);

    uint32_t regval = getreg32(BFLB_USB_BASE + USB_DEV_ADR_OFFSET);
    regval |= USB_AFT_CONF;
    putreg32(regval, BFLB_USB_BASE + USB_DEV_ADR_OFFSET);
    return true;
}

bool dcd_edpt_open(uint8_t rhport, tusb_desc_endpoint_t const *desc_ep)
{
    (void)rhport;
    return ep_configure(desc_ep);
}

bool dcd_edpt_iso_alloc(uint8_t rhport, uint8_t ep_addr, uint16_t largest_packet_size)
{
    (void)rhport;
    uint8_t const ep_idx = tu_edpt_number(ep_addr);
    /* Every endpoint has its own fixed 512-byte FIFO; nothing to allocate. */
    return ep_idx != 0 && ep_idx < EP_COUNT && largest_packet_size <= 512;
}

bool dcd_edpt_iso_activate(uint8_t rhport, tusb_desc_endpoint_t const *desc_ep)
{
    (void)rhport;
    return ep_configure(desc_ep);
}

void dcd_edpt_close_all(uint8_t rhport)
{
    (void)rhport;
    for (uint8_t i = 1; i < EP_COUNT; i++) {
        ep_in[i].enable = false;
        ep_in[i].active = false;
        ep_in[i].zlp_deferred = false;
        ep_out[i].enable = false;
        ep_out[i].active = false;
        if (g_started) {
            vdma_stop((uint8_t)(i - 1));
            reset_fifo((uint8_t)(i - 1));
            cancel_zlp(i);
        }
    }
}

bool dcd_edpt_xfer(uint8_t rhport, uint8_t ep_addr, uint8_t *buffer, uint16_t total_bytes, bool is_isr)
{
    (void)rhport;
    uint8_t const ep_idx = tu_edpt_number(ep_addr);
    bool const in = tu_edpt_dir(ep_addr) == TUSB_DIR_IN;

    if (!g_started || ep_idx >= EP_COUNT) {
        return false;
    }
    ep_state_t *ep = in ? &ep_in[ep_idx] : &ep_out[ep_idx];
    if (!ep->enable) {
        return false;
    }
    if (buffer == NULL && total_bytes != 0) {
        return false;
    }

    if (ep_idx == 0) {
        if (total_bytes == 0) {
            /* Status stage, either direction: the controller acknowledges it
             * when told the control transfer is done. */
            ep->active = false;
            control_transfer_done();
            dcd_event_xfer_complete(0, ep_addr, 0, XFER_RESULT_SUCCESS, is_isr);
            return true;
        }
        uint16_t const n = total_bytes < ep->mps ? total_bytes : ep->mps;
        ep->buf = buffer;
        ep->len = n;
        ep->active = true;
        if (in && addr_is_cached(buffer)) {
            bflb_l1c_dcache_clean_range(buffer, n);
        }
        vdma_start(USB_FIFO_CXF, buffer, n, in);
        return true;
    }

    ep->buf = buffer;
    ep->len = total_bytes;
    ep->active = true;
    if (in) {
        if (total_bytes == 0 && ep->type == TUSB_XFER_ISOCHRONOUS) {
            /* Variant U: completed by this driver one frame later
             * (iso_zlp_take_due), not by the controller. */
            ep->zlp_sfn = getreg32(BFLB_USB_BASE + USB_DEV_SFN_OFFSET) & USB_SOFN_MASK;
            ep->zlp_us = (uint32_t)bflb_mtimer_get_time_us();
            __atomic_store_n(&ep->zlp_deferred, true, __ATOMIC_SEQ_CST);
        } else if (total_bytes == 0) {
            send_zlp(ep_idx); /* completes on the TX0BYTE interrupt */
        } else {
            if (addr_is_cached(buffer)) {
                bflb_l1c_dcache_clean_range(buffer, total_bytes);
            }
            vdma_start((uint8_t)(ep_idx - 1), buffer, total_bytes, true);
        }
    } else {
        if (total_bytes == 0) {
            /* Wait for the host's zero-length packet (RX0BYTE). */
            return true;
        }
        if (addr_is_cached(buffer)) {
            bflb_l1c_dcache_clean_invalidate_range(buffer, total_bytes);
        }
        vdma_start((uint8_t)(ep_idx - 1), buffer, total_bytes, false);
    }
    return true;
}

void dcd_edpt_stall(uint8_t rhport, uint8_t ep_addr)
{
    (void)rhport;
    uint8_t const ep_idx = tu_edpt_number(ep_addr);
    uint32_t regval;

    if (!g_started) {
        return;
    }
    if (ep_idx == 0) {
        regval = getreg32(BFLB_USB_BASE + USB_DEV_CXCFE_OFFSET);
        regval |= USB_CX_STL;
        putreg32(regval, BFLB_USB_BASE + USB_DEV_CXCFE_OFFSET);
    } else if (tu_edpt_dir(ep_addr) == TUSB_DIR_OUT) {
        regval = getreg32(BFLB_USB_BASE + USB_DEV_OUTMPS1_OFFSET + (ep_idx - 1) * 4);
        regval |= USB_STL_OEP1;
        putreg32(regval, BFLB_USB_BASE + USB_DEV_OUTMPS1_OFFSET + (ep_idx - 1) * 4);
    } else {
        regval = getreg32(BFLB_USB_BASE + USB_DEV_INMPS1_OFFSET + (ep_idx - 1) * 4);
        regval |= USB_STL_IEP1;
        putreg32(regval, BFLB_USB_BASE + USB_DEV_INMPS1_OFFSET + (ep_idx - 1) * 4);
    }
}

void dcd_edpt_clear_stall(uint8_t rhport, uint8_t ep_addr)
{
    (void)rhport;
    uint8_t const ep_idx = tu_edpt_number(ep_addr);
    uint32_t regval;

    if (!g_started || ep_idx == 0) {
        return;
    }
    if (tu_edpt_dir(ep_addr) == TUSB_DIR_OUT) {
        regval = getreg32(BFLB_USB_BASE + USB_DEV_OUTMPS1_OFFSET + (ep_idx - 1) * 4);
        regval &= ~USB_STL_OEP1;
        putreg32(regval, BFLB_USB_BASE + USB_DEV_OUTMPS1_OFFSET + (ep_idx - 1) * 4);
    } else {
        regval = getreg32(BFLB_USB_BASE + USB_DEV_INMPS1_OFFSET + (ep_idx - 1) * 4);
        regval &= ~USB_STL_IEP1;
        putreg32(regval, BFLB_USB_BASE + USB_DEV_INMPS1_OFFSET + (ep_idx - 1) * 4);
    }
}


/* ---------------------------------------------------------------- interrupt */

static void complete_out(uint8_t ep_addr, ep_state_t *ep, uint32_t len)
{
    ep->active = false;
    if (len != 0 && addr_is_cached(ep->buf)) {
        bflb_l1c_dcache_invalidate_range(ep->buf, len);
    }
    dcd_event_xfer_complete(0, ep_addr, len, XFER_RESULT_SUCCESS, true);
}

void dcd_int_handler(uint8_t rhport)
{
    (void)rhport;
    uint32_t const glb_intstatus = getreg32(BFLB_USB_BASE + USB_GLB_ISR_OFFSET);
    if (!(glb_intstatus & USB_DEV_INT)) {
        return;
    }
    uint32_t const dev_intstatus = getreg32(BFLB_USB_BASE + USB_DEV_IGR_OFFSET);
    uint32_t status;

    /* A bus reset's end, if SOFs have resumed (bl616_dcd_poll is the usual
     * place; no interrupt comes during the host's reset recovery). */
    if (reset_end_take_due()) {
        reset_end_report();
    }

    /* Variant U: a deferred isochronous zero-length IN whose frame has
     * passed. EP4's input reports alone interrupt every 4 ms; the main loop
     * (bl616_dcd_poll) covers the rest. */
    {
        uint8_t const due = iso_zlp_take_due();
        if (due != 0) {
            iso_zlp_report(due, true);
        }
    }

    if (dev_intstatus & USB_INT_G0) {
        status = group_intstatus(0);
        if (status & USB_CX_SETUP_INT) {
            /* A new SETUP supersedes whatever EP0 was doing. A data-stage
             * VDMA the host abandoned may still be armed on the control
             * channel: stop it before the channel is reprogrammed for the
             * SETUP read, rather than rewriting a running channel. */
            ep_in[0].active = false;
            ep_out[0].active = false;
            if (getreg32(BFLB_USB_BASE + USB_VDMA_CXFPS1_OFFSET) & USB_VDMA_START_CXF) {
                g_cx_vdma_preempted++;
                vdma_stop(USB_FIFO_CXF);
            }
            vdma_start(USB_FIFO_CXF, setup_buf, 8, false);
            if (wait_reg_clear(BFLB_USB_BASE + USB_VDMA_CXFPS1_OFFSET, USB_VDMA_START_CXF,
                               DCD_SETUP_READ_TIMEOUT_US, "the SETUP read (VDMA_CXFPS1 START)")) {
                group_int_clear(3, USB_VDMA_CMPLT_CXF);
                if (g_reset_end_pending) {
                    /* The SETUP came before the reset's end was seen from the
                     * SOF. The speed is settled by now (variant O measured
                     * high here): report the END first, then hand TinyUSB the
                     * SETUP from its task once the END is processed. */
                    g_reset_end_pending = false;
                    reset_end_report();
                    memcpy(g_held_setup, setup_buf, sizeof(g_held_setup));
                    usbd_defer_func(reset_end_deliver_setup, NULL, true);
                } else {
                    dcd_event_setup_received(0, setup_buf, true);
                }
            } else {
                /* The SETUP was not read. Stop the VDMA, empty the control
                 * FIFO and stall EP0: the host retries the request, which
                 * TinyUSB then sees as a fresh SETUP. */
                vdma_stop(USB_FIFO_CXF);
                reset_fifo(USB_FIFO_CXF);
                group_int_clear(3, USB_VDMA_CMPLT_CXF);
                uint32_t const cx = getreg32(BFLB_USB_BASE + USB_DEV_CXCFE_OFFSET);
                putreg32(cx | USB_CX_STL, BFLB_USB_BASE + USB_DEV_CXCFE_OFFSET);
            }
        }
    }

    if (dev_intstatus & USB_INT_G2) {
        status = group_intstatus(2);

        if (status & USB_SUSP_INT) {
            group_int_clear(2, USB_SUSP_INT);
            /* Unlike the SDK driver, the FIFOs are NOT reset here: TinyUSB
             * keeps an endpoint busy until its transfer completes, so a report
             * dropped on suspend would leave that endpoint stuck after resume.
             * A transfer in flight simply finishes once the host resumes. */
            dcd_event_bus_signal(0, DCD_EVENT_SUSPEND, true);
        }
        if (status & USB_RESM_INT) {
            group_int_clear(2, USB_RESM_INT);
            dcd_event_bus_signal(0, DCD_EVENT_RESUME, true);
        }
        if (status & USB_TX0BYTE_INT) {
            uint32_t const txz = getreg32(BFLB_USB_BASE + USB_DEV_TXZ_OFFSET);
            for (uint8_t i = 1; i < EP_COUNT; i++) {
                if (txz & (1u << (i - 1))) {
                    putreg32((1u << (i - 1)), BFLB_USB_BASE + USB_DEV_TXZ_OFFSET);
                    if (ep_in[i].type == TUSB_XFER_ISOCHRONOUS) {
                        /* Variant U: never requested for an isochronous IN
                         * (iso_zlp_take_due completes those); a data
                         * transfer may be running, so do not end it. */
                        g_iso_tx0_ignored++;
                        continue;
                    }
                    ep_in[i].active = false;
                    dcd_event_xfer_complete(0, (uint8_t)(i | TUSB_DIR_IN_MASK), 0, XFER_RESULT_SUCCESS, true);
                }
            }
            group_int_clear(2, USB_TX0BYTE_INT);
        }
        if (status & USB_RX0BYTE_INT) {
            uint32_t const rxz = getreg32(BFLB_USB_BASE + USB_DEV_RXZ_OFFSET);
            for (uint8_t i = 1; i < EP_COUNT; i++) {
                if (rxz & (1u << (i - 1))) {
                    putreg32((1u << (i - 1)), BFLB_USB_BASE + USB_DEV_RXZ_OFFSET);
                    if (!ep_out[i].active) {
                        continue;
                    }
                    if (ep_out[i].type == TUSB_XFER_ISOCHRONOUS) {
                        /* An empty isochronous packet carries no samples. Keep
                         * the transfer armed for the next packet: completing it
                         * with 0 bytes made TinyUSB's audio driver stop
                         * re-arming the endpoint (audiod_rx_xfer_isr returns
                         * before its next usbd_edpt_xfer when it writes 0
                         * bytes), and left this VDMA running underneath a
                         * transfer TinyUSB considered finished. */
                        continue;
                    }
                    /* Stop the VDMA armed for this transfer before it is
                     * reported done, so TinyUSB's next transfer does not
                     * reprogram a channel that is still running. */
                    vdma_stop((uint8_t)(i - 1));
                    complete_out(i, &ep_out[i], 0);
                }
            }
            group_int_clear(2, USB_RX0BYTE_INT);
        }
        if (status & USBRST_INT) {
            group_int_clear(2, USBRST_INT);
            for (uint8_t fifo = 0; fifo < 4; fifo++) {
                vdma_stop(fifo);
            }
            reset_all_fifos();

            uint32_t regval = getreg32(BFLB_USB_BASE + USB_DEV_SMT_OFFSET);
            regval &= ~USB_SOFMT_MASK;
            regval |= g_force_fs ? USB_SOF_TIMER_MASK_AFTER_RESET_FS : USB_SOF_TIMER_MASK_AFTER_RESET_HS;
            putreg32(regval, BFLB_USB_BASE + USB_DEV_SMT_OFFSET);

            ep0_reset_state();
            /* The speed read here is the one before the chirp (header
             * comment), so it is not given to TinyUSB. TinyUSB gets the
             * reset's START now and its END, with the speed, from
             * reset_end_report() once SOFs flow again or a SETUP arrives. */
            g_reset_sfn_last = getreg32(BFLB_USB_BASE + USB_DEV_SFN_OFFSET) & USB_SOFN_MASK;
            g_reset_sfn_changes = 0;
            g_reset_end_pending = true;
            {
                dcd_event_t const ev = { .rhport = 0, .event_id = DCD_EVENT_BUS_RESET_START };
                dcd_event_handler(&ev, true);
            }
        }
    }

    if (dev_intstatus & USB_INT_G3) {
        status = group_intstatus(3);
        group_int_clear(3, status);

        if (status & USB_VDMA_CMPLT_CXF) {
            if (ep_in[0].active) {
                ep_in[0].active = false;
                uint32_t const n = ep_in[0].len - vdma_remain(USB_FIFO_CXF);
                dcd_event_xfer_complete(0, TUSB_DIR_IN_MASK, n, XFER_RESULT_SUCCESS, true);
            } else if (ep_out[0].active) {
                uint32_t const n = ep_out[0].len - vdma_remain(USB_FIFO_CXF);
                complete_out(0x00, &ep_out[0], n);
            }
        }

        for (uint8_t fifo = 0; fifo < 4; fifo++) {
            if (status & (1u << (fifo + 1))) {
                uint8_t const ep_idx = get_fifo_ep(fifo);
                if (ep_idx == 0 || ep_idx >= EP_COUNT) {
                    continue;
                }
                if (ep_in[ep_idx].active) {
                    ep_in[ep_idx].active = false;
                    uint32_t const n = ep_in[ep_idx].len - vdma_remain(fifo);
                    dcd_event_xfer_complete(0, (uint8_t)(ep_idx | TUSB_DIR_IN_MASK), n, XFER_RESULT_SUCCESS, true);
                } else if (ep_out[ep_idx].active) {
                    uint32_t const n = ep_out[ep_idx].len - vdma_remain(fifo);
                    complete_out(ep_idx, &ep_out[ep_idx], n);
                }
            }
        }
    }
}

#endif /* CFG_TUD_ENABLED */
