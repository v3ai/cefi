/* blt_loop.c - the cefi bootloader's main loop for the STM32F7, STM32H7 and AT32F435: OpenBLT's
 * protocol (src/core/ce_blt.c) over USB (a virtual serial port, OpenBLT's RS232 packets) and
 * CAN (rusEFI's ids, 500 kbit/s), flash through src/core/ce_bltflash.c, and a check of the
 * application before it is started. Platform code (C99), the same loop as the F4 bootloader's
 * main.c with the MCU specific parts behind blt_port.h.
 *
 * What rusEFI's bootloader/bootloader_main.cpp does, without ChibiOS: counts watchdog and
 * software resets in the shared RAM parameters and stays if there were too many, stays if the
 * application asked for it (shared byte 0) or has no valid image, otherwise waits 200 ms for
 * a host and then starts the application; once a host has connected it stays until
 * PROGRAM_RESET. Polled throughout: no interrupts are enabled, so the application's vector
 * table can take over cleanly.
 *
 * Deviations from rusEFI: the same as in main.c of the F4 bootloader (no ChibiOS, polled,
 * BOARD_BLT_WAIT_MS), and the flash geometry is read from the device (one binary per MCU
 * family, not per flash size). */
#include <string.h>
#include "board_cfg.h"
#include "hw.h"
#include "usb.h"
#include "blt_shared.h"
#include "blt_port.h"
#include "ce_blt.h"
#include "ce_math.h"

#ifndef BOARD_NAME
#define BOARD_NAME "board"
#endif

static ce_blt blt;
static ce_bltf flash;
static ce_blt_boot boot;
static ce_blt_ser ser;

/* the LEDs: faster blink until the wait is over, red on after a watchdog reset */
static void blink(uint32_t ms, int wd_reset, int waited)
{
    static uint32_t next;
    static int state;
    uint32_t period = waited ? 250u : 125u;       /* rusEFI: 125 ms (dual bank), x2 when waiting is over */

    if (!ce_time_before(ms, next) || next == 0u) {
        next = ms + period;
        state = !state;
        blt_mcu_led(0, state);                    /* running */
        blt_mcu_led(1, state);                    /* comm */
        blt_mcu_led(2, state);                    /* warning */
        blt_mcu_led(3, wd_reset ? 1 : state);     /* red: on after a watchdog reset */
    }
}

/* A modular 32-bit millisecond clock: whole elapsed milliseconds are added to a counter
   (dividing the 32-bit microsecond count directly would jump after 71 minutes). */
static uint32_t ms_now(void)
{
    static uint32_t last_us, ms, rem_us;
    uint32_t now = blt_mcu_us(), d = now - last_us;

    last_us = now;
    rem_us += d;
    ms += rem_us / 1000u;
    rem_us %= 1000u;
    return ms;
}

/* hooks for a device whose flash is not known: every flash operation fails */
static int nf_write(void *ctx, p_u32 a, const unsigned char *d, p_u32 n)
{
    (void)ctx; (void)a; (void)d; (void)n;
    return 0;
}

static int nf_erase(void *ctx, p_u32 a, p_u32 n)
{
    (void)ctx; (void)a; (void)n;
    return 0;
}

static int nf_read(void *ctx, p_u32 a, unsigned char *d, p_u32 n)
{
    (void)ctx; (void)a; (void)d; (void)n;
    return 0;
}

static void nf_start(void *ctx)
{
    (void)ctx;
}

static unsigned char pend[CE_BLT_PKT_MAX + 1];
static unsigned pend_n;

int main(void)
{
    ce_blt_cfg c;
    ce_blt_hw hw;
    ce_bltgeom g;
    ce_bltf_ops ops;
    static char station[48];
    int cause, loop, wd = 0, hse, usb_on, can_ok = 0, app_checked = 0, staying = 0;
    unsigned i;

    cause = blt_mcu_reset_cause();
    hse = hw_clock_init();
    usb_on = blt_mcu_usb_ok(hse);
    blt_mcu_timer_start();
    blt_mcu_wdg_longest();

    ce_blt_sp_init(blt_shared);
    loop = ce_blt_reset_loop(blt_shared, cause, &wd);
    boot.stay = ce_blt_boot_requested(blt_shared) || loop;

    ce_blt_cfg_defaults(&c);
    memset(&ops, 0, sizeof(ops));
    blt_mcu_flash_ops(&ops);
    ops.jump = blt_mcu_jump;
    memset(&hw, 0, sizeof(hw));
    if (blt_mcu_geometry(&g) == 0 && ce_bltf_init(&flash, &g, &ops) == 0) {
        ce_bltf_cfg(&flash, &c);
        ce_bltf_hw(&flash, &blt, &hw);
    } else {
        /* an unknown device: nothing can be written or started; stay and answer (the host
           sees the failure on the first PROGRAM_CLEAR) */
        hw.write = nf_write;
        hw.erase = nf_erase;
        hw.is_erased = nf_erase;
        hw.read = nf_read;
        hw.start_app = nf_start;
    }
#ifdef BOARD_BLT_WAIT_MS
    c.timeout_ms = BOARD_BLT_WAIT_MS;
#endif
    memcpy(station, "cefi.", 5);
    for (i = 0; BOARD_NAME[i] && i < sizeof(station) - 6u; i++)
        station[5u + i] = BOARD_NAME[i];
    c.station = station;
    ce_blt_init(&blt, &c, &hw);
    flash.blt = &blt;
    ce_blt_ser_init(&ser);

    if (usb_on)
        usb_init();
#if BOARD_CAN
    can_ok = blt_mcu_can_init();
#endif

    for (;;) {
        uint32_t ms = ms_now();
        const uint8_t *p;
        size_t n, used = 0;

        blt_mcu_wdg_feed();
        blink(ms, wd, boot.waited);

        if (usb_on) {
            usb_poll();
            if (pend_n && usb_tx(pend, pend_n))
                pend_n = 0;
            if (!pend_n) {
                n = usb_rx_peek(&p);
                while (used < n && !pend_n) {
                    unsigned len = ce_blt_ser_byte(&ser, p[used++], ms, c.cto[CE_BLT_IF_SERIAL]);

                    if (len) {
                        unsigned char r[CE_BLT_PKT_MAX + 1];
                        unsigned rn = ce_blt_rx(&blt, CE_BLT_IF_SERIAL, ser.pkt, len, r);

                        if (rn)
                            pend_n = ce_blt_ser_frame(pend, r, rn);
                    }
                }
                usb_rx_drop(used);
                if (pend_n && usb_tx(pend, pend_n))
                    pend_n = 0;
            }
        }
        if (can_ok) {
            ce_can_frame f, r;
            int k;

            for (k = 0; k < 8 && blt_mcu_can_rx(&f); k++)
                if (ce_blt_can_rx(&blt, &f, &r))
                    blt_mcu_can_tx(&r);
        }
        if (!app_checked && ce_blt_boot_poll(&boot, &blt.cfg, ce_blt_connected(&blt), ms) == CE_BLT_START) {
            app_checked = 1;                      /* only once: the check reads the whole image */
            ce_bltf_start(&flash);                /* returns if there is no valid program */
            staying = 1;
            blt_mcu_reset_flags_clear();
        }
        if (!staying && (boot.stay || boot.was_connected)) {
            staying = 1;                          /* the application will not read them: the next reset gets its own */
            blt_mcu_reset_flags_clear();
        }
    }
}
