/* ce_chip.h - what the smart driver chips (MC33810, L9779, TLE6240) share (universal C).
 * Not a translation of one rusEFI file: it replaces ChibiOS's SPI driver, GPIO ports,
 * semaphores and threads that mc33810.cpp, l9779.cpp and tle6240.cpp are written on
 * (rusEFI firmware/hw_layer/drivers/gpio/ at 4185dc5, (C) rusEFI contributors, GPL v3),
 * and the brain_pin_diag_e flags of firmware/controllers/algo/rusefi_enums.h.
 *
 * Each chip driver is a state machine that the platform steps from the 1 kHz loop:
 *     ce_<chip>_step(chip, &hw, now_ms);
 * A step moves at most one SPI frame: it starts the frame (hw->xfer), or collects its
 * reply (hw->done). All three chips talk 16-bit frames, chip select low for exactly one
 * frame. The platform's xfer starts the exchange (DMA or interrupt driven or a polled
 * 16-bit write: its choice) and returns; done returns 1 once the reply word is in and
 * chip select is released again. rusEFI's rule for the MC33810 ("CS may only change
 * while SCK is low") and the L9779 timing (tlead 525 ns, tcsn 640 ns) are the platform's
 * business inside those two callbacks.
 *
 * L9779 timing: its VDA watchdog is fed from an interrupt that defers by 1 ms when a
 * thread frame is in flight (spi_busy). With a non-blocking xfer whose done() only
 * completes on the next step, about 7..23 % of the feeds meet a frame in flight and are
 * deferred by about 0.92 ms; one deferral still fits the 64 kHz watchdog window (15.8 ..
 * 28.4 ms at the 27 ms period) but with little margin. So for the L9779 the platform
 * should complete the frame inside xfer (polled: about 40 us, done() returns 1 at once);
 * rusEFI only defers during such a short array transfer too.
 *
 * Latency: because a step moves one frame, a write() to a SPI-driven output is sent
 * after the frames ahead of it. L9779: the update (4 frames) can wait behind a diagnostic
 * chunk of up to 9 frames, so at a 1 kHz step about 13 ms worst case; MC33810 (GPGD
 * outputs) and TLE6240 (SPI outputs) 3 .. 6 ms. rusEFI's thread starts the update at
 * once and a whole update takes well under 1 ms. A platform with a blocking xfer (done()
 * returning 1 at once) gets rusEFI-like latency by calling step several times in a row
 * (a few calls, the step returns when it has nothing to do), or from a faster tick. */
#ifndef CE_CHIP_H
#define CE_CHIP_H

#include "port.h"

P_BEGIN_DECLS

/* the optional lock hook of ce_chip_hw */
#define CE_CHIP_LOCK(hw, begin) \
    do { if ((hw)->lock != 0) (hw)->lock((hw)->ctx, (begin)); } while (0)

/* brain_pin_diag_e of rusEFI (rusefi_enums.h): a bit mask, 0 = fine */
#define CE_PIN_OK              0x00
#define CE_PIN_OPEN            0x01
#define CE_PIN_SHORT_TO_GND    0x02
#define CE_PIN_SHORT_TO_BAT    0x04
#define CE_PIN_OVERLOAD        0x08
#define CE_PIN_DRIVER_OVERTEMP 0x10
#define CE_PIN_DRIVER_OFF      0x20
#define CE_PIN_UNKNOWN         0x80

/* pin numbers for hw->pin(): direct outputs are 0 .. 15 (the index into rusEFI's
 * direct_io[] / direct_gpio[] arrays), then the chip's enable and reset lines */
#define CE_CHIP_PIN_EN         16u
#define CE_CHIP_PIN_RESET      17u

/* driver states of rusEFI (mc33810_drv_state, tle6240_drv_state, l9779_drv_state) */
#define CE_CHIP_DISABLED  0
#define CE_CHIP_WAIT_INIT 1
#define CE_CHIP_READY     2
#define CE_CHIP_FAILED    3

typedef struct ce_chip_hw {
    void *ctx;
    /* start one 16-bit frame (CS low, clock out tx MSB first, CS high). 0 = started,
     * nonzero = the bus is not free (the step tries again next time) */
    int (*xfer)(void *ctx, p_u16 tx);
    /* 1 when the frame started by xfer is finished, with the word clocked in at *rx */
    int (*done)(void *ctx, p_u16 *rx);
    /* drive a GPIO: direct output n, CE_CHIP_PIN_EN or CE_CHIP_PIN_RESET */
    void (*pin)(void *ctx, unsigned which, int level);

    /* optional (may be NULL): mask (begin = 1) / unmask (begin = 0) the interrupts that
     * can call write(), around its read-modify-write of the output state. rusEFI uses a
     * CriticalSectionLocker there. Without it all write() calls must come from one
     * interrupt priority, or a bit set by a preempted write can be lost until that
     * output is written again. */
    void (*lock)(void *ctx, int begin);

    /* L9779 only (may be NULL for the other chips): */
    /* one frame from the watchdog timer interrupt: blocking, bounded (rusEFI polls RXNE
     * for 1 ms), CS and its two timing delays included. Returns 0, or -3 on timeout */
    int (*frame_isr)(void *ctx, p_u16 tx, p_u16 *rx);
    /* raise (1) / restore (0) the interrupt mask around a watchdog frame burst
     * (rusEFI sets BASEPRI to priority 4); optional */
    void (*burst)(void *ctx, int begin);
    /* Start the watchdog timer to fire in `ticks` 4 us ticks. Contract (rusEFI's
     * wdaTimerArm): a timer that is running with the same reload value is left alone, so
     * the interrupt period stays exactly delay - 80 us; only when the reload changes (or
     * the timer is stopped) is it reloaded and restarted. A platform that restarts the
     * counter on every call adds the burst time (about 0.5 ms) to every period. wd_stop
     * stops it. */
    void (*wd_arm)(void *ctx, p_u32 ticks);
    void (*wd_stop)(void *ctx);
    /* 1 while the timer runs; ticks left until it fires (large if not running) */
    int (*wd_active)(void *ctx);
    p_u32 (*wd_left)(void *ctx);
} ce_chip_hw;

/* A sequence of frames sent one after the other; the replies are kept by frame number.
 * Reply k answers frame k-1 on all three chips (the chips answer one frame late). */
#define CE_SEQ_MAX 8

typedef struct ce_seq {
    p_u16 tx[CE_SEQ_MAX];
    p_u16 rx[CE_SEQ_MAX];
    unsigned n, i;
    int inflight;
} ce_seq;

void ce_seq_clear(ce_seq *s);
void ce_seq_add(ce_seq *s, p_u16 tx);       /* ignored when full */
/* Start the next frame if none is in flight, collect it if it is done. Returns 1 when a
 * frame completed during this call (its index in *k), else 0. */
int ce_seq_poll(ce_seq *s, const ce_chip_hw *hw, unsigned *k);
int ce_seq_done(const ce_seq *s);           /* n > 0 and every frame answered */

/* wrap-safe "t has been reached" for 32 bit millisecond or microsecond counters */
int ce_chip_due(p_u32 now, p_u32 t);

P_END_DECLS

#endif /* CE_CHIP_H */
