/* ce_tle8888.h - Infineon TLE8888 engine management IC driver (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/tle8888.cpp and tle8888.h at
 * 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * rusEFI runs the chip in a ChibiOS thread that blocks in SPI transfers and sleeps. Here
 * the same sequence is a non-blocking state machine: the platform calls ce_tle8888_step()
 * from its loop; each call sends at most `burst` SPI frames and returns, resuming where
 * it stopped on the next call. All hardware goes through ce_tle8888_hw, so the logic runs
 * against an emulated chip on the host.
 *
 * SPI: 16 bit frames, LSB first, mode 1 (CPHA=1), chip select around each frame. The
 * transfer callback does one frame; LSB first and the chip select are the platform's
 * business (rusEFI: SPI_CR1_LSBFIRST | SPI_CR1_CPHA, div 16).
 *
 * Time is p_u32 microseconds, wrapping; every comparison is wrap safe.
 *
 * Window watchdog: the closed window is 100.8 ms and the open window 12.8 ms, so a service
 * must come 100.8..113.6 ms after the previous one. rusEFI services it every 107 ms
 * (WWD_PERIOD_MS 100.8 + 12.8/2 = 107.2, truncated to ms ticks by TIME_MS2I). The loop
 * must therefore reach step() before the deadline. The WWD frame pre-empts all other work:
 * it is sent at the next job boundary or between register dump frames, and a job in
 * progress is finished past the burst once the WWD is due (at most 21 frames). So its
 * lateness is at most one step period plus that. While the chip reports a watchdog reset
 * cause the loop body ends after the status jobs and the next one starts 7 ms later (rusEFI
 * does the same). The pre-emption above only applies inside an iteration (stage ST_ITER), not
 * while the driver waits for that 7 ms poll, so in that state the WWD frame goes out at the
 * first iteration after it falls due: its lateness is up to 7 ms plus the iteration, which can
 * exceed the 6.6 ms the window leaves. This is rusEFI's behaviour and it is not covered by a
 * test: the bound above holds only without the watchdog reset cause. Otherwise the window
 * leaves 6.6 ms, so steps must come at least every 6.6 ms minus jitter and execution time (the 1 kHz loop does,
 * whatever the burst, re-init storms and verbose dumps included); ce_tle8888_next_us()
 * says when the next call is needed.
 * Deviation: rusEFI's wake semaphore starts at 10 and counts every write, giving 9 extra
 * output-only iterations after boot and one per write; here wake is a single flag. The functional watchdog is
 * answered every 20 ms, one of the four answers per time. */
#ifndef CE_TLE8888_H
#define CE_TLE8888_H

#include "port.h"

/* Smallest burst honoured (6 output frames + the WWD frame, rounded up). A smaller value is
 * raised to it. burst is a platform constant, NOT tune data. */
#define CE_TLE8888_MIN_BURST        8

#define CE_TLE8888_OUTPUTS_REGULAR  28
#define CE_TLE8888_OUTPUT_MR        (CE_TLE8888_OUTPUTS_REGULAR + 0)
#define CE_TLE8888_OUTPUTS          (CE_TLE8888_OUTPUTS_REGULAR + 1)
#define CE_TLE8888_DIRECT_MISC      4
/* IN1..4 = OUT1..4 (injectors), IN5..8 = IGN1..4, IN9..12 remappable */
#define CE_TLE8888_DIRECT_OUTPUTS   (4 + 4 + CE_TLE8888_DIRECT_MISC)
#define CE_TLE8888_INPUT_KEY        (CE_TLE8888_OUTPUTS + 0)
#define CE_TLE8888_INPUT_WAKE       (CE_TLE8888_OUTPUTS + 1)
#define CE_TLE8888_INPUTS           2
#define CE_TLE8888_SIGNALS          (CE_TLE8888_OUTPUTS + CE_TLE8888_INPUTS)

/* rusEFI tle8888_mode_e (the tune's tle8888mode) */
#define CE_TLE8888_MODE_AUTO        0
#define CE_TLE8888_MODE_SEMI_AUTO   1
#define CE_TLE8888_MODE_MANUAL      2
#define CE_TLE8888_MODE_HALL        3

/* gpio ids for ce_tle8888_hw.gpio_out / gpio_set */
#define CE_TLE8888_GPIO_RESET       0
#define CE_TLE8888_GPIO_IGN_EN      1
#define CE_TLE8888_GPIO_INJ_EN      2
#define CE_TLE8888_GPIO_DIRECT(i)   (3 + (i))  /* i = 0..CE_TLE8888_DIRECT_OUTPUTS-1 */

/* Settings: in rusEFI the board file's tle8888_config plus four tune fields (tle8888mode, useTLE8888_stepper,
 * useTLE8888_cranking_hack, verboseTLE8888). Those four are fields of the tune (ce_p2_chips.h), read in place
 * from the ce_cfg given to ce_tle8888_init; this struct is the board's wiring only. The pins themselves are
 * the platform's; here only whether each is wired. */
typedef struct {
    p_u8 reset_used;            /* board: reset.port != NULL */
    p_u8 ign_en_used;
    p_u8 inj_en_used;
    p_u8 direct_used[CE_TLE8888_DIRECT_OUTPUTS];  /* direct_gpio[i].port != NULL */
    p_u8 direct_map[CE_TLE8888_DIRECT_MISC];      /* IN9..IN12 -> OUT n (1 based) */
    p_u8 burst;                 /* platform constant (not tune): frames per step, 0 = 32, min 8 */
} ce_tle8888_cfg;

typedef struct {
    void *ctx;
    /* exchange one 16 bit frame, chip select asserted around it, LSB first */
    p_u16 (*spi)(void *ctx, p_u16 tx);
    /* make the gpio a push-pull output (once per gpio, before the first gpio_set) */
    void (*gpio_out)(void *ctx, int id);
    void (*gpio_set)(void *ctx, int id, int level);
    /* optional (may be NULL): protect o_state against interrupt writers */
    void (*lock)(void *ctx);
    void (*unlock)(void *ctx);
} ce_tle8888_hw;

struct ce_cfg;

typedef struct {
    const ce_tle8888_cfg *cfg;
    const struct ce_cfg *tune;  /* the tune: mode, stepper, cranking hack and verbose */
    const ce_tle8888_hw *hw;
    p_u8 drv;                   /* CE_TLE8888_DISABLED.. */
    p_u8 stage, it, job, wake, upd, need_init, wd_happy, wd_prev, mr_manual;
    p_u8 last_reg;
    int wd_ret;
    p_u8 InConfig[CE_TLE8888_DIRECT_MISC];
    p_u32 o_state, o_direct_mask, o_oe_mask, o_pp_mask, o_data_cached, o_data_pending;
    /* diagnostic and status registers, as rusEFI */
    p_u8 OutDiag[5], PPOVDiag, BriDiag[2], IgnDiag, OpStat[2];
    p_u8 wwd_err_cnt, fwd_err_cnt, tot_err_cnt, wd_diag;
    p_u8 diag_valid;
    /* timers (microseconds) */
    p_u32 now, wwd_ts, fwd_ts, diag_ts, next_wake, diag_ok_ts, reset_ts, crank_ts;
    p_u8 crank_valid;
    /* statistics (rusEFI) */
    int por_cnt, wdr_cnt, comfe_cnt, init_req_cnt, init_cnt, spi_cnt;
    p_u16 recentTx, recentRx;
    /* extra, not in rusEFI: supervision of the window watchdog service interval */
    p_u32 wwd_last_us, wwd_interval_us, wwd_window_viol;
    p_u8 wwd_have_last;
    /* the frames of the job in progress */
    p_u16 tx[24], rx[24];
    p_u8 qn, qpos, stop;
    int job_ret;
    p_u16 dump_pos;
    p_u8 reg_dump[128];
    p_u8 dump_req, dumped, dump_skip;
} ce_tle8888;

/* driver state (rusEFI tle8888_drv_state) */
#define CE_TLE8888_DISABLED  0
#define CE_TLE8888_WAIT_INIT 1
#define CE_TLE8888_READY     2
#define CE_TLE8888_FAILED    3

/* rusEFI's defaults for the microRusEFI board: no reset pin, IGN_EN and INJ_EN wired,
 * INJ1..4 on IN1..4, IN9..12 on OUT5 (LS2), OUT6 (LS1), OUT21, OUT22 (the tune's
 * tle8888mode is Auto, stepper off, hack on as in rusEFI's defaults, not verbose). */
void ce_tle8888_defaults(ce_tle8888_cfg *cfg);

/* tle8888_add() + Tle8888::init(): returns 0, or -1 for a null argument or a second init.
 * The reset command goes out on the first ce_tle8888_step(); the rest of the
 * initialisation (gpio, direct drive map) runs 3 ms later. A bad direct drive map ends in
 * state CE_TLE8888_FAILED. The struct must be zeroed before the first call. */
int ce_tle8888_init(ce_tle8888 *c, const ce_tle8888_cfg *cfg, const ce_tle8888_hw *hw,
                    const struct ce_cfg *tune, p_u32 now_us);
void ce_tle8888_deinit(ce_tle8888 *c);

/* the driver thread, one slice: call from the loop; never blocks */
void ce_tle8888_step(ce_tle8888 *c, p_u32 now_us);
/* microseconds until ce_tle8888_step() has something to do (0 = now) */
p_u32 ce_tle8888_next_us(const ce_tle8888 *c, p_u32 now_us);

/* GpioChip interface; pin = 0..CE_TLE8888_SIGNALS-1 (INJ1..4, OUT5..24, IGN1..4, MR, KEY, WAKE) */
int ce_tle8888_set_pad_mode(ce_tle8888 *c, unsigned int pin);   /* MR -> manual mode */
int ce_tle8888_write(ce_tle8888 *c, unsigned int pin, int value);
int ce_tle8888_read(const ce_tle8888 *c, unsigned int pin);
/* CE_PIN_* mask; CE_PIN_DRIVER_OFF when no diagnostics for 500 ms */
p_u8 ce_tle8888_get_diag(const ce_tle8888 *c, unsigned int pin, p_u32 now_us);

/* tle8888_req_init() (TS command "reset TLE8888") */
void ce_tle8888_req_init(ce_tle8888 *c);
/* tle8888startup(): call every loop; re-inits every 300 ms while cranking */
void ce_tle8888_cranking_hack(ce_tle8888 *c, p_u32 now_us, int cranking);
/* tle8888_dump_regs(): read all registers into c->reg_dump; c->dumped is set when done */
void ce_tle8888_request_dump(ce_tle8888 *c);

#endif
