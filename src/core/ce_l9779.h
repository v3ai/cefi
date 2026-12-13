/* ce_l9779.h - ST L9779WD-SPI engine management power IC (ignition pre-drivers, low-side
 * and relay drivers, O2 heater drivers, VR conditioner, VDA 2.0 question/answer watchdog)
 * on SPI (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/l9779.cpp, l9779.h, l9779_spi.h
 * and l9779_startup.h at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * Pins (rusEFI numbering): 0..3 IGN1..4 and 4..10 OUT1..7 (11 "direct" outputs: SPI
 * enables them, the MCU pins IGNI1..4 / IN1..7 switch them), 11..31 the other OUTs and
 * OUTA..D (switched over SPI), 32 the main relay driver (automatic); pin 33 is the KEY_ON
 * input (readPad).
 *
 * Use: ce_l9779_add, ce_l9779_start (runs the first reset and SPI check), ce_l9779_step()
 * from the 1 kHz loop, ce_l9779_write(), ce_l9779_diag(). The platform arms a 16 bit
 * timer through hw->wd_arm and calls ce_l9779_wd_isr() from its interrupt: that
 * interrupt does the whole watchdog question/answer burst (eight frames, the same as
 * rusEFI's TIM7 handler). The settings come from ce_l9779_cfg, rusEFI's l9779_config:
 * the chip has no tune fields besides its CS pin and SPI device, which the platform
 * owns.
 *
 * Concurrency: write() does a read-modify-write of o_state. rusEFI brackets it with a
 * CriticalSectionLocker; here the platform provides hw->lock (ce_chip.h), or calls write()
 * from one interrupt priority only. */
#ifndef CE_L9779_H
#define CE_L9779_H

#include "ce_chip.h"

P_BEGIN_DECLS

#define CE_L9779_OUTPUTS_IGN     4
#define CE_L9779_DIRECT_OUTPUTS  11     /* 4 x IGNI, IN1..IN7 (IN8 = PWM is not a channel) */
#define CE_L9779_OUTPUTS         33     /* L9779_OUTPUTS_IGN + 28 + 1 */
#define CE_L9779_SIGNALS         34     /* + the KEY_ON input */
#define CE_L9779_DIRECT_DRIVE_MASK ((p_u32)0x7ffU)

#define CE_L9779_DIAG_PERIOD_MS   7
#define CE_L9779_DIAG_REFRESH_MS  125
#define CE_L9779_DIAG_REFRESH_REGS 3
#define CE_L9779_OUT_DIS_HEAL_MS  200
#define CE_L9779_WDA_RESPTIME     10
#define CE_L9779_WDA_DELAY_INIT_MS 27
#define CE_L9779_KEY_ON_MAX_ATTEMPTS 3

typedef struct ce_l9779_cfg {
    /* bit n: the MCU pin routed to direct output n (IGN1..4, IN1..7) exists
     * (hw->pin(n, ..)); outputs without one cannot be switched */
    p_u16 direct_present;
} ce_l9779_cfg;

/* the 8 frame read-reply tracker and 32 frame log of l9779_spi.h */
#define CE_L9779_TRACK_MAX 8
#define CE_L9779_LOG_MAX   32

typedef struct ce_l9779_frame {
    p_u16 tx, rx;
    p_u8 subaddress;
    p_s8 result;
} ce_l9779_frame;

/* one step of a script the driver runs over SPI (a rusEFI function made of spi_rw calls) */
typedef struct ce_l9779_op {
    p_u8 kind, a, b;
    p_u16 w;
} ce_l9779_op;

#define CE_L9779_OPS_MAX 28

typedef struct ce_l9779 {
    ce_l9779_cfg cfg;
    int drv_state;                  /* CE_CHIP_* */
    int start_err;

    volatile p_u32 o_state;         /* state to be sent to the chip (volatile: write() may run in an interrupt) */
    p_u32 o_oe_mask;                /* output enabled mask */
    p_u32 o_data_cached;            /* value last sent to the output registers */
    volatile int o_dirty;           /* volatile: written by write(), maybe from an interrupt */

    /* read replies arrive later than the next frame: matched by sub-address */
    p_u8 pending[CE_L9779_TRACK_MAX];
    unsigned pending_n;
    p_u8 rx_subaddress;             /* sub-address answered by the last validated frame */
    volatile int spi_busy;          /* volatile: the watchdog interrupt reads it (as rusEFI) */
    int spi_configured;

    /* VDA 2.0 level 3 watchdog */
    volatile int wd_running;
    p_u8 wd_last_req, wd_last_ec;
    int wd_int;
    int wd_delay_ms;
    p_u32 wd_ok_cnt, wd_fail_cnt, wd_timing_miss_cnt, wd_wrong_cnt, wd_cnt_bad;
    p_u32 wd_defer_cnt, wd_kill_cnt, wd_poll_timeouts;
    int wd_ec_sat_cycles;
    p_u8 wd_last_requhi;
    int wd_prev_int, wd_prev_cycle_clean;
    p_u32 wda_last_fire_us, wda_fire_period_us, wda_previous_period_us;
    int wda_previous_delay_ms;

    /* statistics */
    p_u32 init_cnt;                 /* statistics: unsigned so that wrapping is defined */
    p_u32 spi_cnt, spi_err_parity, spi_err_frame, spi_err;
    p_u16 recent_tx, recent_rx;
    p_u16 ident_reg, resptime_reg;
    p_u16 dia_cache[8];
    int dia_valid[8];
    p_u8 dia10_cache;
    int dia10_valid;
    volatile int key_on_status, key_on_valid;
    p_u32 diag_ts;
    int diag_next_reg, diag_pending;
    int out_dis_latched;
    p_u32 out_dis_heal_ts;
    p_u32 heal_cnt, heal_fail_cnt;
    volatile int power_stage_on;
    int power_stage_applied;
    unsigned init_attempts;
    int init_error;
    int need_init, ready;
    ce_l9779_frame frame_log[CE_L9779_LOG_MAX];
    unsigned log_count, log_next;

    /* the step */
    int stage;
    volatile int wake;
    p_u32 next_ms, now_ms;
    ce_seq seq;
    ce_l9779_op ops[CE_L9779_OPS_MAX];
    unsigned nops, pc;
    int attempt, sleeping, pend_err, script_err, upd_pending, script_busy;
    p_u32 sleep_until, pend_enabled;
    int heal_req, heal_lost;
} ce_l9779;

/* the snapshot l9779_getWdaCounters() gives */
typedef struct ce_l9779_wda {
    p_u8 ec;
    int wda_int;
    p_u32 ok, fail, timing_miss;
    p_u8 dia10;
    int delay_ms;
    p_u32 defer_count, kill_count;
    p_u8 requhi;
    p_u32 wrong_count, count_bad;
} ce_l9779_wda;

void ce_l9779_defaults(ce_l9779_cfg *cfg);
/* l9779_add(): 0, -1 when added already */
int ce_l9779_add(ce_l9779 *c, const ce_l9779_cfg *cfg);
/* Init(): runs chip_reset (an IDENT read and the software reset frame) from the first
 * steps; the result is drv_state READY (init key-on sequence follows) or FAILED. -1 if
 * called twice. Direct outputs are driven low. */
int ce_l9779_start(ce_l9779 *c, const ce_chip_hw *hw, p_u32 now_ms);
void ce_l9779_step(ce_l9779 *c, const ce_chip_hw *hw, p_u32 now_ms);
/* the watchdog timer interrupt: one burst of frames, then re-arms the timer */
void ce_l9779_wd_isr(ce_l9779 *c, const ce_chip_hw *hw, p_u32 now_us);
void ce_l9779_deinit(ce_l9779 *c, const ce_chip_hw *hw);
/* writePad(): 0, -1 for an invalid pin or a direct output without MCU pin */
int ce_l9779_write(ce_l9779 *c, const ce_chip_hw *hw, unsigned pin, int value);
/* readPad(): the KEY_ON input is pin 33; -1 for others or not yet read */
int ce_l9779_read(const ce_l9779 *c, unsigned pin);
int ce_l9779_diag(const ce_l9779 *c, unsigned pin);         /* CE_PIN_* mask */
/* l9779_setPowerStage(): ignition gated power stage on/off, applied by the step */
void ce_l9779_set_power_stage(ce_l9779 *c, int on);
/* l9779_getWdaCounters(): 0 when the chip is not added */
int ce_l9779_get_wda(const ce_l9779 *c, ce_l9779_wda *out);

/* l9779_spi.h: L9779ReadTracker (push / consume by sub-address, 8 outstanding) and
 * L9779SpiFrameLog (the newest 32 frames; oldest is index log_next once full, else 0);
 * public so the tests can replay rusEFI's sequences. log_frame stores c->rx_subaddress. */
int ce_l9779_track_push(ce_l9779 *c, unsigned sub);
int ce_l9779_track_consume(ce_l9779 *c, unsigned sub);
void ce_l9779_log_frame(ce_l9779 *c, p_u16 tx, p_u16 rx, int result);

/* l9779_spi.h */
#define ce_l9779_odd_parity ce_chip_odd_parity /* one parity helper for the chips (ce_chip.h) */
p_u16 ce_l9779_prepare_word(p_u16 word);
typedef struct ce_l9779_regs {
    p_u32 enabled_state;
    p_u8 control[4];
} ce_l9779_regs;
void ce_l9779_pack_output(ce_l9779_regs *r, p_u32 output_state, p_u32 output_enable_mask);
int ce_l9779_adjust_wda_delay(int delay_ms, p_u8 requhi);
/* location of a pin's 2 bit diagnostic: DIA register index (-1: none) and bit shift */
int ce_l9779_diag_location(unsigned pin, unsigned *shift);
int ce_l9779_dia10_out_dis(p_u8 v);
int ce_l9779_dia10_lost_config(p_u8 v);
extern const p_u8 ce_l9779_wda_responses[16][4];

P_END_DECLS

#endif /* CE_L9779_H */
