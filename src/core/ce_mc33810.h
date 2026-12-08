/* ce_mc33810.h - NXP MC33810 engine control IC: 4 low-side injector drivers and 4 ignition
 * (IGBT / MOSFET) gate pre-drivers on SPI (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/mc33810.cpp and mc33810.h (and
 * the mc33810_state output channels of mc33810_state.txt) at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 *
 * Channels 0..3 are OUT1..4 (injectors), 4..7 are GD0..3 (ignition pre-drivers). The
 * chip's inputs DIN0..3 / GIN0..3 are wired to MCU pins, which switch the channels
 * (direct_present); SPI sets the output enables, the ignition mode (spark and dwell
 * settings, coil current DACs) and returns the fault registers. SPKDUR (spark duration,
 * active low) may be wired to an MCU input: the platform then calls ce_mc33810_on_spkdur()
 * on each edge, which measures the spark time of the coil just fired.
 *
 * Use: ce_mc33810_defaults, set the fields, ce_mc33810_add + ce_mc33810_start, then
 * ce_mc33810_step() from the 1 kHz loop. ce_mc33810_write(pin, value) is rusEFI's
 * writePad() (call it from the ignition/injection output code, task or interrupt),
 * ce_mc33810_diag(pin) its getDiag().
 *
 * Concurrency: the fields shared with interrupts are volatile, but write() and on_spkdur()
 * both do read-modify-write on coil_state, active_coil_idx and spark_fault_mask. rusEFI
 * runs the ignition part of writePad() in a critical section against the SPKDUR EXTI.
 * Here the platform must either run ce_mc33810_write() and ce_mc33810_on_spkdur() at the
 * same interrupt priority (neither can preempt the other), or mask the SPKDUR interrupt
 * around ce_mc33810_write(). The o_state read-modify-write itself is bracketed by the
 * optional hw->lock hook (ce_chip.h); set it if write() is called from several priorities.
 * (The step clears the two spark masks once per chip_init,
 * before any spark is expected.) */
#ifndef CE_MC33810_H
#define CE_MC33810_H

#include "ce_chip.h"

P_BEGIN_DECLS

#define CE_MC33810_INJ_OUTPUTS 4
#define CE_MC33810_IGN_OUTPUTS 4
#define CE_MC33810_OUTPUTS     8
#define CE_MC33810_POLL_MS     100          /* MC33810_POLL_INTERVAL_MS */

/* mc33810maxDwellTimer_e */
#define CE_MC33810_DWELL_2MS   0
#define CE_MC33810_DWELL_4MS   1
#define CE_MC33810_DWELL_8MS   2
#define CE_MC33810_DWELL_16MS  3
#define CE_MC33810_DWELL_32MS  4
#define CE_MC33810_DWELL_64MS  5

/* the mc33810_config of rusEFI without the bus, plus the five tune fields the driver reads
 * from engineConfiguration (mc33810maxDwellTimer, mc33810Nomi, mc33810Maxi,
 * mc33810Gpgd0..3Mode, mc33810DisableRecoveryMode) */
typedef struct ce_mc33810_cfg {
    p_u8 direct_present;    /* bit i: direct_io[i] is wired to an MCU pin (hw->pin(i, ..)) */
    p_u8 has_en;            /* EN pin (CE_CHIP_PIN_EN, active low) is wired */
    p_u8 has_spkdur;        /* SPKDUR is wired to an MCU input; platform calls on_spkdur */
    p_u8 max_dwell;         /* mc33810maxDwellTimer: CE_MC33810_DWELL_*, default 8 ms */
    float nomi;             /* mc33810Nomi, A, 3 .. 10.75 in 0.25 steps, default 5.5 */
    float maxi;             /* mc33810Maxi, A, 6 .. 21 in 1 steps, default 14 */
    p_u8 gpgd_mode;         /* bit n: mc33810Gpgd<n>Mode, GD<n> used as general purpose
                             * gate driver instead of ignition */
    p_u8 disable_recovery;  /* mc33810DisableRecoveryMode */
} ce_mc33810_cfg;

#define CE_MC33810_COIL_IDLE            0
#define CE_MC33810_COIL_WAIT_SPARK_START 1
#define CE_MC33810_COIL_WAIT_SPARK_END   2

typedef struct ce_mc33810 {
    ce_mc33810_cfg cfg;
    int drv_state;                  /* CE_CHIP_* */
    int need_init;
    int had_successful_init;
    int init_err;                   /* result of the last chip_init(): 0, -2, -3 */
    int last_fail;                  /* why the SPI check failed: 0 none, 1 no power
                                     * (reply 0xffff), 2 COR, 3 unexpected */

    volatile p_u8 o_state;                 /* state to be sent to the chip */
    p_u8 o_state_cached;
    p_u8 o_direct_mask;             /* directly driven channels */
    p_u8 o_gpgd_mask;               /* IGN/GPGD mode bits: [7:4] = GP3..GP0 */

    int all_status_updated;
    p_u16 all_status_value;
    p_u16 out_fault[2];             /* OUT1/2 and OUT3/4 fault registers */
    p_u16 gp_fault;
    p_u16 ign_fault;
    p_u16 recent_tx;

    /* SPKDUR handling */
    volatile int coil_state;               /* CE_MC33810_COIL_* */
    volatile p_u8 active_coil_idx;
    volatile p_u8 spark_fault_mask;         /* 4 LSB bits are not used */
    volatile p_u8 spark_fired_mask;
    p_u32 spark_start_us[CE_MC33810_IGN_OUTPUTS];
    p_u32 spark_sync_err;
    float spark_duration[CE_MC33810_IGN_OUTPUTS];   /* ms: output channel sparkDuration */

    /* statistics */
    p_u32 rst_cnt, cor_cnt, sor_cnt, ov_cnt, lv_cnt;   /* unsigned: wrapping is defined */
    p_u32 init_cnt;                   /* smartChipRestartCounter */
    p_u32 alive_cnt;                  /* smartChipAliveCounter */
    p_u32 spi_error_cnt;              /* mc33810spiErrorCounter */

    int stage;
    volatile int dirty;
    p_u32 next_ms;
    ce_seq seq;
} ce_mc33810;

void ce_mc33810_defaults(ce_mc33810_cfg *cfg);
/* mc33810_add(): 0, or -13 when the chip was added already */
int ce_mc33810_add(ce_mc33810 *c, const ce_mc33810_cfg *cfg);
/* Init(): -1 when called twice. EN is driven high, direct pins low; chip_init runs from
 * the first steps and repeats (ce_mc33810_req_init, or every cycle until it passes). */
int ce_mc33810_start(ce_mc33810 *c, const ce_chip_hw *hw, p_u32 now_ms);
void ce_mc33810_step(ce_mc33810 *c, const ce_chip_hw *hw, p_u32 now_ms);
/* writePad(): 0, or -12 for a pin >= 8 */
int ce_mc33810_write(ce_mc33810 *c, const ce_chip_hw *hw, unsigned pin, int value);
/* SPKDUR edge (level = the pin now, 0 = spark burning): rusEFI's on_spkdur */
void ce_mc33810_on_spkdur(ce_mc33810 *c, p_u32 now_us, int level);
int ce_mc33810_diag(const ce_mc33810 *c, unsigned pin);     /* CE_PIN_* mask */
void ce_mc33810_req_init(ce_mc33810 *c);
int ce_mc33810_max_dwell_ms(int dwell);                     /* getMc33810maxDwellTimer */

/* the frames, for the tests */
p_u16 ce_mc33810_cmd_read_reg(unsigned reg);
p_u16 ce_mc33810_cmd_mode_select(unsigned mode);
p_u16 ce_mc33810_cmd_driver_en(unsigned en);
p_u16 ce_mc33810_cmd_spark(unsigned spark);
p_u16 ce_mc33810_cmd_dac(unsigned dac);

P_END_DECLS

#endif /* CE_MC33810_H */
