/* ce_tle8888.c - Infineon TLE8888 engine management IC driver (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/tle8888.cpp and tle8888.h at
 * 4185dc5, (C) rusEFI contributors, GPL v3. The driver thread (blocking SPI, semaphore,
 * chThdSleep) became a non-blocking state machine, ce_tle8888_step(); the register
 * sequences, their order and the watchdog periods are rusEFI's. Deviations are marked
 * "deviation" below. See ce_tle8888.h. */
#include "ce_tle8888.h"
#include "ce_cfg.h"
#include "ce_chip.h"
#include "ce_chipdiag.h"

/* ---- SPI command encoding (tle8888.cpp "SPI communication helpers") ---- */
#define REG_INVALID     0x00u

#define A_CMD0          0x01u
#define CMD0_MRSE       0x01u
#define CMD0_MRON       0x02u
#define A_WWDSERVICE    0x15u   /* data 0x03: window time 12.8 ms, fixed for TLE8888QK */
#define A_FWDRESP       0x16u
#define A_FWDRESPSYNC   0x17u
#define A_SR            0x1au   /* software reset, data 0x03 */
#define A_OE            0x1cu   /* 0x02 set, 0x01 clear */
#define A_UNLOCK        0x1eu
#define A_OUTDIAG       0x25u   /* + n */
#define A_PPOVDIAG      0x2au
#define A_BRIDIAG       0x2bu   /* + n */
#define A_IGNDIAG       0x2du
#define A_WDDIAG        0x2eu
#define A_OPSTAT        0x34u   /* + n */
#define A_DIAG0         0x20u
#define A_WWDSTAT       0x36u
#define A_FWDSTAT       0x37u   /* + n */
#define A_TECSTAT       0x39u
#define A_OUTCONFIG     0x40u   /* + n */
#define A_BRICONFIG     0x46u
#define A_VRSCONFIG     0x49u   /* + n */
#define A_INCONFIG      0x53u   /* + n */
#define A_DDCONFIG      0x57u   /* + n */
#define A_OECONFIG      0x5bu   /* + n */
#define A_CONT          0x7bu   /* + n */

#define OPSTAT_MR       0x08u
#define OPSTAT_WAKE     0x02u
#define OPSTAT_KEY      0x01u

/* Timing. rusEFI ticks are 1 ms (CH_CFG_ST_FREQUENCY 1000). */
#define FWD_PERIOD_US   20000u
/* WWD_PERIOD_MS is 100.8 + 12.8 / 2 = 107.2 in rusEFI, passed through TIME_MS2I with
 * 1 kHz ticks, which truncates to 107 ms. */
#define WWD_PERIOD_US   107000u
/* closed window 100.8 ms, open window 12.8 ms (extra: supervision) */
#define WWD_MIN_US      100800u
#define WWD_MAX_US      113600u
#define DIAG_PERIOD_US  7000u
#define RESET_WAIT_US   3000u
#define DIAG_STALE_US   500000u
#define CRANK_RESET_US  300000u

/* FWD answers, tle8888_fwd_responses[question][3 - respc] */
static const p_u8 fwd_responses[16][4] = {
    {0xFF, 0x0F, 0xF0, 0x00},
    {0xB0, 0x40, 0xBF, 0x4F},
    {0xE9, 0x19, 0xE6, 0x16},
    {0xA6, 0x56, 0xA9, 0x59},
    {0x75, 0x85, 0x7A, 0x8A},
    {0x3A, 0xCA, 0x35, 0xC5},
    {0x63, 0x93, 0x6C, 0x9C},
    {0x2C, 0xDC, 0x23, 0xD3},
    {0xD2, 0x22, 0xDD, 0x2D},
    {0x9D, 0x6D, 0x92, 0x62},
    {0xC4, 0x34, 0xCB, 0x3B},
    {0x8B, 0x7B, 0x84, 0x74},
    {0x58, 0xA8, 0x57, 0xA7},
    {0x17, 0xE7, 0x18, 0xE8},
    {0x4E, 0xBE, 0x41, 0xB1},
    {0x01, 0xF1, 0x0E, 0xFE}
};

/* ---- driver stages, iteration steps, jobs ---- */
enum { ST_IDLE, ST_ITER, ST_RESET_SEND, ST_JOBWAIT, ST_RESET_WAIT };
enum { IT_OUT, IT_WWD, IT_FWD, IT_STAT, IT_WDGET, IT_POSTWD, IT_REOUT, IT_DIAG, IT_END };
enum { J_NONE, J_RESET, J_OUT, J_FWDQ, J_FWDR, J_STAT, J_WDGET, J_INIT, J_DIAG, J_DUMP };

#define DUMP_FRAMES 129u

static p_u32 bit(unsigned n)
{
    return (p_u32)1 << n;
}

/* CMD_W(a, d) / CMD_R(a) */
static p_u16 cmd_w(p_u32 a, p_u32 d)
{
    return (p_u16)(1u | ((a & 0x7fu) << 1) | ((d & 0xffu) << 8));
}

static p_u16 cmd_r(p_u32 a)
{
    return (p_u16)((a & 0x7fu) << 1);
}

static p_u8 reg_of(p_u16 x)
{
    return (p_u8)((x >> 1) & 0x7fu);
}

static p_u8 data_of(p_u16 x)
{
    return (p_u8)((x >> 8) & 0xffu);
}

/* a deadline reached; wrap safe for spans below 2^31 us (ce_chip.h) */
#define due(now, ts) ce_chip_due((now), (ts))

static void lock(ce_tle8888 *c)
{
    if (c->hw->lock != 0) {
        c->hw->lock(c->hw->ctx);
    }
}

static void unlock(ce_tle8888 *c)
{
    if (c->hw->unlock != 0) {
        c->hw->unlock(c->hw->ctx);
    }
}

void ce_tle8888_defaults(ce_tle8888_cfg *cfg)
{
    int i;

    cfg->reset_used = 0;
    cfg->ign_en_used = 1;
    cfg->inj_en_used = 1;
    for (i = 0; i < CE_TLE8888_DIRECT_OUTPUTS; i++) {
        /* microrusefi: IN1..4 injectors and IN9..12 wired, IN5..8 (IGN) not used */
        cfg->direct_used[i] = (p_u8)((i < 4 || i >= 8) ? 1 : 0);
    }
    cfg->direct_map[0] = 5;     /* MRE: LS2 */
    cfg->direct_map[1] = 6;     /* MRE: LS1 */
    cfg->direct_map[2] = 21;    /* MRE: GP1, not used when stepper */
    cfg->direct_map[3] = 22;    /* MRE: GP2, not used when stepper */
    cfg->burst = 0;
}

/* ---- SPI, one frame ---- */

/* Tle8888::spi_validate(); -1 on an unexpected answer */
static int spi_validate(ce_tle8888 *c, p_u16 rx)
{
    p_u8 reg = reg_of(rx);

    if (c->last_reg != REG_INVALID && c->last_reg != reg) {
        if (reg == A_OPSTAT) {
            /* after power on reset the status register OpStat0 comes with the next
             * transmission */
            c->por_cnt++;
        } else if (reg == A_FWDSTAT + 1u) {
            /* after a watchdog reset FWDStat1 comes with the first transmission after
             * RST low to high */
            c->wdr_cnt++;
        } else if (reg == A_DIAG0) {
            /* after an invalid frame Diag0 comes with the next transmission and COMFE is
             * set */
            c->comfe_cnt++;
        }
        /* during power on reset SPI commands are ignored; during watchdog reset too */
        c->need_init = 1;
        return -1;
    }
    return 0;
}

/* Tle8888::spi_rw(): one frame, validate, remember the register for the next answer */
static int xfer(ce_tle8888 *c, p_u16 tx, p_u16 *rx_out)
{
    p_u16 rx = c->hw->spi(c->hw->ctx, tx);
    int ret;

    c->recentTx = tx;
    c->recentRx = rx;
    c->spi_cnt++;
    if (rx_out != 0) {
        *rx_out = rx;
    }
    ret = spi_validate(c, rx);
    c->last_reg = reg_of(tx);
    return ret;
}

/* ---- jobs: a list of frames sent with the burst budget ---- */

static void begin(ce_tle8888 *c, int job, int stop)
{
    c->job = (p_u8)job;
    c->qn = 0;
    c->qpos = 0;
    c->stop = (p_u8)stop;
    c->job_ret = 0;
}

static void add(ce_tle8888 *c, p_u16 frame)
{
    c->tx[c->qn] = frame;
    c->qn++;
}

static p_u32 sleep_us(const ce_tle8888 *c, p_u32 now);

/* Tle8888::update_output(): bridge config, the four output registers, main relay */
static void queue_output(ce_tle8888 *c)
{
    unsigned i;
    p_u32 briconfig0 = 0;
    p_u32 o_data;

    lock(c);
    for (i = 20; i < 24; i++) {
        if ((c->o_pp_mask & bit(i)) != 0) {
            if ((c->o_state & bit(i)) == 0) {
                /* enable high-side switch mode; on = low-side switch mode */
                briconfig0 |= bit((i - 20u) * 2u);
            }
        }
    }
    /* TODO in rusEFI: freewheeling bits, hi-Z mask */
    /* value only for the non-direct driven pins; push-pull pins are always enabled */
    o_data = (c->o_state & ~c->o_direct_mask) | c->o_pp_mask;
    unlock(c);

    begin(c, J_OUT, 1);
    add(c, cmd_w(A_BRICONFIG + 0u, briconfig0));
    add(c, cmd_w(A_CONT + 0u, o_data >> 0));
    add(c, cmd_w(A_CONT + 1u, o_data >> 8));
    add(c, cmd_w(A_CONT + 2u, o_data >> 16));
    add(c, cmd_w(A_CONT + 3u, o_data >> 24));
    add(c, cmd_w(A_CMD0, (c->mr_manual ? CMD0_MRSE : 0u) |
                         ((o_data & bit(CE_TLE8888_OUTPUT_MR)) != 0 ? CMD0_MRON : 0u)));
    c->o_data_pending = o_data;
}

/* Tle8888::chip_init() */
static void queue_init(ce_tle8888 *c)
{
    unsigned i;

    c->init_cnt++;
    begin(c, J_INIT, 1);
    add(c, cmd_w(A_UNLOCK, 0x01));
    for (i = 0; i < 4; i++) {
        add(c, cmd_w(A_INCONFIG + i, c->InConfig[i]));
    }
    /* open load detection on and switch off on overcurrent off for OUT1..4 */
    add(c, cmd_w(A_OUTCONFIG + 0u, bit(7) | bit(5) | bit(3) | bit(1)));
    /* OUT5..7 */
    add(c, cmd_w(A_OUTCONFIG + 1u, bit(5) | bit(3) | bit(1)));
    /* MRE 0.5.? shares OUT8..13 with analog inputs: diagnostic pull-down and open load
     * detection off, short to bat threshold 125 mV (rusEFI's "#if 1" branch) */
    add(c, cmd_w(A_OUTCONFIG + 2u, 0x00));
    /* OUT14 open load detection on; thresholds for OUT12..13 and OUT10..11 default */
    add(c, cmd_w(A_OUTCONFIG + 3u, bit(5)));
    /* no delayed off for OUT17; OUT15..17 */
    add(c, cmd_w(A_OUTCONFIG + 4u, bit(5) | bit(3) | bit(1)));
    /* OUT18..20 */
    add(c, cmd_w(A_OUTCONFIG + 5u, bit(5) | bit(3) | bit(1)));
    /* OE and DD registers */
    for (i = 0; i < 4; i++) {
        add(c, cmd_w(A_OECONFIG + i, c->o_oe_mask >> (8u * i)));
        add(c, cmd_w(A_DDCONFIG + i, c->o_direct_mask >> (8u * i)));
    }
    /* VR mode: VRS/Hall */
    add(c, cmd_w(A_VRSCONFIG + 1u, (p_u32)c->tune->tle8888mode << 2));
    /* enable outputs */
    add(c, cmd_w(A_OE, 0x02));
}

/* Tle8888::update_status_and_diag(): chained read, answers come one frame late */
static void queue_diag(ce_tle8888 *c)
{
    begin(c, J_DIAG, 1);
    add(c, cmd_r(A_OUTDIAG + 0u));
    add(c, cmd_r(A_OUTDIAG + 1u));
    add(c, cmd_r(A_OUTDIAG + 2u));
    add(c, cmd_r(A_OUTDIAG + 3u));
    add(c, cmd_r(A_OUTDIAG + 4u));
    add(c, cmd_r(A_PPOVDIAG));
    add(c, cmd_r(A_BRIDIAG + 0u));
    add(c, cmd_r(A_BRIDIAG + 1u));
    add(c, cmd_r(A_IGNDIAG));
    add(c, cmd_r(A_OPSTAT + 0u));
    add(c, cmd_r(A_OPSTAT + 1u));
    add(c, cmd_r(A_OPSTAT + 1u));
}

/* send the next frame of the job in progress */
static void send_next(ce_tle8888 *c)
{
    if (c->job == J_DUMP) {
        /* tle8888_dump_regs(): R(0) first, then R(0..0x7e) and R(0x7e) again; each answer
         * names the register it carries */
        p_u32 req = c->dump_pos;
        p_u16 rx;

        if (c->dump_pos > 0) {
            req = (p_u32)c->dump_pos - 1u;
            if (req > 0x7eu) {
                req = 0x7eu;
            }
        }
        (void)xfer(c, cmd_r(req), &rx);
        if (c->dump_pos == 0) {
            c->dump_skip = 0;
        } else if (c->dump_skip) {
            c->dump_skip = 0;       /* the answer to an inserted WWD frame */
        } else {
            c->reg_dump[reg_of(rx)] = data_of(rx);
        }
        c->dump_pos++;
        return;
    }
    {
        int ret = xfer(c, c->tx[c->qpos], &c->rx[c->qpos]);

        c->qpos++;
        if (ret < 0) {
            c->job_ret = -1;
            if (c->stop) {
                /* spi_rw_array() stops at the first bad answer */
                c->qpos = c->qn;
            }
        }
    }
}

/* ---- initial data (Tle8888::chip_init_data) ---- */

static int chip_init_data(ce_tle8888 *c)
{
    const ce_tle8888_cfg *cfg = c->cfg;
    int i;

    c->o_direct_mask = 0;
    c->o_oe_mask = 0;
    c->o_pp_mask = 0;

    /* (rusEFI also marks the pins used in its pin repository; not here) */
    if (cfg->reset_used) {
        c->hw->gpio_out(c->hw->ctx, CE_TLE8888_GPIO_RESET);
        c->hw->gpio_set(c->hw->ctx, CE_TLE8888_GPIO_RESET, 1);
    }
    if (cfg->ign_en_used) {
        c->hw->gpio_out(c->hw->ctx, CE_TLE8888_GPIO_IGN_EN);
        c->hw->gpio_set(c->hw->ctx, CE_TLE8888_GPIO_IGN_EN, 0);
    }
    if (cfg->inj_en_used) {
        c->hw->gpio_out(c->hw->ctx, CE_TLE8888_GPIO_INJ_EN);
        c->hw->gpio_set(c->hw->ctx, CE_TLE8888_GPIO_INJ_EN, 0);
    }

    /* A non-existent output as default: keeping the register at 0 would map an input to
     * OUT5 and block SPI control of it. */
    for (i = 0; i < CE_TLE8888_DIRECT_MISC; i++) {
        c->InConfig[i] = 25 - 1 - 4;
    }

    for (i = 0; i < CE_TLE8888_DIRECT_OUTPUTS; i++) {
        int out;
        p_u32 mask;

        if (i < 4) {
            out = i;                    /* injector */
        } else if (i < 8) {
            out = (i - 4) + 24;         /* ignition */
        } else {
            out = (int)cfg->direct_map[i - 8] - 1;  /* counted from 1 in the config */
        }

        if (out < 0 || !cfg->direct_used[i]) {
            continue;
        }
        /* TODO in rusEFI: PP pin driving through direct gpio */
        if (CE_B(c->tune, useTLE8888_stepper) && out >= 20 && out <= 23) {
            continue;
        }
        /* deviation: rusEFI does BIT(out) for any uint8 map value, which is undefined
         * above 31; an output above 27 does not exist */
        if (out > 27) {
            return -1;
        }
        mask = bit((unsigned)out);
        if ((c->o_direct_mask & mask) != 0) {
            return -1;                  /* output already taken: incorrect config */
        }
        c->hw->gpio_out(c->hw->ctx, CE_TLE8888_GPIO_DIRECT(i));
        c->hw->gpio_set(c->hw->ctx, CE_TLE8888_GPIO_DIRECT(i), 0);
        c->o_direct_mask |= mask;

        /* INCONFIG: aux input mapping for IN9..IN12 */
        if (i >= 8) {
            if (out < 4 || out >= 24) {
                return -1;
            }
            c->InConfig[i - 8] = (p_u8)(out - 4);
        }
    }

    /* push-pull mode for OUT21..OUT24 */
    if (CE_B(c->tune, useTLE8888_stepper)) {
        c->o_pp_mask |= bit(20) | bit(21) | bit(22) | bit(23);
    }
    /* enable all direct driven, and all outputs (TODO in rusEFI: API to enable/disable) */
    c->o_oe_mask |= c->o_direct_mask;
    c->o_oe_mask |= 0x0ffffff0u;
    return 0;
}

int ce_tle8888_init(ce_tle8888 *c, const ce_tle8888_cfg *cfg, const ce_tle8888_hw *hw,
                    const ce_cfg *tune, p_u32 now_us)
{
    int i;
    unsigned char *p = (unsigned char *)c;

    if (c == 0 || cfg == 0 || hw == 0 || tune == 0 || hw->spi == 0 || hw->gpio_out == 0 ||
        hw->gpio_set == 0) {
        return -1;
    }
    if (c->drv != CE_TLE8888_DISABLED) {
        return -1;          /* multiple init */
    }
    for (i = 0; i < (int)sizeof(*c); i++) {
        p[i] = 0;
    }
    c->cfg = cfg;
    c->tune = tune;
    c->hw = hw;
    c->drv = CE_TLE8888_WAIT_INIT;
    c->now = now_us;
    c->stage = ST_RESET_SEND;
    return 0;
}

void ce_tle8888_deinit(ce_tle8888 *c)
{
    if (c->cfg == 0) {
        return;
    }
    if (c->cfg->ign_en_used) {
        c->hw->gpio_set(c->hw->ctx, CE_TLE8888_GPIO_IGN_EN, 0);
    }
    if (c->cfg->inj_en_used) {
        c->hw->gpio_set(c->hw->ctx, CE_TLE8888_GPIO_INJ_EN, 0);
    }
    c->drv = CE_TLE8888_DISABLED;
}

/* ---- the driver thread ---- */

/* Tle8888::calc_sleep_interval(). DEVIATION: rusEFI uses the unsigned difference, so a
 * deadline already in the past reads as ~2^32 us; that never matters there because an
 * iteration is 0.3..0.6 ms inside one tick. Here an iteration can span several step()
 * calls, so a deadline (the WWD one above all) can pass mid-iteration: past deadlines
 * count as 0 so the earliest one is always picked. */
static p_u32 sleep_us(const ce_tle8888 *c, p_u32 now)
{
    p_u32 wwd = due(now, c->wwd_ts) ? 0u : c->wwd_ts - now;
    p_u32 fwd = due(now, c->fwd_ts) ? 0u : c->fwd_ts - now;
    p_u32 dg = due(now, c->diag_ts) ? 0u : c->diag_ts - now;

    if (dg <= wwd && dg <= fwd) {
        return dg;
    }
    if (fwd <= wwd) {
        return fwd;
    }
    return wwd;
}

/* the WWD frame went out at c->now: supervise the interval and restamp the deadline */
static void wwd_done(ce_tle8888 *c)
{
    /* wwd_feed() always counts as done */
    if (c->wwd_have_last) {
        c->wwd_interval_us = c->now - c->wwd_last_us;
        if (c->wwd_interval_us < WWD_MIN_US || c->wwd_interval_us > WWD_MAX_US) {
            c->wwd_window_viol++;   /* extra: the chip would have flagged this */
        }
    }
    c->wwd_have_last = 1;
    c->wwd_last_us = c->now;
    c->wwd_ts = c->now + WWD_PERIOD_US;
}

/* DEVIATION: wd_feed() service at a job boundary or between the frames of the register
 * dump, whatever iteration step the driver is at. rusEFI runs a whole iteration inside one
 * tick and sends the WWD frame in its fixed place; here an iteration can take many step()
 * calls, so waiting for that place could miss the 113.6 ms window. Sending the frame
 * between jobs is safe for the answer chain: every job reads rx[i + 1], never rx[0]. */
static void wwd_preempt(ce_tle8888 *c)
{
    (void)xfer(c, cmd_w(A_WWDSERVICE, 0x03), 0);
    c->upd = 1;     /* as in the iteration: the status registers are read afterwards */
    wwd_done(c);
}

static void finish_job(ce_tle8888 *c)
{
    int job = c->job;
    unsigned i;

    c->job = J_NONE;
    switch (job) {
    case J_RESET:
        /* chip_reset(): the SR command is out; 3 ms until the chip is back (reset times
         * are under 20 us, rusEFI sleeps 3 ms) */
        c->reset_ts = c->now;
        c->stage = ST_RESET_WAIT;
        break;
    case J_OUT:
        if (c->job_ret == 0) {
            c->o_data_cached = c->o_data_pending;
        }
        break;
    case J_FWDQ:
    {
        /* the answer to the first frame is FWDStat1: question and answer counter */
        p_u8 data = data_of(c->rx[1]);
        unsigned fwdquest = data & 0xfu;
        unsigned fwdrespc = (unsigned)(data >> 4) & 3u;
        p_u8 response = fwd_responses[fwdquest][3u - fwdrespc];

        begin(c, J_FWDR, 0);
        if (fwdrespc != 0) {
            add(c, cmd_w(A_FWDRESP, response));
        } else {
            /* to restart the heartbeat timer the sync command is used for answer 0 */
            add(c, cmd_w(A_FWDRESPSYNC, response));
        }
        break;
    }
    case J_FWDR:
        c->fwd_ts = c->now + FWD_PERIOD_US;
        break;
    case J_STAT:
        /* the answers are one frame late: rx[1] is WWDStat, rx[2] FWDStat0, rx[3] TECStat */
        c->wwd_err_cnt = (p_u8)(data_of(c->rx[1]) & 0x7fu);
        c->fwd_err_cnt = (p_u8)(data_of(c->rx[2]) & 0x7fu);
        c->tot_err_cnt = (p_u8)(data_of(c->rx[3]) & 0x7fu);
        c->wd_happy = (p_u8)(c->wwd_err_cnt == 0 && c->fwd_err_cnt == 0);
        break;
    case J_WDGET:
        c->wd_diag = data_of(c->rx[1]);
        if ((c->wd_diag & 0x70u) != 0) {
            c->wd_ret = -1;     /* reset caused by TEC, FWD or WWD */
        } else if ((c->wd_diag & 0x0fu) != 0) {
            c->wd_ret = 1;      /* some error in watchdog handling */
        } else {
            c->wd_ret = 0;
        }
        break;
    case J_INIT:
        if (c->job_ret == 0) {
            if (c->cfg->ign_en_used) {
                c->hw->gpio_set(c->hw->ctx, CE_TLE8888_GPIO_IGN_EN, 1);
            }
            if (c->cfg->inj_en_used) {
                c->hw->gpio_set(c->hw->ctx, CE_TLE8888_GPIO_INJ_EN, 1);
            }
        }
        if (CE_B(c->tune, verboseTLE8888)) {
            c->dump_req = 1;
        }
        break;
    case J_DIAG:
        if (c->job_ret == 0) {
            /* the answer to frame n is the register asked in frame n-1 */
            for (i = 0; i < 5; i++) {
                c->OutDiag[i] = data_of(c->rx[i + 1u]);
            }
            c->PPOVDiag = data_of(c->rx[6]);
            c->BriDiag[0] = data_of(c->rx[7]);
            c->BriDiag[1] = data_of(c->rx[8]);
            c->IgnDiag = data_of(c->rx[9]);
            c->OpStat[0] = data_of(c->rx[10]);
            c->OpStat[1] = data_of(c->rx[11]);
            c->diag_valid = 1;
            c->diag_ok_ts = c->now;
        }
        /* rusEFI: TODO procedure to switch on after a failure (read diag twice, set OE) */
        c->diag_ts = c->now + DIAG_PERIOD_US;
        break;
    case J_DUMP:
        /* a dump requested while this one ran is a new one (request_dump cleared dumped): its register values are the
           ones to wait for, not these */
        if (!c->dump_req) {
            c->dumped = 1;
        }
        break;
    default:
        break;
    }
}

/* One decision of the driver loop body. Returns 1 when it started a job or moved on, 0
 * when it has to wait. */
static int advance(ce_tle8888 *c)
{
    p_u32 now = c->now;

    switch (c->stage) {
    case ST_RESET_SEND:
        begin(c, J_RESET, 0);
        add(c, cmd_w(A_SR, 0x03));
        c->stage = ST_JOBWAIT;
        return 1;
    case ST_JOBWAIT:
        return 0;
    case ST_RESET_WAIT:
        if (!due(now, c->reset_ts + RESET_WAIT_US)) {
            return 0;
        }
        c->last_reg = REG_INVALID;
        if (chip_init_data(c) != 0) {
            c->drv = CE_TLE8888_FAILED;
            return 0;
        }
        /* force init from the driver loop */
        c->need_init = 1;
        c->drv = CE_TLE8888_READY;
        c->wwd_ts = now;
        c->fwd_ts = now;
        c->diag_ts = now;
        c->next_wake = now;
        c->stage = ST_IDLE;
        return 1;
    case ST_IDLE:
        /* DEVIATION: rusEFI starts the thread with chSemObjectInit(&wake, 10) and every
         * writePad() signals it once more, so after boot it runs 9 more back-to-back
         * iterations (each with its 6 output frames) and queued wakes each cost an
         * iteration. Here wake is one flag: the boot and any number of writes make at
         * most one extra iteration. The output frames of those extra iterations are not
         * sent; the chip state is the same. */
        if (!c->wake && !due(now, c->next_wake)) {
            return 0;
        }
        c->wake = 0;
        c->upd = 0;
        c->wd_ret = 0;
        c->wd_prev = c->wd_happy;
        c->it = IT_OUT;
        c->stage = ST_ITER;
        return 1;
    default:
        break;
    }

    /* ST_ITER */
    switch (c->it) {
    case IT_OUT:
        if (c->dump_req) {
            c->dump_req = 0;
            c->dump_pos = 0;
            c->dumped = 0;
            begin(c, J_DUMP, 0);
            return 1;
        }
        /* rusEFI: "if ((wd_happy) || (1))": outputs are updated whatever the watchdog says */
        queue_output(c);
        c->it = IT_WWD;
        return 1;
    case IT_WWD:
        c->it = IT_FWD;
        /* wd_feed()'s WWD service in its place in the iteration; wwd_preempt() sends it
         * earlier when it falls due at another job boundary */
        if (due(now, c->wwd_ts)) {
            wwd_preempt(c);
        }
        return 1;
    case IT_FWD:
        c->it = IT_STAT;
        if (due(now, c->fwd_ts)) {
            c->upd = 1;
            begin(c, J_FWDQ, 0);
            add(c, cmd_r(A_FWDSTAT + 1u));
            add(c, cmd_r(A_WDDIAG));
        }
        return 1;
    case IT_STAT:
        if (c->upd) {
            begin(c, J_STAT, 0);
            add(c, cmd_r(A_WWDSTAT));
            add(c, cmd_r(A_FWDSTAT + 0u));
            add(c, cmd_r(A_TECSTAT));
            add(c, cmd_r(A_TECSTAT));
            c->it = IT_WDGET;
        } else {
            c->wd_ret = 0;
            c->it = IT_POSTWD;
        }
        return 1;
    case IT_WDGET:
        /* wd_get_status() */
        begin(c, J_WDGET, 0);
        add(c, cmd_r(A_WDDIAG));
        add(c, cmd_r(A_WDDIAG));
        c->it = IT_POSTWD;
        return 1;
    case IT_POSTWD:
        if (c->wd_ret < 0) {
            /* watchdog is not happy: the loop body ends here, polling again in 7 ms */
            c->next_wake = now + DIAG_PERIOD_US;
            c->stage = ST_IDLE;
            return 1;
        }
        /* happiness state has changed to happy */
        if (c->wd_happy != c->wd_prev && c->wd_happy) {
            c->need_init = 1;
        }
        if (c->need_init) {
            /* cleared first, can be raised again during init */
            c->need_init = 0;
            queue_init(c);
            c->it = IT_REOUT;
        } else {
            c->it = IT_DIAG;
        }
        return 1;
    case IT_REOUT:
        if (c->dump_req) {
            c->dump_req = 0;
            c->dump_pos = 0;
            c->dumped = 0;
            begin(c, J_DUMP, 0);
            return 1;
        }
        /* sync the pins state */
        queue_output(c);
        c->it = IT_DIAG;
        return 1;
    case IT_DIAG:
        c->it = IT_END;
        if (due(now, c->diag_ts)) {
            /* an expensive call: a lot of SPI transfers */
            queue_diag(c);
        }
        return 1;
    default:    /* IT_END */
        c->next_wake = now + sleep_us(c, now);
        c->stage = ST_IDLE;
        return 1;
    }
}

void ce_tle8888_step(ce_tle8888 *c, p_u32 now_us)
{
    int budget;
    int guard = 0;

    if (c->cfg == 0 || (c->drv != CE_TLE8888_READY && c->drv != CE_TLE8888_WAIT_INIT)) {
        return;
    }
    c->now = now_us;
    /* stale diagnostics are dropped here so their age can never wrap (71.6 min); rusEFI's
     * 64 bit Timer saturates instead */
    if (c->diag_valid && (p_u32)(now_us - c->diag_ok_ts) > DIAG_STALE_US) {
        c->diag_valid = 0;
    }
    budget = c->cfg->burst != 0 ? (int)c->cfg->burst : 32;
    if (budget < CE_TLE8888_MIN_BURST) {
        budget = CE_TLE8888_MIN_BURST;  /* the 6 output frames must not starve the WWD frame */
    }
    for (;;) {
        int mid_dump = c->job == J_DUMP && c->dump_pos < DUMP_FRAMES;

        /* the WWD service pre-empts other work, so its lateness does not depend on the
         * burst or on the size of the iteration in progress. Not when the iteration is about
         * to do the output update (6 frames) or the WWD service itself, to keep rusEFI's
         * frame order. */
        if (c->stage == ST_ITER && due(now_us, c->wwd_ts) &&
            ((c->job == J_NONE && c->it != IT_OUT && c->it != IT_WWD) || mid_dump)) {
            wwd_preempt(c);
            if (mid_dump && c->dump_pos > 0) {
                /* the answer chain is broken by the extra frame: ask the last register
                 * again and drop its answer (it is the WWD frame's) */
                c->dump_pos--;
                c->dump_skip = 1;
            }
            continue;
        }
        if (c->qpos < c->qn || mid_dump) {
            /* a job in progress runs to its end once the WWD is due (at most 21 frames) */
            if (budget <= 0 && !(c->stage == ST_ITER && due(now_us, c->wwd_ts))) {
                return;
            }
            budget--;
            send_next(c);
            continue;
        }
        if (c->job != J_NONE) {
            finish_job(c);
            continue;
        }
        if (!advance(c)) {
            return;
        }
        /* a loop body is at most about 20 decisions; never spin */
        guard++;
        if (guard > 64) {
            return;
        }
    }
}

p_u32 ce_tle8888_next_us(const ce_tle8888 *c, p_u32 now_us)
{
    p_u32 t;

    if (c->cfg == 0 || (c->drv != CE_TLE8888_READY && c->drv != CE_TLE8888_WAIT_INIT)) {
        return 0xffffffffu;
    }
    if (c->job != J_NONE) {
        return 0;
    }
    if (c->stage == ST_RESET_WAIT) {
        /* a write during the reset wait wakes nothing */
        t = c->reset_ts + RESET_WAIT_US;
    } else if (c->stage == ST_IDLE) {
        if (c->wake) {
            return 0;
        }
        t = c->next_wake;
    } else {
        return 0;
    }
    return due(now_us, t) ? 0u : t - now_us;
}

/* ---- GpioChip interface ---- */

int ce_tle8888_set_pad_mode(ce_tle8888 *c, unsigned int pin)
{
    if (pin >= CE_TLE8888_SIGNALS) {
        return -1;
    }
    /* if someone has requested the MR pin, switch it to manual mode; rusEFI ignores the
     * pin mode itself (push-pull for OUT21..24 is "#if 0" there) */
    if (pin == CE_TLE8888_OUTPUT_MR) {
        c->mr_manual = 1;
    }
    return 0;
}

/* Tle8888::update_direct_output(): drive the MCU pin wired to an IN, faster than SPI */
static int update_direct_output(ce_tle8888 *c, unsigned int pin, int value)
{
    int index = -1;
    int i;

    if (pin < 4) {
        index = (int)pin;                   /* OUT1..4 */
    } else if (pin >= 24) {
        index = (int)(pin - 24) + 4;        /* IGN1..4 */
    } else {
        for (i = 0; i < CE_TLE8888_DIRECT_MISC; i++) {
            /* outputs in the config are counted from 1 */
            if (c->cfg->direct_map[i] == pin + 1) {
                index = 8 + i;
                break;
            }
        }
    }
    if (index < 0) {
        return -1;
    }
    c->hw->gpio_set(c->hw->ctx, CE_TLE8888_GPIO_DIRECT(index), value != 0);
    return 0;
}

int ce_tle8888_write(ce_tle8888 *c, unsigned int pin, int value)
{
    if (pin >= CE_TLE8888_OUTPUTS || c->hw == 0) {
        return -1;      /* not initialised yet (rusEFI would only update o_state) */
    }
    lock(c);
    if (value) {
        c->o_state |= bit(pin);
    } else {
        c->o_state &= ~bit(pin);
    }
    unlock(c);
    if ((c->o_direct_mask & bit(pin)) != 0) {
        return update_direct_output(c, pin, value);
    }
    c->wake = 1;        /* wake_driver() */
    return 0;
}

int ce_tle8888_read(const ce_tle8888 *c, unsigned int pin)
{
    if (pin >= CE_TLE8888_SIGNALS) {
        return -1;
    }
    if (pin < CE_TLE8888_OUTPUTS_REGULAR) {
        /* the output state last sent to the chip */
        return (c->o_data_cached & bit(pin)) != 0;
    }
    if (pin == CE_TLE8888_OUTPUT_MR) {
        /* the main relay can be enabled by the KEY input, so report the real state */
        return (c->OpStat[0] & OPSTAT_MR) != 0;
    }
    /* deviation: rusEFI rejects pin >= TLE8888_OUTPUTS first, so its KEY and WAKE
     * branches are unreachable */
    if (pin == CE_TLE8888_INPUT_KEY) {
        return (c->OpStat[0] & OPSTAT_KEY) != 0;
    }
    return (c->OpStat[0] & OPSTAT_WAKE) != 0;
}

static p_u8 diag_2b_no_temp(unsigned bits)
{
    if (bits == 0x01u) {
        return CE_PIN_SHORT_TO_BAT;
    }
    if (bits == 0x02u) {
        return CE_PIN_OPEN;
    }
    if (bits == 0x03u) {
        return CE_PIN_SHORT_TO_GND;
    }
    return CE_PIN_OK;
}

static p_u8 diag_2b_with_temp(unsigned bits)
{
    p_u8 d = diag_2b_no_temp(bits);

    if (d == CE_PIN_SHORT_TO_BAT) {
        d = (p_u8)(d | CE_PIN_DRIVER_OVERTEMP);
    }
    return d;
}

static p_u8 output_diag(const ce_tle8888 *c, unsigned pin, p_u32 now_us)
{
    unsigned v;

    /* rusEFI's Timer is "elapsed" before the first reset: no diagnostics yet is also off */
    if (!c->diag_valid || (p_u32)(now_us - c->diag_ok_ts) > DIAG_STALE_US) {
        return CE_PIN_DRIVER_OFF;
    }
    if (pin < 4) {              /* OUT1..OUT4 */
        return diag_2b_with_temp((c->OutDiag[0] >> (pin * 2u)) & 3u);
    }
    if (pin < 7) {              /* OUT5..OUT7 */
        return diag_2b_with_temp((c->OutDiag[1] >> ((pin - 4u) * 2u)) & 3u);
    }
    if (pin < 13) {             /* OUT8..OUT13 */
        p_u8 ret;

        if (pin == 7) {
            ret = diag_2b_no_temp((c->OutDiag[1] >> 6) & 3u);
        } else if (pin < 12) {
            ret = diag_2b_no_temp((c->OutDiag[2] >> ((pin - 8u) * 2u)) & 3u);
        } else {
            ret = diag_2b_no_temp(c->OutDiag[3] & 3u);
        }
        if ((c->PPOVDiag & (1u << (pin - 7u))) != 0) {   /* overvoltage bit */
            ret = (p_u8)(ret | CE_PIN_SHORT_TO_BAT);
        }
        return ret;
    }
    if (pin < 16) {             /* OUT14..OUT16 */
        return diag_2b_with_temp((c->OutDiag[3] >> ((pin - 13u + 1u) * 2u)) & 3u);
    }
    if (pin < 20) {             /* OUT17..OUT20 */
        return diag_2b_with_temp((c->OutDiag[4] >> ((pin - 16u) * 2u)) & 3u);
    }
    if (pin < 24) {             /* OUT21..OUT24: half bridges */
        p_u8 d = diag_2b_no_temp((c->BriDiag[0] >> ((pin - 20u) * 2u)) & 3u);

        if ((pin == 22 || pin == 23) && (c->BriDiag[1] & 0x20u) != 0) {
            d = (p_u8)(d | CE_PIN_DRIVER_OVERTEMP);
        }
        if ((pin == 20 || pin == 21) && (c->BriDiag[1] & 0x10u) != 0) {
            d = (p_u8)(d | CE_PIN_DRIVER_OVERTEMP);
        }
        v = 1u << (pin - 20u);
        if ((c->BriDiag[1] & v) != 0) {
            d = (p_u8)(d | CE_PIN_OVERLOAD);        /* overcurrent */
        }
        return d;
    }
    if (pin < 28) {             /* IGN1..IGN4 */
        return diag_2b_with_temp((c->IgnDiag >> ((pin - 24u) * 2u)) & 3u);
    }
    return CE_PIN_OK;
}

p_u8 ce_tle8888_get_diag(const ce_tle8888 *c, unsigned int pin, p_u32 now_us)
{
    if (pin >= CE_TLE8888_SIGNALS) {
        return CE_PIN_UNKNOWN;
    }
    if (pin < CE_TLE8888_OUTPUTS) {
        return output_diag(c, pin, now_us);
    }
    return CE_PIN_OK;       /* getInputDiag() */
}

void ce_tle8888_req_init(ce_tle8888 *c)
{
    c->need_init = 1;
    c->init_req_cnt++;
}

void ce_tle8888_cranking_hack(ce_tle8888 *c, p_u32 now_us, int cranking)
{
    if (c->cfg == 0 || !CE_B(c->tune, useTLE8888_cranking_hack) || !cranking) {
        return;
    }
    /* Reset the chip every 300 ms while cranking: the best rusEFI can do against the
     * undervoltage reset.
     * DEVIATION (first 300 ms of the clock): rusEFI's tle8888startup() keeps a static reset time that starts at 0 and
     * resets when "now - 0 > 300 ms", so cranking that starts within 300 ms of the time base's zero (boot) gets no reset
     * until the clock passes 300 ms. Here the first cranking call always resets (crank_valid is 0). After 300 ms of uptime
     * the two behave the same. The hack is on by default (useTLE8888_cranking_hack). */
    if (!c->crank_valid || (p_u32)(now_us - c->crank_ts) > CRANK_RESET_US) {
        ce_tle8888_req_init(c);
        c->crank_ts = now_us;
        c->crank_valid = 1;
    }
}

void ce_tle8888_request_dump(ce_tle8888 *c)
{
    c->dump_req = 1;
    c->dumped = 0;
}
