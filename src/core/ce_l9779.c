/* ce_l9779.c - L9779WD-SPI engine management power IC driver (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/l9779.cpp, l9779.h, l9779_spi.h
 * and l9779_startup.h at 4185dc5, (C) rusEFI contributors, GPL v3. Deviations from
 * rusEFI:
 *  - the driver thread, its semaphore and the critical sections are gone: ce_l9779_step()
 *    is the thread body cut into frame-sized steps (see ce_chip.h). rusEFI's functions
 *    that chain spi_rw() calls (chip_reset, chip_init, update_output, the diagnostic
 *    refresh, the OUT_DIS heal) are short "scripts" of write / read-with-retry / sleep
 *    operations that the step plays one frame at a time; the 3 ms wait after the
 *    software reset is a time stamp;
 *  - the SPI timing (tlead, tcsn) and the bounded RXNE poll of the ISR frames are the
 *    platform's: hw->xfer/done for the thread, hw->frame_isr for the watchdog burst;
 *    TIM7 is hw->wd_arm/wd_stop/wd_active/wd_left (4 us ticks as in rusEFI), including
 *    the calibration of its prescaler against the NT clock; the burst's BASEPRI is
 *    hw->burst;
 *  - the ISR time stamps are 32 bit microseconds from the platform instead of the NT
 *    tick counter (period checks use differences, so a wrap is harmless);
 *  - spi_busy is true only while a frame is in flight (rusEFI holds it for a whole
 *    spi_rw_array of four frames); replies are matched by sub-address, so a watchdog
 *    burst between two frames of an update is harmless, and the watchdog is not
 *    deferred for several steps;
 *  - o_dirty is cleared when an output update is built, not when it succeeded: a write
 *    that arrives during the four frames is not lost; a failed update sets it again;
 *  - init() runs chip_reset() as a script and the driver is FAILED (rusEFI: stays
 *    WAIT_INIT with no thread) when it fails;
 *  - writePad(32): the main relay driver has no bit in o_state (rusEFI shifts 1 << 32,
 *    undefined); it is accepted and ignored;
 *  - messages (efiPrintf), the debug() dump and gpio_pin_markUsed are left out; the
 *    counters they print are in the struct. */
#include "ce_l9779.h"

/* SPI word layout */
#define MSG_SET_DATA(d)     ((p_u32)((d) & 0xffu) << 1)
#define MSG_SET_SUBADDR(s)  ((p_u32)((s) & 0x1fu) << 1)
#define MSG_SET_ADDR(a)     ((p_u32)((a) & 0x1fu) << 10)
#define MSG_READ_ADDR       0x10u
#define MSG_GET_ADDR(x)     (((unsigned)(x) >> 10) & 0x1fu)
#define MSG_GET_DATA(x)     (((unsigned)(x) >> 1) & 0xffu)
#define MSG_GET_SUBADDR(tx) (MSG_GET_DATA(tx) & 0x1fu)
#define MSG_GET_WR(rx)      (((unsigned)(rx) >> 9) & 0x01u)
#define MSG_GET_SPIERROR(rx) (((unsigned)(rx) >> 15) & 0x01u)

#define MSG_W(a, d)         ((p_u16)(MSG_SET_ADDR(a) | MSG_SET_DATA(d)))
#define CMD_CLOCK_UNLOCK_SW_RST(d) MSG_W(0x0cu, (d))
#define CMD_START_REACT(d)  MSG_W(0x0du, (d))
#define CMD_CONTR_REG(n, d) MSG_W(0x08u + (n), (d))
#define L9779_WD_ANSW(d)    MSG_W(0x0eu, (d))

#define REG_INVALID         0xffu

#define L9779_CONFIG_REG1   0x01u
#define L9779_CONFIG_REG5   0x05u
#define L9779_CONFIG6_PWR   0x06u
#define L9779_CONFIG6_PSOFF 0x16u
#define L9779_WD_RESPTIME_REG 0x11u

#define L9779_IDENT_SUB     0x00u
#define L9779_DIA_REG1_SUB  0x01u
#define L9779_DIA_REG9_SUB  0x09u
#define L9779_DIA_REG10_SUB 0x0au
#define L9779_WD_RESPTIME_SUB 0x0du
#define L9779_WD_REQULO_SUB 0x0eu
#define L9779_WD_REQUHI_SUB 0x0fu

#define READ_FRAME(sub)     ((p_u16)(MSG_SET_ADDR(MSG_READ_ADDR) | MSG_SET_SUBADDR(sub)))

#define WDA_EC_SAT_ESCAPE_CYCLES 8
#define WDA_BURST_LEAD_US   80

/* VRS configuration: full adaptive mode (l9779FullAdaptiveVrsConfiguration) */
#define VRS_CONFIG1         0x02u
#define VRS_CONFIG5         0xd8u

/* script operations */
#define K_W      0      /* write frame w; a failed reply ends the script */
#define K_WSOFT  1      /* write frame w; remember a failed reply for K_CHK */
#define K_R      2      /* read sub a into dest b, up to 3 tries; w: failure is fatal */
#define K_SLEEP  3      /* w milliseconds */
#define K_CLR    4      /* forget the pending read requests */
#define K_CHK    5      /* end the script with the remembered error */
#define K_COMMIT 6      /* the output update went through */
#define K_CNT    7      /* chip_init() was entered */

/* K_R destinations: 0..7 DIA_REG1..8 */
#define D_KEYON   8
#define D_DIA10   9
#define D_IDENT   10
#define D_RESPTIME 11
#define D_NONE    12

/* step stages */
#define ST_OFF     0
#define ST_START   1
#define ST_IDLE    2
#define ST_PSOFF   3
#define ST_INITRUN 4
#define ST_UPDRUN  5
#define ST_DIAGRUN 6
#define ST_HEALRUN 7

/* the VDA 2.0 answers to the 16 questions, four bytes each (L9779_WDA_RESPONSES) */
const p_u8 ce_l9779_wda_responses[16][4] = {
    {0xff, 0x0f, 0xf0, 0x00},
    {0xb0, 0x40, 0xbf, 0x4f},
    {0xe9, 0x19, 0xe6, 0x16},
    {0xa6, 0x56, 0xa9, 0x59},
    {0x75, 0x85, 0x7a, 0x8a},
    {0x3a, 0xca, 0x35, 0xc5},
    {0x63, 0x93, 0x6c, 0x9c},
    {0x2c, 0xdc, 0x23, 0xd3},
    {0xd2, 0x22, 0xdd, 0x2d},
    {0x9d, 0x6d, 0x92, 0x62},
    {0xc4, 0x34, 0xcb, 0x3b},
    {0x8b, 0x7b, 0x84, 0x74},
    {0x58, 0xa8, 0x57, 0xa7},
    {0x17, 0xe7, 0x18, 0xe8},
    {0x4e, 0xbe, 0x41, 0xb1},
    {0x01, 0xf1, 0x0e, 0xfe}
};

/* ---- l9779_spi.h ------------------------------------------------------ */

int ce_l9779_odd_parity(p_u16 word)
{
    unsigned w = word;

    w ^= w >> 8;
    w ^= w >> 4;
    w ^= w >> 2;
    w ^= w >> 1;
    return (w & 1u) != 0;
}

/* bit 0 makes the complete frame odd parity */
p_u16 ce_l9779_prepare_word(p_u16 word)
{
    unsigned w = (unsigned)word & ~1u;

    return (p_u16)(w | (ce_l9779_odd_parity((p_u16)w) ? 0u : 1u));
}

static p_u8 out_bit(p_u32 enabled, unsigned output, unsigned bit)
{
    return (p_u8)(((enabled >> (output + 3u)) & 1u) << bit);
}

static p_u8 ign_bit(p_u32 enabled, unsigned ignition, unsigned bit)
{
    return (p_u8)(((enabled >> (ignition - 1u)) & 1u) << bit);
}

void ce_l9779_pack_output(ce_l9779_regs *r, p_u32 output_state, p_u32 output_enable_mask)
{
    /* IGN1..4 and OUT1..7 are enabled through SPI, then switched by their dedicated
     * parallel inputs. Keep those enables independent of the live output state; all
     * other channels are controlled directly over SPI. */
    p_u32 e = (output_state & ~CE_L9779_DIRECT_DRIVE_MASK) |
              (output_enable_mask & CE_L9779_DIRECT_DRIVE_MASK);

    r->enabled_state = e;
    r->control[0] = (p_u8)(
        out_bit(e, 1, 7) | out_bit(e, 2, 6) | out_bit(e, 3, 5) |
        out_bit(e, 4, 4) | out_bit(e, 5, 3) | out_bit(e, 20, 2));
    r->control[1] = (p_u8)(
        out_bit(e, 15, 7) | out_bit(e, 14, 6) |
        ign_bit(e, 1, 3) | ign_bit(e, 2, 2) | ign_bit(e, 3, 1) | ign_bit(e, 4, 0));
    r->control[2] = (p_u8)(
        out_bit(e, 22, 7) | out_bit(e, 21, 6) | out_bit(e, 16, 5) | out_bit(e, 13, 4) |
        out_bit(e, 17, 3) | out_bit(e, 18, 2) | out_bit(e, 7, 1) | out_bit(e, 6, 0));
    r->control[3] = (p_u8)(
        out_bit(e, 28, 5) | out_bit(e, 27, 4) | out_bit(e, 26, 3) |
        out_bit(e, 25, 2) | out_bit(e, 24, 1) | out_bit(e, 23, 0));
}

int ce_l9779_adjust_wda_delay(int delay_ms, p_u8 requhi)
{
    /* NO_RESP takes precedence when late also appears early to the next cycle */
    if ((requhi & 0x02u) != 0)
        delay_ms -= 5;
    else if ((requhi & 0x01u) != 0)
        delay_ms += 5;

    return delay_ms < 17 ? 17 : (delay_ms > 38 ? 38 : delay_ms);
}

int ce_l9779_diag_location(unsigned pin, unsigned *shift)
{
    unsigned output;

    if (pin < 4u) {
        *shift = pin * 2u;
        return 7;
    }
    if (pin < 11u) {
        output = pin - 4u;
        *shift = (output % 4u) * 2u;
        return (int)(output / 4u);
    }
    if (pin >= 16u && pin < 18u) {
        *shift = 4u + (pin - 16u) * 2u;
        return 2;
    }
    if (pin >= 18u && pin < 22u) {
        *shift = (pin - 18u) * 2u;
        return 3;
    }
    if (pin == 23u) {
        *shift = 2u;
        return 4;
    }
    if (pin >= 24u && pin < 32u) {
        *shift = ((pin - 24u) % 4u) * 2u;
        return (int)(5u + (pin - 24u) / 4u);
    }
    *shift = 0;
    return -1;
}

int ce_l9779_dia10_out_dis(p_u8 v)
{
    return (v & 0x02u) != 0;                    /* L9779_DIA10_OUT_DIS */
}

int ce_l9779_dia10_lost_config(p_u8 v)
{
    /* TNL_RST | CRK_RST | OV_RST */
    return (v & (0x80u | 0x20u | 0x01u)) != 0;
}

/* ---- read request tracking and frame log ------------------------------- */

int ce_l9779_track_consume(ce_l9779 *c, unsigned sub)
{
    unsigned i, j;

    for (i = 0; i < c->pending_n; i++) {
        if (c->pending[i] != sub)
            continue;
        for (j = i + 1; j < c->pending_n; j++)
            c->pending[j - 1] = c->pending[j];
        c->pending_n--;
        return 1;
    }
    return 0;
}

int ce_l9779_track_push(ce_l9779 *c, unsigned sub)
{
    if (c->pending_n == CE_L9779_TRACK_MAX)
        return 0;
    c->pending[c->pending_n++] = (p_u8)sub;
    return 1;
}

void ce_l9779_log_frame(ce_l9779 *c, p_u16 tx, p_u16 rx, int result)
{
    ce_l9779_frame *f = &c->frame_log[c->log_next];

    f->tx = tx;
    f->rx = rx;
    f->subaddress = c->rx_subaddress;
    f->result = (p_s8)result;
    c->log_next = (c->log_next + 1u) % CE_L9779_LOG_MAX;
    if (c->log_count < CE_L9779_LOG_MAX)
        c->log_count++;
}

static int spi_validate(ce_l9779 *c, p_u16 rx)
{
    unsigned reply_subaddress;

    c->rx_subaddress = REG_INVALID;

    if (!ce_l9779_odd_parity(rx)) {
        c->spi_err_parity++;
        return -1;
    }
    if (MSG_GET_SPIERROR(rx)) {
        /* not clear what this means */
        c->spi_err_frame++;
        return -1;
    }
    /* a write/status frame does not answer an outstanding read */
    if (!MSG_GET_WR(rx))
        return 0;

    /* read replies carry their own sub-address; content-addressed matching lets the
     * stream recover after a delayed or skipped response */
    reply_subaddress = MSG_GET_ADDR(rx);
    if (!ce_l9779_track_consume(c, reply_subaddress))
        c->spi_err++;
    else
        c->rx_subaddress = (p_u8)reply_subaddress;
    return 0;
}

/* what spi_rw(), spi_rw_array() and spi_frame_isr() do with a finished frame */
static int account_frame(ce_l9779 *c, p_u16 tx, p_u16 rx)
{
    int ret;

    c->recent_tx = tx;
    c->recent_rx = rx;
    c->spi_cnt++;
    ret = spi_validate(c, rx);
    /* this request can only be answered by a later frame, so record it after validating
     * the reply received in the current frame */
    if (MSG_GET_ADDR(tx) == MSG_READ_ADDR && !ce_l9779_track_push(c, MSG_GET_SUBADDR(tx)))
        c->spi_err++;
    ce_l9779_log_frame(c, tx, rx, ret);
    return ret;
}

/* ---- scripts ---------------------------------------------------------- */

static void add_op(ce_l9779 *c, unsigned kind, unsigned a, unsigned b, unsigned w)
{
    ce_l9779_op *op;

    if (c->nops >= CE_L9779_OPS_MAX)
        return;
    op = &c->ops[c->nops++];
    op->kind = (p_u8)kind;
    op->a = (p_u8)a;
    op->b = (p_u8)b;
    op->w = (p_u16)w;
}

static void script_begin(ce_l9779 *c)
{
    c->nops = 0;
    c->pc = 0;
    c->attempt = 0;
    c->sleeping = 0;
    c->pend_err = 0;
    c->script_err = 0;
    c->script_busy = 0;
    ce_seq_clear(&c->seq);
}

/* chip_reset(): synchronize with a bounded, validated IDENT read (the first cold-start
 * reply can have SPI_ERR set before we sent any request), reset, give it 3 ms */
static void add_reset(ce_l9779 *c)
{
    add_op(c, K_CLR, 0, 0, 0);
    add_op(c, K_R, L9779_IDENT_SUB, D_IDENT, 1);
    add_op(c, K_WSOFT, 0, 0, CMD_CLOCK_UNLOCK_SW_RST(0x02u));
    add_op(c, K_SLEEP, 0, 0, 3);
    add_op(c, K_CLR, 0, 0, 0);
    add_op(c, K_CHK, 0, 0, 0);
}

/* chip_init() */
static void add_init(ce_l9779 *c)
{
    add_op(c, K_CNT, 0, 0, 0);
    /* unlock, while unlocked by default */
    add_op(c, K_W, 0, 0, CMD_CLOCK_UNLOCK_SW_RST(0));
    /* enable the power stages */
    add_op(c, K_W, 0, 0, CMD_START_REACT(0x02u));
    /* pin the watchdog clock configuration, then select the short response window */
    add_op(c, K_W, 0, 0, MSG_W(0x06u, L9779_CONFIG6_PWR));
    add_op(c, K_W, 0, 0, MSG_W(L9779_WD_RESPTIME_REG, CE_L9779_WDA_RESPTIME));
    add_op(c, K_R, L9779_WD_RESPTIME_SUB, D_RESPTIME, 0);
    /* vrs_configure(): the VR conditioner in full adaptive mode; a power-on or smart
     * reset restores these write-only registers, so every init applies them */
    add_op(c, K_W, 0, 0, MSG_W(L9779_CONFIG_REG1, VRS_CONFIG1));
    add_op(c, K_W, 0, 0, MSG_W(L9779_CONFIG_REG5, VRS_CONFIG5));
    /* verify the link; a failed probe is diagnostic, not fatal */
    add_op(c, K_R, L9779_IDENT_SUB, D_IDENT, 0);
}

/* update_output() */
static void add_update(ce_l9779 *c)
{
    ce_l9779_regs packed;
    unsigned n;

    /* clear the flag first: a write from an interrupt after this point sets it again
     * and is sent by the next update (rusEFI has the same race, cefi closes it) */
    c->o_dirty = 0;
    ce_l9779_pack_output(&packed, c->o_state, c->o_oe_mask);
    c->upd_pending = 1;
    c->pend_enabled = packed.enabled_state;
    for (n = 0; n < 4; n++)
        add_op(c, K_W, 0, 0, CMD_CONTR_REG(n, packed.control[n]));
    add_op(c, K_COMMIT, 0, 0, 0);
}

static void store_dia10(ce_l9779 *c, p_u16 rx)
{
    unsigned dia10 = MSG_GET_DATA(rx);
    int out_dis;

    c->dia10_cache = (p_u8)dia10;
    c->dia10_valid = 1;
    out_dis = ce_l9779_dia10_out_dis((p_u8)dia10);

    if (out_dis && c->power_stage_on && !c->need_init) {
        if ((p_u32)(c->now_ms - c->out_dis_heal_ts) >= CE_L9779_OUT_DIS_HEAL_MS) {
            c->out_dis_heal_ts = c->now_ms;
            c->heal_req = 1;
            c->heal_lost = ce_l9779_dia10_lost_config((p_u8)dia10);
        }
    } else {
        c->out_dis_heal_ts = 0;
    }
    c->out_dis_latched = out_dis;
}

static void store_read(ce_l9779 *c, unsigned dest, p_u16 rx)
{
    if (dest < 8u) {
        c->dia_cache[dest] = rx;
        c->dia_valid[dest] = 1;
    } else if (dest == D_KEYON) {
        c->key_on_status = (MSG_GET_DATA(rx) & 0x80u) != 0;
        c->key_on_valid = 1;
    } else if (dest == D_DIA10) {
        store_dia10(c, rx);
    } else if (dest == D_IDENT) {
        c->ident_reg = rx;
    } else if (dest == D_RESPTIME) {
        c->resptime_reg = rx;
    }
}

/* plays the script, at most one frame per call; 1 when it ended (script_err is the result) */
static int script_run(ce_l9779 *c, const ce_chip_hw *hw)
{
    unsigned k;
    p_u8 sub;

    for (;;) {
        ce_l9779_op *op;
        int ret;
        p_u16 tx, rx;

        if (c->pc >= c->nops)
            return 1;
        op = &c->ops[c->pc];

        switch (op->kind) {
        case K_CLR:
            c->pending_n = 0;
            c->pc++;
            continue;
        case K_CNT:
            c->init_cnt++;
            c->pc++;
            continue;
        case K_COMMIT:
            c->o_data_cached = c->pend_enabled;
            c->upd_pending = 0;
            c->pc++;
            continue;
        case K_CHK:
            if (c->pend_err != 0) {
                c->script_err = c->pend_err;
                return 1;
            }
            c->pc++;
            continue;
        case K_SLEEP:
            if (!c->sleeping) {
                c->sleeping = 1;
                c->sleep_until = c->now_ms + op->w;
            }
            if (!ce_chip_due(c->now_ms, c->sleep_until))
                return 0;
            c->sleeping = 0;
            c->pc++;
            continue;
        default:
            break;
        }

        /* a frame */
        if (c->seq.n == 0) {
            tx = (op->kind == K_R) ? READ_FRAME(op->a) : op->w;
            ce_seq_add(&c->seq, ce_l9779_prepare_word(tx));
            c->spi_configured = 1;
        }
        c->spi_busy = 1;
        if (!ce_seq_poll(&c->seq, hw, &k)) {
            c->spi_busy = c->seq.inflight;
            return 0;
        }
        tx = c->seq.tx[0];
        rx = c->seq.rx[0];
        ce_seq_clear(&c->seq);
        ret = account_frame(c, tx, rx);
        /* take the answered sub-address while spi_busy still keeps the watchdog interrupt
         * from overwriting it (deviation: rusEFI reads it under its mutex-less thread) */
        sub = c->rx_subaddress;
        c->spi_busy = 0;

        if (op->kind == K_W) {
            if (ret < 0) {
                c->script_err = ret;
                return 1;
            }
            c->pc++;
        } else if (op->kind == K_WSOFT) {
            if (ret < 0)
                c->pend_err = ret;
            c->pc++;
        } else {
            /* read_diag_reg(): the same request until its reply arrives, 3 tries */
            if (ret == 0 && sub == op->a) {
                store_read(c, op->b, rx);
                c->attempt = 0;
                c->pc++;
            } else {
                c->attempt++;
                if (c->attempt >= 3) {
                    c->attempt = 0;
                    if (op->w) {
                        c->script_err = -1;
                        return 1;
                    }
                    c->pc++;
                }
            }
        }
        return 0;
    }
}

/* the result of a finished script; a failed update stays dirty for the next cycle */
static int script_end(ce_l9779 *c)
{
    if (c->script_err != 0 && c->upd_pending) {
        c->o_dirty = 1;
        c->upd_pending = 0;
    }
    return c->script_err;
}

/* ---- watchdog ---------------------------------------------------------- */

static void wd_arm(ce_l9779 *c, const ce_chip_hw *hw, int delay_ms)
{
    /* deviation: unsigned math (rusEFI's int delay_ms * 1000 reaches 38000, more than a
     * 16 bit int holds); delay_ms is at least 1 so the result is at least 920 */
    p_u32 interval_us;
    p_u32 ticks;

    if (delay_ms < 1)
        delay_ms = 1;
    interval_us = (p_u32)delay_ms * 1000u - (p_u32)WDA_BURST_LEAD_US;
    ticks = (interval_us + 3u) / 4u;

    (void)c;
    /* the 16 bit timer: wdaTimerArm() clamps */
    if (ticks < 2u)
        ticks = 2u;
    else if (ticks > 65535u)
        ticks = 65535u;
    hw->wd_arm(hw->ctx, ticks);
}

static void stop_watchdog(ce_l9779 *c, const ce_chip_hw *hw)
{
    c->wd_running = 0;
    hw->wd_stop(hw->ctx);
}

/* spi_frame_isr(): -3 when the platform's bounded wait ran out */
static int spi_frame_isr(ce_l9779 *c, const ce_chip_hw *hw, p_u16 tx, p_u16 *rx_out)
{
    p_u16 rx = 0;
    int r;

    tx = ce_l9779_prepare_word(tx);
    r = hw->frame_isr(hw->ctx, tx, &rx);
    if (r != 0) {
        c->wd_poll_timeouts++;
        return -3;
    }
    if (rx_out != 0)
        *rx_out = rx;
    return account_frame(c, tx, rx);
}

/* One atomic VDA 2.0 level-3 feed. Four reads cover the chip's one- or two-frame reply
 * delay; all four response bytes then follow back-to-back so RESP_CNT cannot remain
 * shifted after a missed cycle. */
static void wd_feed(ce_l9779 *c, const ce_chip_hw *hw)
{
    p_u16 frames[4];
    unsigned requhi = 0, requlo = 0, i;
    int requlo_received = 0;
    int ret = 0;
    int previous_clean;
    const p_u8 *response;

    if (!c->wd_running)
        return;

    if (!c->spi_configured || c->spi_busy) {
        c->wd_defer_cnt++;
        c->wd_prev_cycle_clean = 0;
        wd_arm(c, hw, c->spi_configured ? 1 : 10);
        return;
    }

    /* L9779_WD_REQUHI, L9779_WD_REQULO, REQUHI, REQUHI */
    frames[0] = READ_FRAME(L9779_WD_REQUHI_SUB);
    frames[1] = READ_FRAME(L9779_WD_REQULO_SUB);
    frames[2] = READ_FRAME(L9779_WD_REQUHI_SUB);
    frames[3] = READ_FRAME(L9779_WD_REQUHI_SUB);

    if (c->pending_n > 4)
        c->pending_n = 0;

    if (hw->burst != 0)
        hw->burst(hw->ctx, 1);
    for (i = 0; i < 4; i++) {
        p_u16 rx = 0;

        ret = spi_frame_isr(c, hw, frames[i], &rx);
        if (ret < 0)
            break;
        if (c->rx_subaddress == L9779_WD_REQUHI_SUB) {
            requhi = MSG_GET_DATA(rx);
        } else if (c->rx_subaddress == L9779_WD_REQULO_SUB) {
            requlo = MSG_GET_DATA(rx);
            requlo_received = 1;
        }
    }
    if (hw->burst != 0)
        hw->burst(hw->ctx, 0);

    if (ret < 0 || !requlo_received) {
        c->wd_fail_cnt++;
        c->wd_prev_cycle_clean = 0;
        wd_arm(c, hw, 10);
        return;
    }

    previous_clean = c->wd_prev_cycle_clean;
    c->wd_prev_cycle_clean = 0;
    if (c->wda_previous_period_us != 0 && c->wda_previous_delay_ms > 0) {
        p_u32 period_us = c->wda_previous_period_us;
        p_u32 armed_us = (p_u32)c->wda_previous_delay_ms * 1000u;

        if (period_us < (armed_us * 3u) / 4u || period_us > (armed_us * 5u) / 4u)
            previous_clean = 0;
    }

    if (previous_clean) {
        int adjusted;

        if ((requhi & 0x03u) != 0)
            c->wd_timing_miss_cnt++;
        adjusted = ce_l9779_adjust_wda_delay(c->wd_delay_ms, (p_u8)requhi);
        if (adjusted != c->wd_delay_ms)
            c->wd_delay_ms = adjusted;
    }

    /* l9779DecodeWdaStatus(): question, error count, interrupt */
    c->wd_last_req = (p_u8)(requlo & 0x0fu);
    c->wd_last_ec = (p_u8)((requlo >> 4) & 0x07u);
    c->wd_int = (requlo & 0x80u) != 0;
    c->wd_last_requhi = (p_u8)requhi;
    if (c->wd_int && !c->wd_prev_int)
        c->wd_kill_cnt++;
    c->wd_prev_int = c->wd_int;

    if ((requhi & (0x04u | 0x10u | 0x20u)) != 0) {
        c->wd_wrong_cnt++;
        c->wd_delay_ms = CE_L9779_WDA_DELAY_INIT_MS;
    }

    if (previous_clean && c->wd_last_ec >= 6 && c->wd_delay_ms != CE_L9779_WDA_DELAY_INIT_MS) {
        c->wd_ec_sat_cycles++;
        if (c->wd_ec_sat_cycles >= WDA_EC_SAT_ESCAPE_CYCLES) {
            c->wd_ec_sat_cycles = 0;
            c->wd_delay_ms += c->wd_delay_ms > CE_L9779_WDA_DELAY_INIT_MS ? -5 : 5;
        }
    } else {
        c->wd_ec_sat_cycles = 0;
    }

    /* l9779WdaResponseCounterAligned() */
    if ((requhi & 0xc0u) != 0xc0u) {
        c->wd_cnt_bad++;
        c->wd_delay_ms = CE_L9779_WDA_DELAY_INIT_MS;
        wd_arm(c, hw, c->wd_delay_ms);
        return;
    }

    response = ce_l9779_wda_responses[c->wd_last_req];
    if (hw->burst != 0)
        hw->burst(hw->ctx, 1);
    for (i = 0; i < 4; i++) {
        ret = spi_frame_isr(c, hw, L9779_WD_ANSW(response[i]), 0);
        if (ret < 0)
            break;
    }
    if (hw->burst != 0)
        hw->burst(hw->ctx, 0);

    if (ret == 0) {
        c->wd_ok_cnt++;
        c->wd_prev_cycle_clean = 1;
    } else {
        c->wd_fail_cnt++;
    }

    wd_arm(c, hw, c->wd_delay_ms);
}

void ce_l9779_wd_isr(ce_l9779 *c, const ce_chip_hw *hw, p_u32 now_us)
{
    /* the bookkeeping of the TIM7 handler */
    c->wda_previous_period_us = c->wda_fire_period_us;
    c->wda_previous_delay_ms = c->wd_delay_ms;
    if (c->wda_last_fire_us != 0)
        c->wda_fire_period_us = now_us - c->wda_last_fire_us;
    c->wda_last_fire_us = now_us;

    wd_feed(c, hw);
}

/* ---- API ---------------------------------------------------------------- */

void ce_l9779_defaults(ce_l9779_cfg *cfg)
{
    cfg->direct_present = 0;
}

int ce_l9779_add(ce_l9779 *c, const ce_l9779_cfg *cfg)
{
    unsigned i;

    if (c->drv_state != CE_CHIP_DISABLED)
        return -1;
    c->cfg = *cfg;
    c->drv_state = CE_CHIP_WAIT_INIT;
    c->start_err = 0;
    c->o_state = 0;
    c->o_oe_mask = 0;
    c->o_data_cached = 0;
    c->o_dirty = 0;
    c->pending_n = 0;
    c->rx_subaddress = REG_INVALID;
    c->spi_busy = 0;
    c->spi_configured = 0;
    c->wd_running = 0;
    c->wd_last_req = 0;
    c->wd_last_ec = 0;
    c->wd_int = 0;
    c->wd_delay_ms = CE_L9779_WDA_DELAY_INIT_MS;
    c->wd_ok_cnt = c->wd_fail_cnt = c->wd_timing_miss_cnt = 0;
    c->wd_wrong_cnt = c->wd_cnt_bad = c->wd_defer_cnt = 0;
    c->wd_kill_cnt = c->wd_poll_timeouts = 0;
    c->wd_ec_sat_cycles = 0;
    c->wd_last_requhi = 0;
    c->wd_prev_int = 0;
    c->wd_prev_cycle_clean = 0;
    c->wda_last_fire_us = 0;
    c->wda_fire_period_us = 0;
    c->wda_previous_period_us = 0;
    c->wda_previous_delay_ms = 0;
    c->init_cnt = 0;
    c->spi_cnt = c->spi_err_parity = c->spi_err_frame = c->spi_err = 0;
    c->recent_tx = c->recent_rx = 0;
    c->ident_reg = c->resptime_reg = 0;
    for (i = 0; i < 8; i++) {
        c->dia_cache[i] = 0;
        c->dia_valid[i] = 0;
    }
    c->dia10_cache = 0;
    c->dia10_valid = 0;
    c->key_on_status = c->key_on_valid = 0;
    c->diag_ts = 0;
    c->diag_next_reg = 0;
    c->diag_pending = 0;
    c->out_dis_latched = 0;
    c->out_dis_heal_ts = 0;
    c->heal_cnt = c->heal_fail_cnt = 0;
    /* the defaults keep boards without an ignition gate working as before */
    c->power_stage_on = 1;
    c->power_stage_applied = 1;
    c->init_attempts = 0;
    c->init_error = 0;
    c->need_init = 0;
    c->ready = 0;
    c->log_count = 0;
    c->log_next = 0;
    c->stage = ST_OFF;
    c->wake = 0;
    c->next_ms = 0;
    c->now_ms = 0;
    c->nops = 0;
    c->pc = 0;
    c->upd_pending = 0;
    c->heal_req = 0;
    c->heal_lost = 0;
    ce_seq_clear(&c->seq);
    return 0;
}

int ce_l9779_start(ce_l9779 *c, const ce_chip_hw *hw, p_u32 now_ms)
{
    unsigned i;

    /* check for multiple init */
    if (c->drv_state != CE_CHIP_WAIT_INIT || c->stage != ST_OFF)
        return -1;

    /* chip_init_data() comes after chip_reset() in rusEFI, but touches only our side: do
     * it first so the pins are quiet while the chip is reset */
    c->o_oe_mask = 0;
    for (i = 0; i < CE_L9779_DIRECT_OUTPUTS; i++) {
        if ((c->cfg.direct_present & (1u << i)) == 0)
            continue;
        hw->pin(hw->ctx, i, 0);
        /* enable output */
        c->o_oe_mask |= (p_u32)1 << i;
    }
    /* enable all spi-driven outputs */
    c->o_oe_mask |= ~CE_L9779_DIRECT_DRIVE_MASK;

    c->now_ms = now_ms;
    script_begin(c);
    add_reset(c);
    c->stage = ST_START;
    return 0;
}

/* l9779RequestInitialization() */
static void request_init(ce_l9779 *c)
{
    c->need_init = 1;
    c->init_attempts = 0;
    c->init_error = 0;
}

void ce_l9779_set_power_stage(ce_l9779 *c, int on)
{
    if (c->drv_state == CE_CHIP_DISABLED)
        return;
    c->power_stage_on = on ? 1 : 0;
    if (c->stage != ST_OFF)
        c->wake = 1;
}

void ce_l9779_deinit(ce_l9779 *c, const ce_chip_hw *hw)
{
    stop_watchdog(c, hw);
}

/* the rest of the thread loop after the init: output update and diagnostic refresh */
static void iteration_ready(ce_l9779 *c, const ce_chip_hw *hw)
{
    /* the power stages and the key-on init are in order */
    if (c->ready) {
        if (!c->wd_running) {
            c->wd_running = 1;
            wd_arm(c, hw, c->wd_delay_ms);
        }
        /* recover if a system reset stopped the timer while the driver RAM survived */
        if (!hw->wd_active(hw->ctx))
            wd_arm(c, hw, c->wd_delay_ms);

        if (c->o_dirty) {
            script_begin(c);
            add_update(c);
            c->stage = ST_UPDRUN;
            return;
        }
    }
    c->stage = ST_IDLE;
}

/* the diagnostic part of the thread loop */
static void iteration_diag(ce_l9779 *c, const ce_chip_hw *hw)
{
    p_u32 now = c->now_ms;

    c->stage = ST_IDLE;
    if (c->diag_pending == 0 && ce_chip_due(now, c->diag_ts)) {
        c->diag_next_reg = 0;
        c->diag_pending = 10;
        c->diag_ts = now + CE_L9779_DIAG_REFRESH_MS;
    }

    if (c->diag_pending > 0) {
        /* keep the bus free when the watchdog burst is 2 ms away (500 ticks of 4 us) */
        int burst_imminent = c->wd_running && hw->wd_left(hw->ctx) < 500u;

        if (!burst_imminent) {
            /* refresh_diag_cache(): DIA_REG1..8, KEY_ON in REG9 and DIA_REG10, in chunks */
            int processed = 0;

            script_begin(c);
            for (; processed < CE_L9779_DIAG_REFRESH_REGS && c->diag_next_reg < 10;
                 processed++, c->diag_next_reg++) {
                if (c->diag_next_reg < 8)
                    add_op(c, K_R, L9779_DIA_REG1_SUB + (unsigned)c->diag_next_reg,
                           (unsigned)c->diag_next_reg, 0);
                else if (c->diag_next_reg == 8)
                    add_op(c, K_R, L9779_DIA_REG9_SUB, D_KEYON, 0);
                else
                    add_op(c, K_R, L9779_DIA_REG10_SUB, D_DIA10, 0);
            }
            if (c->diag_next_reg >= 10)
                c->diag_next_reg = 0;
            c->diag_pending -= processed;
            c->heal_req = 0;
            c->stage = ST_DIAGRUN;
        }
    }
}

void ce_l9779_step(ce_l9779 *c, const ce_chip_hw *hw, p_u32 now_ms)
{
    c->now_ms = now_ms;

    switch (c->stage) {
    case ST_START:
        if (script_run(c, hw)) {
            c->start_err = script_end(c);
            if (c->start_err != 0) {
                c->drv_state = CE_CHIP_FAILED;
                c->stage = ST_OFF;
                break;
            }
            c->drv_state = CE_CHIP_READY;
            /* force the chip init from the driver step */
            request_init(c);
            c->next_ms = now_ms;
            c->stage = ST_IDLE;
        }
        break;
    case ST_IDLE:
        if (c->drv_state != CE_CHIP_READY)
            break;
        if (!(c->wake || ce_chip_due(now_ms, c->next_ms)))
            break;
        c->wake = 0;
        /* default polling interval */
        c->next_ms = now_ms + CE_L9779_DIAG_PERIOD_MS;

        if (c->power_stage_on != c->power_stage_applied) {
            c->power_stage_applied = c->power_stage_on;
            if (c->power_stage_on) {
                request_init(c);
            } else {
                /* chip_power_off(): stop the watchdog traffic, then PSOFF: chip logic,
                 * SPI and KEY_ON monitoring stay alive for the wake edge */
                stop_watchdog(c, hw);
                script_begin(c);
                add_op(c, K_W, 0, 0, MSG_W(0x06u, L9779_CONFIG6_PSOFF));
                c->stage = ST_PSOFF;
                break;
            }
        }
        /* fall into the key-on init */
        /* l9779InitializeOnKeyOn(): true only when the worker may service the watchdog
         * and the normal outputs; exhaustion stays pending until another key-on */
        if (!c->power_stage_on) {
            c->ready = 0;
        } else if (!c->need_init) {
            c->ready = 1;
        } else if (c->init_attempts >= CE_L9779_KEY_ON_MAX_ATTEMPTS) {
            c->ready = 0;
        } else {
            /* a surviving watchdog timer must not feed during reset or partial setup */
            stop_watchdog(c, hw);
            c->init_attempts++;
            script_begin(c);
            add_reset(c);
            add_init(c);
            add_update(c);
            c->stage = ST_INITRUN;
            break;
        }
        if (c->ready)
            iteration_ready(c, hw);
        if (c->stage == ST_IDLE)
            iteration_diag(c, hw);
        break;
    case ST_PSOFF:
        if (script_run(c, hw)) {
            /* a failed write is only logged in rusEFI */
            (void)script_end(c);
            c->ready = 0;
            iteration_diag(c, hw);
        }
        break;
    case ST_INITRUN:
        if (script_run(c, hw)) {
            c->init_error = script_end(c);
            if (c->init_error == 0) {
                c->need_init = 0;
                c->ready = 1;
            } else {
                c->ready = 0;
            }
            if (c->ready)
                iteration_ready(c, hw);
            else
                c->stage = ST_IDLE;
            if (c->stage == ST_IDLE)
                iteration_diag(c, hw);
        }
        break;
    case ST_UPDRUN:
        if (script_run(c, hw)) {
            /* a failed update stays dirty and is retried; rusEFI has no failed state */
            (void)script_end(c);
            iteration_diag(c, hw);
        }
        break;
    case ST_DIAGRUN:
        if (script_run(c, hw)) {
            (void)script_end(c);
            c->stage = ST_IDLE;
            if (c->heal_req) {
                /* chip_heal_out_dis(): re-init after a reset event, else START again;
                 * either way the outputs are written afterwards */
                c->heal_req = 0;
                script_begin(c);
                if (c->heal_lost)
                    add_init(c);
                else
                    add_op(c, K_W, 0, 0, CMD_START_REACT(0x02u));
                add_update(c);
                c->stage = ST_HEALRUN;
            }
        }
        break;
    case ST_HEALRUN:
        if (script_run(c, hw)) {
            if (script_end(c) == 0)
                c->heal_cnt++;
            else
                c->heal_fail_cnt++;
            c->stage = ST_IDLE;
        }
        break;
    default:
        break;
    }
}

int ce_l9779_write(ce_l9779 *c, const ce_chip_hw *hw, unsigned pin, int value)
{
    if (pin >= CE_L9779_OUTPUTS)
        return -1;
    /* the main relay driver is automatic and has no bit in the state */
    if (pin >= 32u)
        return 0;

    /* rusEFI: CriticalSectionLocker around the read-modify-write */
    CE_CHIP_LOCK(hw, 1);
    if (value)
        c->o_state |= (p_u32)1 << pin;
    else
        c->o_state &= ~((p_u32)1 << pin);
    CE_CHIP_LOCK(hw, 0);

    /* direct driven? */
    if (CE_L9779_DIRECT_DRIVE_MASK & ((p_u32)1 << pin)) {
        /* no direct-drive gpio is allocated for this output */
        if ((c->cfg.direct_present & (1u << pin)) == 0)
            return -1;
        hw->pin(hw->ctx, pin, value ? 1 : 0);
        return 0;
    }
    c->o_dirty = 1;
    c->wake = 1;
    return 0;
}

int ce_l9779_read(const ce_l9779 *c, unsigned pin)
{
    if (pin >= CE_L9779_SIGNALS)
        return -1;
    /* the only input exposed is KEY_ON from DIA_REG9 */
    if (pin == CE_L9779_OUTPUTS)
        return c->key_on_valid ? (c->key_on_status ? 1 : 0) : -1;
    return -1;
}

int ce_l9779_diag(const ce_l9779 *c, unsigned pin)
{
    int reg;
    unsigned shift, field;

    if (pin >= CE_L9779_SIGNALS)
        return CE_PIN_UNKNOWN;
    if (pin >= CE_L9779_OUTPUTS)
        return CE_PIN_OK;                       /* getInputDiag() */

    reg = ce_l9779_diag_location(pin, &shift);
    if (reg < 0)
        return CE_PIN_UNKNOWN;
    if (!c->dia_valid[reg])
        return CE_PIN_UNKNOWN;

    field = (MSG_GET_DATA(c->dia_cache[reg]) >> shift) & 0x03u;
    switch (field) {
    case 0: return CE_PIN_SHORT_TO_GND;
    case 1: return CE_PIN_OPEN;
    case 2: return CE_PIN_SHORT_TO_BAT;
    default: break;
    }
    return CE_PIN_OK;
}

int ce_l9779_get_wda(const ce_l9779 *c, ce_l9779_wda *out)
{
    if (c->drv_state == CE_CHIP_DISABLED)
        return 0;
    out->ec = c->wd_last_ec;
    out->wda_int = c->wd_int;
    out->ok = c->wd_ok_cnt;
    out->fail = c->wd_fail_cnt;
    out->timing_miss = c->wd_timing_miss_cnt;
    out->dia10 = c->dia10_cache;
    out->delay_ms = c->wd_delay_ms;
    out->defer_count = c->wd_defer_cnt;
    out->kill_count = c->wd_kill_cnt;
    out->requhi = c->wd_last_requhi;
    out->wrong_count = c->wd_wrong_cnt;
    out->count_bad = c->wd_cnt_bad;
    return 1;
}
