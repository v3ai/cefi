/* ce_tle6240.c - TLE6240GP 16 channel low-side switch driver (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/tle6240.cpp and tle6240.h at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Deviations from rusEFI:
 *  - the driver thread, its semaphore and chSysLock are gone: ce_tle6240_step() is the
 *    thread body cut into frame-sized steps (see ce_chip.h); a write wakes the next step
 *    through `dirty` instead of chSemSignalI;
 *  - the reset pulse and its 1 ms / 10 ms waits are time stamps, not chThdSleep;
 *  - a failed init (-2, -3, -4) leaves the chip in CE_CHIP_FAILED with init_err set,
 *    where rusEFI's init() returns the error to the board code;
 *  - gpio_pin_markUsed/markUnused (pin ownership) is the board's business here. */
#include "ce_tle6240.h"

#define TLE_RST0  0
#define TLE_RST1  1
#define TLE_RST2  2
#define TLE_ECHO  3
#define TLE_DIR0  4
#define TLE_DIR1  5
#define TLE_UPD   6
#define TLE_IDLE  7
#define TLE_OFF   8

/* set 0000b for channels 0..7 and 1111b for channels 8..15 */
static unsigned chip_of(unsigned ch)
{
    return ch < 8u ? 0x00u : 0x0fu;
}

p_u16 ce_tle6240_cmd_full_diag(unsigned ch)
{
    return (p_u16)(((0x00u | chip_of(ch)) << 8) | 0x00u);
}

p_u16 ce_tle6240_cmd_io_shortdiag(unsigned ch)
{
    return (p_u16)(((0xc0u | chip_of(ch)) << 8) | 0x00u);
}

p_u16 ce_tle6240_cmd_echo(unsigned ch)
{
    return (p_u16)(((0xA0u | chip_of(ch)) << 8) | 0x00u);
}

p_u16 ce_tle6240_cmd_or_diag(unsigned ch, unsigned data)
{
    return (p_u16)(((0x30u | chip_of(ch)) << 8) | (data & 0xffu));
}

p_u16 ce_tle6240_cmd_and_diag(unsigned ch, unsigned data)
{
    return (p_u16)(((0xf0u | chip_of(ch)) << 8) | (data & 0xffu));
}

void ce_tle6240_defaults(ce_tle6240_cfg *cfg)
{
    cfg->direct_present = 0;
    cfg->has_reset = 0;
}

int ce_tle6240_add(ce_tle6240 *c, const ce_tle6240_cfg *cfg)
{
    unsigned i;

    /* deviation: rusEFI returns -1 once cfg is set, so a chip that failed its init can
     * never be added again until reset; cefi also accepts a re-add from FAILED so that
     * the board code can retry (state and config are rebuilt from scratch) */
    if (c->drv_state != CE_CHIP_DISABLED && c->drv_state != CE_CHIP_FAILED)
        return -1;
    c->cfg = *cfg;
    c->o_state = 0;
    c->o_state_cached = 0;
    c->out_sent = 0;
    c->o_direct_mask = 0;
    c->diag[0] = 0;
    c->diag[1] = 0;
    c->diag_8_requested = 0;
    c->init_err = 0;
    c->stage = TLE_OFF;
    c->dirty = 0;
    c->next_ms = 0;
    c->update_cnt = 0;
    ce_seq_clear(&c->seq);
    c->drv_state = CE_CHIP_WAIT_INIT;
    for (i = 0; i < CE_TLE6240_DIRECT_OUTPUTS; i++) {
        if (c->cfg.direct_present & (1u << i))
            c->o_direct_mask = (p_u16)(c->o_direct_mask | (1u << ((i < 4u) ? i : (i + 4u))));
    }
    return 0;
}

int ce_tle6240_start(ce_tle6240 *c)
{
    if (c->drv_state != CE_CHIP_WAIT_INIT || c->stage != TLE_OFF)
        return -1;
    c->stage = TLE_RST0;
    ce_seq_clear(&c->seq);
    return 0;
}

static void direct_all(const ce_tle6240 *c, const ce_chip_hw *hw, int level)
{
    unsigned n;

    for (n = 0; n < CE_TLE6240_DIRECT_OUTPUTS; n++) {
        unsigned i = (n < 4u) ? n : (n + 4u);
        if (c->o_direct_mask & (1u << i))
            hw->pin(hw->ctx, n, level);
    }
}

/* the direct inputs to the state written so far */
static void direct_state(const ce_tle6240 *c, const ce_chip_hw *hw)
{
    unsigned n;

    for (n = 0; n < CE_TLE6240_DIRECT_OUTPUTS; n++) {
        unsigned i = (n < 4u) ? n : (n + 4u);
        if (c->o_direct_mask & (1u << i))
            hw->pin(hw->ctx, n, (c->o_state >> i) & 1u ? 1 : 0);
    }
}

static void fail(ce_tle6240 *c, int err)
{
    c->init_err = err;
    c->drv_state = CE_CHIP_FAILED;
    c->stage = TLE_OFF;
    ce_seq_clear(&c->seq);
}

/* rx = ((rx >> 4) & 0x0f00) | ((rx >> 8) & 0x000f): the 8 direct inputs as an output mask */
static unsigned io_mask(p_u16 rx)
{
    return (((unsigned)rx >> 4) & 0x0f00u) | (((unsigned)rx >> 8) & 0x000fu);
}

/* update_output_and_diag(): sets the OR-mode outputs of both banks, collects the diag */
static void build_update(ce_tle6240 *c)
{
    unsigned out_data;

    /* clear the flag before the state is read: a write from an interrupt in between
     * sets it again and is not lost (deviation: rusEFI signals a semaphore) */
    c->dirty = 0;
    out_data = (unsigned)c->o_state & ~(unsigned)c->o_direct_mask & 0xffffu;
    c->out_sent = (p_u16)out_data;
    ce_seq_clear(&c->seq);
    /* without diag_8_requested the reply to the second frame holds 0..7 and the third
     * frame (the second one again) fetches 8..15 */
    ce_seq_add(&c->seq, ce_tle6240_cmd_or_diag(0, (out_data >> 0) & 0xffu));
    ce_seq_add(&c->seq, ce_tle6240_cmd_or_diag(8, (out_data >> 8) & 0xffu));
    if (!c->diag_8_requested)
        ce_seq_add(&c->seq, ce_tle6240_cmd_or_diag(8, (out_data >> 8) & 0xffu));
}

static void finish_update(ce_tle6240 *c)
{

    if (c->diag_8_requested) {
        c->diag[1] = c->seq.rx[0];
        c->diag[0] = c->seq.rx[1];
    } else {
        /* rx[0] is the reply to whatever was sent before */
        c->diag[0] = c->seq.rx[1];
        c->diag[1] = c->seq.rx[2];
    }
    /* the value that went out (saved by build_update), not the current o_state: a write
     * during the frames is not in it yet. same as rusEFI's o_state_cached = out_data. */
    c->o_state_cached = c->out_sent;
    c->diag_8_requested = 1;
    c->update_cnt++;
    ce_seq_clear(&c->seq);
}

void ce_tle6240_step(ce_tle6240 *c, const ce_chip_hw *hw, p_u32 now_ms)
{
    unsigned k;
    unsigned rx;

    switch (c->stage) {
    case TLE_RST0:
        /* release reset: low for 1 ms, then high and 10 ms to start up */
        if (c->cfg.has_reset) {
            hw->pin(hw->ctx, CE_CHIP_PIN_RESET, 0);
            c->next_ms = now_ms + 1u;
            c->stage = TLE_RST1;
        } else {
            c->stage = TLE_ECHO;
        }
        break;
    case TLE_RST1:
        if (ce_chip_due(now_ms, c->next_ms)) {
            hw->pin(hw->ctx, CE_CHIP_PIN_RESET, 1);
            c->next_ms = now_ms + 10u;
            c->stage = TLE_RST2;
        }
        break;
    case TLE_RST2:
        if (ce_chip_due(now_ms, c->next_ms))
            c->stage = TLE_ECHO;
        break;
    case TLE_ECHO:
        /* 0. echo mode, 1. the next word comes back unchanged */
        if (c->seq.n == 0) {
            ce_seq_add(&c->seq, ce_tle6240_cmd_echo(0));
            ce_seq_add(&c->seq, 0x5555u);
        }
        ce_seq_poll(&c->seq, hw, &k);
        if (ce_seq_done(&c->seq)) {
            if (c->seq.rx[1] != 0x5555u) {
                fail(c, -2);
                break;
            }
            ce_seq_clear(&c->seq);
            /* direct io check 0: all direct inputs low */
            direct_all(c, hw, 0);
            c->stage = TLE_DIR0;
        }
        break;
    case TLE_DIR0:
        if (c->seq.n == 0) {
            /* 1. disable outputs 0..7 (ANDed with 0, full diag on the next access),
             * 2. the same for 8..15 and get diag of 0..7, 3. get diag of 8..15 and read
             * back the input status, 4. a dummy short diag: 8 bit of inputs */
            ce_seq_add(&c->seq, ce_tle6240_cmd_and_diag(0, 0x00));
            ce_seq_add(&c->seq, ce_tle6240_cmd_and_diag(8, 0x00));
            ce_seq_add(&c->seq, ce_tle6240_cmd_io_shortdiag(0));
            ce_seq_add(&c->seq, ce_tle6240_cmd_io_shortdiag(0));
        }
        ce_seq_poll(&c->seq, hw, &k);
        if (ce_seq_done(&c->seq)) {
            c->diag[0] = c->seq.rx[1];
            c->diag[1] = c->seq.rx[2];
            rx = io_mask(c->seq.rx[3]);
            ce_seq_clear(&c->seq);
            if (rx & c->o_direct_mask) {
                fail(c, -3);
                break;
            }
            /* 5. all direct inputs high */
            direct_all(c, hw, 1);
            c->stage = TLE_DIR1;
        }
        break;
    case TLE_DIR1:
        /* 6. read the short diagnostic again */
        if (c->seq.n == 0)
            ce_seq_add(&c->seq, ce_tle6240_cmd_io_shortdiag(0));
        ce_seq_poll(&c->seq, hw, &k);
        if (ce_seq_done(&c->seq)) {
            rx = io_mask(c->seq.rx[0]) & c->o_direct_mask;
            ce_seq_clear(&c->seq);
            if (rx != c->o_direct_mask) {
                fail(c, -4);
                break;
            }
            /* DEVIATION: test #2 leaves every direct input high, and in OR mode that switches the
             * outputs on; rusEFI relies on its OutputPins starting low. Here the direct inputs are put
             * to the state the engine has written (low until a write), before the OR mode starts. */
            direct_state(c, hw);
            /* 7. all pins to OR mode and upload the pin states */
            build_update(c);
            c->stage = TLE_UPD;
        }
        break;
    case TLE_UPD:
        ce_seq_poll(&c->seq, hw, &k);
        if (ce_seq_done(&c->seq)) {
            finish_update(c);
            c->drv_state = CE_CHIP_READY;
            c->next_ms = now_ms + CE_TLE6240_POLL_MS;
            c->stage = TLE_IDLE;
        }
        break;
    case TLE_IDLE:
        if (c->dirty || ce_chip_due(now_ms, c->next_ms)) {
            c->next_ms = now_ms + CE_TLE6240_POLL_MS;
            build_update(c);
            c->stage = TLE_UPD;
        }
        break;
    default:
        break;
    }
}

int ce_tle6240_write(ce_tle6240 *c, const ce_chip_hw *hw, unsigned pin, int value)
{
    if (pin >= CE_TLE6240_OUTPUTS)
        return -1;

    /* rusEFI: CriticalSectionLocker around the read-modify-write */
    CE_CHIP_LOCK(hw, 1);
    if (value)
        c->o_state = (p_u16)(c->o_state | (1u << pin));
    else
        c->o_state = (p_u16)(c->o_state & ~(1u << pin));
    CE_CHIP_LOCK(hw, 0);

    /* direct driven? (TODO in rusEFI: ensure the chip is configured active high) */
    if (c->o_direct_mask & (1u << pin)) {
        unsigned n = (pin < 8u) ? pin : (pin - 4u);
        hw->pin(hw->ctx, n, value ? 1 : 0);
    } else {
        c->dirty = 1;
    }
    return 0;
}

int ce_tle6240_diag(const ce_tle6240 *c, unsigned pin)
{
    unsigned val;

    if (pin >= CE_TLE6240_OUTPUTS)
        return CE_PIN_UNKNOWN;

    val = ((unsigned)c->diag[(pin > 7u) ? 1 : 0] >> ((pin % 8u) * 2u)) & 0x03u;
    if (val == 0x3u)
        return CE_PIN_OK;
    if (val == 0x2u)
        /* overload, shorted load or overtemperature */
        return CE_PIN_OVERLOAD | CE_PIN_DRIVER_OVERTEMP;
    if (val == 0x1u)
        return CE_PIN_OPEN;
    return CE_PIN_SHORT_TO_GND;
}
