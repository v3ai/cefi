/* ce_mc33972.c - MC33972 switch input chip (universal C). See ce_mc33972.h.
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/mc33972.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 * Changes: thread and semaphore become the poll state machine (the 3 ms wait after the
 * reset is a state, not a sleep); the SPI is a ce_spi_ops. */
#include "ce_mc33972.h"
#include "ce_math.h"

#define CMD(cmd, data)          (((p_u32)(cmd) << 16) | ((p_u32)(data) & 0xFFFFUL))
#define CMD_SETTINGS(mask)      CMD(0x01, mask)
#define CMD_ANALOG(curr, ch)    CMD(0x06, ((((unsigned)(curr)) & 0x3u) << 5) | \
                                          ((((unsigned)(ch)) & 0x1fu) << 0))
#define CMD_TRI_STATE(i, mask)  CMD(0x09 + (i), mask)
#define CMD_METALLIC(i, mask)   CMD(0x04 + (i), mask)

/* all switch to battery or ground pins mask */
#define SP_PINS_MASK            0x00ffUL
#define SP_PINS_EXTRACT(pins)   (((pins) >> 14) & SP_PINS_MASK)
/* all switch-to-ground inputs mask */
#define SG_PINS_MASK            0x3fffUL
#define SG_PINS_EXTRACT(pins)   (((pins) >>  0) & SG_PINS_MASK)

/* from LSB to MSB: SG0..SG13, SP0..SP7 */
#define PIN_MASK(pin)           (1UL << (pin))

int ce_mc33972_spi_w(ce_mc33972 *m, p_u32 tx)
{
    p_u16 txw[3], rxw[3];

    txw[0] = (p_u16)((tx >> 16) & 0xffu);
    txw[1] = (p_u16)((tx >> 8) & 0xffu);
    txw[2] = (p_u16)(tx & 0xffu);
    ce_spi_xfer(&m->spi, txw, rxw, 3);
    /* save received data: input state + 2 bits of diagnostic */
    m->i_state = ((p_u32)(rxw[0] & 0xffu) << 16) | ((p_u32)(rxw[1] & 0xffu) << 8) |
                 (p_u32)(rxw[2] & 0xffu);
    return 0;                   /* no errors for now */
}

static int update_status(ce_mc33972 *m)
{
    return ce_mc33972_spi_w(m, CE_MC33972_CMD_STATUS);
}

int ce_mc33972_update_pullups(ce_mc33972 *m)
{
    p_u32 un = (~m->en_pins) & 0xFFFFFFFFUL;
    int ret;

    /* enable tri-state for all unused pins */
    ret = ce_mc33972_spi_w(m, CMD_TRI_STATE(CE_MC33972_SP_BANK, SP_PINS_EXTRACT(un)));
    if (ret) {
        return ret;
    }
    return ce_mc33972_spi_w(m, CMD_TRI_STATE(CE_MC33972_SG_BANK, SG_PINS_EXTRACT(un)));
}

/* One channel of the communication test (i = 0..21). */
int ce_mc33972_comm_test_step(ce_mc33972 *m, int i)
{
    int ret;

    /* After an input has been selected as the analog, the corresponding bit in the next
     * SO data stream will be logic [0]. Go through all inputs, read the input status and
     * check that the muxed input bit is zero. */
    /* indexed starting from 1 */
    ret = ce_mc33972_spi_w(m, CMD_ANALOG(0, i + 1));
    if (ret) {
        return ret;
    }
    ret = update_status(m);
    if (ret) {
        return ret;
    }
    if (m->i_state & PIN_MASK(i)) {
        return -1;
    }
    return 0;
}

/* The whole test in one call (rusEFI's loop); the poll state machine uses the steps. */
int ce_mc33972_comm_test(ce_mc33972 *m)
{
    int i, ret;

    for (i = 0; i < CE_MC33972_INPUTS; i++) {
        ret = ce_mc33972_comm_test_step(m, i);
        if (ret) {
            return ret;
        }
    }
    return 0;
}

/* rest of chip_init after the communication test passed */
static int chip_init_after_test(ce_mc33972 *m)
{
    int ret;

    /* disable tri-state for used pins only */
    ret = ce_mc33972_update_pullups(m);
    if (ret) {
        return ret;
    }
    /* Set wetting current to 2 mA */
    ret = ce_mc33972_spi_w(m, CMD_METALLIC(CE_MC33972_SP_BANK, 0));
    if (ret) {
        return ret;
    }
    return ce_mc33972_spi_w(m, CMD_METALLIC(CE_MC33972_SG_BANK, 0));
}

static int mc_set_pad_mode(void *ctx, unsigned pin, int mode)
{
    ce_mc33972 *m = (ce_mc33972 *)ctx;

    if (pin >= CE_MC33972_INPUTS) {
        return -1;
    }
    (void)mode;     /* the driver does not know other modes */
    /* Only input mode: if this is called someone wants to read the pin and the pull-up is
     * enabled. Pull down is not supported yet. */
    m->en_pins |= PIN_MASK(pin);
    m->wake = 1;    /* ask for reinit */
    return 0;
}

static int mc_read_pad(void *ctx, unsigned pin)
{
    ce_mc33972 *m = (ce_mc33972 *)ctx;

    if (pin >= CE_MC33972_INPUTS) {
        return -1;
    }
    return (m->i_state & PIN_MASK(pin)) ? 1 : 0;
}

static int mc_get_diag(void *ctx, unsigned pin)
{
    ce_mc33972 *m = (ce_mc33972 *)ctx;

    if (pin >= CE_MC33972_INPUTS) {
        return CE_DIAG_UNKNOWN;
    }
    /* one diag bit for all pins */
    if (m->i_state & CE_MC33972_FLAG_THERM) {
        return CE_DIAG_DRIVER_OVERTEMP;
    }
    return CE_DIAG_OK;
}

static int mc_init(void *ctx)
{
    ce_mc33972 *m = (ce_mc33972 *)ctx;

    m->en_pins = 0;             /* no pins enabled yet */
    m->wake = 0;
    m->init_step = 0;
    m->test_ch = 0;
    m->timer_set = 0;
    m->state = CE_MC33972_WAIT_INIT;
    return 0;
}

static int mc_deinit(void *ctx)
{
    ce_mc33972 *m = (ce_mc33972 *)ctx;

    /* TODO in rusEFI too: disable pulls for all pins; the thread is stopped */
    m->state = CE_MC33972_DISABLED;
    return 0;
}

int ce_mc33972_add(ce_mc33972 *m, ce_gpio_hub *hub, p_u16 base, const ce_spi_ops *spi)
{
    if (!spi || !spi->exchange || !spi->select || !spi->unselect) {
        return -1;
    }
    if (m->added) {
        return -1;      /* already initted */
    }
    m->spi = *spi;
    m->i_state = 0;
    m->en_pins = 0;
    m->wake = 0;
    m->init_step = 0;
    m->test_ch = 0;
    m->t_next = 0;
    m->timer_set = 0;
    m->state = CE_MC33972_WAIT_INIT;
    m->chip.ctx = m;
    m->chip.init = mc_init;
    m->chip.set_pad_mode = mc_set_pad_mode;
    m->chip.write_pad = 0;
    m->chip.read_pad = mc_read_pad;
    m->chip.set_pad_pwm = 0;
    m->chip.get_diag = mc_get_diag;
    m->chip.deinit = mc_deinit;
    m->chip.debug = 0;
    m->added = 1;
    return ce_gpio_register(hub, base, "mc33972", &m->chip, CE_MC33972_INPUTS);
}

void ce_mc33972_poll(ce_mc33972 *m, p_u32 now_ms)
{
    if (m->state == CE_MC33972_DISABLED || m->state == CE_MC33972_FAILED) {
        return;
    }
    if (m->state == CE_MC33972_WAIT_INIT) {
        /* repeat init until success. Deviation: rusEFI runs chip_init (reset, 3 ms, the
         * 22 channel communication test, pull-ups) in a low priority thread; here the test
         * is one channel (2 frames) per poll (init_step 2) so the 1 kHz loop is not
         * stalled by 48 frames. Default settings from Power-ON Reset or the Reset Command:
         * programmable switch set to switch to battery, all inputs wake-up, wetting current
         * on (16 mA) with timer on (20 ms), all inputs tri-state, analog select 00000. */
        if (m->init_step != 2 && m->timer_set && ce_time_before(now_ms, m->t_next)) {
            return;
        }
        if (m->init_step == 0) {
            if (ce_mc33972_spi_w(m, CE_MC33972_CMD_RST)) {
                m->t_next = now_ms + 1000;
                m->timer_set = 1;
                return;
            }
            m->init_step = 1;
            m->t_next = now_ms + 3;     /* chThdSleepMilliseconds(3): is it enough? */
            m->timer_set = 1;
            return;
        }
        if (m->init_step == 1) {
            m->init_step = 2;           /* the reset wait is over: start the test */
            m->test_ch = 0;
        }
        /* init_step 2: one channel of the communication test (there is no other way to
         * check communication) */
        if (ce_mc33972_comm_test_step(m, m->test_ch)) {
            m->init_step = 0;
            m->t_next = now_ms + 1000;
            m->timer_set = 1;
            return;
        }
        m->test_ch++;
        if (m->test_ch < CE_MC33972_INPUTS) {
            return;
        }
        m->init_step = 0;
        if (chip_init_after_test(m)) {
            m->t_next = now_ms + 1000;
            m->timer_set = 1;
            return;
        }
        m->state = CE_MC33972_READY;
        m->t_next = now_ms + CE_MC33972_POLL_MS;
        return;
    }
    /* READY: chSemWaitTimeout(wake, 100 ms) */
    if (m->wake) {
        /* someone asked us to update the pin config; inputs are read too */
        m->wake = 0;
        (void)ce_mc33972_update_pullups(m);
        m->t_next = now_ms + CE_MC33972_POLL_MS;
    } else if (!ce_time_before(now_ms, m->t_next)) {
        (void)update_status(m);             /* only input state update */
        m->t_next = now_ms + CE_MC33972_POLL_MS;
    }
}
