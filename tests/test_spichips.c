/* test_spichips.c - the SPI chip drivers (TLE9201, MC33972, DRV8860) against emulated
 * chips that log every frame, and the H-bridge as GPIO. The frames are the ones rusEFI's
 * drivers send (hw_layer/drivers/gpio/tle9201.cpp, mc33972.cpp, drv8860.cpp at 4185dc5).
 * rusEFI has no unit tests for these chips (they are production-only code); the H-bridge
 * GPIO tests are translated from unit_tests/tests/actuators/test_dc_hardware_pool.cpp
 * (HbridgeGpio*) with rusEFI's numbers. */
#include <string.h>
#include "t.h"
#include "ce_tle9201.h"
#include "ce_mc33972.h"
#include "ce_drv8860.h"
#include "ce_hbridge.h"

#define BASE0 (CE_PIN_ONCHIP_LAST + 1)

/* ---- a recording SPI bus with a chip model behind it ---- */

#define MAX_FRAMES 128
#define MAX_WORDS  8

typedef struct emu_spi {
    p_u16 w[MAX_FRAMES][MAX_WORDS];
    int n[MAX_FRAMES];
    int frames;
    int open;                   /* a frame is open */
    int selects;
    /* the chip model: called with the frame and the index of the word; returns the answer */
    p_u16 (*model)(struct emu_spi *e, int idx, p_u16 tx);
    void (*done)(struct emu_spi *e);       /* a frame is complete */
    void *chip;
} emu_spi;

static void emu_select(void *ctx)
{
    emu_spi *e = (emu_spi *)ctx;

    if (e->frames < MAX_FRAMES) {
        e->n[e->frames] = 0;
    }
    e->open = 1;
    e->selects++;
}

static p_u16 emu_exchange(void *ctx, p_u16 tx)
{
    emu_spi *e = (emu_spi *)ctx;
    int idx = e->n[e->frames];

    if (e->frames < MAX_FRAMES && idx < MAX_WORDS) {
        e->w[e->frames][idx] = tx;
        e->n[e->frames] = idx + 1;
    }
    return e->model ? e->model(e, idx, tx) : 0;
}

static void emu_unselect(void *ctx)
{
    emu_spi *e = (emu_spi *)ctx;

    e->open = 0;
    if (e->done) {
        e->done(e);
    }
    if (e->frames < MAX_FRAMES) {
        e->frames++;
    }
}

static void emu_clear(emu_spi *e)
{
    e->frames = 0;
    e->open = 0;
}

static void emu_ops(emu_spi *e, ce_spi_ops *o)
{
    o->ctx = e;
    o->select = emu_select;
    o->exchange = emu_exchange;
    o->unselect = emu_unselect;
}

/* 24 bit frame as one number */
static p_u32 frame24(const emu_spi *e, int f)
{
    return ((p_u32)e->w[f][0] << 16) | ((p_u32)e->w[f][1] << 8) | (p_u32)e->w[f][2];
}

static void mix_frames(const emu_spi *e)
{
    int f, i;

    for (f = 0; f < e->frames; f++) {
        for (i = 0; i < e->n[f]; i++) {
            t_mix_u32(e->w[f][i]);
        }
        t_mix_u32(0xFFFFu);
    }
}

/* ---- TLE9201 ---- */

typedef struct tle_model {
    p_u8 diag, rev;
    p_u8 last_cmd;
    int have_cmd;
    int resets;
} tle_model;

static p_u16 tle_answer(emu_spi *e, int idx, p_u16 tx)
{
    tle_model *m = (tle_model *)e->chip;
    p_u16 rx = 0;

    (void)idx;
    /* SPI is a pipeline: the answer to a command comes in the next frame */
    if (m->have_cmd) {
        if (m->last_cmd == CE_TLE9201_REG_RD_DIA) {
            rx = m->diag;
        } else if (m->last_cmd == CE_TLE9201_REG_RD_REV) {
            rx = m->rev;
        }
    }
    m->last_cmd = (p_u8)tx;
    m->have_cmd = 1;
    if (tx == CE_TLE9201_REG_RES_DIA) {
        m->resets++;
        m->diag = 0xDF;             /* cleared: all ok */
    }
    return rx;
}

static void test_tle9201(void)
{
    emu_spi e;
    tle_model m;
    ce_spi_ops ops;
    ce_tle9201 c;
    p_u32 t;

    memset(&e, 0, sizeof(e));
    memset(&m, 0, sizeof(m));
    memset(&c, 0, sizeof(c));
    m.diag = 0xDF;      /* CL, OT, EN set, TV clear, outputs 0xF: all fine */
    m.rev = 0x23;
    e.model = tle_answer;
    e.chip = &m;
    emu_ops(&e, &ops);

    EQ(ce_tle9201_add(&c, 0, 0), -1);
    EQ(ce_tle9201_add(&c, 0, &ops), 0);
    EQ(ce_tle9201_add(&c, 0, &ops), -1);        /* already added */

    /* no ignition voltage: the chip is not touched */
    ce_tle9201_poll(&c, 0, 0);             /* the interval is spent: rusEFI sleeps 100 ms, then skips */
    EQ(e.frames, 0);

    /* first poll with voltage: diagnosis then revision, each register read is the
     * address sent twice, one chip select per word */
    ce_tle9201_poll(&c, 100, 1);
    EQ(e.frames, 4);
    EQ(e.w[0][0], 0x00);
    EQ(e.w[1][0], 0x00);
    EQ(e.w[2][0], 0x20);
    EQ(e.w[3][0], 0x20);
    EQ(e.n[0], 1);
    EQ(c.detected_rev, 0x23);
    CHECK(c.rev_ok);
    EQ(c.saved_diag, 0xDF);
    EQ(c.out_status, 0xF);
    EQ(c.diag_ok_counter, 1);
    CHECK(!c.f_overcurrent && !c.f_overtemp && !c.f_disabled && !c.f_tv);
    mix_frames(&e);

    /* every 100 ms, not before */
    emu_clear(&e);
    ce_tle9201_poll(&c, 150, 1);
    ce_tle9201_poll(&c, 199, 1);
    EQ(e.frames, 0);
    ce_tle9201_poll(&c, 200, 1);
    EQ(e.frames, 4);

    /* a diagnosis change: over current, over temperature and a short to ground on OUT1 */
    m.diag = (p_u8)(CE_TLE9201_DIAG_EN | 0xE);      /* CL=0, OT=0, EN=1, out 0xE */
    emu_clear(&e);
    ce_tle9201_poll(&c, 300, 1);
    EQ(c.saved_diag, m.diag);
    CHECK(c.f_overcurrent);
    CHECK(c.f_overtemp);
    CHECK(!c.f_disabled);
    EQ(c.out_status, 0xE);
    CHECK(strcmp(ce_tle9201_out_text(c.out_status), "Short to GND at OUT1") == 0);
    EQ(c.diag_ok_counter, 1);
    EQ(c.diag_changes, 2);

    /* outputs disabled, transmission validation bit set, back to no failure */
    m.diag = (p_u8)(CE_TLE9201_DIAG_TV | CE_TLE9201_DIAG_CL | CE_TLE9201_DIAG_OT | 0xF);
    ce_tle9201_poll(&c, 400, 1);
    CHECK(c.f_tv);
    CHECK(c.f_disabled);
    EQ(c.diag_ok_counter, 2);
    /* the same byte again is not a change */
    ce_tle9201_poll(&c, 500, 1);
    EQ(c.diag_changes, 3);

    /* an unknown revision */
    m.rev = 0x13;
    ce_tle9201_poll(&c, 600, 1);
    EQ(c.detected_rev, 0x13);
    CHECK(!c.rev_ok);

    /* the reset_9201 console command */
    emu_clear(&e);
    ce_tle9201_reset(&c);
    EQ(e.frames, 1);
    EQ(e.w[0][0], CE_TLE9201_REG_RES_DIA);
    EQ(m.resets, 1);

    /* power loss: skipped again, no traffic */
    emu_clear(&e);
    ce_tle9201_poll(&c, 700, 0);
    EQ(e.frames, 0);

    /* constants of the datasheet */
    EQ(CE_TLE9201_REG_RD_CTRL, 0x60);
    EQ(CE_TLE9201_REG_WR_CTRL, 0xE0);
    EQ(CE_TLE9201_REG_WR_CTRL_RD_DIA, 0xC0);
    for (t = 0; t < 16; t++) {
        CHECK(ce_tle9201_out_text((unsigned)t) != 0);
    }
    mix_frames(&e);
}

/* ---- MC33972 ---- */

typedef struct mc_model {
    p_u32 sw;                   /* switch inputs, 22 bits, 1 = closed/high */
    int therm;
    int analog;                 /* selected analog input, 1 based, 0 = none */
    int stuck_bit;              /* -1, or an input that does not follow the analog select */
    p_u32 cmds[MAX_FRAMES];
    int ncmds;
    p_u32 status_at_frame_start;
} mc_model;

static p_u32 mc_status(const mc_model *m)
{
    p_u32 s = m->sw & 0x3FFFFFUL;

    if (m->analog > 0 && m->analog != m->stuck_bit + 1) {
        s &= (p_u32)(~(1UL << (m->analog - 1)));    /* the muxed input reads 0 */
    }
    if (m->therm) {
        s |= CE_MC33972_FLAG_THERM;
    }
    return s;
}

static p_u16 mc_answer(emu_spi *e, int idx, p_u16 tx)
{
    mc_model *m = (mc_model *)e->chip;

    (void)tx;
    if (idx == 0) {
        m->status_at_frame_start = mc_status(m);
    }
    /* every command is answered with the status, MSB first */
    return (p_u16)((m->status_at_frame_start >> (16 - 8 * idx)) & 0xFFu);
}

static void mc_done(emu_spi *e)
{
    mc_model *m = (mc_model *)e->chip;
    p_u32 cmd = frame24(e, e->frames);

    if (m->ncmds < MAX_FRAMES) {
        m->cmds[m->ncmds++] = cmd;
    }
    if ((cmd >> 16) == 0x06) {
        m->analog = (int)(cmd & 0x1F);
    }
    if ((cmd >> 16) == 0x7F) {
        m->analog = 0;
    }
}

static void test_mc33972(void)
{
    emu_spi e;
    mc_model m;
    ce_spi_ops ops;
    ce_mc33972 c;
    ce_gpio_hub hub;
    p_u32 t;
    int i, k;

    ce_gpio_hub_init(&hub);
    memset(&e, 0, sizeof(e));
    memset(&m, 0, sizeof(m));
    memset(&c, 0, sizeof(c));
    m.stuck_bit = -1;
    e.model = mc_answer;
    e.done = mc_done;
    e.chip = &m;
    emu_ops(&e, &ops);

    EQ(ce_mc33972_add(&c, &hub, BASE0, 0), -1);
    EQ(ce_mc33972_add(&c, &hub, BASE0, &ops), BASE0);
    EQ(ce_mc33972_add(&c, &hub, BASE0 + 30, &ops), -1);     /* already added */
    EQ(ce_gpio_total_pins(&hub), 22);
    EQ(ce_gpio_init_all(&hub), 22);
    EQ(c.state, CE_MC33972_WAIT_INIT);

    /* t = 0: the reset command; the 3 ms wait; then the communication test */
    ce_mc33972_poll(&c, 0);
    EQ(m.ncmds, 1);
    EQ(m.cmds[0], 0x7F0000UL);
    ce_mc33972_poll(&c, 1);
    ce_mc33972_poll(&c, 2);
    EQ(m.ncmds, 1);
    /* the communication test is one channel per poll: 22 polls of 2 frames each */
    ce_mc33972_poll(&c, 3);
    EQ(m.ncmds, 1 + 2);
    EQ(c.state, CE_MC33972_WAIT_INIT);
    for (i = 1; i < 21; i++) {
        ce_mc33972_poll(&c, 3);
    }
    EQ(m.ncmds, 1 + 2 * 21);
    ce_mc33972_poll(&c, 3);                 /* the last channel, then pull-ups and wetting */
    EQ(c.state, CE_MC33972_READY);
    /* 22 x (analog select i + 1, status), then tri-state SP and SG banks (all pins unused:
     * everything tri-stated), then the wetting current of both banks */
    EQ(m.ncmds, 1 + 44 + 4);
    for (i = 0; i < 22; i++) {
        EQ(m.cmds[1 + 2 * i], 0x060000UL | (p_u32)(i + 1));
        EQ(m.cmds[2 + 2 * i], 0x000000UL);
    }
    EQ(m.cmds[45], 0x090000UL | 0xFFUL);        /* SP bank: SP_PINS_EXTRACT(~0) */
    EQ(m.cmds[46], 0x0A0000UL | 0x3FFFUL);      /* SG bank */
    EQ(m.cmds[47], 0x040000UL);                 /* CMD_METALLIC(SP, 0) */
    EQ(m.cmds[48], 0x050000UL);                 /* CMD_METALLIC(SG, 0) */
    for (k = 0; k < m.ncmds; k++) {
        t_mix_u32(m.cmds[k]);
    }

    /* the state is polled every 100 ms: status command */
    m.sw = 0x2A5UL;
    m.ncmds = 0;
    m.analog = 0;
    ce_mc33972_poll(&c, 50);
    EQ(m.ncmds, 0);
    ce_mc33972_poll(&c, 103);
    EQ(m.ncmds, 1);
    EQ(m.cmds[0], 0);
    EQ(ce_gpio_read_pad(&hub, BASE0 + 0), 1);
    EQ(ce_gpio_read_pad(&hub, BASE0 + 1), 0);
    EQ(ce_gpio_read_pad(&hub, BASE0 + 2), 1);
    EQ(ce_gpio_read_pad(&hub, BASE0 + 9), 1);
    EQ(ce_gpio_read_pad(&hub, BASE0 + 22), -109);       /* not a pin of the chip */
    EQ(ce_gpio_get_diag(&hub, BASE0 + 3), CE_DIAG_OK);
    m.therm = 1;
    ce_mc33972_poll(&c, 203);
    EQ(ce_gpio_get_diag(&hub, BASE0 + 3), CE_DIAG_DRIVER_OVERTEMP);
    EQ(ce_gpio_get_diag(&hub, BASE0 + 30), CE_DIAG_UNKNOWN);
    m.therm = 0;

    /* a pin is configured as an input: the pull-ups are updated at once */
    m.ncmds = 0;
    EQ(ce_gpio_set_pad_mode(&hub, BASE0 + 2, CE_PAD_INPUT_PULLUP), 0);   /* SG2 */
    EQ(ce_gpio_set_pad_mode(&hub, BASE0 + 14, CE_PAD_INPUT), 0);         /* SP0 */
    EQ(ce_gpio_set_pad_mode(&hub, BASE0 + 22, CE_PAD_INPUT), -107);
    ce_mc33972_poll(&c, 204);
    EQ(m.ncmds, 2);
    EQ(m.cmds[0], 0x090000UL | 0xFEUL);          /* SP0 enabled */
    EQ(m.cmds[1], 0x0A0000UL | 0x3FFBUL);        /* SG2 enabled */
    EQ(ce_gpio_write_pad(&hub, BASE0 + 2, 1), -1);       /* input only */

    /* a chip that fails the communication test is retried every second */
    {
        emu_spi e2;
        mc_model m2;
        ce_mc33972 c2;
        ce_gpio_hub hub2;
        ce_spi_ops ops2;

        ce_gpio_hub_init(&hub2);
        memset(&e2, 0, sizeof(e2));
        memset(&m2, 0, sizeof(m2));
        memset(&c2, 0, sizeof(c2));
        m2.stuck_bit = 4;
        m2.sw = 0x10;
        e2.model = mc_answer;
        e2.done = mc_done;
        e2.chip = &m2;
        emu_ops(&e2, &ops2);
        EQ(ce_mc33972_add(&c2, &hub2, BASE0, &ops2), BASE0);
        EQ(ce_gpio_init_all(&hub2), 22);
        ce_mc33972_poll(&c2, 0);
        for (i = 0; i < 22; i++) {
            ce_mc33972_poll(&c2, 3);
        }
        EQ(c2.state, CE_MC33972_WAIT_INIT);
        EQ(m2.ncmds, 1 + 2 * 5);                /* stopped at the stuck input 5 */
        ce_mc33972_poll(&c2, 500);
        EQ(m2.ncmds, 1 + 2 * 5);
        ce_mc33972_poll(&c2, 1003);             /* retry: reset again */
        EQ(m2.cmds[1 + 2 * 5], 0x7F0000UL);
        m2.stuck_bit = -1;
        for (i = 0; i < 22; i++) {
            ce_mc33972_poll(&c2, 1010);
        }
        EQ(c2.state, CE_MC33972_READY);
    }

    /* deinit stops the driver */
    EQ(ce_gpio_unregister(&hub, BASE0), 0);
    for (t = 0; t < 3; t++) {
        t_mix_u32(t);
    }
}

/* ---- DRV8860 ---- */

static void test_drv8860(void)
{
    emu_spi e;
    ce_spi_ops ops;
    ce_drv8860 d;
    ce_gpio_hub hub;

    ce_gpio_hub_init(&hub);
    memset(&e, 0, sizeof(e));
    memset(&d, 0, sizeof(d));
    emu_ops(&e, &ops);

    EQ(ce_drv8860_add(&d, &hub, BASE0, 0), -1);
    EQ(ce_drv8860_add(&d, &hub, BASE0, &ops), BASE0);       /* rusEFI's inverted check refused this */
    EQ(ce_drv8860_add(&d, &hub, BASE0 + 20, &ops), -1);
    CHECK(strcmp(ce_gpio_pin_name(&hub, BASE0 + 0), "drv8860.OUT1") == 0);
    CHECK(strcmp(ce_gpio_pin_name(&hub, BASE0 + 15), "drv8860.OUT16") == 0);
    EQ(ce_gpio_total_pins(&hub), 16);

    /* not started yet: nothing is sent */
    ce_drv8860_poll(&d, 0);
    EQ(e.frames, 0);
    /* init uploads the pin states: one 16 bit word */
    EQ(ce_gpio_init_all(&hub), 16);
    EQ(e.frames, 1);
    EQ(e.n[0], 1);
    EQ(e.w[0][0], 0x0000);

    /* an output change goes out at the next poll; the chip is refreshed every 500 ms */
    EQ(ce_gpio_write_pad(&hub, BASE0 + 3, 1), 0);
    EQ(ce_gpio_write_pad(&hub, BASE0 + 15, 1), 0);
    EQ(e.frames, 1);
    ce_drv8860_poll(&d, 1);
    EQ(e.frames, 2);
    EQ(e.w[1][0], 0x8008);
    ce_drv8860_poll(&d, 400);
    EQ(e.frames, 2);
    ce_drv8860_poll(&d, 501);
    EQ(e.frames, 3);
    EQ(e.w[2][0], 0x8008);
    EQ(ce_gpio_write_pad(&hub, BASE0 + 3, 0), 0);
    ce_drv8860_poll(&d, 502);
    EQ(e.w[3][0], 0x8000);
    EQ(ce_gpio_write_pad(&hub, BASE0 + 16, 1), -108);
    EQ(ce_gpio_read_pad(&hub, BASE0), -1);              /* output only */
    EQ(ce_gpio_get_diag(&hub, BASE0), CE_DIAG_OK);
    mix_frames(&e);
}

/* ---- H-bridge as GPIO (test_dc_hardware_pool.cpp) ---- */

static int feq_f(float a, float b)
{
    float d = a - b;
    return d < 0.00001f && d > -0.00001f;
}

typedef struct fake_motor {
    ce_dcmotor m;
    float duty;
    const char *msg;
} fake_motor;

static int fm_set(void *ctx, float d)
{
    ((fake_motor *)ctx)->duty = d;
    return 0;
}

static float fm_get(void *ctx)
{
    return ((fake_motor *)ctx)->duty;
}

static void fm_disable(void *ctx, const char *msg)
{
    fake_motor *f = (fake_motor *)ctx;
    f->msg = msg;
    f->duty = 0.0f;
}

static void fm_enable(void *ctx)
{
    ((fake_motor *)ctx)->msg = 0;
}

static void fm_setup(fake_motor *f)
{
    f->m.ctx = f;
    f->m.set = fm_set;
    f->m.get = fm_get;
    f->m.disable = fm_disable;
    f->m.enable = fm_enable;
    f->duty = 0.0f;
    f->msg = "uninit";
}

typedef struct hb_env {
    fake_motor motor[CE_HBRIDGE_COUNT];
    int gpio[CE_HBRIDGE_COUNT];     /* etbFunctions[i] == DC_Gpio */
    int freq_calls, last_hz, accept;
    int config_errors;
    float timer_duty;
} hb_env;

static int hbe_is_gpio(void *ctx, unsigned i)
{
    return ((hb_env *)ctx)->gpio[i];
}

static ce_dcmotor *hbe_init_motor(void *ctx, unsigned i)
{
    hb_env *e = (hb_env *)ctx;
    fm_setup(&e->motor[i]);
    return &e->motor[i].m;
}

static int hbe_freq(void *ctx, unsigned i, int hz)
{
    hb_env *e = (hb_env *)ctx;
    (void)i;
    e->freq_calls++;
    if (!e->accept) {
        return 0;
    }
    e->last_hz = hz;
    return 1;
}

static void hbe_error(void *ctx, unsigned i)
{
    (void)i;
    ((hb_env *)ctx)->config_errors++;
}

static void hb_env_setup(hb_env *e, ce_hbridge_hw *hw)
{
    memset(e, 0, sizeof(*e));
    e->accept = 1;
    e->gpio[0] = 1;             /* etbFunctions[0] = DC_Gpio, [1] = DC_None */
    hw->ctx = e;
    hw->is_gpio = hbe_is_gpio;
    hw->init_motor = hbe_init_motor;
    hw->set_frequency = hbe_freq;
    hw->config_error = hbe_error;
}

static void test_hbridge(void)
{
    static const p_u32 nan_bits = 0x7FC00000UL;
    float nan;
    hb_env e;
    ce_hbridge_hw hw;
    ce_hbridge hb;
    ce_gpio_chip *g;
    ce_gpio_hub hub;

    /* HbridgeGpioDrivesSelectedDcSlot */
    hb_env_setup(&e, &hw);
    ce_hbridge_setup(&hb, &hw);
    g = &hb.chip;
    EQ(g->init(g->ctx), 0);
    CHECK(e.motor[0].msg != 0);         /* disabled with a message at init */
    /* OutputPin writes the safe state before changing the pin to output mode */
    EQ(g->write_pad(g->ctx, 0, 0), 0);
    EQ(g->set_pad_mode(g->ctx, 0, CE_PAD_OUTPUT_PUSHPULL), 0);
    CHECK(e.motor[0].msg == 0);
    CHECK(feq_f(e.motor[0].duty, 0.0f));
    EQ(g->write_pad(g->ctx, 0, 1), 0);
    EQ(g->read_pad(g->ctx, 0), 1);
    CHECK(feq_f(e.motor[0].duty, 1.0f));
    EQ(g->write_pad(g->ctx, 0, 0), 0);
    EQ(g->set_pad_mode(g->ctx, 0, 1), 0);
    CHECK(e.motor[0].msg != 0);
    CHECK(feq_f(e.motor[0].duty, 0.0f));
    EQ(g->write_pad(g->ctx, 1, 1), -1);
    EQ(g->write_pad(g->ctx, CE_HBRIDGE_COUNT, 1), -1);
    /* a slot without the GPIO function cannot become an output (configError) */
    EQ(e.config_errors, 0);
    EQ(g->set_pad_mode(g->ctx, 1, CE_PAD_OUTPUT_PUSHPULL), -1);
    EQ(e.config_errors, 1);
    EQ(g->set_pad_mode(g->ctx, 1, CE_PAD_INPUT), -1);
    EQ(e.config_errors, 1);
    EQ(g->read_pad(g->ctx, 1), -1);

    /* HbridgeGpioPwmDrivesMotorDuty */
    hb_env_setup(&e, &hw);
    ce_hbridge_setup(&hb, &hw);
    EQ(g->init(g->ctx), 0);
    EQ(g->set_pad_mode(g->ctx, 0, CE_PAD_OUTPUT_PUSHPULL), 0);
    EQ(g->set_pad_pwm(g->ctx, 0, 100.0f, 0.5f), 0);
    CHECK(feq_f(e.motor[0].duty, 0.5f));
    /* external_hardware_pwm::setDuty() re-calls setPadPWM() with the original frequency */
    EQ(g->set_pad_pwm(g->ctx, 0, 100.0f, 0.25f), 0);
    CHECK(feq_f(e.motor[0].duty, 0.25f));
    EQ(g->set_pad_pwm(g->ctx, 0, 100.0f, 0.0f), 0);
    CHECK(feq_f(e.motor[0].duty, 0.0f));
    EQ(g->read_pad(g->ctx, 0), 0);
    /* slot without DC_Gpio function */
    EQ(g->set_pad_pwm(g->ctx, 1, 100.0f, 0.5f), -1);
    /* a frequency that is not a number is refused, the duty stays */
    memcpy(&nan, &nan_bits, sizeof(nan));
    EQ(g->set_pad_pwm(g->ctx, 0, nan, 0.5f), -1);
    CHECK(feq_f(e.motor[0].duty, 0.0f));

    /* HbridgeGpioPwmAppliesRequestedFrequency: boost-solenoid style consumer, 300 Hz */
    hb_env_setup(&e, &hw);
    ce_hbridge_setup(&hb, &hw);
    EQ(g->init(g->ctx), 0);
    EQ(g->set_pad_mode(g->ctx, 0, CE_PAD_OUTPUT_PUSHPULL), 0);
    EQ(g->set_pad_pwm(g->ctx, 0, 300.0f, 0.5f), 0);
    CHECK(feq_f(e.motor[0].duty, 0.5f));
    EQ(e.freq_calls, 1);
    EQ(e.last_hz, 300);
    EQ(g->set_pad_pwm(g->ctx, 0, 300.0f, 0.75f), 0);
    CHECK(feq_f(e.motor[0].duty, 0.75f));
    EQ(e.freq_calls, 1);

    /* HbridgeGpioPwmRefusedFrequencyLeavesBridgeAlone */
    hb_env_setup(&e, &hw);
    e.accept = 0;
    ce_hbridge_setup(&hb, &hw);
    EQ(g->init(g->ctx), 0);
    EQ(g->set_pad_mode(g->ctx, 0, CE_PAD_OUTPUT_PUSHPULL), 0);
    CHECK(feq_f(e.motor[0].duty, 0.0f));
    EQ(g->set_pad_pwm(g->ctx, 0, 10.0f, 0.5f), -1);
    EQ(e.freq_calls, 1);
    CHECK(feq_f(e.motor[0].duty, 0.0f));
    /* the on/off path is still available for the software PWM fallback */
    EQ(g->write_pad(g->ctx, 0, 1), 0);
    CHECK(feq_f(e.motor[0].duty, 1.0f));

    /* through the hub, with the external PWM object: this is the path of a Lua or solenoid
     * PWM on the pin; the frequency of the first request is programmed once */
    hb_env_setup(&e, &hw);
    ce_gpio_hub_init(&hub);
    EQ(ce_hbridge_add(&hb, &hub, &hw), CE_PIN_HBRIDGE_1_OUT);
    EQ(ce_gpio_total_pins(&hub), CE_HBRIDGE_COUNT);
    EQ(ce_gpio_init_all(&hub), CE_HBRIDGE_COUNT);
    EQ(ce_gpio_set_pad_mode(&hub, CE_PIN_HBRIDGE_1_OUT, CE_PAD_OUTPUT_PUSHPULL), 0);
    {
        ce_gpio_pwm *pwm = ce_gpio_try_init_pwm(&hub, "lua", CE_PIN_HBRIDGE_1_OUT, 200.0f, 0.4f);
        CHECK(pwm != 0);
        CHECK(feq_f(e.motor[0].duty, 0.4f));
        EQ(e.last_hz, 200);
        ce_gpio_pwm_set_duty(pwm, 0.6f);
        CHECK(feq_f(e.motor[0].duty, 0.6f));
        EQ(e.freq_calls, 1);
        CHECK(ce_gpio_pwm_set_frequency(pwm, 500.0f));
        EQ(e.last_hz, 500);
        EQ(e.freq_calls, 2);
    }
    /* the second bridge has no GPIO function: no PWM, the caller falls back */
    CHECK(ce_gpio_try_init_pwm(&hub, "lua", CE_PIN_HBRIDGE_2_OUT, 200.0f, 0.4f) == 0);
}

void test_spichips(void)
{
    test_tle9201();
    test_mc33972();
    test_drv8860();
    test_hbridge();
}
