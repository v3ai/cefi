/* test_tle6240.c - the TLE6240GP driver against an emulated chip: the exact SPI frames of
 * rusEFI's tle6240.cpp (tle6240_add / init / update_output_and_diag / writePad / getDiag),
 * the init failure codes and the diagnostic decoding. rusEFI has no unit test for this
 * driver (it needs ChibiOS); the command words are compared with rusEFI's own CMD_*
 * macros (chip_gold.h). */
#include "chip_mock.h"
#include "chip_gold.h"
#include "ce_tle6240.h"

#define STUCK_NONE 0
#define STUCK_HIGH 1
#define STUCK_LOW  2

typedef struct tle {
    mock *m;
    int echo;
    p_u16 next;
    int next_short;         /* the reply is the direct input state, read at that access */
    p_u16 st[2];
    p_u16 diag[2];
    int stuck;              /* direct inputs read back stuck high / low */
    int dead;               /* answers 0 to everything */
} tle;

static p_u16 tle_chip(void *self, p_u16 tx)
{
    tle *t = (tle *)self;
    p_u16 rx;
    unsigned hi = ((unsigned)tx >> 12) & 0xfu;
    unsigned bank = (((unsigned)tx >> 8) & 0xfu) ? 1u : 0u;
    unsigned data = (unsigned)tx & 0xffu;
    unsigned n, in = 0;

    if (t->dead)
        return 0;
    if (t->echo) {
        t->echo = 0;
        t->next = 0;
        return tx;
    }
    for (n = 0; n < 8; n++)
        if (t->m->pin_level[n])
            in |= 1u << n;
    if (t->stuck == STUCK_HIGH)
        in = 0xff;
    else if (t->stuck == STUCK_LOW)
        in = 0;

    rx = t->next_short ? (p_u16)(in << 8) : t->next;
    t->next_short = 0;
    switch (hi) {
    case 0xa:
        t->echo = 1;
        break;
    case 0x3:
        t->st[bank] = (p_u16)(t->st[bank] | data);
        t->next = t->diag[bank];
        break;
    case 0xf:
        t->st[bank] = (p_u16)(t->st[bank] & data);
        t->next = t->diag[bank];
        break;
    case 0xc:
        t->next_short = 1;
        break;
    default:
        t->next = t->diag[bank];
        break;
    }
    return rx;
}

static void steps(ce_tle6240 *c, mock *m, p_u32 *ms, p_u32 n)
{
    p_u32 i;

    for (i = 0; i < n; i++) {
        ce_tle6240_step(c, &m->hw, *ms);
        (*ms)++;
    }
}

static void setup(tle *t, mock *m, ce_tle6240 *c, ce_tle6240_cfg *cfg)
{
    t->m = m;
    t->echo = 0;
    t->next = 0xffffu;
    t->next_short = 0;
    t->st[0] = t->st[1] = 0;
    t->diag[0] = t->diag[1] = 0xffffu;
    t->stuck = STUCK_NONE;
    t->dead = 0;
    mock_init(m, tle_chip, t);
    c->drv_state = CE_CHIP_DISABLED;
    EQ(ce_tle6240_add(c, cfg), 0);
}

static void mix_frames(const mock *m)
{
    unsigned i;

    for (i = 0; i < m->n && i < MOCK_LOG; i++)
        t_mix_u32(((p_u32)m->tx[i] << 16) | m->rx[i]);
}

static void test_words(void)
{
    unsigned i;
    static const unsigned chs[4] = {0, 7, 8, 15};

    for (i = 0; i < 4; i++) {
        EQ(ce_tle6240_cmd_full_diag(chs[i]), gold_tle[i][0]);
        EQ(ce_tle6240_cmd_io_shortdiag(chs[i]), gold_tle[i][1]);
        EQ(ce_tle6240_cmd_echo(chs[i]), gold_tle[i][2]);
        EQ(ce_tle6240_cmd_or_diag(chs[i], 0xa5), gold_tle[i][3]);
    }
    EQ(ce_tle6240_cmd_and_diag(0, 0x00), gold_tle_and[0]);
    EQ(ce_tle6240_cmd_and_diag(8, 0x3c), gold_tle_and[1]);
}

static void test_init_and_update(void)
{
    static tle t;
    static mock m;
    static ce_tle6240 c;
    ce_tle6240_cfg cfg;
    p_u32 ms = 0;
    unsigned n0;
    /* the frames of tle6240.cpp chip_init() with direct inputs 0..3 (outputs 0..3) and a
     * reset pin: echo, loopback, AND 0, AND 8, short diag x2, short diag, OR 0, OR 8, OR 8 */
    static const p_u16 want[10] = {
        0xa000u, 0x5555u, 0xf000u, 0xff00u, 0xc000u, 0xc000u, 0xc000u,
        0x3000u, 0x3f00u, 0x3f00u
    };
    unsigned i;

    ce_tle6240_defaults(&cfg);
    cfg.direct_present = 0x0f;
    cfg.has_reset = 1;
    setup(&t, &m, &c, &cfg);
    EQ(c.o_direct_mask, 0x000f);
    EQ(ce_tle6240_add(&c, &cfg), -1);

    /* the reset pulse: low at once, high 1 ms later, 10 ms to start up */
    EQ(ce_tle6240_start(&c), 0);
    EQ(ce_tle6240_start(&c), -1);
    steps(&c, &m, &ms, 1);
    EQ(m.npins, 1);
    EQ(m.pins[0].which, CE_CHIP_PIN_RESET);
    EQ(m.pins[0].level, 0);
    steps(&c, &m, &ms, 1);      /* t = 1 ms */
    EQ(m.npins, 2);
    EQ(m.pins[1].level, 1);
    steps(&c, &m, &ms, 10);     /* t = 2 .. 11: not yet */
    EQ(m.n, 0);
    EQ(c.drv_state, CE_CHIP_WAIT_INIT);
    steps(&c, &m, &ms, 1);      /* t = 12 */

    steps(&c, &m, &ms, 40);
    EQ(c.drv_state, CE_CHIP_READY);
    EQ(c.init_err, 0);
    EQ(m.n, 10);
    for (i = 0; i < 10 && i < m.n; i++)
        EQ(m.tx[i], want[i]);
    EQ(m.overlap, 0);
    /* the direct pins: low before the AND frames, high before the last short diag, then (a deviation from
       rusEFI, which relies on its OutputPins starting low: test #2 leaves the inputs high and the OR mode would
       switch the outputs on) back to the state written so far, low, before the OR mode starts */
    EQ(mock_pin_count(&m, 0), 3);
    EQ(m.pins[2].level, 0);
    EQ(m.pins[2].at_frame, 2);
    EQ(m.pins[m.npins - 5].level, 1);
    EQ(m.pins[m.npins - 5].at_frame, 6);
    EQ(m.pins[m.npins - 1].level, 0);
    EQ(m.pins[m.npins - 1].at_frame, 7);
    EQ(c.diag_8_requested, 1);
    EQ(c.update_cnt, 1);
    mix_frames(&m);

    /* nothing is sent until the poll interval is over (100 ms from the end of the init) */
    n0 = m.n;
    steps(&c, &m, &ms, c.next_ms - 1 - ms);
    EQ(m.n, n0);
    steps(&c, &m, &ms, 6);
    /* the diagnostic of 8..15 was requested by the last access: two frames */
    EQ(m.n, n0 + 2);
    EQ(m.tx[n0], 0x3000);
    EQ(m.tx[n0 + 1], 0x3f00);

    /* writePad: a SPI driven output (5) is sent at once (next step), a direct one (1) is
     * switched on its pin and only shows in the periodic frames, masked out */
    n0 = m.n;
    EQ(ce_tle6240_write(&c, &m.hw, 5, 1), 0);
    EQ(ce_tle6240_write(&c, &m.hw, 9, 1), 0);
    EQ(ce_tle6240_write(&c, &m.hw, 1, 1), 0);
    EQ(m.pin_level[1], 1);
    steps(&c, &m, &ms, 6);
    EQ(m.n, n0 + 2);
    EQ(m.tx[n0], 0x3020);
    EQ(m.tx[n0 + 1], 0x3f02);
    EQ(c.o_state, 0x0222);
    EQ(c.o_state_cached, 0x0220);
    EQ(ce_tle6240_write(&c, &m.hw, 1, 0), 0);
    EQ(m.pin_level[1], 0);
    /* a direct output of the upper bank: input 4 drives output 8, ..7 drives 11 */
    EQ(ce_tle6240_write(&c, &m.hw, 16, 1), -1);
    mix_frames(&m);
}

static void test_direct_upper(void)
{
    static tle t;
    static mock m;
    static ce_tle6240 c;
    ce_tle6240_cfg cfg;
    p_u32 ms = 0;

    ce_tle6240_defaults(&cfg);
    cfg.direct_present = 0xf0;          /* inputs 5..8 -> outputs 8..11 */
    setup(&t, &m, &c, &cfg);
    EQ(c.o_direct_mask, 0x0f00);
    EQ(ce_tle6240_start(&c), 0);
    steps(&c, &m, &ms, 20);
    EQ(c.drv_state, CE_CHIP_READY);
    /* no reset pin: no pulse */
    EQ(mock_pin_count(&m, CE_CHIP_PIN_RESET), 0);
    EQ(ce_tle6240_write(&c, &m.hw, 8, 1), 0);
    EQ(m.pin_level[4], 1);
    EQ(ce_tle6240_write(&c, &m.hw, 11, 1), 0);
    EQ(m.pin_level[7], 1);
}

/* the optional lock hook brackets every write's read-modify-write; a null hook is allowed */
static void test_lock_hook(void)
{
    static tle t;
    static mock m;
    static ce_tle6240 c;
    ce_tle6240_cfg cfg;
    p_u32 ms = 0;

    ce_tle6240_defaults(&cfg);
    cfg.direct_present = 0x0f;
    setup(&t, &m, &c, &cfg);
    EQ(ce_tle6240_start(&c), 0);
    steps(&c, &m, &ms, 30);
    EQ(ce_tle6240_write(&c, &m.hw, 3, 1), 0);
    EQ(ce_tle6240_write(&c, &m.hw, 9, 1), 0);
    EQ(m.lock_cnt, 2);
    EQ(m.lock_depth, 0);
    EQ(ce_tle6240_write(&c, &m.hw, 16, 1), -1);          /* a bad pin takes no lock */
    EQ(m.lock_cnt, 2);
    m.hw.lock = 0;
    EQ(ce_tle6240_write(&c, &m.hw, 4, 1), 0);
    EQ(m.lock_cnt, 2);
}

static void test_failures(void)
{
    static tle t;
    static mock m;
    static ce_tle6240 c;
    ce_tle6240_cfg cfg;
    p_u32 ms = 0;

    ce_tle6240_defaults(&cfg);
    cfg.direct_present = 0x0f;

    /* no chip: the echo test fails (-2) */
    setup(&t, &m, &c, &cfg);
    t.dead = 1;
    EQ(ce_tle6240_start(&c), 0);
    steps(&c, &m, &ms, 20);
    EQ(c.drv_state, CE_CHIP_FAILED);
    EQ(c.init_err, -2);
    EQ(m.n, 2);

    /* direct inputs stuck high: the low test fails (-3), four + two frames */
    ms = 0;
    setup(&t, &m, &c, &cfg);
    t.stuck = STUCK_HIGH;
    EQ(ce_tle6240_start(&c), 0);
    steps(&c, &m, &ms, 20);
    EQ(c.drv_state, CE_CHIP_FAILED);
    EQ(c.init_err, -3);
    EQ(m.n, 6);
    EQ(m.pin_level[0], 0);

    /* stuck low: the high test fails (-4) */
    ms = 0;
    setup(&t, &m, &c, &cfg);
    t.stuck = STUCK_LOW;
    EQ(ce_tle6240_start(&c), 0);
    steps(&c, &m, &ms, 20);
    EQ(c.drv_state, CE_CHIP_FAILED);
    EQ(c.init_err, -4);
    EQ(m.n, 7);
    EQ(c.update_cnt, 0);
}

static void test_diag(void)
{
    static tle t;
    static mock m;
    static ce_tle6240 c;
    ce_tle6240_cfg cfg;
    p_u32 ms = 0;
    unsigned p;

    ce_tle6240_defaults(&cfg);
    setup(&t, &m, &c, &cfg);
    /* OUT0 ok, OUT1 open (01), OUT2 overload (10), OUT3 short to ground (00);
     * OUT8 open, OUT15 short to ground */
    t.diag[0] = (p_u16)0xff00u;
    t.diag[0] = (p_u16)(t.diag[0] | (0x3u << 0) | (0x1u << 2) | (0x2u << 4) | (0x0u << 6));
    t.diag[1] = (p_u16)(0xffffu & ~(0x3u << 0) & ~(0x3u << 14));
    t.diag[1] = (p_u16)(t.diag[1] | (0x1u << 0));
    EQ(ce_tle6240_start(&c), 0);
    steps(&c, &m, &ms, 20);
    EQ(c.drv_state, CE_CHIP_READY);
    EQ(ce_tle6240_diag(&c, 0), CE_PIN_OK);
    EQ(ce_tle6240_diag(&c, 1), CE_PIN_OPEN);
    EQ(ce_tle6240_diag(&c, 2), CE_PIN_OVERLOAD | CE_PIN_DRIVER_OVERTEMP);
    EQ(ce_tle6240_diag(&c, 3), CE_PIN_SHORT_TO_GND);
    EQ(ce_tle6240_diag(&c, 4), CE_PIN_OK);
    EQ(ce_tle6240_diag(&c, 8), CE_PIN_OPEN);
    EQ(ce_tle6240_diag(&c, 15), CE_PIN_SHORT_TO_GND);
    EQ(ce_tle6240_diag(&c, 16), CE_PIN_UNKNOWN);
    for (p = 0; p < 16; p++)
        t_mix_u32((p_u32)ce_tle6240_diag(&c, p));
    mix_frames(&m);
}

void test_tle6240(void)
{
    test_words();
    test_init_and_update();
    test_direct_upper();
    test_failures();
    test_lock_hook();
    test_diag();
}
