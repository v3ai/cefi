/* test_l9779.c - the L9779 driver against an emulated chip: rusEFI's l9779_spi.h helpers
 * (checked against values printed by rusEFI's own header, chip_gold.h), the SPI frames of
 * chip_reset / chip_init / update_output / the diagnostic refresh / the OUT_DIS heal, the
 * VDA 2.0 watchdog burst and its timing adaptation, key-on retries and the power stage.
 * rusEFI has no unit test for this driver (it needs ChibiOS and a timer). */
#include "chip_mock.h"
#include "chip_gold.h"
#include "ce_l9779.h"

typedef struct l9 {
    unsigned char reg[32];      /* data returned for a read of sub-address n */
    p_u16 fifo[4];
    unsigned delay;             /* replies come this many frames late (1 or 2) */
    int dead;                   /* no chip: all ones */
    int corrupt;                /* frames still to answer with bad parity */
    unsigned wd_q, wd_ec, wd_int, wd_requhi;
    unsigned char answers[64];
    unsigned nans;
} l9;

static int par(unsigned w)
{
    int n = 0;

    while (w) {
        n += (int)(w & 1u);
        w >>= 1;
    }
    return n & 1;
}

/* the frame the chip must see / send: odd parity over all 16 bits, set by bit 0 */
static p_u16 pw(unsigned w)
{
    w &= ~1u;
    return (p_u16)(w | (par(w) ? 0u : 1u));
}

static unsigned rd_data(const l9 *c, unsigned sub)
{
    if (sub == 0x0eu)
        return (c->wd_int << 7) | (c->wd_ec << 4) | c->wd_q;
    if (sub == 0x0fu)
        return c->wd_requhi;
    return c->reg[sub & 31u];
}

static p_u16 l9_chip(void *self, p_u16 tx)
{
    l9 *c = (l9 *)self;
    unsigned addr = ((unsigned)tx >> 10) & 0x1fu;
    unsigned w = 0;
    p_u16 rx;
    unsigned i;

    if (c->dead)
        return 0xffffu;
    if (addr == 0x10u) {
        unsigned sub = ((unsigned)tx >> 1) & 0x1fu;
        w = (sub << 10) | (1u << 9) | (rd_data(c, sub) << 1);
    } else if (addr == 0x0eu && c->nans < 64) {
        c->answers[c->nans++] = (unsigned char)(((unsigned)tx >> 1) & 0xffu);
    }
    w = pw(w);
    if (c->corrupt > 0) {
        c->corrupt--;
        w ^= 0x0100u;
    }
    rx = c->fifo[0];
    for (i = 0; i + 1 < c->delay; i++)
        c->fifo[i] = c->fifo[i + 1];
    c->fifo[c->delay - 1] = (p_u16)w;
    return rx;
}

static void l9_init(l9 *c, unsigned delay)
{
    unsigned i;

    for (i = 0; i < 32; i++)
        c->reg[i] = 0;
    c->reg[0] = 0x79;           /* IDENT */
    c->reg[13] = 0x0a;          /* RESPTIME */
    c->delay = delay;
    for (i = 0; i < 4; i++)
        c->fifo[i] = pw(0x8000u);   /* the stale reply of a cold start: SPI_ERR set */
    c->dead = 0;
    c->corrupt = 0;
    c->wd_q = 0;
    c->wd_ec = 0;
    c->wd_int = 0;
    c->wd_requhi = 0xc0;        /* the response counter is aligned */
    c->nans = 0;
}

static void steps(ce_l9779 *c, mock *m, p_u32 *ms, p_u32 n)
{
    p_u32 i;

    for (i = 0; i < n; i++) {
        ce_l9779_step(c, &m->hw, *ms);
        (*ms)++;
    }
}

static void setup(l9 *k, mock *m, ce_l9779 *c, unsigned delay, unsigned direct)
{
    ce_l9779_cfg cfg;

    l9_init(k, delay);
    mock_init(m, l9_chip, k);
    ce_l9779_defaults(&cfg);
    cfg.direct_present = (p_u16)direct;
    c->drv_state = CE_CHIP_DISABLED;
    EQ(ce_l9779_add(c, &cfg), 0);
}

static void mix_frames(const mock *m)
{
    unsigned i;

    for (i = 0; i < m->n && i < MOCK_LOG; i++)
        t_mix_u32(((p_u32)m->tx[i] << 16) | m->rx[i]);
}

static void test_helpers(void)
{
    unsigned i, k;
    ce_l9779_regs r;
    unsigned shift;
    int reg;

    for (i = 0; i < sizeof gold_prep / sizeof gold_prep[0]; i++) {
        EQ(ce_l9779_prepare_word((p_u16)gold_prep[i][0]), gold_prep[i][1]);
        EQ(ce_l9779_odd_parity((p_u16)gold_prep[i][0]), gold_prep[i][2]);
        EQ(ce_l9779_prepare_word((p_u16)gold_prep[i][0]), pw(gold_prep[i][0]));
    }
    for (i = 0; i < sizeof gold_pack / sizeof gold_pack[0]; i++) {
        ce_l9779_pack_output(&r, (p_u32)gold_pack[i][0], (p_u32)gold_pack[i][1]);
        EQ(r.enabled_state, gold_pack[i][2]);
        for (k = 0; k < 4; k++)
            EQ(r.control[k], gold_pack[i][3 + k]);
        t_mix_u32(r.enabled_state);
    }
    EQ(sizeof gold_pack / sizeof gold_pack[0], 42);
    for (i = 0; i < sizeof gold_adj / sizeof gold_adj[0]; i++) {
        EQ(ce_l9779_adjust_wda_delay(gold_adj[i][0], (p_u8)gold_adj[i][1]), gold_adj[i][2]);
    }
    for (i = 0; i < 34; i++) {
        reg = ce_l9779_diag_location(i, &shift);
        EQ(reg, gold_loc[i][0]);
        if (reg >= 0)
            EQ(shift, gold_loc[i][1]);
    }
    for (i = 0; i < 256; i++) {
        EQ(ce_l9779_dia10_out_dis((p_u8)i), gold_d10[i] & 1);
        EQ(ce_l9779_dia10_lost_config((p_u8)i), (gold_d10[i] >> 1) & 1);
    }
    for (i = 0; i < 16; i++)
        for (k = 0; k < 4; k++)
            EQ(ce_l9779_wda_responses[i][k], gold_wda[i][k]);
}

/* the key-on sequence: chip_reset, chip_init, update_output, as they go on the wire */
static void test_key_on(void)
{
    static l9 k;
    static mock m;
    static ce_l9779 c;
    p_u32 ms = 0;
    unsigned i;
    /* with the chip answering one frame late, every read needs two frames (the first is
     * answered by the next frame, which is the same read again; the reply to that one
     * arrives with the frame after) */
    static const unsigned want[] = {
        /* start: chip_reset */
        0x4000, 0x4000, 0x3004,
        /* key-on: chip_reset again */
        0x4000, 0x4000, 0x3004,
        /* chip_init: unlock, START_REACT, CONFIG6, WD_RESPTIME, read RESPTIME x2,
         * VRS config 1 and 5, IDENT x2 */
        0x3000, 0x3404, 0x180c, 0x4414, 0x401a, 0x401a, 0x0404, 0x15b0, 0x4000, 0x4000,
        /* update_output: all outputs off, IGN1..4 / OUT1..7 enables set, rest SPI */
        0x2000, 0x2400, 0x2800, 0x2c00
    };
    ce_l9779_regs r;
    p_u16 exp_upd[4];

    setup(&k, &m, &c, 1, 0x7ff);
    EQ(ce_l9779_start(&c, &m.hw, 0), 0);
    EQ(ce_l9779_start(&c, &m.hw, 0), -1);
    /* the direct pins are driven low, outputs enabled */
    EQ(mock_pin_count(&m, 0), 1);
    EQ(c.o_oe_mask, 0xffffffffUL);
    steps(&c, &m, &ms, 3);
    EQ(m.n, 3);                 /* the stale reply, the IDENT reply, the reset frame */
    steps(&c, &m, &ms, 100);
    EQ(c.drv_state, CE_CHIP_READY);
    EQ(c.need_init, 0);
    EQ(c.init_error, 0);
    EQ(c.init_attempts, 1);
    EQ(c.ready, 1);
    EQ(c.ident_reg, pw((0u << 10) | (1u << 9) | (0x79u << 1)));
    ce_l9779_pack_output(&r, 0, c.o_oe_mask);
    for (i = 0; i < 4; i++)
        exp_upd[i] = pw((0x08u + i) << 10 | (unsigned)r.control[i] << 1);
    for (i = 0; i < sizeof want / sizeof want[0]; i++) {
        unsigned w = want[i];
        if (i >= 16)
            w = exp_upd[i - 16];
        else
            w = pw(w);
        EQ(m.tx[i], w);
    }
    /* what the first four control registers carry: IGN1..4 and OUT1..7 enabled */
    EQ(r.control[1], 0x0f);
    EQ(r.control[2], 0x03);
    EQ(m.overlap, 0);
    EQ(c.init_cnt, 1);
    EQ(c.o_dirty, 0);
    EQ(c.o_data_cached, 0x7ffUL);
    /* the watchdog started after the init: armed for 27 ms - 80 us in 4 us ticks */
    EQ(c.wd_running, 1);
    EQ(m.wd_on, 1);
    EQ(m.wd_ticks, (27000 - 80 + 3) / 4);
    EQ(m.wd_stops >= 1, 1);
    mix_frames(&m);
}

/* with a two frame delay the reads still work */
static void test_two_frame_delay(void)
{
    static l9 k;
    static mock m;
    static ce_l9779 c;
    p_u32 ms = 0;

    setup(&k, &m, &c, 2, 0x7ff);
    EQ(ce_l9779_start(&c, &m.hw, 0), 0);
    steps(&c, &m, &ms, 150);
    EQ(c.drv_state, CE_CHIP_READY);
    EQ(c.ready, 1);
    EQ(c.init_error, 0);
    EQ(c.ident_reg & 0xffffu, pw((0u << 10) | (1u << 9) | (0x79u << 1)));
    mix_frames(&m);
}

static void test_failures(void)
{
    static l9 k;
    static mock m;
    static ce_l9779 c;
    p_u32 ms = 0;
    unsigned n0;

    /* no chip: init() fails (drv state FAILED), after three IDENT tries */
    setup(&k, &m, &c, 1, 0);
    k.dead = 1;
    EQ(ce_l9779_start(&c, &m.hw, 0), 0);
    steps(&c, &m, &ms, 20);
    EQ(c.drv_state, CE_CHIP_FAILED);
    EQ(c.start_err, -1);
    EQ(m.n, 3);
    EQ(c.spi_err_parity, 3);

    /* the chip goes away after init: key-on gets three attempts, then waits for the next
     * key cycle */
    ms = 0;
    setup(&k, &m, &c, 1, 0);
    EQ(ce_l9779_start(&c, &m.hw, 0), 0);
    steps(&c, &m, &ms, 10);
    EQ(c.drv_state, CE_CHIP_READY);
    k.dead = 1;
    steps(&c, &m, &ms, 100);
    EQ(c.init_attempts, 3);
    EQ(c.init_error, -1);
    EQ(c.ready, 0);
    EQ(c.need_init, 1);
    EQ(c.wd_running, 0);
    n0 = m.n;
    steps(&c, &m, &ms, 100);
    /* only the (failing) diagnostic refresh may still talk, no key-on traffic */
    EQ(c.init_attempts, 3);
    EQ(c.init_cnt, 0);
    (void)n0;
    /* key off and on: a fresh budget */
    k.dead = 0;
    ce_l9779_set_power_stage(&c, 0);
    steps(&c, &m, &ms, 30);
    EQ(c.power_stage_applied, 0);
    ce_l9779_set_power_stage(&c, 1);
    steps(&c, &m, &ms, 100);
    EQ(c.ready, 1);
    EQ(c.need_init, 0);
    EQ(c.init_attempts, 1);
    mix_frames(&m);
}

static void test_power_stage(void)
{
    static l9 k;
    static mock m;
    static ce_l9779 c;
    p_u32 ms = 0;
    unsigned n0, stops;

    setup(&k, &m, &c, 1, 0);
    EQ(ce_l9779_start(&c, &m.hw, 0), 0);
    steps(&c, &m, &ms, 100);
    EQ(c.ready, 1);
    stops = m.wd_stops;
    n0 = m.n;
    ce_l9779_set_power_stage(&c, 0);
    steps(&c, &m, &ms, 5);
    /* the watchdog stops, then CONFIG_REG6 = PSOFF (0x16) */
    EQ(m.wd_stops, stops + 1);
    EQ(c.wd_running, 0);
    CHECK(m.n > n0);
    EQ(m.tx[n0], pw((0x06u << 10) | (0x16u << 1)));
    EQ(c.ready, 0);
    /* the watchdog interrupt does nothing now */
    n0 = m.n;
    ce_l9779_wd_isr(&c, &m.hw, 1000000UL);
    EQ(m.n, n0);
    /* no output writes while off */
    EQ(ce_l9779_write(&c, &m.hw, 12, 1), 0);
    steps(&c, &m, &ms, 20);
    EQ(c.o_dirty, 1);
    /* back on: the init runs again and the output is written */
    ce_l9779_set_power_stage(&c, 1);
    steps(&c, &m, &ms, 100);
    EQ(c.ready, 1);
    EQ(c.o_dirty, 0);
    EQ(c.init_cnt, 2);
    EQ(c.wd_running, 1);
    mix_frames(&m);
}

static void test_outputs(void)
{
    static l9 k;
    static mock m;
    static ce_l9779 c;
    p_u32 ms = 0;
    unsigned n0;
    ce_l9779_regs r;

    setup(&k, &m, &c, 1, 0x0f3);     /* IGN1..4 and OUT3.. wired; OUT1, OUT2 not */
    EQ(ce_l9779_start(&c, &m.hw, 0), 0);
    steps(&c, &m, &ms, 100);
    EQ(c.ready, 1);
    EQ(c.o_oe_mask, 0xfffff8f3UL);

    /* a direct output: the pin only; one without a pin is refused */
    EQ(ce_l9779_write(&c, &m.hw, 1, 1), 0);
    EQ(m.pin_level[1], 1);
    EQ(ce_l9779_write(&c, &m.hw, 8, 1), -1);
    EQ(ce_l9779_write(&c, &m.hw, 33, 1), -1);
    EQ(ce_l9779_write(&c, &m.hw, 32, 1), 0);
    n0 = m.n;
    steps(&c, &m, &ms, 20);

    /* a SPI output: OUT13 (pin 16) and OUT20 (pin 23) */
    n0 = m.n;
    EQ(ce_l9779_write(&c, &m.hw, 16, 1), 0);
    EQ(ce_l9779_write(&c, &m.hw, 23, 1), 0);
    EQ(c.o_dirty, 1);
    steps(&c, &m, &ms, 20);
    EQ(c.o_dirty, 0);
    ce_l9779_pack_output(&r, c.o_state, c.o_oe_mask);
    /* OUT13 is bit 4 of control 2, OUT20 bit 2 of control 0 */
    EQ(r.control[2] & 0x10, 0x10);
    EQ(r.control[0] & 0x04, 0x04);
    EQ(m.tx[n0], pw((0x08u << 10) | ((unsigned)r.control[0] << 1)));
    EQ(m.tx[n0 + 1], pw((0x09u << 10) | ((unsigned)r.control[1] << 1)));
    EQ(m.tx[n0 + 2], pw((0x0au << 10) | ((unsigned)r.control[2] << 1)));
    EQ(m.tx[n0 + 3], pw((0x0bu << 10) | ((unsigned)r.control[3] << 1)));
    EQ(c.o_data_cached, r.enabled_state);

    /* a failed write (bad parity in the reply) is retried from its first frame */
    k.corrupt = 1;
    n0 = m.n;
    EQ(ce_l9779_write(&c, &m.hw, 17, 1), 0);
    steps(&c, &m, &ms, 2);
    steps(&c, &m, &ms, 30);
    EQ(c.spi_err_parity, 1);
    EQ(c.o_dirty, 0);
    ce_l9779_pack_output(&r, c.o_state, c.o_oe_mask);
    {
        unsigned i, j, found[4];

        for (j = 0; j < 4; j++) {
            found[j] = 0;
            for (i = n0; i < m.n; i++)
                if (m.tx[i] == pw((0x08u + j) << 10 | (unsigned)r.control[j] << 1))
                    found[j]++;
        }
        /* the chip answers a frame with the next one: the corrupted reply (to CONTR0)
         * arrives while CONTR1 completes, which is where the update fails. The retry
         * sends all four frames again from the start, so CONTR0 and 1 appear twice */
        EQ(found[0], 2);
        EQ(found[1], 2);
        EQ(found[2], 1);
        EQ(found[3], 1);
        for (j = 0; j < 6; j++) {
            static const unsigned order[6] = {0, 1, 0, 1, 2, 3};

            EQ(m.tx[n0 + j], pw((0x08u + order[j]) << 10 | (unsigned)r.control[order[j]] << 1));
        }
        EQ(m.rx[n0 + 1] != pw(m.rx[n0 + 1]), 1);        /* the bad parity word */
        EQ(m.rx[n0 + 2], pw(m.rx[n0 + 2]));
    }
    EQ(c.o_data_cached, r.enabled_state);
    mix_frames(&m);
}

static void test_diag(void)
{
    static l9 k;
    static mock m;
    static ce_l9779 c;
    p_u32 ms = 0;
    unsigned i;

    setup(&k, &m, &c, 1, 0);
    /* DIA_REG8 (sub 8) holds IGN1..4: 3 = ok, 2 = short to battery, 1 = open, 0 = short
     * to ground; DIA_REG1 OUT1..4 = pins 4..7; REG9 bit 7 is KEY_ON */
    k.reg[8] = 0x3 | (0x2 << 2) | (0x1 << 4) | (0x0 << 6);
    k.reg[1] = 0x3 | (0x3 << 2) | (0x1 << 4) | (0x2 << 6);
    k.reg[3] = 0xff;
    k.reg[9] = 0x80;
    k.reg[10] = 0x00;
    EQ(ce_l9779_start(&c, &m.hw, 0), 0);
    EQ(ce_l9779_diag(&c, 0), CE_PIN_UNKNOWN);   /* nothing read yet */
    EQ(ce_l9779_read(&c, 33), -1);
    steps(&c, &m, &ms, 400);
    EQ(c.dia10_valid, 1);
    EQ(c.key_on_valid, 1);
    EQ(ce_l9779_read(&c, 33), 1);
    EQ(ce_l9779_read(&c, 5), -1);
    EQ(ce_l9779_read(&c, 40), -1);
    EQ(ce_l9779_diag(&c, 0), CE_PIN_OK);
    EQ(ce_l9779_diag(&c, 1), CE_PIN_SHORT_TO_BAT);
    EQ(ce_l9779_diag(&c, 2), CE_PIN_OPEN);
    EQ(ce_l9779_diag(&c, 3), CE_PIN_SHORT_TO_GND);
    EQ(ce_l9779_diag(&c, 4), CE_PIN_OK);
    EQ(ce_l9779_diag(&c, 6), CE_PIN_OPEN);
    EQ(ce_l9779_diag(&c, 7), CE_PIN_SHORT_TO_BAT);
    EQ(ce_l9779_diag(&c, 11), CE_PIN_UNKNOWN);          /* no diagnostic there */
    EQ(ce_l9779_diag(&c, 32), CE_PIN_UNKNOWN);
    EQ(ce_l9779_diag(&c, 33), CE_PIN_OK);               /* the input */
    EQ(ce_l9779_diag(&c, 34), CE_PIN_UNKNOWN);
    /* OUT15..18 = pins 18..21 are in DIA_REG4 (sub 4: index 3 = sub 4?) see location table */
    for (i = 0; i < 34; i++)
        t_mix_u32((p_u32)ce_l9779_diag(&c, i));

    /* key off in REG9 */
    k.reg[9] = 0x00;
    steps(&c, &m, &ms, 400);
    EQ(ce_l9779_read(&c, 33), 0);
    mix_frames(&m);
}

static void test_heal(void)
{
    static l9 k;
    static mock m;
    static ce_l9779 c;
    p_u32 ms = 0;
    unsigned n0;
    p_u32 h;

    setup(&k, &m, &c, 1, 0);
    EQ(ce_l9779_start(&c, &m.hw, 0), 0);
    steps(&c, &m, &ms, 400);
    EQ(c.ready, 1);
    EQ(c.heal_cnt, 0);

    /* OUT_DIS without a reset event: START_REACT again, then the outputs */
    k.reg[10] = 0x02;
    n0 = m.n;
    steps(&c, &m, &ms, 150);
    EQ(c.out_dis_latched, 1);
    EQ(c.heal_cnt, 1);
    EQ(c.init_cnt, 1);
    {
        unsigned i, found = 0;

        for (i = n0; i < m.n; i++)
            if (m.tx[i] == pw((0x0du << 10) | (2u << 1)))
                found++;
        EQ(found, 1);
    }
    /* OUT_DIS stays: retried every 200 ms at most */
    h = c.heal_cnt;
    steps(&c, &m, &ms, 700);
    CHECK(c.heal_cnt >= h + 2);
    CHECK(c.heal_cnt <= h + 4);

    /* OUT_DIS with a smart reset (TNL_RST): the whole configuration again */
    k.reg[10] = 0x82;
    h = c.heal_cnt;
    steps(&c, &m, &ms, 300);
    CHECK(c.heal_cnt > h);
    EQ(c.init_cnt >= 2, 1);

    /* cleared */
    k.reg[10] = 0x00;
    steps(&c, &m, &ms, 400);
    EQ(c.out_dis_latched, 0);
    h = c.heal_cnt;
    steps(&c, &m, &ms, 400);
    EQ(c.heal_cnt, h);
    mix_frames(&m);
}

static void feed(ce_l9779 *c, mock *m, p_u32 *us, p_u32 dt)
{
    *us += dt;
    ce_l9779_wd_isr(c, &m->hw, *us);
}

static void test_watchdog(void)
{
    static l9 k;
    static mock m;
    static ce_l9779 c;
    p_u32 ms = 0, us = 500000UL;
    unsigned n0, i;
    ce_l9779_wda w;
    p_u8 q5[4];

    setup(&k, &m, &c, 1, 0);
    EQ(ce_l9779_get_wda(&c, &w), 1);
    EQ(ce_l9779_start(&c, &m.hw, 0), 0);
    steps(&c, &m, &ms, 100);
    EQ(c.ready, 1);
    EQ(m.wd_on, 1);

    /* question 5: the four answers of the table, after the four reads */
    k.wd_q = 5;
    k.wd_ec = 2;
    n0 = m.n;
    k.nans = 0;
    feed(&c, &m, &us, 27000);
    EQ(m.n, n0 + 8);
    EQ(m.tx[n0 + 0], pw((0x10u << 10) | (0x0fu << 1)));
    EQ(m.tx[n0 + 1], pw((0x10u << 10) | (0x0eu << 1)));
    EQ(m.tx[n0 + 2], pw((0x10u << 10) | (0x0fu << 1)));
    EQ(m.tx[n0 + 3], pw((0x10u << 10) | (0x0fu << 1)));
    for (i = 0; i < 4; i++) {
        q5[i] = ce_l9779_wda_responses[5][i];
        EQ(m.tx[n0 + 4 + i], pw((0x0eu << 10) | ((unsigned)q5[i] << 1)));
        EQ(k.answers[i], q5[i]);
        EQ(m.isr[n0 + 4 + i], 1);
    }
    EQ(c.wd_ok_cnt, 1);
    EQ(c.wd_last_req, 5);
    EQ(c.wd_last_ec, 2);
    EQ(m.burst_max, 1);
    EQ(m.burst_depth, 0);
    EQ(m.wd_ticks, (27000 - 80 + 3) / 4);
    EQ(c.wd_prev_cycle_clean, 1);

    /* the cycle before was clean (the interval before it is not known yet, so it counts):
     * the chip reports "late" (REQUHI bit 0): the delay goes up 5 ms */
    k.wd_requhi = 0xc1;
    feed(&c, &m, &us, 27000);
    EQ(c.wd_timing_miss_cnt, 1);
    EQ(c.wd_delay_ms, 32);
    EQ(m.wd_ticks, (32000 - 80 + 3) / 4);
    /* "no response" (bit 1) wins over late and steps back */
    k.wd_requhi = 0xc3;
    feed(&c, &m, &us, 32000);
    EQ(c.wd_timing_miss_cnt, 2);
    EQ(c.wd_delay_ms, 27);
    /* the timer fired at the wrong time (3 ms after the last one): the next verdict is
     * not trusted, no adaptation */
    k.wd_requhi = 0xc0;
    feed(&c, &m, &us, 3000);
    k.wd_requhi = 0xc1;
    feed(&c, &m, &us, 27000);
    EQ(c.wd_delay_ms, 27);
    EQ(c.wd_timing_miss_cnt, 2);
    /* wrong answer flags (0x04): back to the initial delay */
    k.wd_requhi = 0xc4;
    c.wd_delay_ms = 30;
    feed(&c, &m, &us, 27000);
    EQ(c.wd_wrong_cnt, 1);
    EQ(c.wd_delay_ms, 27);

    /* the response counter is not aligned: no answers, delay reset */
    k.wd_requhi = 0x40;
    n0 = m.n;
    feed(&c, &m, &us, 27000);
    EQ(m.n, n0 + 4);
    EQ(c.wd_cnt_bad, 1);

    /* error count saturated for 8 clean cycles: step the delay off its nominal value */
    k.wd_requhi = 0xc0;
    k.wd_ec = 7;
    c.wd_delay_ms = 32;
    c.wd_prev_cycle_clean = 1;
    c.wd_ec_sat_cycles = 0;
    c.wda_fire_period_us = 32000;
    for (i = 0; i < 8; i++)
        feed(&c, &m, &us, 32000);
    CHECK(c.wd_delay_ms != 32);

    /* the interrupt line: kill counted on a rising edge only */
    k.wd_int = 1;
    feed(&c, &m, &us, 27000);
    feed(&c, &m, &us, 27000);
    EQ(c.wd_kill_cnt, 1);
    EQ(ce_l9779_get_wda(&c, &w), 1);
    EQ(w.kill_count, 1);
    EQ(w.wda_int, 1);
    k.wd_int = 0;
    k.wd_ec = 0;

    /* the bus is busy with a thread frame: deferred 1 ms */
    c.spi_busy = 1;
    n0 = m.n;
    i = m.wd_arms;
    feed(&c, &m, &us, 27000);
    EQ(m.n, n0);
    EQ(c.wd_defer_cnt, 1);
    EQ(m.wd_ticks, (1000 - 80 + 3) / 4);
    EQ(m.wd_arms, i + 1);
    c.spi_busy = 0;

    /* a frame that times out in the interrupt: failure, retry in 10 ms */
    m.isr_fail = 1;
    feed(&c, &m, &us, 27000);
    EQ(c.wd_fail_cnt, 1);
    EQ(c.wd_poll_timeouts, 1);
    EQ(m.wd_ticks, (10000 - 80 + 3) / 4);
    m.isr_fail = 0;
    mix_frames(&m);
}


/* the watchdog interrupt fires between the frames of the thread's scripts, with a slow
 * bus (a frame needs a done() call more) and chips answering one or two frames late: the
 * diagnostics, the key-on input and the answer bytes all stay right */
static p_u32 interleave(unsigned delay, unsigned latency, unsigned phase)
{
    static l9 k;
    static mock m;
    static ce_l9779 c;
    p_u32 ms = 0, us = 500000UL;
    unsigned i, n;
    ce_l9779_wda w;

    setup(&k, &m, &c, delay, 0);
    m.latency = latency;
    k.reg[8] = 0x3 | (0x2 << 2) | (0x1 << 4) | (0x0 << 6);
    k.reg[1] = 0x3 | (0x3 << 2) | (0x1 << 4) | (0x2 << 6);
    k.reg[9] = 0x80;
    k.wd_q = 5;
    EQ(ce_l9779_start(&c, &m.hw, 0), 0);
    for (n = 0; n < 3000; n++) {
        /* the interrupt every 27 steps (27 ms), at a different place of the scripts for
         * each phase */
        if (n % 27 == phase) {
            us += 27000;
            ce_l9779_wd_isr(&c, &m.hw, us);
        }
        ce_l9779_step(&c, &m.hw, ms);
        ms++;
    }
    EQ(c.ready, 1);
    EQ(m.overlap, 0);
    EQ(m.burst_depth, 0);
    EQ(ce_l9779_get_wda(&c, &w), 1);
    CHECK(w.ok + w.defer_count > 80);
    EQ(w.fail, 0);
    EQ(w.wrong_count, 0);
    EQ(c.dia10_valid, 1);
    EQ(c.key_on_valid, 1);
    EQ(ce_l9779_read(&c, 33), 1);
    EQ(ce_l9779_diag(&c, 0), CE_PIN_OK);
    EQ(ce_l9779_diag(&c, 1), CE_PIN_SHORT_TO_BAT);
    EQ(ce_l9779_diag(&c, 2), CE_PIN_OPEN);
    EQ(ce_l9779_diag(&c, 3), CE_PIN_SHORT_TO_GND);
    EQ(ce_l9779_diag(&c, 6), CE_PIN_OPEN);
    EQ(ce_l9779_diag(&c, 7), CE_PIN_SHORT_TO_BAT);
    /* the answer bytes arrive in groups of four, the table row of question 5 */
    CHECK(k.nans >= 4);
    for (i = 0; i + 3 < k.nans && i + 3 < 64; i += 4) {
        unsigned j;

        for (j = 0; j < 4; j++)
            EQ(k.answers[i + j], ce_l9779_wda_responses[5][j]);
    }
    return w.defer_count;
}

static void test_watchdog_interleave(void)
{
    unsigned phase;
    p_u32 deferred = 0;

    for (phase = 0; phase < 27; phase++) {
        (void)interleave(1, 0, phase);
        deferred += interleave(1, 1, phase);
        (void)interleave(2, 0, phase);
        deferred += interleave(2, 1, phase);
        deferred += interleave(2, 2, phase);
    }
    /* with a frame in flight at the interrupt (latency > 0) the burst is deferred 1 ms
     * and not lost: it did happen for some phases */
    CHECK(deferred > 0);
}

/* the diagnostic refresh keeps the bus free when the burst is less than 2 ms (500 ticks)
 * away, and runs when it is not */
static void test_burst_imminent(void)
{
    static l9 k;
    static mock m;
    static ce_l9779 c;
    p_u32 ms = 0;
    unsigned n0;

    setup(&k, &m, &c, 1, 0);
    EQ(ce_l9779_start(&c, &m.hw, 0), 0);
    steps(&c, &m, &ms, 100);
    EQ(c.ready, 1);
    EQ(c.wd_running, 1);

    /* let the pending refresh finish, then the next one is due at diag_ts */
    steps(&c, &m, &ms, 300);
    m.wd_left_v = 499;
    n0 = m.n;
    steps(&c, &m, &ms, 400);
    /* no diag read (address 0x10) frames while the burst is imminent */
    {
        unsigned i, reads = 0;

        for (i = n0; i < m.n; i++)
            if (((m.tx[i] >> 10) & 0x1fu) == 0x10u)
                reads++;
        EQ(reads, 0);
    }
    EQ(c.diag_pending > 0, 1);
    m.wd_left_v = 500;
    n0 = m.n;
    steps(&c, &m, &ms, 100);
    CHECK(m.n > n0);
    EQ(((m.tx[n0] >> 10) & 0x1fu), 0x10u);
}

void test_l9779(void)
{
    test_helpers();
    test_key_on();
    test_two_frame_delay();
    test_failures();
    test_power_stage();
    test_outputs();
    test_diag();
    test_heal();
    test_watchdog();
    test_watchdog_interleave();
    test_burst_imminent();
}
