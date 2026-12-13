/* test_mc33810.c - the MC33810 driver against an emulated chip: the exact SPI frames of
 * rusEFI's mc33810.cpp (chip_init, update_output_and_diag), the failure paths, the
 * reply statistics, SPKDUR spark timing and getDiag. rusEFI has no unit test for this
 * driver (it needs ChibiOS); the command words are compared with rusEFI's own MC_CMD_*
 * macros (chip_gold.h). */
#include "chip_mock.h"
#include "chip_gold.h"
#include "ce_mc33810.h"
#include "ce_cfg.h"

/* the tune the driver reads its settings from: the factory tune (rusEFI's defaults) */
static ce_cfg T;

typedef struct mcchip {
    p_u16 prev;
    p_u16 status;           /* the ALL STATUS RESPONSE */
    p_u16 regs[16];
    p_u16 ack;              /* the answer to the SPI check */
    int dead;
} mcchip;

static p_u16 mc_chip(void *self, p_u16 tx)
{
    mcchip *c = (mcchip *)self;
    p_u16 rx;

    if (c->dead)
        return 0xffffu;
    if (c->prev == 0x0f00u)
        rx = c->ack;
    else if (((unsigned)c->prev & 0xff0fu) == 0x0a00u)
        rx = c->regs[((unsigned)c->prev >> 4) & 0xfu];
    else
        rx = c->status;
    c->prev = tx;
    return rx;
}

static void steps(ce_mc33810 *c, mock *m, p_u32 *ms, p_u32 n)
{
    p_u32 i;

    for (i = 0; i < n; i++) {
        ce_mc33810_step(c, &m->hw, *ms);
        (*ms)++;
    }
}

static void setup(mcchip *k, mock *m, ce_mc33810 *c, const ce_mc33810_cfg *cfg)
{
    unsigned i;

    k->prev = 0xf000u;
    k->status = 0x0000u;
    for (i = 0; i < 16; i++)
        k->regs[i] = 0;
    k->ack = 0x0d0au;
    k->dead = 0;
    mock_init(m, mc_chip, k);
    c->drv_state = CE_CHIP_DISABLED;
    EQ(ce_mc33810_add(c, cfg, &T), 0);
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
    static const unsigned v[6] = {0x00, 0x0f, 0xa5, 0x1ff, 0xfff, 0x1234};

    for (i = 0; i < 6; i++) {
        EQ(ce_mc33810_cmd_mode_select(v[i]), gold_mc[i][0]);
        EQ(ce_mc33810_cmd_driver_en(v[i]), gold_mc[i][1]);
        EQ(ce_mc33810_cmd_spark(v[i]), gold_mc[i][2]);
        EQ(ce_mc33810_cmd_dac(v[i]), gold_mc[i][3]);
        EQ(ce_mc33810_cmd_read_reg(v[i] & 0xf), gold_mc[i][4]);
    }
    /* getMc33810maxDwellTimer() */
    EQ(ce_mc33810_max_dwell_ms(CE_MC33810_DWELL_2MS), 2);
    EQ(ce_mc33810_max_dwell_ms(CE_MC33810_DWELL_4MS), 4);
    EQ(ce_mc33810_max_dwell_ms(CE_MC33810_DWELL_8MS), 8);
    EQ(ce_mc33810_max_dwell_ms(CE_MC33810_DWELL_16MS), 16);
    EQ(ce_mc33810_max_dwell_ms(CE_MC33810_DWELL_32MS), 32);
    EQ(ce_mc33810_max_dwell_ms(CE_MC33810_DWELL_64MS), 64);
    EQ(ce_mc33810_max_dwell_ms(9), 0);
}

static void test_init_frames(void)
{
    static mcchip k;
    static mock m;
    static ce_mc33810 c;
    ce_mc33810_cfg cfg;
    p_u32 ms = 0;
    unsigned i, n0;
    /* defaults (8 ms dwell, 5.5 A nominal, 14 A max): SPI check, revision, status, then
     * spark / DAC / mode select, then the output update */
    static const p_u16 want[15] = {
        0x0f00u, 0x0af0u, 0x0a00u, 0x450du, 0x688au, 0x1000u,
        0x3000u, 0x0a10u, 0x0a20u, 0x0a30u, 0x0a40u, 0x0a00u
    };

    ce_mc33810_defaults(&cfg);
    ce_cfg_defaults(&T);
    cfg.direct_present = 0xff;
    cfg.has_en = 1;
    setup(&k, &m, &c, &cfg);
    EQ(ce_mc33810_add(&c, &cfg, &T), -13);
    EQ(ce_mc33810_start(&c, &m.hw, 0), 0);
    EQ(ce_mc33810_start(&c, &m.hw, 0), -1);
    /* EN high (disabled) and the 8 direct inputs low, before any frame */
    EQ(mock_pin_count(&m, CE_CHIP_PIN_EN), 1);
    EQ(m.pin_level[16 - 16], 0);
    EQ(c.drv_state, CE_CHIP_READY);
    EQ(c.need_init, 1);

    /* rusEFI's thread sleeps 2 ms first */
    steps(&c, &m, &ms, 2);
    EQ(m.n, 0);
    steps(&c, &m, &ms, 30);
    EQ(c.need_init, 0);
    EQ(c.had_successful_init, 1);
    EQ(c.init_err, 0);
    EQ(c.init_cnt, 1);
    EQ(c.alive_cnt, 1);
    EQ(m.n, 12);
    for (i = 0; i < 12 && i < m.n; i++)
        EQ(m.tx[i], want[i]);
    EQ(m.overlap, 0);
    /* EN went low when the setup frames were through (after frame 6) */
    EQ(mock_pin_count(&m, CE_CHIP_PIN_EN), 2);
    EQ(m.pins[m.npins - 1].which, CE_CHIP_PIN_EN);
    EQ(m.pins[m.npins - 1].level, 0);
    EQ(m.pins[m.npins - 1].at_frame, 6);
    mix_frames(&m);

    /* every 100 ms the update alone */
    n0 = m.n;
    steps(&c, &m, &ms, 105);
    EQ(m.n, n0 + 6);
    EQ(m.tx[n0], 0x3000);
    EQ(m.tx[n0 + 5], 0x0a00);
    EQ(c.alive_cnt, 2);
    EQ(c.init_cnt, 1);

    /* a forced init (mc33810_req_init) repeats it */
    ce_mc33810_req_init(&c);
    n0 = m.n;
    steps(&c, &m, &ms, 105);
    EQ(m.n, n0 + 12);
    EQ(m.tx[n0], 0x0f00);
    EQ(m.tx[n0 + 3], 0x450d);
    EQ(c.init_cnt, 2);
}

static void test_init_settings(void)
{
    static mcchip k;
    static mock m;
    static ce_mc33810 c;
    ce_mc33810_cfg cfg;
    p_u32 ms = 0;

    ce_mc33810_defaults(&cfg);
    ce_cfg_defaults(&T);
    T.mc33810maxDwellTimer = CE_MC33810_DWELL_64MS;      /* 5 */
    T.mc33810Nomi = 43;                         /* 10.75 A: (10.75 - 3) / 0.25 = 31 */
    T.mc33810Maxi = 21;                         /* 15 */
    ce_cfg_bit_set(&T, CE_BI_mc33810Gpgd0Mode, 1);                     /* GD0 and GD2 */
    ce_cfg_bit_set(&T, CE_BI_mc33810Gpgd2Mode, 1);
    ce_cfg_bit_set(&T, CE_BI_mc33810DisableRecoveryMode, 1);
    setup(&k, &m, &c, &cfg);
    EQ(ce_mc33810_start(&c, &m.hw, 0), 0);
    steps(&c, &m, &ms, 30);
    EQ(m.n, 12);
    /* spark: 5 << 9 | 1 << 8 | 3 << 2 | 1 = 0xb0d */
    EQ(m.tx[3], 0x4b0d);
    /* DAC: 31 | 4 << 5 | 15 << 8 = 0xf9f */
    EQ(m.tx[4], 0x6f9f);
    /* mode: GPGD modes at [11:8], recovery bit 6 */
    EQ(m.tx[5], 0x1540);
    EQ(c.o_gpgd_mask, 0x50);

    /* out of range currents fall back to the defaults (5.5 A and 14 A) */
    ms = 0;
    T.mc33810Nomi = 8;                          /* 2.0 A: raw values the tune would refuse */
    T.mc33810Maxi = 22;
    c.drv_state = CE_CHIP_DISABLED;
    setup(&k, &m, &c, &cfg);
    EQ(ce_mc33810_start(&c, &m.hw, 0), 0);
    steps(&c, &m, &ms, 30);
    EQ(m.tx[4], 0x688a);
    T.mc33810Nomi = 12;                         /* 3.0 A */
    T.mc33810Maxi = 6;
    ms = 0;
    c.drv_state = CE_CHIP_DISABLED;
    setup(&k, &m, &c, &cfg);
    EQ(ce_mc33810_start(&c, &m.hw, 0), 0);
    steps(&c, &m, &ms, 30);
    EQ(m.tx[4], 0x6080);
    mix_frames(&m);
}

static void test_failures(void)
{
    static mcchip k;
    static mock m;
    static ce_mc33810 c;
    ce_mc33810_cfg cfg;
    p_u32 ms = 0;
    unsigned n0;

    ce_mc33810_defaults(&cfg);
    ce_cfg_defaults(&T);
    cfg.has_en = 1;

    /* no power: every reply is 0xffff */
    setup(&k, &m, &c, &cfg);
    k.dead = 1;
    EQ(ce_mc33810_start(&c, &m.hw, 0), 0);
    steps(&c, &m, &ms, 20);
    EQ(c.need_init, 1);
    EQ(c.init_err, -2);
    EQ(c.last_fail, 1);
    EQ(c.spi_error_cnt, 1);
    /* the update goes on, the init is repeated every cycle */
    EQ(c.alive_cnt, 1);
    EQ(m.n, 2 + 6);
    n0 = m.n;
    steps(&c, &m, &ms, 100);
    EQ(c.init_cnt, 2);
    EQ(c.spi_error_cnt, 2);
    EQ(m.n, n0 + 8);
    /* EN stays high: never enabled */
    EQ(m.pin_level[0], 0);
    EQ(mock_pin_count(&m, CE_CHIP_PIN_EN), 1);
    EQ(m.pins[m.npins - 1].level, 1);

    /* the chip answers, but with a command out of range flag */
    ms = 0;
    setup(&k, &m, &c, &cfg);
    k.ack = 0x4000u;
    EQ(ce_mc33810_start(&c, &m.hw, 0), 0);
    steps(&c, &m, &ms, 20);
    EQ(c.init_err, -2);
    EQ(c.last_fail, 2);

    /* something else */
    ms = 0;
    setup(&k, &m, &c, &cfg);
    k.ack = 0x1234u;
    EQ(ce_mc33810_start(&c, &m.hw, 0), 0);
    steps(&c, &m, &ms, 20);
    EQ(c.last_fail, 3);

    /* the check passes, the reply collected by the third frame says COR */
    ms = 0;
    setup(&k, &m, &c, &cfg);
    k.regs[15] = 0x4000u;      /* the revision register reply, read by the ALL_STAT frame */
    EQ(ce_mc33810_start(&c, &m.hw, 0), 0);
    steps(&c, &m, &ms, 20);
    EQ(c.init_err, -3);
    EQ(c.need_init, 1);
    EQ(c.cor_cnt > 0, 1);
    mix_frames(&m);
}

static void test_statistics(void)
{
    static mcchip k;
    static mock m;
    static ce_mc33810 c;
    ce_mc33810_cfg cfg;
    p_u32 ms = 0;

    ce_mc33810_defaults(&cfg);
    ce_cfg_defaults(&T);
    setup(&k, &m, &c, &cfg);
    /* status response with reset, and SOR (bit 13) */
    k.status = 0x8000u | 0x2000u;
    /* the fault registers reply with OV (bit 13) and LV (bit 12) */
    k.regs[1] = 0x3000u;
    EQ(ce_mc33810_start(&c, &m.hw, 0), 0);
    steps(&c, &m, &ms, 30);
    EQ(c.rst_cnt > 0, 1);
    EQ(c.sor_cnt > 0, 1);
    EQ(c.ov_cnt, 1);
    EQ(c.lv_cnt, 1);
    EQ(c.all_status_updated, 1);
    EQ(c.all_status_value, 0xa000);
    /* the last four registers read: OUT10, OUT32, GPGD, IGN come back one frame late */
    k.regs[1] = 0x0005u;
    k.regs[2] = 0x000au;
    k.regs[3] = 0x0006u;
    k.regs[4] = 0x0123u;
    steps(&c, &m, &ms, 120);
    EQ(c.out_fault[0], 0x0005);
    EQ(c.out_fault[1], 0x000a);
    EQ(c.gp_fault, 0x0006);
    EQ(c.ign_fault, 0x0123);
    mix_frames(&m);
}

static void test_diag(void)
{
    static mcchip k;
    static mock m;
    static ce_mc33810 c;
    ce_mc33810_cfg cfg;
    p_u32 ms = 0;

    ce_mc33810_defaults(&cfg);
    ce_cfg_defaults(&T);
    ce_cfg_bit_set(&T, CE_BI_mc33810Gpgd3Mode, 1);     /* GD3 as general purpose: no IGN mode checks */
    setup(&k, &m, &c, &cfg);
    k.regs[1] = 0x0045u;        /* OUT1: ON open, short to bat; OUT2: short to bat? see below */
    k.regs[2] = 0x0008u;        /* OUT3: overtemp */
    k.regs[3] = 0x0000u | (0x1u << 0) | (0x2u << 2) | (0x3u << 6);
    k.regs[4] = 0x0002u | (0x4u << 3) | (0x1u << 6) | (0x1u << 9);
    EQ(ce_mc33810_start(&c, &m.hw, 0), 0);
    steps(&c, &m, &ms, 30);
    steps(&c, &m, &ms, 110);
    /* out_fault[0] = 0x45: OUT1 nibble 5 (open, short to battery), OUT2 nibble 4 (short to bat) */
    EQ(ce_mc33810_diag(&c, 0), CE_PIN_OPEN | CE_PIN_SHORT_TO_BAT);
    EQ(ce_mc33810_diag(&c, 1), CE_PIN_SHORT_TO_BAT);
    EQ(ce_mc33810_diag(&c, 2), CE_PIN_DRIVER_OVERTEMP);
    EQ(ce_mc33810_diag(&c, 3), CE_PIN_OK);
    /* GP faults: GD0 open, GD1 short to ground, GD3 open + short to ground */
    /* IGN faults: GD0 max dwell (bit 1), GD1 maxi (bit 2 << 3), GD2 open (bit 0 << 6 = bit 6),
     * GD3 open (bit 0 << 9 = bit 9: ignored, GD3 is in GPGD mode) */
    EQ(ce_mc33810_diag(&c, 4), CE_PIN_OPEN | CE_PIN_OVERLOAD);
    EQ(ce_mc33810_diag(&c, 5), CE_PIN_SHORT_TO_GND | CE_PIN_OVERLOAD);
    EQ(ce_mc33810_diag(&c, 6), CE_PIN_OPEN);
    /* GD3 is in GPGD mode: only the common GP faults */
    EQ(ce_mc33810_diag(&c, 7), CE_PIN_OPEN | CE_PIN_SHORT_TO_GND);
    EQ(ce_mc33810_diag(&c, 8), CE_PIN_UNKNOWN);
}

/* the optional lock hook brackets every write's state update; a null hook is allowed */
static void test_lock_hook(void)
{
    static mcchip k;
    static mock m;
    static ce_mc33810 c;
    ce_mc33810_cfg cfg;
    p_u32 ms = 0;

    ce_mc33810_defaults(&cfg);
    ce_cfg_defaults(&T);
    cfg.direct_present = 0xff;
    setup(&k, &m, &c, &cfg);
    EQ(ce_mc33810_start(&c, &m.hw, 0), 0);
    steps(&c, &m, &ms, 30);
    EQ(ce_mc33810_write(&c, &m.hw, 4, 1), 0);
    EQ(ce_mc33810_write(&c, &m.hw, 2, 1), 0);
    EQ(m.lock_cnt, 2);
    EQ(m.lock_depth, 0);
    EQ(ce_mc33810_write(&c, &m.hw, 9, 1), -12);          /* a bad pin takes no lock */
    EQ(m.lock_cnt, 2);
    m.hw.lock = 0;
    EQ(ce_mc33810_write(&c, &m.hw, 3, 1), 0);
    EQ(m.lock_cnt, 2);
}

static void test_spkdur(void)
{
    static mcchip k;
    static mock m;
    static ce_mc33810 c;
    ce_mc33810_cfg cfg;
    p_u32 ms = 0;

    ce_mc33810_defaults(&cfg);
    ce_cfg_defaults(&T);
    cfg.direct_present = 0xff;
    cfg.has_spkdur = 1;
    setup(&k, &m, &c, &cfg);
    EQ(ce_mc33810_start(&c, &m.hw, 0), 0);
    steps(&c, &m, &ms, 30);

    /* a coil: charge, fire, SPKDUR low at 1000 us, high at 3500 us: 2.5 ms */
    EQ(ce_mc33810_write(&c, &m.hw, 4, 1), 0);
    EQ(m.pin_level[4], 1);
    EQ(c.coil_state, CE_MC33810_COIL_IDLE);
    EQ(ce_mc33810_write(&c, &m.hw, 4, 0), 0);
    EQ(m.pin_level[4], 0);
    EQ(c.coil_state, CE_MC33810_COIL_WAIT_SPARK_START);
    EQ(c.spark_fired_mask, 0x10);
    ce_mc33810_on_spkdur(&c, 1000, 0);
    EQ(c.coil_state, CE_MC33810_COIL_WAIT_SPARK_END);
    ce_mc33810_on_spkdur(&c, 3500, 1);
    EQ(c.coil_state, CE_MC33810_COIL_IDLE);
    NEAR((long)(c.spark_duration[0] * 1000.0f), 2500, 1);
    EQ(ce_mc33810_diag(&c, 4), CE_PIN_OK);
    /* spurious edges are ignored while idle */
    ce_mc33810_on_spkdur(&c, 4000, 0);
    EQ(c.coil_state, CE_MC33810_COIL_IDLE);
    EQ(c.spark_sync_err, 0);

    /* a spark of 100 us: oscillating coil, open secondary; across a timer wrap */
    EQ(ce_mc33810_write(&c, &m.hw, 5, 1), 0);
    EQ(ce_mc33810_write(&c, &m.hw, 5, 0), 0);
    ce_mc33810_on_spkdur(&c, 0xffffffceUL, 0);
    ce_mc33810_on_spkdur(&c, 0x00000032UL, 1);
    NEAR((long)(c.spark_duration[1] * 1000.0f), 100, 1);
    EQ(ce_mc33810_diag(&c, 5), CE_PIN_OPEN);
    /* a coil that never fired is not judged */
    EQ(ce_mc33810_diag(&c, 6), CE_PIN_OK);

    /* the falling edge arrives twice: sync error, fault flag, duration zero */
    EQ(ce_mc33810_write(&c, &m.hw, 6, 1), 0);
    EQ(ce_mc33810_write(&c, &m.hw, 6, 0), 0);
    ce_mc33810_on_spkdur(&c, 100, 0);
    ce_mc33810_on_spkdur(&c, 200, 0);
    EQ(c.spark_sync_err, 1);
    EQ(c.coil_state, CE_MC33810_COIL_IDLE);
    EQ(c.spark_fault_mask, 0x40);
    CHECK(ce_mc33810_diag(&c, 6) & CE_PIN_OPEN);

    /* the next coil fires before the previous one got its edges: that one is marked */
    EQ(ce_mc33810_write(&c, &m.hw, 7, 1), 0);
    EQ(ce_mc33810_write(&c, &m.hw, 7, 0), 0);
    EQ(c.coil_state, CE_MC33810_COIL_WAIT_SPARK_START);
    EQ(ce_mc33810_write(&c, &m.hw, 4, 1), 0);
    EQ(ce_mc33810_write(&c, &m.hw, 4, 0), 0);
    EQ(c.spark_fault_mask & 0x80, 0x80);
    EQ(c.active_coil_idx, 0);
    /* a good spark clears the flag of its own coil only */
    ce_mc33810_on_spkdur(&c, 10, 0);
    ce_mc33810_on_spkdur(&c, 2010, 1);
    EQ(c.spark_fault_mask, 0xc0);
    EQ(ce_mc33810_write(&c, &m.hw, 8, 1), -12);

    /* deviation of cefi: a spark of exactly 1 s still counts, 1 s + 1 us is a fault */
    EQ(ce_mc33810_write(&c, &m.hw, 4, 1), 0);
    EQ(ce_mc33810_write(&c, &m.hw, 4, 0), 0);
    ce_mc33810_on_spkdur(&c, 5, 0);
    ce_mc33810_on_spkdur(&c, 1000005UL, 1);
    EQ(c.spark_sync_err, 1);
    NEAR((long)c.spark_duration[0], 1000, 0);
    EQ(c.spark_fault_mask & 0x10, 0);
    EQ(ce_mc33810_write(&c, &m.hw, 4, 1), 0);
    EQ(ce_mc33810_write(&c, &m.hw, 4, 0), 0);
    ce_mc33810_on_spkdur(&c, 5, 0);
    ce_mc33810_on_spkdur(&c, 1000006UL, 1);
    EQ(c.spark_sync_err, 2);
    NEAR((long)(c.spark_duration[0] * 1000.0f), 0, 0);
    EQ(c.spark_fault_mask & 0x10, 0x10);
    EQ(c.coil_state, CE_MC33810_COIL_IDLE);

    /* without SPKDUR wired nothing is tracked */
    cfg.has_spkdur = 0;
    ms = 0;
    c.drv_state = CE_CHIP_DISABLED;
    setup(&k, &m, &c, &cfg);
    EQ(ce_mc33810_write(&c, &m.hw, 4, 1), 0);
    EQ(ce_mc33810_write(&c, &m.hw, 4, 0), 0);
    EQ(c.coil_state, CE_MC33810_COIL_IDLE);
    EQ(c.spark_fired_mask, 0);
}

static void test_spi_outputs(void)
{
    static mcchip k;
    static mock m;
    static ce_mc33810 c;
    ce_mc33810_cfg cfg;
    p_u32 ms = 0;
    unsigned n0;

    /* injectors 0, 1 on direct inputs; 2 and 3 over SPI (DRIVER_EN) */
    ce_mc33810_defaults(&cfg);
    ce_cfg_defaults(&T);
    cfg.direct_present = 0x03;
    setup(&k, &m, &c, &cfg);
    EQ(ce_mc33810_start(&c, &m.hw, 0), 0);
    steps(&c, &m, &ms, 30);
    n0 = m.n;
    EQ(ce_mc33810_write(&c, &m.hw, 0, 1), 0);
    EQ(m.pin_level[0], 1);
    EQ(ce_mc33810_write(&c, &m.hw, 2, 1), 0);
    EQ(ce_mc33810_write(&c, &m.hw, 3, 1), 0);
    steps(&c, &m, &ms, 10);
    EQ(m.n, n0 + 6);
    EQ(m.tx[n0], 0x300c);
    EQ(c.o_state, 0x0d);
    EQ(c.o_state_cached, 0x0c);
    mix_frames(&m);
}

void test_mc33810(void)
{
    test_words();
    test_init_frames();
    test_init_settings();
    test_failures();
    test_lock_hook();
    test_statistics();
    test_diag();
    test_spkdur();
    test_spi_outputs();
}
