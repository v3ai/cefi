/* test_feat.c - the control blocks and engine features beyond basic fuel and spark:
 * PID, software PWM, frequency input, knock DSP, presets, overrun cut, closed-loop
 * fuel, knock retard, A/C and fans, bench test, the output-channel table. */
#include <string.h>
#include "t.h"
#include "ce_can.h"
#include "ce_canio.h"
#include "p_util.h"

/* ---------------------------------------------------------------- blocks */

static void test_pid(void)
{
    ce_pid p;
    int i;
    p_s32 out = 0;

    ce_pid_reset(&p);
    EQ(ce_pid_run(&p, 2000L, 0L, 0L, 25L, 10u, -500L, 500L), 50);       /* P only */
    ce_pid_reset(&p);
    for (i = 0; i < 1000; i++)
        out = ce_pid_run(&p, 0L, 100000L, 0L, 100L, 10u, -200L, 300L);
    EQ(out, 300);                                  /* the integral stops at the limit */
    out = ce_pid_run(&p, 0L, 100000L, 0L, -100L, 10u, -200L, 300L);
    CHECK(out < 300);                              /* and comes straight back off it */
    ce_pid_reset(&p);
    (void)ce_pid_run(&p, 0L, 0L, 1L, 0L, 10u, -500L, 500L);
    EQ(ce_pid_run(&p, 0L, 0L, 1L, 50L, 10u, -500L, 500L), 5);             /* D: 1 x 50 / 10 ms */
    t_mix_u32((p_u32)out);
}

static void test_pwm(void)
{
    ce_pwm p;
    p_u32 m, nx;

    ce_pwm_init(&p);
    ce_pwm_set(&p, 0, 100u, 250L, 1000u);          /* 100 Hz, 25 % */
    ce_pwm_set(&p, 3, 0u, 600L, 1000u);            /* on/off, on */
    ce_pwm_set(&p, 4, 250u, 1000L, 1000u);         /* 100 %: static high */
    m = ce_pwm_run(&p, 1000u, &nx);
    EQ(m, 0x19u);
    EQ(nx, 3500u);
    m = ce_pwm_run(&p, 3500u, &nx);
    EQ(m, 0x18u);
    EQ(nx, 11000u);
    ce_pwm_set(&p, 0, 100u, 500L, 5000u);          /* new duty: from the next period */
    m = ce_pwm_run(&p, 11000u, &nx);
    EQ(m, 0x19u);
    EQ(nx, 16000u);
    ce_pwm_set(&p, 0, 100u, 0L, 12000u);           /* 0 %: static low at once */
    m = ce_pwm_run(&p, 12000u, &nx);
    EQ(m, 0x18u);
    t_mix_u32(m);
}

static void test_freq(void)
{
    ce_freq f;
    p_u32 t = 0xFFFFF000UL;                        /* across the clock wrap */
    int i;

    memset(&f, 0, sizeof(f));
    EQ(ce_freq_hz100(&f, t, 100000u), 0);
    for (i = 0; i < 5; i++) {
        ce_freq_edge(&f, t);
        t += 10000u;                               /* 100 Hz */
    }
    EQ(ce_freq_hz100(&f, t - 5000u, 100000u), 10000);
    EQ(ce_freq_hz100(&f, t + 20000u, 100000u), 0); /* stopped */
}

static void tone(p_u16 *x, int n, p_s32 amp, p_u32 hz, p_u32 fs)
{
    int i;
    for (i = 0; i < n; i++)
        x[i] = (p_u16)(2048L + ce_muldiv(amp, ce_cos_q14(hz * (p_u32)i, fs), 16384L));
}

static p_u16 buf[512];

static void test_dsp(void)
{
    p_s32 coeff = 2L * ce_cos_q14(7350u, 218750u), on, off;

    EQ(ce_cos_q14(0u, 1u), 16384);
    NEAR(ce_cos_q14(1u, 4u), 0, 1);
    EQ(ce_cos_q14(1u, 2u), -16384);
    NEAR(ce_cos_q14(1u, 8u), 11585, 2);
    NEAR(ce_cos_q14(1u, 6u), 8192, 2);
    NEAR(ce_cos_q14(5u, 6u), 8192, 2);
    EQ(ce_db10(1u), 0);
    NEAR(ce_db10(2u), 30, 1);
    NEAR(ce_db10(10u), 100, 1);
    NEAR(ce_db10(1000000u), 600, 1);
    EQ(ce_isqrt64(1000000u), 1000);
    EQ(ce_isqrt64(999999u), 999);

    tone(buf, 512, 1000L, 7350u, 218750u);
    on = ce_goertzel_db10(buf, 512, coeff);
    NEAR(on, 600, 10);                             /* amplitude 1000 counts = 60 dB */
    tone(buf, 512, 1000L, 2000u, 218750u);
    off = ce_goertzel_db10(buf, 512, coeff);
    CHECK(off < on - 200);                         /* 20 dB down off the knock frequency */
    t_mix_u32((p_u32)on);
    t_mix_u32((p_u32)off);
}

static void test_presets(void)
{
    static ce_cfg c;
    int p;

    ce_cfg_defaults(&c);                           /* a preset applies on top of a tune */
    for (p = 1; p <= CE_NPRESETS; p++) {
        CHECK(ce_cfg_preset(&c, p));
        EQ(ce_cfg_check(&c), 0);
        t_mix((const unsigned char *)&c.inj_flow, sizeof(c.inj_flow));
    }
    CHECK(!ce_cfg_preset(&c, 0));
    CHECK(!ce_cfg_preset(&c, CE_NPRESETS + 1));
    (void)ce_cfg_preset(&c, CE_PRESET_NB2);
    EQ(c.trigger_type, CE_TRIG_NB);
    EQ(c.out_mainrly, CE_FN_MAIN);
    EQ(c.out_vvt, CE_FN_VVT);
    CHECK(c.ign_sense);
}

/* ---------------------------------------------------------------- engine rig */

typedef struct rig {
    ce_cfg c;
    ce_engine e;
    p_u16 adc[CE_NAN];
    p_u32 ms;
    int published;
} rig;

static rig R;

static p_u16 counts(p_s32 mv, p_s32 div)
{
    return (p_u16)ce_udiv_round((p_u64)mv * 4095000UL, (p_u64)3300UL * (p_u64)div);
}

static void rig_init(rig *r)
{
    memset(r, 0, sizeof(*r));
    ce_cfg_defaults(&r->c);
    r->c.stft_delay = 0;
    r->c.ase_time = 0;
    r->adc[CE_AN_VBAT] = counts(14000, 5853);
    r->adc[CE_AN_VIGN] = counts(14000, 5853);
    r->adc[CE_AN_MAP] = counts(457, 1560);         /* 40 kPa */
    r->adc[CE_AN_CLT] = counts(523, 1560);         /* 80 C */
    r->adc[CE_AN_IAT] = counts(2198, 1560);        /* 20 C */
    r->adc[CE_AN_TPS] = counts(500, 1560);         /* closed */
}

static void rig_start(rig *r)
{
    ce_engine_init(&r->e, &r->c);
}

static void rig_map(rig *r, p_s32 kpa10)
{
    r->adc[CE_AN_MAP] = counts(200L + ce_muldiv(kpa10, 4500L, 7000L), 1560);
}

static void rig_tps(rig *r, p_s32 pct10)
{
    r->adc[CE_AN_TPS] = counts(500L + ce_muldiv(pct10, 4000L, 1000L), 1560);
}

/* run the slow loop every 10 ms for `ms` at `rpm` (the crank decoder is faked) */
static void rig_run(rig *r, p_u32 rpm, p_u32 ms)
{
    p_u32 end = r->ms + ms;

    while (ce_time_before(r->ms, end)) {
        r->e.trig.rev_us = rpm ? ce_udiv_round((p_u64)60000000UL, (p_u64)rpm) : 0u;
        r->e.trig.sync = rpm ? CE_SYNC_FULL : CE_SYNC_NONE;
        if (rpm)
            r->e.trig.teeth++;
        ce_engine_slow(&r->e, r->ms, r->ms * 1000u + 7u, r->adc);
        if (ce_engine_publish(&r->e, r->ms * 1000u + 7u))
            r->published++;
        r->e.q.n = 0;                              /* no interrupt side here */
        r->ms += 10u;
    }
}

static void test_dfco(void)
{
    rig *r = &R;

    rig_init(r);
    rig_start(r);
    rig_map(r, 250L);
    rig_run(r, 3000u, 500u);
    CHECK(!r->e.dfco);                             /* not before dfco_delay */
    rig_run(r, 3000u, 1000u);
    CHECK(r->e.dfco);
    CHECK(r->e.next.fuel_cut);
    CHECK(r->e.status & CE_ST_DFCO);
    rig_run(r, 1100u, 50u);                        /* below the resume speed */
    CHECK(!r->e.dfco);
    CHECK(!r->e.next.fuel_cut);
    rig_run(r, 3000u, 200u);
    rig_tps(r, 100L);                              /* throttle: fuel back at once */
    rig_run(r, 3000u, 20u);
    CHECK(!r->e.dfco);
}

static void test_stft(void)
{
    rig *r = &R;
    p_s32 lam, mv;
    p_u32 base;

    rig_init(r);
    r->c.lambda_src = CE_LAM_ANALOG;
    r->c.lam_prot_on = 0;
    rig_start(r);
    rig_map(r, 500L);
    rig_tps(r, 200L);
    r->adc[CE_AN_AFR] = counts(2500, 1560);
    rig_run(r, 2500u, 20u);
    base = r->e.next.fuel_us;
    /* measured lambda 10 % leaner than the target */
    lam = ce_muldiv(r->e.lam1000, 1100L, 1000L);
    mv = ce_muldiv(lam - 680L, 5000L, 681L);
    r->adc[CE_AN_AFR] = counts(mv, 1560);
    rig_run(r, 2500u, 3000u);
    EQ(r->e.stft_region, 1);
    EQ(r->e.stft10, 100);                          /* +10 %, the cruise limit */
    NEAR(r->e.next.fuel_us, ce_muldiv((p_s32)base, 1100L, 1000L), 3);
    CHECK(r->e.status & CE_ST_STFT);
    /* rich: trims back down, then to the -10 % limit */
    lam = ce_muldiv(r->e.lam1000, 850L, 1000L);
    r->adc[CE_AN_AFR] = counts(ce_muldiv(lam - 680L, 5000L, 681L), 1560);
    rig_run(r, 2500u, 6000u);
    EQ(r->e.stft10, -100);
    t_mix_u32(r->e.next.fuel_us);
}

static void test_knock(void)
{
    rig *r = &R;
    p_s32 base1;

    rig_init(r);
    r->c.knock_on = 1;
    rig_start(r);
    rig_map(r, 700L);
    rig_tps(r, 500L);
    rig_run(r, 3000u, 100u);
    base1 = r->e.next.cyl_adv[1];
    tone(buf, 512, 300L, 7350u, 218750u);
    ce_knock_window(&r->e, 1, buf, 512, 218750u);
    EQ(r->e.knock_ret[1], 0);                      /* 49.5 dB: quiet */
    tone(buf, 512, 1800L, 7350u, 218750u);
    ce_knock_window(&r->e, 1, buf, 512, 218750u);
    EQ(r->e.knock_ret[1], 200);                    /* one 2-degree step */
    EQ(r->e.knock_ret[0], 0);
    EQ(r->e.knock_count, 1);
    ce_knock_window(&r->e, 1, buf, 512, 218750u);
    ce_knock_window(&r->e, 1, buf, 512, 218750u);
    ce_knock_window(&r->e, 1, buf, 512, 218750u);
    ce_knock_window(&r->e, 1, buf, 512, 218750u);
    EQ(r->e.knock_ret[1], 800);                    /* up to knock_max */
    rig_run(r, 3000u, 500u);
    CHECK(r->e.status & CE_ST_KNOCK);              /* shown for a second */
    rig_run(r, 3000u, 500u);                       /* recovers 1 deg/s */
    NEAR(r->e.knock_ret[1], 700, 1);
    NEAR(r->e.next.cyl_adv[1], base1 - 700L, 1);
    CHECK(!(r->e.status & CE_ST_KNOCK));
    t_mix_u32((p_u32)r->e.knock_db10);
}

static void test_ac_fan(void)
{
    rig *r = &R;
    p_s32 tgt;

    rig_init(r);
    rig_start(r);
    rig_run(r, 900u, 1000u);
    CHECK(!r->e.ac);
    CHECK(!r->e.fan);
    EQ(r->e.aux_duty[CE_AUX_AC], 0);
    tgt = r->e.idle_tgt;
    r->e.din &= ~CE_DIN_AC;                        /* the switch pulls to ground */
    rig_run(r, 900u, 300u);
    CHECK(!r->e.ac);                               /* ac_delay */
    rig_run(r, 900u, 500u);
    CHECK(r->e.ac);
    CHECK(r->e.fan);
    EQ(r->e.aux_duty[CE_AUX_AC], 1000);
    EQ(r->e.aux_duty[CE_AUX_FAN], 1000);
    EQ(r->e.idle_tgt, tgt + (p_s32)r->c.idle_ac_rpm);
    rig_tps(r, 950L);                              /* wide open: compressor off */
    rig_run(r, 3000u, 100u);
    CHECK(!r->e.ac);
}

/* The O2 heater output: off while cranking, on once running, as rusEFI
   (engine.cpp: o2heater = rpmCalculator.isRunning()). */
static void test_o2_heater(void)
{
    rig *r = &R;

    rig_init(r);
    r->c.out_vvt = CE_FN_O2H;
    rig_start(r);
    rig_run(r, 0u, 300u);
    EQ(r->e.aux_duty[CE_AUX_VVT], 0);              /* key on, stopped */
    rig_run(r, 200u, 300u);
    EQ(r->e.run_ms, 0);
    EQ(r->e.aux_duty[CE_AUX_VVT], 0);              /* cranking */
    rig_run(r, 1000u, 500u);
    CHECK(r->e.run_ms != 0u);
    EQ(r->e.aux_duty[CE_AUX_VVT], 1000);           /* running */
    rig_run(r, 0u, 2000u);
    EQ(r->e.aux_duty[CE_AUX_VVT], 0);              /* stopped again */
}

static void test_bench(void)
{
    rig *r = &R;
    int n;

    rig_init(r);
    rig_start(r);
    rig_run(r, 0u, 700u);
    EQ(r->published, 1);                           /* the key-on priming pulse, rusEFI delay 0.5 s + 100 ms */
    CHECK(r->e.primed);
    CHECK(ce_engine_bench(&r->e, CE_OUT_INJ2, 3, 5u, 100u));
    CHECK(!ce_engine_bench(&r->e, 99, 1, 5u, 100u));
    n = r->published;
    rig_run(r, 0u, 500u);
    EQ(r->published - n, 3);
    CHECK(ce_engine_bench(&r->e, 100 + CE_AUX_FP, 1, 200u, 100u));
    rig_run(r, 0u, 20u);
    EQ(r->e.aux_duty[CE_AUX_FP], 1000);
    EQ(r->e.bench_status, 1);
    rig_run(r, 0u, 300u);
    EQ(r->e.bench_status, 0);
    CHECK(ce_engine_bench(&r->e, CE_OUT_INJ1, 5, 5u, 100u));
    rig_run(r, 1000u, 300u);                       /* refused while turning */
    CHECK(!ce_engine_bench(&r->e, CE_OUT_INJ1, 5, 5u, 100u));
    EQ(r->e.bench.left, 0);
}

static void test_och(void)
{
    unsigned char b[CE_OCH_SIZE];
    static unsigned char used[CE_OCH_SIZE];
    int i, k, end = 0, sz;
    rig *r = &R;

    CHECK(ce_och_nfields > 40);
    memset(used, 0, sizeof(used));
    for (i = 0; i < ce_och_nfields; i++) {
        const ce_och_field *f = &ce_och_fields[i];
        sz = f->type[1] == '0' ? 1 : (f->type[1] == '1' ? 2 : 4);
        CHECK(f->offset >= 0 && f->offset + sz <= CE_OCH_SIZE);
        if (f->offset + sz > end)
            end = f->offset + sz;
        for (k = f->offset; k < f->offset + sz && k < CE_OCH_SIZE; k++) {
            CHECK(!used[k]);                       /* no overlap (the areas' extension ranges come after the other areas' own) */
            used[k] = 1;
        }
    }
    CHECK(end <= CE_OCH_SIZE);
    rig_init(r);
    rig_start(r);
    rig_run(r, 2500u, 100u);
    ce_engine_och(&r->e, b);
    EQ(b[0] | (b[1] << 8), 2500);
    NEAR(b[2] | (b[3] << 8), 400, 2);              /* ADC steps */
    t_mix(b, 28);                                  /* not the uptime field */
}

/* the CAN stack of one test: the frames it sent that are answers of the OBD-II responder (0x7E8) */
static struct {
    ce_canio io;
    ce_can_frame f[8];
    int n;
} CAN_IO;

static int can_send(void *ctx, int bus, const ce_can_frame *f)
{
    (void)ctx;
    (void)bus;
    if (f->id == 0x7E8u && CAN_IO.n < 8)
        CAN_IO.f[CAN_IO.n++] = *f;
    return 1;
}

static void test_can(void)
{
    rig *r = &R;
    ce_can s;
    ce_can_frame f, rep, out[16];
    static const unsigned char wbo[8] = { 0xA0, 0x01, 0x04, 0x29, 0x0C, 0x03, 0, 0 };
    int i, n;

    rig_init(r);
    rig_start(r);
    ce_can_init(&s);
    rig_run(r, 2500u, 50u);
    CHECK(!r->e.lam_ok);                           /* nothing from the wideband yet */
    f.id = 0x190u;
    f.ext = 0;
    f.len = 8;
    for (i = 0; i < 8; i++)
        f.d[i] = wbo[i];
    ce_canio_init(&CAN_IO.io, &r->e, 1, "CEFI");
    EQ(ce_canio_rx(&CAN_IO.io, &r->e, 0, &f, 50u), 1);
    rig_run(r, 2500u, 10u);
    CHECK(r->e.lam_ok);
    EQ(r->e.lam_meas, 1050);
    EQ(r->e.wbo_temp, 780);
    rig_run(r, 2500u, 600u);                       /* stale after 500 ms */
    CHECK(!r->e.lam_ok);

    /* OBD-II mode 01 through the CAN stack (ce_canio: the bus layer, ce_obd2 as a listener) */
    CAN_IO.n = 0;
    ce_canio_init(&CAN_IO.io, &r->e, 1, "CEFI");
    f.id = 0x7DFu;
    f.len = 8;
    f.d[0] = 2;
    f.d[1] = 1;
    f.d[2] = 0x0C;
    f.d[3] = 0;
    (void)ce_canio_rx(&CAN_IO.io, &r->e, 0, &f, 100u);
    ce_canio_service(&CAN_IO.io, &r->e, 101u, can_send, &CAN_IO);
    EQ(CAN_IO.n, 1);
    rep = CAN_IO.f[0];
    EQ(rep.id, 0x7E8);
    EQ(rep.d[0], 4);
    EQ(rep.d[1], 0x41);
    EQ(ce_rd16be(rep.d + 3), 10000);               /* rpm x 4 */
    CAN_IO.n = 0;
    f.d[2] = 0x00;
    (void)ce_canio_rx(&CAN_IO.io, &r->e, 0, &f, 200u);
    ce_canio_service(&CAN_IO.io, &r->e, 201u, can_send, &CAN_IO);
    EQ(CAN_IO.n, 1);
    EQ(p_load_u32be(CAN_IO.f[0].d + 3), 0xBD3F8001UL);   /* rusEFI's full mode 01 list, ce_obd2.c */
    CAN_IO.n = 0;
    f.d[2] = 0x99;
    (void)ce_canio_rx(&CAN_IO.io, &r->e, 0, &f, 300u);
    ce_canio_service(&CAN_IO.io, &r->e, 301u, can_send, &CAN_IO);
    EQ(CAN_IO.n, 0);

    /* the wideband's ECU status at 10 Hz, the broadcast at 20 Hz */
    n = ce_can_tx(&s, &r->e, 1000u, out, 16);
    EQ(n, 13);
    CHECK(out[0].ext);
    EQ(out[0].id, 0x0EF50000UL);
    EQ(out[0].d[0], 140);
    EQ(out[0].d[1], 1);
    EQ(out[2].id, 0x201);
    EQ(ce_rd16le(out[2].d), 2500);
    EQ(ce_can_tx(&s, &r->e, 1010u, out, 16), 0);
    EQ(ce_can_tx(&s, &r->e, 1050u, out, 16), 12);
    EQ(ce_can_tx(&s, &r->e, 1100u, out, 16), 13);
    for (i = 0; i < 13; i++)
        t_mix(out[i].d, 8);

    /* heater allowed only once past cranking, as rusEFI (rpmCalculator.isRunning()) */
    CHECK(r->e.run_ms != 0u);
    r->e.run_ms = 0u;                               /* cranking: turning, not yet running */
    CHECK(ce_can_tx(&s, &r->e, 1200u, out, 16) > 0);
    EQ(out[0].id, 0x0EF50000UL);
    EQ(out[0].d[1], 0);
    r->e.run_ms = 900u;
    r->e.rpm = 0u;                                  /* stopped */
    CHECK(ce_can_tx(&s, &r->e, 1300u, out, 16) > 0);
    EQ(out[0].id, 0x0EF50000UL);
    EQ(out[0].d[1], 0);
}

void test_feat(void)
{
    test_pid();
    test_pwm();
    test_freq();
    test_dsp();
    test_presets();
    test_dfco();
    test_stft();
    test_knock();
    test_ac_fan();
    test_o2_heater();
    test_bench();
    test_och();
    test_can();
}
