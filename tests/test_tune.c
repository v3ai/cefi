/* test_tune.c - the one decoded tune and its codec (ce_tune.c): the field table's new members,
 * the page windows against the whole-page encoder, split and out-of-range writes, restart
 * fields, the hold, loading from records, and the streaming flash save with a power cut at
 * every word. */
#include <stdio.h>
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_store.h"
#include "ce_tune.h"
#include "ce_ts.h"
#include "p_util.h"

/* ---------------------------------------------------------------- helpers */

static p_u32 rng_state = 12345u;

static p_u32 rnd(void)
{
    rng_state = (p_u32)(rng_state * 1664525UL + 1013904223UL);
    return rng_state >> 8;
}

static p_s64 floor_div(p_s64 a, p_s64 b)
{
    p_s64 q = a / b;
    if (a % b != 0 && a < 0)
        q--;
    return q;
}

static p_s64 ceil_div(p_s64 a, p_s64 b)
{
    p_s64 q = a / b;
    if (a % b != 0 && a > 0)
        q++;
    return q;
}

/* the raw counts a field may hold: its limits, within what its stored type can */
static void raw_span(const ce_field *f, p_s32 *lo, p_s32 *hi)
{
    ce_range r;
    p_s64 l, h;

    switch (f->ty) {
    case CE_T_U08: l = 0; h = 255; break;
    case CE_T_S08: l = -128; h = 127; break;
    case CE_T_U16: l = 0; h = 65535L; break;
    case CE_T_S16: l = -32768L; h = 32767L; break;
    default: l = 0; h = 2147483647L; break;
    }
    ce_field_range(f, &r);
    if (r.on && r.sm > 0) {
        if (ceil_div(r.lm, r.sm) > l)
            l = ceil_div(r.lm, r.sm);
        if (floor_div(r.hm, r.sm) < h)
            h = floor_div(r.hm, r.sm);
    }
    *lo = (p_s32)l;
    *hi = (p_s32)h;
}

/* every element of c a random value within its limits */
static void random_tune(ce_cfg *c)
{
    int i, k;
    p_s32 lo, hi;
    unsigned char e[4];
    const ce_field *f;

    memset(c, 0, sizeof(*c));
    for (i = 0; i < ce_cfg_nfields; i++) {
        f = &ce_cfg_fields[i];
        raw_span(f, &lo, &hi);
        for (k = 0; k < ce_field_count(f); k++) {
            if (f->ty == CE_T_F32 && ce_field_restart(i)) {
                /* the restart floats (the trigger gap override) stay at their default 0: the 64 hold ranges are the
                   capacity test_hold_full pins, and an F32 per element would need more than the whole-tune transfer has;
                   one whose limits exclude 0 (the idle stepper's reaction time) is at its lowest */
                ce_range rr;

                ce_field_range(f, &rr);
                p_store_u32le(e, rr.on && (rr.flo > 0.0f || rr.fhi < 0.0f) ? ce_f32_to_bits(rr.flo) : 0u);
            } else if (f->ty == CE_T_F32) {
                /* a float within its limits (a limit above 0, like misfireK's 0.5, excludes 0) */
                ce_range fr;
                float u = (float)(rnd() & 0xFFFFu) / 65535.0f, v;

                ce_field_range(f, &fr);
                v = fr.on ? fr.flo * (1.0f - u) + fr.fhi * u : (float)(lo + (p_s32)(rnd() % 1000u));
                if (fr.on && (v < fr.flo || v > fr.fhi))
                    v = fr.flo;
                p_store_u32le(e, ce_f32_to_bits(v));
            } else {
                ce_field_raw_bytes(f, lo + (p_s32)(rnd() % ((p_u32)(hi - lo) + 1u)), e);
            }
            ce_field_dec(c, f, k, e);
        }
    }
    c->tune1_rev = CE_TUNE_REV;          /* the revision stamps are the firmware's, not a tune's */
    c->wbo_idx = 0;                      /* retired at rev 19: the byte is a gap */
    c->tune2_rev = CE_TUNE_REV;
    c->tune4_layout = CE_P4_LAYOUT;
    c->tune4_rev = CE_TUNE_REV;
}

static int same_cfg(const ce_cfg *a, const ce_cfg *b)
{
    return memcmp(a, b, sizeof(*a)) == 0;
}

/* the reference whole pages */
static unsigned char ref_buf[CE_PAGE_SIZE + CE_PAGE2_SIZE + 2048];
static unsigned char *const ref_pg[4] = {      /* by internal page index (2, the Lua page, is not here) */
    ref_buf, ref_buf + CE_PAGE_SIZE, ref_buf, ref_buf + CE_PAGE_SIZE + CE_PAGE2_SIZE
};

static void ref_pages(const ce_cfg *c)
{
    memset(ref_buf, 0, sizeof(ref_buf));
    ce_cfg_encode(c, ref_pg[0]);
    ce_cfg2_encode(c, ref_pg[1]);
    ce_cfg4_encode(c, ref_pg[CE_PG_SECOND]);
}

/* ---------------------------------------------------------------- the field table */

static int n_restart_names;

static void test_fields(void)
{
    int i, a, k, nrs = 0, ok = 1, sc;
    const ce_field *f;

    for (i = 0; i < ce_cfg_nfields; i++) {
        f = &ce_cfg_fields[i];
        if (ce_ty_size(f->ty) != ce_type_size(f->type))
            ok = 0;
        if (f->ty != CE_T_BIT &&
            f->member + (size_t)ce_ty_size(f->ty) * (size_t)ce_field_count(f) > sizeof(ce_cfg))
            ok = 0;
        if (f->ty == CE_T_BIT && (f->member >= CE_NBITS || f->bit > 7 || f->rows != 0))
            ok = 0;
        if (ce_field_restart(i))
            nrs++;
    }
    CHECK(ok);

    /* every page-2 field is in the scalar, array or bit run of the area that owns its bytes */
    ok = 1;
    for (i = ce_cfg_nfields1; i < ce_cfg_nfields2; i++) {
        f = &ce_cfg_fields[i];
        sc = f->rows == 0;
        for (a = 0; a < CE_P2_NAREAS; a++)
            if (f->offset >= ce_p2_areas[a].off && f->offset < ce_p2_areas[a].off + ce_p2_areas[a].size)
                break;
        if (a == CE_P2_NAREAS)
            ok = 0;
        else if (f->ty == CE_T_BIT)
            ok = ok && i >= ce_p2_areas[a].b_first && i < ce_p2_areas[a].b_end;
        else if (sc)
            ok = ok && i >= ce_p2_areas[a].f_first && i < ce_p2_areas[a].f_end;
        else
            ok = ok && i >= ce_p2_areas[a].a_first && i < ce_p2_areas[a].a_end;
    }
    CHECK(ok);
    /* the runs follow each other and cover every page-2 field once */
    k = ce_cfg_nfields1;
    for (a = 0; a < CE_P2_NAREAS; a++) {
        EQ(ce_p2_areas[a].f_first, k);
        k = ce_p2_areas[a].f_end;
    }
    for (a = 0; a < CE_P2_NAREAS; a++) {
        EQ(ce_p2_areas[a].a_first, k);
        k = ce_p2_areas[a].a_end;
    }
    for (a = 0; a < CE_P2_NAREAS; a++) {
        EQ(ce_p2_areas[a].b_first, k);
        k = ce_p2_areas[a].b_end;
    }
    EQ(k, ce_cfg_nfields2);
    EQ(ce_cfg_nfields2 + 21, ce_cfg_nfields);          /* page 4: rusEFI's 19 fields and the record's two stamps */

    /* the restart lists: every name is a field, flagged; nothing else is */
    n_restart_names = 0;
#define CHK_RS(name) { int fi_ = ce_tune_find(#name); n_restart_names++; \
        CHECK(fi_ >= 0); CHECK(fi_ >= 0 && ce_field_restart(fi_)); }
    CE_CFG_RESTART(CHK_RS)
    CE_CFG2_RESTART(CHK_RS)
    CE_P4_RESTART(CHK_RS)
    CE_CFG2_RESTART_BITS(CHK_RS)
    CE_P4_RESTART_BITS(CHK_RS)
#undef CHK_RS
    EQ(nrs, n_restart_names);
    EQ(n_restart_names, 48 + 32 + 2 + 3 + 2 + 13 + 2 + 6 + 1 + 6 + 8 + 11 + 11 + 54 + 53 + 21 + 4);                  /* today's layout_changed + cams + outputs, and the firing order; + the 32 sensor inputs, + the two inputs that switch the second tables, + the Lua pins and pin modes (3), + the SD log button pin and its mode (tslog), + the emulator, comparator, VR pins, logic analyzer pins and MAP cam settings (trigio: 13), + twoStroke and allow_no_sync (twostroke), + kick-start, the noiseless decoder, the gap override (3 bits, the length, the 2 ratio arrays: enginetests), + isSdCardEnabled (sdcard), + the ETB hardware (etb: etbFunctions1/2, etbFreq and the three bridge bits), + the GDI hardware (the valve pin and its mode, the MC33816 pins and SPI device, injectorCompensationMode: 8), + the chips' hardware (the tle8888 mode, four chip selects, three pin modes, three SPI devices: 11), + the actuators' hardware (the fuel pump mode, its second relay and mode, the two aux valve pins, the four GPPWM pins, the two Harley ACR pins: 11), + the transmission control's hardware (tcuEnabled, the two controller modes, 20 pins, 18 pin modes, 6 ADC channels, 3 solenoid frequencies and the shaft teeth and filters: 54), + the external devices (step 10a): the I2C buses, the MC33972, DRV8860 and PCA9685, the stepper and the key input (53), the SENT input, the accelerometer, DAC, MAX3185x and LPS2x pins and the K-line (21), + the TunerStudio UARTs (step 10c: two speeds, two pins) */
    CHECK(ce_field_restart(ce_tune_find("rev_limit")) == 0);
    EQ(ce_tune_find("no_such_field"), -1);
}

/* ---------------------------------------------------------------- windows against the encoder */

static void check_window(const ce_tune *t, int pg, size_t off, size_t n)
{
    unsigned char out[CE_TS_BLOCK];

    ce_tune_read(t, pg, off, out, n);
    if (memcmp(out, ref_pg[pg] + off, n) != 0)
        t_check(0, "ce_tune_read window equals the encoder", __FILE__, __LINE__);
    else
        t_pass++;
}

static void test_windows(void)
{
    static ce_cfg c, d;
    static ce_tune t;
    unsigned char w[CE_TS_BLOCK];
    int pg, round;
    size_t off, n, size;

    ce_tune_init(&t, &c);
    for (round = 0; round < 2; round++) {
        if (round == 0)
            ce_cfg_defaults(&c);
        else
            random_tune(&c);
        ref_pages(&c);
        for (pg = 0; pg < 4; pg++) {
            if (pg == CE_PG_LUA)
                continue;
            size = (size_t)ce_cfg_page_size(pg);
            /* every offset, short windows */
            for (off = 0; off < size; off += 1)
                for (n = 1; n <= 5 && off + n <= size; n++)
                    check_window(&t, pg, off, n);
            /* every length, a few offsets */
            for (n = 1; n <= CE_TS_BLOCK; n++) {
                check_window(&t, pg, 0, n);
                check_window(&t, pg, size - n, n);
                off = rnd() % (size - n + 1u);
                check_window(&t, pg, off, n);
            }
            for (off = 0; off < 400; off++) {
                n = 1 + rnd() % CE_TS_BLOCK;
                check_window(&t, pg, rnd() % (size - n + 1u), n);
            }
            /* a window past the end is clipped, the rest is zero */
            memset(w, 0xA5, sizeof(w));
            ce_tune_read(&t, pg, size - 2, w, 8);
            if (pg == CE_PG_SECOND) {               /* page 4's record goes on for 4 bytes: the stamps */
                EQ(w[2], CE_P4_LAYOUT);
                EQ(w[4], CE_TUNE_REV);
            } else {
                EQ(w[2], 0);
            }
            EQ(w[7], 0);
        }
        /* write(read) is the identity: nothing changes, nothing is held, no edit counted */
        d = c;
        for (pg = 0; pg < 4; pg++) {
            if (pg == CE_PG_LUA)
                continue;
            size = (size_t)ce_cfg_page_size(pg);
            for (off = 0; off < size; off += CE_TS_BLOCK) {
                n = size - off < CE_TS_BLOCK ? size - off : CE_TS_BLOCK;
                ce_tune_read(&t, pg, off, w, n);
                EQ(ce_tune_write(&t, pg, off, w, n, 1000), CE_TS_OK);
            }
        }
        CHECK(same_cfg(&c, &d));
        EQ(t.hold.nr, 0);
        EQ(t.live_ver, 0);
        EQ(t.dirty, 0);
    }
}

/* a whole other tune sent in 256-byte chunks, as TunerStudio does: it reads back as sent */
static void test_page_transfer(void)
{
    static ce_cfg a, b;
    static ce_tune t;
    unsigned char w[CE_TS_BLOCK];
    int pg;
    size_t off, n, size;

    random_tune(&a);
    ref_pages(&a);
    ce_cfg_defaults(&b);
    ce_tune_init(&t, &b);
    for (pg = 0; pg < 4; pg++) {
            if (pg == CE_PG_LUA)
                continue;
        size = (size_t)ce_cfg_page_size(pg);
        for (off = 0; off < size; off += CE_TS_BLOCK) {
            n = size - off < CE_TS_BLOCK ? size - off : CE_TS_BLOCK;
            EQ(ce_tune_write(&t, pg, off, ref_pg[pg] + off, n, 5), CE_TS_OK);
        }
        for (off = 0; off < size; off += CE_TS_BLOCK) {
            n = size - off < CE_TS_BLOCK ? size - off : CE_TS_BLOCK;
            ce_tune_read(&t, pg, off, w, n);
            CHECK(memcmp(w, ref_pg[pg] + off, n) == 0);
        }
    }
    /* every element not a restart field is the sent one; restart fields wait */
    {
        int i, k, same = 1;
        for (i = 0; i < ce_cfg_nfields; i++)
            if (!ce_field_restart(i))
                for (k = 0; k < ce_field_count(&ce_cfg_fields[i]); k++)
                    if (ce_field_get(&a, &ce_cfg_fields[i], k) != ce_field_get(&b, &ce_cfg_fields[i], k))
                        same = 0;
        CHECK(same);
    }
    CHECK(t.hold.nr > 0);
    CHECK(ce_tune_burn_check(&t) != 0);
}

/* ---------------------------------------------------------------- split, range, hold */

static void put_raw(ce_tune *t, const char *name, int idx, p_s32 raw, p_u32 ms, int *res)
{
    const ce_field *f = &ce_cfg_fields[ce_tune_find(name)];
    unsigned char e[4];
    int r;

    ce_field_raw_bytes(f, raw, e);
    r = ce_tune_write(t, f->page, (size_t)f->offset + (size_t)idx * (size_t)ce_ty_size(f->ty),
                      e, (size_t)ce_ty_size(f->ty), ms);
    if (res)
        *res = r;
}

static void test_split_and_range(void)
{
    static ce_cfg c;
    static ce_tune t;
    const ce_field *f;
    unsigned char b[2], out[2];
    int res;

    ce_cfg_defaults(&c);
    ce_tune_init(&t, &c);
    f = &ce_cfg_fields[ce_tune_find("rev_limit")];     /* U16, 1000..12000 */
    EQ(c.rev_limit, 7200);
    /* the high byte arrives first: 0x1C20 -> 0x1B... is in range; use a value whose high
       half alone is out of range: 7200 = 0x1C20 -> new 0x0A28 (2600): high byte first gives
       0x0A20 = 2592, in range; so go through 0xFF20 (out of range) */
    b[0] = 0xFF;
    EQ(ce_tune_write(&t, 0, (size_t)f->offset + 1, b, 1, 10), CE_TS_OK);
    EQ(c.rev_limit, 7200);                             /* never stored: held */
    EQ(t.hold.nr, 1);
    EQ(t.bad, 1);
    ce_tune_read(&t, 0, (size_t)f->offset, out, 2);
    EQ(out[0], 7200 & 0xFF);                           /* merged: the old low byte */
    EQ(out[1], 0xFF);                                  /* what was written */
    CHECK(ce_tune_burn_check(&t) != 0);
    b[0] = 0x28;                                       /* now the low half: 0xFF28 still out */
    EQ(ce_tune_write(&t, 0, (size_t)f->offset, b, 1, 11), CE_TS_OK);
    EQ(c.rev_limit, 7200);
    b[0] = 0x0A;                                       /* the high half 0x0A: 0x0A28 = 2600 */
    EQ(ce_tune_write(&t, 0, (size_t)f->offset + 1, b, 1, 12), CE_TS_OK);
    EQ(c.rev_limit, 2600);                             /* the held bytes completed it */
    EQ(t.hold.nr, 0);
    EQ(t.hold.used, 0);
    EQ(t.live_ver, 1);
    /* the tick: two quiet ms later the tune is checked, and is good again */
    EQ(ce_tune_tick(&t, 13, 0), CE_TUNE_IDLE);
    EQ(t.dirty, 1);                                    /* not yet: 1 ms since the edit */
    EQ(ce_tune_tick(&t, 14, 0), CE_TUNE_IDLE);
    EQ(t.dirty, 0);
    EQ(t.bad, 0);
    EQ(t.ok_ver, 1);
    CHECK(ce_tune_burn_check(&t) == 0);

    /* an out-of-range value, then a good one for the same element */
    put_raw(&t, "rev_limit", 0, 13000, 20, &res);
    EQ(res, CE_TS_OK);
    EQ(c.rev_limit, 2600);
    EQ(t.hold.nr, 1);
    (void)ce_tune_tick(&t, 30, 0);
    EQ(t.bad, 1);
    EQ(ce_tune_tick(&t, 31, 0), CE_TUNE_IDLE);
    put_raw(&t, "rev_limit", 0, 6500, 40, &res);
    EQ(c.rev_limit, 6500);
    EQ(t.hold.nr, 0);
    (void)ce_tune_tick(&t, 50, 0);
    EQ(t.bad, 0);

    /* a value written again that equals the live one is no edit */
    {
        p_u32 v = t.live_ver;
        put_raw(&t, "rev_limit", 0, 6500, 60, &res);
        EQ(t.live_ver, v);
    }
}

/* the raw count one above a field's upper limit, if the type has room for it; else -1 */
static int above_hi(const ce_field *f, p_s32 *raw)
{
    p_s32 lo, hi;

    raw_span(f, &lo, &hi);
    if (f->ty == CE_T_U08 && hi == 255)
        return 0;
    if (f->ty == CE_T_S08 && hi == 127)
        return 0;
    if (f->ty == CE_T_U16 && hi == 65535L)
        return 0;
    if (f->ty == CE_T_S16 && hi == 32767L)
        return 0;
    *raw = hi + 1;
    return 1;
}

static void test_hold_full(void)
{
    static ce_cfg c;
    static ce_tune t;
    const ce_field *f = &ce_cfg_fields[ce_tune_find("ve")];   /* S16 16 x 16, 0..200 % */
    p_s32 raw = 0;
    int i, busy = 0, res;
    unsigned char e[2], out[512];

    ce_cfg_defaults(&c);
    ce_tune_init(&t, &c);
    CHECK(above_hi(f, &raw));
    /* every other element out of range: one range each, CE_HOLD_RANGES of them fit */
    for (i = 0; i < 2 * CE_HOLD_RANGES + 32; i += 2) {
        put_raw(&t, "ve", i, raw, 100, &res);
        if (res == CE_TS_BUSY && !busy)
            busy = i;
    }
    EQ(busy, 2 * CE_HOLD_RANGES);
    EQ(t.hold.nr, CE_HOLD_RANGES);
    EQ(t.holds_full, 16);
    /* a good value for a held element frees its slot (a whole range goes) */
    put_raw(&t, "ve", 2, 500, 101, &res);
    EQ(res, CE_TS_OK);
    EQ(t.hold.nr, CE_HOLD_RANGES - 1);
    put_raw(&t, "ve", 2 * CE_HOLD_RANGES, raw, 102, &res);
    EQ(res, CE_TS_OK);
    EQ(t.hold.nr, CE_HOLD_RANGES);
    ce_field_raw_bytes(f, raw, e);
    ce_tune_read(&t, 0, (size_t)f->offset + 2u * (size_t)CE_HOLD_RANGES * 2u, out, 2);
    CHECK(out[0] == e[0] && out[1] == e[1]);                  /* reads back what was written */

    /* a whole table out of range in one write: adjacent elements share one range */
    ce_tune_init(&t, &c);
    for (i = 0; i < 256; i++) {
        ce_field_raw_bytes(f, raw, e);
        EQ(ce_tune_write(&t, 0, (size_t)f->offset + (size_t)i * 2u, e, 2, 200), CE_TS_OK);
    }
    EQ(t.hold.nr, 1);
    EQ(t.hold.used, 512);
    /* one good element in the middle splits the range in two */
    put_raw(&t, "ve", 100, 500, 201, &res);
    EQ(t.hold.nr, 2);
    EQ(t.hold.used, 510);
    EQ(c.ve[100], 500);
    put_raw(&t, "ve", 100, raw, 202, &res);                   /* and out again: a third piece */
    EQ(t.hold.nr, 3);
    EQ(t.hold.used, 512);
    {
        unsigned char all[512];
        ce_tune_read(&t, 0, (size_t)f->offset, all, 512);
        for (i = 0; i < 256; i++) {
            ce_field_raw_bytes(f, raw, e);
            if (all[2 * i] != e[0] || all[2 * i + 1] != e[1])
                break;
        }
        EQ(i, 256);
    }
}

/* ---------------------------------------------------------------- restart fields */

static void test_restart(void)
{
    static ce_cfg c;
    static ce_tune t;
    int res;
    unsigned char out[1];
    const ce_field *f = &ce_cfg_fields[ce_tune_find("trig_rusefi")];

    ce_cfg_defaults(&c);
    ce_tune_init(&t, &c);
    EQ(c.trigger_type, CE_TRIG_NA_CAS);
    /* a restart field written while the engine runs is held; the live tune is unchanged */
    put_raw(&t, "trigger_type", 0, CE_TRIG_NB, 10, &res);
    EQ(res, CE_TS_OK);
    EQ(c.trigger_type, CE_TRIG_NA_CAS);
    EQ(t.hold.nr, 1);
    ce_tune_read(&t, 0, (size_t)ce_cfg_fields[ce_tune_find("trigger_type")].offset, out, 1);
    EQ(out[0], CE_TRIG_NB);
    CHECK(ce_tune_burn_check(&t) != 0);
    EQ(ce_tune_tick(&t, 20, 0), CE_TUNE_IDLE);                /* the engine runs: waits */
    EQ(c.trigger_type, CE_TRIG_NA_CAS);
    EQ(ce_tune_tick(&t, 21, 0), CE_TUNE_IDLE);
    EQ(c.trigger_type, CE_TRIG_NA_CAS);
    /* the engine stops: applied, the platform restarts the engine core */
    EQ(ce_tune_tick(&t, 22, 1), CE_TUNE_RESTART);
    EQ(c.trigger_type, CE_TRIG_NB);
    EQ(t.hold.nr, 0);
    EQ(t.act_ver, 1);
    CHECK(t.ok_ver >= 1);
    ce_tune_read(&t, 0, (size_t)ce_cfg_fields[ce_tune_find("trigger_type")].offset, out, 1);
    EQ(out[0], CE_TRIG_NB);
    EQ(ce_tune_tick(&t, 23, 1), CE_TUNE_IDLE);
    CHECK(ce_tune_burn_check(&t) == 0);

    /* with the engine already stopped the write is still held, and applied by the tick */
    put_raw(&t, "trigger_type", 0, CE_TRIG_NA_CAS, 30, &res);
    EQ(c.trigger_type, CE_TRIG_NB);
    EQ(ce_tune_tick(&t, 31, 1), CE_TUNE_IDLE);                /* not before the quiet time */
    EQ(ce_tune_tick(&t, 32, 1), CE_TUNE_RESTART);
    EQ(c.trigger_type, CE_TRIG_NA_CAS);
    EQ(t.act_ver, 2);

    /* writing the live value again drops the hold */
    put_raw(&t, "trigger_type", 0, CE_TRIG_NB, 40, &res);
    EQ(t.hold.nr, 1);
    put_raw(&t, "trigger_type", 0, CE_TRIG_NA_CAS, 41, &res);
    EQ(t.hold.nr, 0);
    EQ(ce_tune_tick(&t, 42, 1), CE_TUNE_IDLE);
    EQ(t.act_ver, 2);

    /* a restart value that fails the checks is swapped back; it stays held, the tune is bad */
    put_raw(&t, "cylinders", 0, 3, 50, &res);                 /* 3 cylinders, 4 firing-order entries */
    EQ(c.cylinders, 4);
    EQ(ce_tune_tick(&t, 51, 1), CE_TUNE_IDLE);
    EQ(ce_tune_tick(&t, 52, 1), CE_TUNE_IDLE);
    EQ(c.cylinders, 4);
    EQ(t.bad, 1);
    EQ(t.hold.nr, 1);
    EQ(t.act_ver, 2);
    CHECK(ce_tune_burn_check(&t) != 0);
    EQ(ce_tune_tick(&t, 53, 1), CE_TUNE_IDLE);                /* no new attempt without an edit */
    EQ(t.bad, 1);                                             /* and the tune stays bad */
    /* the tuner sets the firing order to match (a restart field, held too) and the count again */
    put_raw(&t, "cylinders", 0, 4, 60, &res);                 /* back to the live value: dropped */
    EQ(t.hold.nr, 0);
    (void)ce_tune_tick(&t, 70, 1);
    EQ(t.bad, 0);

    /* a held restart field written out of range becomes a range hold */
    put_raw(&t, "cylinders", 0, 40, 80, &res);
    EQ(t.hold.nr, 1);
    EQ(t.hold.r[0].why, CE_HOLD_RANGE);
    EQ(ce_tune_tick(&t, 90, 1), CE_TUNE_IDLE);
    EQ(c.cylinders, 4);
    CHECK(f != 0);
}

/* a held restart value that failed the check because of a live field is tried again after the
   live field is fixed (the review's stuck.c), and a whole-page upload with the engine stopped
   is not swapped in half written */
/* a restart BIT (camSimulatorPinMode) is held as its byte while the engine runs, read back as written,
   applied by the tick with the engine stopped, and a write of the live value drops the hold */
static void test_restart_bit(void)
{
    static ce_cfg c;
    static ce_tune t;
    unsigned char b, out[1];
    int fi = ce_tune_find("camSimulatorPinMode");
    size_t off;

    CHECK(fi >= 0);
    off = (size_t)ce_cfg_fields[fi].offset;
    CHECK(ce_field_restart(fi));
    ce_cfg_defaults(&c);
    ce_tune_init(&t, &c);
    EQ(CE_B(&c, camSimulatorPinMode), 0);
    b = 1;
    EQ(ce_tune_write(&t, CE_PG_SET2, off, &b, 1, 10), CE_TS_OK);
    EQ(CE_B(&c, camSimulatorPinMode), 0);                      /* held, the live tune is unchanged */
    EQ(t.hold.nr, 1);
    ce_tune_read(&t, CE_PG_SET2, off, out, 1);
    EQ(out[0], 1);
    CHECK(ce_tune_burn_check(&t) != 0);
    EQ(ce_tune_tick(&t, 20, 0), CE_TUNE_IDLE);                 /* the engine runs: waits */
    EQ(CE_B(&c, camSimulatorPinMode), 0);
    EQ(ce_tune_tick(&t, 22, 1), CE_TUNE_RESTART);              /* stopped: applied */
    EQ(CE_B(&c, camSimulatorPinMode), 1);
    EQ(t.hold.nr, 0);
    ce_tune_read(&t, CE_PG_SET2, off, out, 1);
    EQ(out[0], 1);
    b = 0;
    EQ(ce_tune_write(&t, CE_PG_SET2, off, &b, 1, 30), CE_TS_OK);
    EQ(t.hold.nr, 1);
    b = 1;
    EQ(ce_tune_write(&t, CE_PG_SET2, off, &b, 1, 31), CE_TS_OK);   /* the live value again */
    EQ(t.hold.nr, 0);
    EQ(CE_B(&c, camSimulatorPinMode), 1);
}

static void test_restart_retry(void)
{
    static ce_cfg c, src;
    static ce_tune t, ts;
    static unsigned char pg[CE_PAGE_SIZE];
    static const int fo[5] = { 1, 2, 4, 5, 3 };
    int res, k, rr;
    p_u32 ms = 100;
    size_t off;

    ce_cfg_defaults(&c);
    ce_tune_init(&t, &c);
    put_raw(&t, "cylinders", 0, 5, ms, &res);
    for (k = 0; k < 5; k++)
        put_raw(&t, "firing_order", k, fo[k], ms, &res);
    EQ(ce_tune_tick(&t, ms + 1, 1), CE_TUNE_IDLE);            /* quiet time not over */
    EQ(c.cylinders, 4);
    ms += 5;
    EQ(ce_tune_tick(&t, ms, 1), CE_TUNE_IDLE);                /* tried: wasted spark, 5 cylinders */
    EQ(c.cylinders, 4);
    EQ(t.bad, 1);
    for (k = 0; k < 4; k++) {                                 /* stays bad, and refuses a burn */
        ms++;
        EQ(ce_tune_tick(&t, ms, 1), CE_TUNE_IDLE);
        EQ(t.bad, 1);
        CHECK(ce_tune_burn_check(&t) != 0);
    }
    put_raw(&t, "ign_mode", 0, CE_IGN_COP, ms, &res);         /* the live fix */
    EQ(c.ign_mode, CE_IGN_COP);
    EQ(ce_tune_tick(&t, ms + 1, 1), CE_TUNE_IDLE);            /* quiet first */
    EQ(c.cylinders, 4);
    EQ(ce_tune_tick(&t, ms + 2, 1), CE_TUNE_RESTART);         /* then the retry applies it */
    EQ(c.cylinders, 5);
    EQ(c.firing_order[4], 3);
    EQ(t.hold.nr, 0);
    EQ(t.bad, 0);
    CHECK(ce_tune_burn_check(&t) == 0);

    /* a whole page 1 uploaded with the engine stopped, a tick between the 256-byte chunks */
    ce_cfg_defaults(&src);
    src.cylinders = 6;
    src.ign_mode = CE_IGN_COP;
    for (k = 0; k < 6; k++)
        src.firing_order[k] = (p_u8)(k == 0 ? 1 : (k == 1 ? 5 : (k == 2 ? 3 : (k == 3 ? 6 : (k == 4 ? 2 : 4)))));
    ce_tune_init(&ts, &src);
    CHECK(ce_cfg_check(&src) == 0);
    ce_tune_read(&ts, 0, 0, pg, sizeof(pg));
    ce_cfg_defaults(&c);
    ce_tune_init(&t, &c);
    ms = 1000;
    rr = 0;
    for (off = 0; off < sizeof(pg); off += 256) {
        size_t n = sizeof(pg) - off < 256 ? sizeof(pg) - off : 256;
        EQ(ce_tune_write(&t, 0, off, pg + off, n, ms), CE_TS_OK);
        ms++;
        rr += ce_tune_tick(&t, ms, 1) == CE_TUNE_RESTART;
        EQ(c.cylinders, 4);                                   /* nothing is swapped in mid-upload */
    }
    EQ(rr, 0);
    ms += 2;
    EQ(ce_tune_tick(&t, ms, 1), CE_TUNE_RESTART);
    EQ(c.cylinders, 6);
    EQ(c.ign_mode, CE_IGN_COP);
    EQ(t.hold.nr, 0);
    EQ(t.bad, 0);
    CHECK(ce_tune_burn_check(&t) == 0);
}

/* ---------------------------------------------------------------- by name */

static void test_set_get(void)
{
    static ce_cfg c;
    static ce_tune t;
    float v = 0.0f;
    int fi;

    ce_cfg_defaults(&c);
    ce_tune_init(&t, &c);
    fi = ce_tune_find("rev_limit");
    EQ(ce_tune_set(&t, fi, 0, 6800.0f, 1), CE_TUNE_APPLIED);
    EQ(c.rev_limit, 6800);
    CHECK(ce_tune_get(&t, fi, 0, &v) && v > 6799.5f && v < 6800.5f);
    EQ(ce_tune_set(&t, fi, 0, 13000.0f, 2), CE_TUNE_HELD);    /* above 12000 */
    EQ(c.rev_limit, 6800);
    EQ(t.bad, 1);
    EQ(ce_tune_set(&t, fi, 0, 70000.0f, 2), CE_TUNE_REFUSED); /* not a U16 at all */
    EQ(ce_tune_set(&t, fi, 1, 6000.0f, 2), CE_TUNE_REFUSED);  /* no element 1 */
    EQ(ce_tune_set(&t, -1, 0, 1.0f, 2), CE_TUNE_REFUSED);
    EQ(ce_tune_set(&t, fi, 0, 7000.0f, 3), CE_TUNE_APPLIED);
    /* a scaled field: clt_t is in 0.1 degrees */
    fi = ce_tune_find("clt_t");
    EQ(ce_tune_set(&t, fi, 3, 25.5f, 4), CE_TUNE_APPLIED);
    EQ(c.clt_t[3], 255);
    CHECK(ce_tune_get(&t, fi, 3, &v) && v > 25.49f && v < 25.51f);
    EQ(ce_tune_set(&t, fi, 3, 150.04f, 5), CE_TUNE_APPLIED);  /* rounds to the nearest count */
    EQ(c.clt_t[3], 1500);
    EQ(ce_tune_set(&t, fi, 3, 151.0f, 5), CE_TUNE_HELD);
    /* a restart field by name is held while running */
    fi = ce_tune_find("cylinders");
    EQ(ce_tune_set(&t, fi, 0, 6.0f, 6), CE_TUNE_HELD);
    EQ(c.cylinders, 4);
}

/* ---------------------------------------------------------------- loading from records */

static void board_p(ce_cfg *c)
{
    c->vref = 3310;
}

static void test_tune_load(void)
{
    static ce_cfg c, d, r;
    static unsigned char p1[CE_PAGE_SIZE], p2[CE_PAGE2_SIZE];
    size_t n2;
    int fl;

    ce_cfg_defaults(&r);
    board_p(&r);
    r.rev_limit = 6900;
    r.ignBlends1_blendBins[3] = 1234;
    memset(p1, 0, sizeof(p1));
    memset(p2, 0, sizeof(p2));
    ce_cfg_encode(&r, p1);
    ce_cfg2_encode(&r, p2);
    /* a page-2 record without its trailing zeros reads the same */
    n2 = ce_store_trim(p2, sizeof(p2));
    CHECK(n2 < sizeof(p2));
    fl = t_tune_load(&c, p1, sizeof(p1), p2, n2, board_p);
    EQ(fl, 0);
    EQ(c.rev_limit, 6900);
    EQ(c.ignBlends1_blendBins[3], 1234);
    fl = t_tune_load(&d, p1, sizeof(p1), p2, sizeof(p2), board_p);
    EQ(fl, 0);
    CHECK(same_cfg(&c, &d));
    /* a record of the wrong length for page 1 is no page 1 */
    fl = t_tune_load(&d, p1, sizeof(p1) - 4, p2, n2, board_p);
    EQ(fl & CE_LOAD_DEFAULTS, CE_LOAD_DEFAULTS);
    EQ(d.rev_limit, 7200);
    /* nothing stored */
    fl = t_tune_load(&d, 0, 0, 0, 0, board_p);
    EQ(fl, CE_LOAD_DEFAULTS | CE_LOAD_P2_DEFAULTS);
    EQ(d.vref, 3310);
    /* an out-of-range element refuses its page (I1) */
    p1[ce_cfg_fields[ce_tune_find("rev_limit")].offset + 1] = 0xFF;
    fl = t_tune_load(&d, p1, sizeof(p1), p2, n2, board_p);
    EQ(fl, CE_LOAD_DEFAULTS | CE_LOAD_BAD);            /* page 2 is judged on its own: kept */
    EQ(d.ignBlends1_blendBins[3], 1234);
    EQ(d.rev_limit, 7200);
    CHECK(ce_cfg_check(&d) == 0);
}

/* ---------------------------------------------------------------- streaming flash save */

#define SIM_SIZE 36864u    /* the settings-2 record is up to 30 KB with the trigio area (26150 bytes of fields) */
static unsigned char sim[SIM_SIZE];
static long sim_budget;            /* words that may still be programmed; <0: no limit */
static int sim_erases;

static int sim_erase(void *ctx)
{
    (void)ctx;
    if (sim_budget == 0)
        return 0;
    if (sim_budget > 0)
        sim_budget--;
    memset(sim, 0xFF, sizeof(sim));
    sim_erases++;
    return 1;
}

static int sim_word(void *ctx, size_t off, p_u32 v)
{
    p_u32 old;
    (void)ctx;
    if (off + 4 > sizeof(sim) || (off & 3u) != 0u)
        return 0;
    if (sim_budget == 0)
        return 0;
    if (sim_budget > 0)
        sim_budget--;
    old = p_load_u32le(sim + off);
    p_store_u32le(sim + off, old & v);
    return 1;
}

static const ce_store_io sim_io = { 0, 0, 0, sim_erase, sim_word };

static void test_stream_store(void)
{
    static ce_cfg a, b;
    static ce_tune ta, tb;
    static unsigned char p3[CE_PAGE3_SIZE];
    static unsigned char exp1[CE_PAGE_SIZE], exp2[CE_PAGE2_SIZE];
    ce_tune_src sa, sb;
    const unsigned char *rec;
    size_t n, cut, total, len2;
    int ok_old, ok_new, bad = 0;
    static unsigned char img_old[SIM_SIZE];

    ce_cfg_defaults(&a);
    ce_tune_init(&ta, &a);
    ce_cfg_defaults(&b);
    b.rev_limit = 6100;
    b.ignBlends1_blendBins[3] = 99;
    ce_tune_init(&tb, &b);
    memset(p3, 0, sizeof(p3));
    memcpy(p3, "print('hi')", 12);
    ce_tune_src_init(&sa, &ta, p3);
    ce_tune_src_init(&sb, &tb, p3);

    /* the source: page 1 whole, page 2 trimmed, page 3 trimmed */
    EQ(sa.src.len(sa.src.ctx, 0), CE_PAGE_SIZE);
    len2 = sa.src.len(sa.src.ctx, 1);
    CHECK(len2 > 0 && len2 < CE_PAGE2_SIZE && (len2 & 3u) == 0);
    EQ(sa.src.len(sa.src.ctx, 2), 12);

    /* all three pages saved, found, equal to the encoder's pages */
    memset(sim, 0xFF, sizeof(sim));
    sim_budget = -1;
    EQ(ce_store_save(sim, sizeof(sim), &sim_io, 0, &sa.src), 1);
    EQ(ce_store_save(sim, sizeof(sim), &sim_io, 1, &sa.src), 1);
    EQ(ce_store_save(sim, sizeof(sim), &sim_io, 2, &sa.src), 1);
    ref_pages(&a);
    rec = ce_store_find(sim, sizeof(sim), 0, &n);
    CHECK(rec != 0 && n == CE_PAGE_SIZE && memcmp(rec, ref_pg[0], n) == 0);
    rec = ce_store_find(sim, sizeof(sim), 1, &n);
    CHECK(rec != 0 && n == len2 && memcmp(rec, ref_pg[1], n) == 0);
    CHECK(memcmp(ref_pg[1] + n, ref_pg[1] + n + 4, 8) == 0);
    rec = ce_store_find(sim, sizeof(sim), 2, &n);
    CHECK(rec != 0 && n == 12 && memcmp(rec, p3, 12) == 0);
    EQ(ce_store_find(sim, sizeof(sim), 3, &n) == 0, 1);
    memcpy(img_old, sim, sizeof(sim));
    memcpy(exp1, ref_pg[0], sizeof(exp1));
    memcpy(exp2, ref_pg[1], sizeof(exp2));
    ref_pages(&b);

    /* the trimmed record loads into the same tune */
    {
        static ce_cfg l;
        const unsigned char *r1, *r2;
        size_t n1, nn2;
        r1 = ce_store_find(sim, sizeof(sim), 0, &n1);
        r2 = ce_store_find(sim, sizeof(sim), 1, &nn2);
        EQ(t_tune_load(&l, r1, n1, r2, nn2, 0), 0);
        CHECK(same_cfg(&l, &a));
    }

    /* the new tune's page 1 burned with the power cut after every word: the log always holds
       the old page 1 or the new one, whole, and page 2 and 3 are still there */
    memcpy(sim, img_old, sizeof(sim));
    sim_budget = -1;
    EQ(ce_store_save(sim, sizeof(sim), &sim_io, 0, &sb.src), 1);
    total = 0;
    {
        size_t used_before = ce_store_free(img_old, sizeof(img_old));
        total = (ce_store_free(sim, sizeof(sim)) - used_before) / 4;
    }
    CHECK(total > 1000);
    for (cut = 0; cut <= total; cut++) {
        memcpy(sim, img_old, sizeof(sim));
        sim_budget = (long)cut;
        (void)ce_store_save(sim, sizeof(sim), &sim_io, 0, &sb.src);
        rec = ce_store_find(sim, sizeof(sim), 0, &n);
        ok_old = rec != 0 && n == CE_PAGE_SIZE && memcmp(rec, exp1, n) == 0;
        ok_new = rec != 0 && n == CE_PAGE_SIZE && memcmp(rec, ref_pg[0], n) == 0;
        if (!(ok_old || ok_new))
            bad++;
        if (ok_new && cut < total)
            bad++;                                            /* new before its magic: no */
        rec = ce_store_find(sim, sizeof(sim), 1, &n);
        if (rec == 0 || n != len2 || memcmp(rec, exp2, n) != 0)
            bad++;
        rec = ce_store_find(sim, sizeof(sim), 2, &n);
        if (rec == 0 || n != 12)
            bad++;
    }
    EQ(bad, 0);
    sim_budget = -1;

    /* a full sector: erased, the other pages written again from the source, the burnt page
       last. A power cut before the erase leaves the old log whole; after it, whatever is
       found is whole, pages 2 and 3 come back before page 1 does, and page 1 is missing in
       a window (the gap that step 3's A/B sectors close: counted below, not hidden) */
    {
        static unsigned char img_pre[SIM_SIZE];
        int burns = 0, missing = 0, pre = 0, post = 0;
        long words;

        memset(sim, 0xFF, sizeof(sim));
        sim_erases = 0;
        sim_budget = -1;
        EQ(ce_store_save(sim, sizeof(sim), &sim_io, 1, &sb.src), 1);
        EQ(ce_store_save(sim, sizeof(sim), &sim_io, 2, &sb.src), 1);
        while (sim_erases == 0 && burns < 20) {
            memcpy(img_pre, sim, sizeof(sim));
            EQ(ce_store_save(sim, sizeof(sim), &sim_io, 0, &sb.src), 1);
            burns++;
        }
        CHECK(sim_erases == 1);
        rec = ce_store_find(sim, sizeof(sim), 0, &n);
        CHECK(rec != 0 && memcmp(rec, ref_pg[0], n) == 0);
        /* the words the compacting burn programs: measure with a large budget */
        memcpy(sim, img_pre, sizeof(sim));
        sim_budget = 1000000L;
        (void)ce_store_save(sim, sizeof(sim), &sim_io, 0, &sb.src);
        words = 1000000L - sim_budget;
        CHECK(words > 1000);
        for (cut = 0; cut <= (size_t)words; cut++) {
            memcpy(sim, img_pre, sizeof(sim));
            sim_erases = 0;
            sim_budget = (long)cut;
            (void)ce_store_save(sim, sizeof(sim), &sim_io, 0, &sb.src);
            rec = ce_store_find(sim, sizeof(sim), 0, &n);
            if (sim_erases == 0) {
                pre++;
                if (rec == 0 || n != CE_PAGE_SIZE || memcmp(rec, ref_pg[0], n) != 0)
                    bad++;
                rec = ce_store_find(sim, sizeof(sim), 1, &n);
                if (rec == 0 || n != sb.src.len(sb.src.ctx, 1))
                    bad++;
            } else {
                post++;
                if (rec == 0)
                    missing++;
                else if (n != CE_PAGE_SIZE || memcmp(rec, ref_pg[0], n) != 0)
                    bad++;
            }
        }
        EQ(bad, 0);
        CHECK(pre > 0 && post > 0);
        CHECK(missing <= post);
        sim_budget = -1;
    }
}

/* ---------------------------------------------------------------- everything */

void test_tune(void)
{
    test_fields();
    test_windows();
    test_page_transfer();
    test_split_and_range();
    test_hold_full();
    test_restart();
    test_restart_retry();
    test_restart_bit();
    test_set_get();
    test_tune_load();
    test_stream_store();
}
