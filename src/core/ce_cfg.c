/* ce_cfg.c - tune page encode/decode (universal C). */
#include <string.h>
#include "ce_cfg.h"
#include "ce_fuel.h"
#include "ce_trigtab.h"
#include "ce_tcam.h"
#include "ce_trigrf.h"
#include "p_util.h"

#define CE_X_SFIELD(name, type, off, u, sc, lo, hi, dg, opts) \
    { #name, #type, off, 0, 0, u, sc, lo, hi, dg, opts, 0 },
#define CE_X_AFIELD(name, type, off, rows, cols, u, sc, lo, hi, dg) \
    { #name, #type, off, rows, cols, u, sc, lo, hi, dg, "", 0 },
#define CE_X_SFIELD2(name, type, off, u, sc, lo, hi, dg, opts) \
    { #name, #type, off, 0, 0, u, sc, lo, hi, dg, opts, 1 },
#define CE_X_AFIELD2(name, type, off, rows, cols, u, sc, lo, hi, dg) \
    { #name, #type, off, rows, cols, u, sc, lo, hi, dg, "", 1 },

/* page 1's fields, then page 2's */
const ce_field ce_cfg_fields[] = {
    CE_CFG_SCALARS(CE_X_SFIELD)
    CE_CFG_ARRAYS(CE_X_AFIELD)
    CE_CFG2_SCALARS(CE_X_SFIELD2)
    CE_CFG2_ARRAYS(CE_X_AFIELD2)
    { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 }
};
const int ce_cfg_nfields = (int)(sizeof(ce_cfg_fields) / sizeof(ce_cfg_fields[0])) - 1;
const int ce_cfg_nfields1 = (int)(0
#define CE_X_COUNT(name, type, off, u, sc, lo, hi, dg, opts) + 1
#define CE_X_ACOUNT(name, type, off, rows, cols, u, sc, lo, hi, dg) + 1
    CE_CFG_SCALARS(CE_X_COUNT) CE_CFG_ARRAYS(CE_X_ACOUNT)
);

int ce_cfg_page_size(int page)
{
    return page == 0 ? CE_PAGE_SIZE : (page == 1 ? CE_PAGE2_SIZE : (page == 2 ? CE_PAGE3_SIZE : 0));
}

int ce_type_size(const char *type)
{
    if (strcmp(type, "U08") == 0 || strcmp(type, "S08") == 0)
        return 1;
    if (strcmp(type, "U16") == 0 || strcmp(type, "S16") == 0)
        return 2;
    if (strcmp(type, "U32") == 0)
        return 4;
    return 0;
}

/* ---- per-type readers/writers on the byte page ---- */
static ce_t_U08 rd_U08(const unsigned char *p) { return (ce_t_U08)p[0]; }
static ce_t_S08 rd_S08(const unsigned char *p)
{
    return (ce_t_S08)(p[0] >= 0x80u ? (int)p[0] - 256 : (int)p[0]);
}
static ce_t_U16 rd_U16(const unsigned char *p) { return (ce_t_U16)ce_rd16le(p); }
static ce_t_S16 rd_S16(const unsigned char *p) { return (ce_t_S16)ce_rd16le_s(p); }
static ce_t_U32 rd_U32(const unsigned char *p) { return p_load_u32le(p); }

static void wr_U08(unsigned char *p, ce_t_U08 v) { p[0] = (unsigned char)v; }
static void wr_S08(unsigned char *p, ce_t_S08 v)
{
    p[0] = (unsigned char)(v < 0 ? (int)v + 256 : (int)v);
}
static void wr_U16(unsigned char *p, ce_t_U16 v) { ce_wr16le(p, (p_u32)v); }
static void wr_S16(unsigned char *p, ce_t_S16 v)
{
    ce_wr16le(p, v < 0 ? (p_u32)((p_s32)v + 65536L) : (p_u32)v);
}
static void wr_U32(unsigned char *p, ce_t_U32 v) { p_store_u32le(p, v); }

#define CE_SIZE_U08 1
#define CE_SIZE_S08 1
#define CE_SIZE_U16 2
#define CE_SIZE_S16 2
#define CE_SIZE_U32 4

#define CE_X_SDEC(name, type, off, u, sc, lo, hi, dg, opts) \
    c->name = rd_##type(page + (off));
#define CE_X_ADEC(name, type, off, rows, cols, u, sc, lo, hi, dg) \
    for (i = 0; i < (rows) * (cols); i++) \
        c->name[i] = rd_##type(page + (off) + i * CE_SIZE_##type);

void ce_cfg_decode(ce_cfg *c, const unsigned char *page)
{
    int i;
    CE_CFG_SCALARS(CE_X_SDEC)
    CE_CFG_ARRAYS(CE_X_ADEC)
}

void ce_cfg2_decode(ce_cfg *c, const unsigned char *page)
{
    int i;
    CE_CFG2_SCALARS(CE_X_SDEC)
    CE_CFG2_ARRAYS(CE_X_ADEC)
}

#define CE_X_SENC(name, type, off, u, sc, lo, hi, dg, opts) \
    wr_##type(page + (off), c->name);
#define CE_X_AENC(name, type, off, rows, cols, u, sc, lo, hi, dg) \
    for (i = 0; i < (rows) * (cols); i++) \
        wr_##type(page + (off) + i * CE_SIZE_##type, c->name[i]);

void ce_cfg_encode(const ce_cfg *c, unsigned char *page)
{
    int i;
    CE_CFG_SCALARS(CE_X_SENC)
    CE_CFG_ARRAYS(CE_X_AENC)
}

#define CE_X_SZERO(name, type, off, u, sc, lo, hi, dg, opts) \
    c->name = 0;
#define CE_X_AZERO(name, type, off, rows, cols, u, sc, lo, hi, dg) \
    for (i = 0; i < (rows) * (cols); i++) \
        c->name[i] = 0;

void ce_cfg2_zero(ce_cfg *c)
{
    int i;
    CE_CFG2_SCALARS(CE_X_SZERO)
    CE_CFG2_ARRAYS(CE_X_AZERO)
}

#define CE_X_SCOPY(name, type, off, u, sc, lo, hi, dg, opts) \
    dst->name = src->name;
#define CE_X_ACOPY(name, type, off, rows, cols, u, sc, lo, hi, dg) \
    for (i = 0; i < (rows) * (cols); i++) \
        dst->name[i] = src->name[i];

void ce_cfg2_copy(ce_cfg *dst, const ce_cfg *src)
{
    int i;
    CE_CFG2_SCALARS(CE_X_SCOPY)
    CE_CFG2_ARRAYS(CE_X_ACOPY)
}

void ce_cfg2_encode(const ce_cfg *c, unsigned char *page)
{
    int i;
    CE_CFG2_SCALARS(CE_X_SENC)
    CE_CFG2_ARRAYS(CE_X_AENC)
}

/* every reader/writer is used by some field; keep the unused ones quiet */
static void ce_cfg_unused(void)
{
    P_UNUSED(rd_U08);
    P_UNUSED(rd_S08);
    P_UNUSED(rd_U32);
    P_UNUSED(wr_U08);
    P_UNUSED(wr_S08);
    P_UNUSED(wr_U32);
}

static p_bool ascending(const p_s16 *v, int n)
{
    int i;
    for (i = 1; i < n; i++)
        if (v[i] <= v[i - 1])
            return P_FALSE;
    return P_TRUE;
}

static p_bool ascending_u8(const p_u8 *v, int n)
{
    int i;
    for (i = 1; i < n; i++)
        if (v[i] <= v[i - 1])
            return P_FALSE;
    return P_TRUE;
}

#define CHECK_BINS(arr) if (!ascending(c->arr, (int)P_ARRAY_LEN(c->arr))) return #arr " bins must ascend"

void ce_cfg_aux_pins(const ce_cfg *c, p_u8 *pins)
{
    pins[0] = c->pin_iacv;
    pins[1] = c->pin_vvt;
    pins[2] = c->pin_boost;
    pins[3] = c->pin_alt;
    pins[4] = c->pin_fp;
    pins[5] = c->pin_mainrly;
    pins[6] = c->pin_ac;
    pins[7] = c->pin_fan;
    pins[8] = c->pin_cel;
    pins[9] = c->pin_ls7;
}

/* Two jobs on one output: injectors, coils, each auxiliary slot and the tach are
   separate jobs (injectors may share an output with each other, as may coils, for
   wired-together pairs). 0 if none, else the output number. */
static int pin_clash(const ce_cfg *c)
{
    p_u8 owner[33], aux[CE_NAUX_PINS];
    int k, n = c->cylinders > CE_MAXCYL ? CE_MAXCYL : c->cylinders;

    memset(owner, 0, sizeof(owner));
    ce_cfg_aux_pins(c, aux);
#define CLAIM(p, job) do { int p_ = (p), j_ = (job); \
        if (p_ > 32) return p_; \
        if (p_ > 0) { if (owner[p_] && owner[p_] != j_) return p_; owner[p_] = (p_u8)j_; } \
    } while (0)
    for (k = 0; k < n; k++) {
        CLAIM(c->inj_pin[k], 1);
        CLAIM(c->ign_pin[k], 2);
    }
    for (k = 0; k < CE_NAUX_PINS; k++)
        CLAIM(aux[k], 3 + k);
    CLAIM(c->pin_tach, 3 + CE_NAUX_PINS);
#undef CLAIM
    return 0;
}

/* a decimal from the tune layout ("0.1", "-720"): value = *m / 10^*d; 0 if empty */
static int dec(const char *s, p_s64 *m, int *d)
{
    int neg = 0, frac = -1;

    if (*s == '\0')
        return 0;
    if (*s == '-') {
        neg = 1;
        s++;
    }
    *m = 0;
    for (; *s != '\0'; s++) {
        if (*s == '.') {
            frac = 0;
            continue;
        }
        *m = *m * 10 + (*s - '0');
        if (frac >= 0)
            frac++;
    }
    if (neg)
        *m = -*m;
    *d = frac < 0 ? 0 : frac;
    return 1;
}

static p_s64 pow10i(int n)
{
    p_s64 r = 1;
    while (n-- > 0)
        r *= 10;
    return r;
}

/* the limits of one field, as raw values compare: raw * sm / 10^sd in [lo, hi] */
typedef struct {
    int on, sd, ld, hd, dd;
    p_s64 sm, lm, hm;
} range;

static void range_of(range *r, const char *sc, const char *lo, const char *hi)
{
    r->on = dec(sc, &r->sm, &r->sd) && dec(lo, &r->lm, &r->ld) && dec(hi, &r->hm, &r->hd);
    if (r->on) {
        r->dd = r->sd;
        if (r->ld > r->dd)
            r->dd = r->ld;
        if (r->hd > r->dd)
            r->dd = r->hd;
        r->sm *= pow10i(r->dd - r->sd);
        r->lm *= pow10i(r->dd - r->ld);
        r->hm *= pow10i(r->dd - r->hd);
    }
}

static int outside(const range *r, p_s32 raw)
{
    p_s64 v = (p_s64)raw * r->sm;
    return r->on && (v < r->lm || v > r->hm);
}

/* every number in the tune within the limits TunerStudio shows for it: a page written
   by hand or damaged in storage must not reach the engine (a fuel trim of -110 % used
   to wrap to an injector pulse of seconds). One table row per field, from the layout. */
#define RT_U08 0
#define RT_S08 1
#define RT_U16 2
#define RT_S16 3
#define RT_U32 4

typedef struct {
    const char *name, *sc, *lo, *hi;
    p_u16 off, n;
    p_u8 ty;
} limit;

static const limit limits[] = {
#define LIM_S(name, type, off, u, sc, lo, hi, dg, opts) \
    { #name, sc, lo, hi, (p_u16)offsetof(ce_cfg, name), 1, RT_##type },
#define LIM_A(name, type, off, rows, cols, u, sc, lo, hi, dg) \
    { #name, sc, lo, hi, (p_u16)offsetof(ce_cfg, name), (rows) * (cols), RT_##type },
    CE_CFG_SCALARS(LIM_S)
    CE_CFG_ARRAYS(LIM_A)
    CE_CFG2_SCALARS(LIM_S)
    CE_CFG2_ARRAYS(LIM_A)
#undef LIM_S
#undef LIM_A
};

static p_s32 field_at(const ce_cfg *c, const limit *l, int k)
{
    const unsigned char *b = (const unsigned char *)c + l->off;
    p_u8 u8;
    p_s8 s8;
    p_u16 u16;
    p_s16 s16;
    p_u32 u32;

    switch (l->ty) {
    case RT_U08: memcpy(&u8, b + k, 1); return (p_s32)u8;
    case RT_S08: memcpy(&s8, b + k, 1); return (p_s32)s8;
    case RT_U16: memcpy(&u16, b + 2 * k, 2); return (p_s32)u16;
    case RT_S16: memcpy(&s16, b + 2 * k, 2); return (p_s32)s16;
    default:     memcpy(&u32, b + 4 * k, 4); return (p_s32)u32;
    }
}

static const char *check_ranges(const ce_cfg *c)
{
    static char why[48];
    range r;
    int i, k, j;

    for (i = 0; i < (int)P_ARRAY_LEN(limits); i++) {
        range_of(&r, limits[i].sc, limits[i].lo, limits[i].hi);
        if (!r.on)
            continue;
        for (k = 0; k < (int)limits[i].n; k++)
            if (outside(&r, field_at(c, &limits[i], k))) {
                const char *tail = " is out of range";
                for (j = 0; limits[i].name[j] != '\0' && j < 30; j++)
                    why[j] = limits[i].name[j];
                for (k = 0; tail[k] != '\0'; k++)
                    why[j++] = tail[k];
                why[j] = '\0';
                return why;
            }
    }
    return 0;
}

const char *ce_cfg_check(const ce_cfg *c)
{
    const char *why;

    ce_cfg_unused();
    why = check_ranges(c);
    if (why != 0)
        return why;
    if (c->trigger_type > CE_TRIG_RUSEFI)
        return "unknown trigger type";
    if (c->trigger_type == CE_TRIG_RUSEFI) {
        const char *m;
        ce_tcam_cfg k;
        ce_tcam_cfg_tune(&k, c);
        m = ce_trigrf_check(c->trig_rusefi, c->trig_rf_cam, c->trig_rf_teeth,
                            c->trig_rf_skip, c->cylinders, &k);
        if (m)
            return m;
    }
    if (c->trigger_type == CE_TRIG_SHAPE) {
        const char *m = ce_trigtab_check(ce_trigtab_shape(c->trig_shape), c->cylinders);
        if (m)
            return m;
    }
    if (c->trigger_type == CE_TRIG_WHEEL) {
        if (c->trig_teeth < 3 || c->trig_teeth > 120 || c->trig_missing < 1 || c->trig_missing > 3 ||
            c->trig_teeth - c->trig_missing < 2)
            return "the wheel needs 3-120 teeth, 1-3 missing, and at least 2 present";
        if (c->trig_on_cam > 1 || c->trig_cam > 1)
            return "a list setting has an invalid value";
        if (!c->trig_on_cam && !c->trig_cam && (c->cylinders & 1))
            return "an odd cylinder count needs 720-degree sync: a cam signal or a cam wheel";
    }
    if (c->displacement_cc < 100 || c->inj_flow < 50 || c->fuel_density < 500 || c->stoich < 500)
        return "engine or injector constants out of range";
    if (c->rev_limit <= c->crank_rpm || c->rev_hyst >= c->rev_limit)
        return "rev limit must be above cranking rpm";
    if (c->max_dwell < 1000 || c->max_dwell > 15000)
        return "max dwell must be 1-15 ms";
    if (c->map_v1 <= c->map_v0 || c->tps_v1 == c->tps_v0)
        return "MAP or TPS calibration voltages are equal";
    if (c->vref < 3000 || c->an_div < 1000 || c->vbat_div < 1000)
        return "ADC reference or divider out of range";
    CHECK_BINS(clt_mv);
    CHECK_BINS(iat_mv);
    CHECK_BINS(wue_bins);
    CHECK_BINS(crank_bins);
    CHECK_BINS(dead_bins);
    CHECK_BINS(dwell_bins);
    CHECK_BINS(ve_rpm);
    CHECK_BINS(ve_map);
    CHECK_BINS(ign_rpm);
    CHECK_BINS(ign_map);
    CHECK_BINS(lam_rpm);
    CHECK_BINS(lam_map);
    CHECK_BINS(idle_bins);
    CHECK_BINS(iat_adv_bins);
    CHECK_BINS(clt_adv_bins);
    CHECK_BINS(ase_bins);
    CHECK_BINS(clt_rev_bins);
    CHECK_BINS(ae_bins);
    CHECK_BINS(flex_bins);
    CHECK_BINS(mest_tps);
    CHECK_BINS(mest_rpm);
    CHECK_BINS(boost_rpm);
    CHECK_BINS(boost_tps);
    CHECK_BINS(vvt_rpm);
    CHECK_BINS(vvt_map);
    CHECK_BINS(gp1_rpm);
    CHECK_BINS(gp1_load);
    CHECK_BINS(gp2_rpm);
    CHECK_BINS(gp2_load);
    CHECK_BINS(phase_rpm);
    CHECK_BINS(phase_map);
    CHECK_BINS(knock_rpm);
    CHECK_BINS(prime_bins);
    CHECK_BINS(coast_rpm);
    if (c->load_mode > CE_LOAD_MAF || c->lambda_src > CE_LAM_CAN || c->rev_cut > CE_CUT_BOTH ||
        c->boost_mode > CE_BOOST_CLOSED || c->gp1_axis > CE_AXIS_VSS || c->gp2_axis > CE_AXIS_VSS)
        return "a list setting has an invalid value";
    {
        /* the firing order: each of cylinders 1..n exactly once, then zeros */
        unsigned seen = 0;
        int k, n = c->cylinders;
        if (n < 1 || n > CE_MAXCYL)
            return "cylinders must be 1 to 12";
        for (k = 0; k < CE_MAXCYL; k++) {
            int f = c->firing_order[k];
            if (k < n && (f < 1 || f > n || (seen & (1u << f))))
                return "the firing order must list each cylinder once";
            if (k >= n && f != 0)
                return "the firing order has more entries than cylinders";
            if (k < n)
                seen |= 1u << f;
        }
        if (c->ign_mode > CE_IGN_SINGLE || c->inj_mode > CE_INJ_SIMUL)
            return "invalid ignition or injection mode";
        if (c->ign_mode == CE_IGN_WASTED && (n & 1))
            return "wasted spark needs an even number of cylinders";
        if (c->ign_mode == CE_IGN_SINGLE && (72000L % (long)n) != 0)
            return "one coil needs 720 degrees to divide evenly by the cylinder count";
    }
    if (pin_clash(c))
        return "one output is assigned to two jobs (or is above 32)";
    if (c->load_mode == CE_LOAD_MAF && !ascending(c->maf_mv, 16))
        return "maf_mv bins must ascend";
    /* the fuel models translated from rusEFI (ce_fuel.c): their bins only when used */
    if (c->tchg_mode > CE_TCHG_TABLE || c->ww_complex > 1 || c->inj_nl_mode > CE_INJNL_FORD)
        return "a list setting has an invalid value";
    if (c->tchg_mode == CE_TCHG_TABLE && !ascending(c->tchg_bins, 8))
        return "tchg_bins bins must ascend";
    if (c->iat_fuel_on && !ascending(c->iat_fuel_bins, 8))
        return "iat_fuel_bins bins must ascend";
    if (c->ww_complex && (!ascending(c->ww_clt_bins, 8) || !ascending_u8(c->ww_map_bins, 8)))
        return "ww_clt_bins and ww_map_bins bins must ascend";
    if (c->wot_on && !ascending(c->wot_time, 8))
        return "wot_time bins must ascend";
    if (c->ve_idle_on && (!ascending_u8(c->ve_idle_rpm, 4) || !ascending_u8(c->ve_idle_load, 4)))
        return "ve_idle_rpm and ve_idle_load bins must ascend";
    if (c->crank_tps_on && !ascending(c->crank_tps_bins, 8))
        return "crank_tps_bins bins must ascend";
    if (c->baro_corr_on && (!ascending_u8(c->baro_corr_kpa, 4) || !ascending_u8(c->baro_corr_rpm, 4)))
        return "baro_corr_kpa and baro_corr_rpm bins must ascend";
    if (c->lambda_src == CE_LAM_ANALOG && c->lam_v1 == c->lam_v0)
        return "analog lambda calibration voltages are equal";
    if (c->fps_comp && (c->fps_ref < 1000 || c->fps_rail < 1000))
        return "fuel pressure compensation needs reference and rail pressures";
    if (c->fan_off > c->fan_on || c->fan2_off > c->fan2_on)
        return "fan off temperature must be below the on temperature";
    if (c->idle_min > c->idle_max || c->vvt_min > c->vvt_max || c->boost_min > c->boost_max ||
        c->alt_min > c->alt_max)
        return "a controller's minimum is above its maximum";
    if (c->crank_dwell < 1000 || c->crank_dwell > c->max_dwell)
        return "cranking dwell must be 1 ms to the max dwell";
    why = ce_tcam_check(c);
    if (why != 0)
        return why;
    return ce_cfg2_check(c);
}

/* the factory tune for this board, with the year preset of a refused tune (0: none);
   returns 1 if the preset applied. Page 2 gets the defaults and the preset's changes. */
static int factory(ce_cfg *c, void (*board)(ce_cfg *), int year)
{
    ce_cfg_defaults(c);
    if (board)
        board(c);
    if (year >= 1 && year <= CE_NPRESETS && ce_cfg_preset(c, year)) {
        /* the preset keeps page 1's board settings but restarts page 2 from its defaults:
           the board's hook (pins, scaling: nothing about the car) goes on again */
        if (board)
            board(c);
        return 1;
    }
    return 0;
}

/* the factory page 2 for this board and year, taken from a factory tune built in
   scratch; c's page 1 is left as it is */
static void factory2(ce_cfg *c, ce_cfg *scratch, void (*board)(ce_cfg *), int year)
{
    (void)factory(scratch, board, year);
    ce_cfg2_copy(c, scratch);
}

int ce_cfg_load(ce_cfg *c, ce_cfg *scratch, unsigned char *page, unsigned char *page2, int have,
                void (*board)(ce_cfg *))
{
    int flags = CE_LOAD_DEFAULTS, year = 0, p2 = 0;

    if (have & CE_HAVE_P1) {
        ce_cfg_decode(c, page);
        if (c->tune_layout == 0u)
            c->tune_layout = 1u;          /* saved before the layout was recorded */
        /* page 1 alone is judged with the factory page 2 beside it: the board's and,
           for the car page 1 names, the year preset's */
        year = c->year_preset;            /* its offset is the same in every layout */
        factory2(c, scratch, board, year);
        if (c->tune_layout == CE_CFG_LAYOUT && ce_cfg_check(c) == 0) {
            flags = 0;
        } else {
            flags |= CE_LOAD_BAD;
        }
    }
    if (flags != 0 && factory(c, board, year))
        flags |= CE_LOAD_PRESET;
    /* page 2 on its own: the stored one if it is this layout and the whole tune passes.
       It is decoded into c; page 2 is self-contained, so when it is refused c gets back
       the page 2 it had (the factory's, with the year preset's changes if page 1 was
       refused), and page 1 is untouched either way. */
    if (have & CE_HAVE_P2) {
        ce_cfg2_decode(c, page2);
        if (c->tune2_layout == CE_CFG2_LAYOUT && ce_cfg_check(c) == 0) {
            p2 = 1;
        } else {
            flags |= CE_LOAD_P2_BAD;
            if (flags & CE_LOAD_DEFAULTS)
                (void)factory(c, board, year);
            else
                factory2(c, scratch, board, year);
        }
    }
    if (!p2)
        flags |= CE_LOAD_P2_DEFAULTS;
    memset(page, 0, CE_PAGE_SIZE);
    ce_cfg_encode(c, page);
    memset(page2, 0, CE_PAGE2_SIZE);
    ce_cfg2_encode(c, page2);
    return flags;
}
