/* ce_cfg.c - tune page encode/decode (universal C). */
#include <string.h>
#include "ce_cfg.h"
#include "ce_trigtab.h"
#include "p_util.h"

#define CE_X_SFIELD(name, type, off, u, sc, lo, hi, dg, opts) \
    { #name, #type, off, 0, 0, u, sc, lo, hi, dg, opts },
#define CE_X_AFIELD(name, type, off, rows, cols, u, sc, lo, hi, dg) \
    { #name, #type, off, rows, cols, u, sc, lo, hi, dg, "" },

const ce_field ce_cfg_fields[] = {
    CE_CFG_SCALARS(CE_X_SFIELD)
    CE_CFG_ARRAYS(CE_X_AFIELD)
    { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 }
};
const int ce_cfg_nfields = (int)(sizeof(ce_cfg_fields) / sizeof(ce_cfg_fields[0])) - 1;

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

const char *ce_cfg_check(const ce_cfg *c)
{
    ce_cfg_unused();
    if (c->trigger_type > CE_TRIG_SHAPE)
        return "unknown trigger type";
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
    return 0;
}
