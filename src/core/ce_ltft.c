/* ce_ltft.c - long-term fuel trim (universal C).
 * Translated from rusEFI firmware/controllers/long_term_fuel_trim.{h,cpp} at 4185dc5
 * (rusefi/rusefi), (C) rusEFI contributors, GPL v3.
 * Deviations:
 *  - No engine singleton, no storage manager: the trims are a ce_ltft_state the caller
 *    persists; "save requested" is reported in ce_ltft.save_requested.
 *  - The learn step takes its length (rusEFI: FAST_CALLBACK_PERIOD_MS = 5 ms) and the
 *    short-term trim / launch states as parameters.
 *  - hypotf() is ce_fsqrt(x*x + y*y) (no libm); the last bit can differ.
 *  - The custom board hook for applying the trims to the VE table is not carried.
 *  - fillRandom (development only) is not carried. */
#include "ce_ltft.h"
#include "ce_fmath.h"
#include <string.h>

#define PERCENT_DIV 0.01f



void ce_ltft_state_reset(ce_ltft_state *s)
{
    int b, i, j;

    s->hold_mask = 0u;
    s->hold_e = 0u;
    s->hold[0] = s->hold[1] = s->hold[2] = s->hold[3] = 0u;
    for (b = 0; b < CE_LTFT_BANKS; b++) {
        for (i = 0; i < CE_LTFT_LOAD; i++) {
            for (j = 0; j < CE_LTFT_RPM; j++) {
                s->trims[b][i][j] = 0.0f;
            }
        }
    }
}

void ce_ltft_reset(ce_ltft *l, ce_ltft_state *s)
{
    int b;
    ce_ltft_state_reset(s);
    l->cnt_hit = 0;
    l->cnt_miss = 0;
    l->cnt_deadband = 0;
    for (b = 0; b < CE_LTFT_BANKS; b++) {
        l->accumulated[b] = 0.0f;
    }
}

void ce_ltft_init(ce_ltft *l, ce_ltft_state *s)
{
    int b;
    l->learning = 0;
    l->correcting = 0;
    l->save_pending = 0;
    l->load_pending = 0;
    l->load_error = 0;
    l->save_requested = 0;
    l->ve_need_refresh = 0;
    l->show_update = 0;
    for (b = 0; b < CE_LTFT_BANKS; b++) {
        l->correction[b] = 1.0f;
    }
    ce_ltft_reset(l, s);
}

/* ltft.timeConstant[region]: rusEFI's ini lists the four elements as ltft_timeConstant1..4 */
static float time_constant(const ce_cfg *c, int region)
{
    switch (region) {
    case CE_FT_IDLE:
        return CE_F_ltft_timeConstant1(c);
    case CE_FT_OVERRUN:
        return CE_F_ltft_timeConstant2(c);
    case CE_FT_POWER:
        return CE_F_ltft_timeConstant3(c);
    default:
        return CE_F_ltft_timeConstant4(c);
    }
}

static float integrator_gain(const ce_cfg *c, int region)
{
    return 1.0f / ce_pr_clampf(1.0f, time_constant(c, region), 3000.0f);
}

static float max_adjustment(const ce_cfg *c)
{
    /* not less than 0, nor more than the maximum add */
    return ce_pr_clampf(0.0f, PERCENT_DIV * CE_F_ltft_maxAdd(c), CE_LTFT_MAX_ADJ);
}

static float min_adjustment(const ce_cfg *c)
{
    return ce_pr_clampf(-CE_LTFT_MAX_ADJ, -PERCENT_DIV * CE_F_ltft_maxRemove(c), 0.0f);
}

void ce_ltft_learn(ce_ltft *l, ce_ltft_state *s, const ce_cfg *c, const ce_cl_result *in,
                   float rpm, float load, const float *load_bins, const float *rpm_bins,
                   float dt_s, p_bool stft_enabled, p_bool launch_active)
{
    ce_bin x, y;
    float weight, k;
    int b;
    p_bool adjusted = 0;

    /* LTFT uses the STFT output: if the STFT is not correcting, LTFT does not learn */
    if (!((p_bool)CE_B(c, ltft_enabled)) || l->save_pending || l->load_pending || !stft_enabled) {
        l->learning = 0;
        return;
    }
    /* pause learning during two-step launch: the STFT output is frozen */
    if (launch_active) {
        l->learning = 0;
        return;
    }
    /* x - load, y - rpm */
    x = ce_pr_closest_bin(load, load_bins, CE_LTFT_LOAD);
    y = ce_pr_closest_bin(rpm, rpm_bins, CE_LTFT_RPM);
    /* skip learning if the point falls far outside the table */
    if (ce_fabs(x.frac) > 0.5f || ce_fabs(y.frac) > 0.5f) {
        l->cnt_miss++;
        l->learning = 0;
        return;
    }
    /* weight by the distance from the cell centre */
    weight = 1.0f - ce_fsqrt(x.frac * x.frac + y.frac * y.frac) /
                    ce_fsqrt(0.5f * 0.5f + 0.5f * 0.5f);
    k = integrator_gain(c, in->region) * dt_s * weight;

    for (b = 0; b < CE_LTFT_BANKS; b++) {
        float correction = in->banks[b] - 1.0f;
        float trim, new_trim;
        /* within the deadband: no adjustment */
        if (ce_fabs(correction) < PERCENT_DIV * CE_F_ltft_deadband(c)) {
            continue;
        }
        trim = s->trims[b][x.idx][y.idx];
        new_trim = trim + k * (correction - trim);
        new_trim = ce_pr_clampf(min_adjustment(c), new_trim, max_adjustment(c));
        l->accumulated[b] += new_trim - trim;
        s->trims[b][x.idx][y.idx] = new_trim;
        adjusted = 1;
    }
    l->learning = adjusted;
    if (adjusted) {
        l->cnt_hit++;
        l->show_update = 1;
        if ((l->cnt_hit % CE_LTFT_SAVE_AFTER_HITS) == 0) {
            l->save_requested = 1;      /* the caller queues the write and clears this */
        }
    } else {
        l->cnt_deadband++;
    }
}

ce_cl_result ce_ltft_get_trims(ce_ltft *l, const ce_ltft_state *s, const ce_cfg *c,
                               float rpm, float load, const float *load_bins,
                               const float *rpm_bins)
{
    ce_cl_result r;
    int b;
    r.region = CE_FT_IDLE;
    for (b = 0; b < CE_LTFT_BANKS; b++) {
        r.banks[b] = 1.0f;
    }
    if (!((p_bool)CE_B(c, ltft_correctionEnabled)) || l->load_pending) {
        for (b = 0; b < CE_LTFT_BANKS; b++) {
            l->correction[b] = 1.0f;
        }
        l->correcting = 0;
        /* rusEFI returns a default ClosedLoopFuelResult here (banks 1.0) */
        return r;
    }
    for (b = 0; b < CE_LTFT_BANKS; b++) {
        l->correction[b] = 1.0f + ce_pr_interp3d(&s->trims[b][0][0], load_bins, CE_LTFT_LOAD,
                                                 load, rpm_bins, CE_LTFT_RPM, rpm);
        r.banks[b] = l->correction[b];
    }
    l->correcting = 1;
    return r;
}

void ce_ltft_apply_to_ve(ce_ltft *l, ce_ltft_state *s, float *ve)
{
    int i, j, b;
    for (i = 0; i < CE_LTFT_LOAD; i++) {
        for (j = 0; j < CE_LTFT_RPM; j++) {
            float k = 0.0f;
            /* one VE table, CE_LTFT_BANKS banks of trims */
            for (b = 0; b < CE_LTFT_BANKS; b++) {
                k += 1.0f + s->trims[b][i][j];
            }
            k = k / (float)CE_LTFT_BANKS;
            ve[i * CE_LTFT_RPM + j] = ve[i * CE_LTFT_RPM + j] * k;
        }
    }
    ce_ltft_state_reset(s);
    l->ve_need_refresh = 1;
}

void ce_ltft_load_begin(ce_ltft *l)
{
    l->load_pending = 1;
}

void ce_ltft_loaded(ce_ltft *l, ce_ltft_state *s, p_bool ok)
{
    if (!ok) {
        ce_ltft_state_reset(s);     /* LtftState::load: reset to defaults */
    }
    l->load_pending = 0;
}

void ce_ltft_slow(ce_ltft *l, ce_ltft_state *s, float secs_since_start)
{
    /* we can wait some time for LTFT to be loaded from storage */
    if (l->load_pending && secs_since_start > 5.0f) {
        ce_ltft_state_reset(s);
        l->load_pending = 0;
        l->load_error = 1;
    }
}

void ce_ltft_stored(ce_ltft *l)
{
    l->save_requested = 0;
    l->save_pending = 0;
}

p_bool ce_ltft_ve_updated(ce_ltft *l)
{
    if (l->ve_need_refresh) {
        l->ve_need_refresh = 0;
        return 1;
    }
    return 0;
}

/* ---- TunerStudio's page 0x0200 and the CEF5 record */
#define LTFT_LIMIT 0.35f        /* the .ini's limits of ltft_table_bank1/2: -35 .. 35 percent, the trims are fractions */

static p_u32 f2bits(float v)
{
    return ce_f32_to_bits(v);
}

void ce_ltft_page_read(const ce_ltft_state *s, size_t off, unsigned char *out, size_t n)
{
    const float *t = &s->trims[0][0][0];
    size_t i;

    for (i = 0; i < n; i++) {
        size_t at = off + i;

        if (at >= (size_t)CE_LTFT_PAGE_SIZE) {
            out[i] = 0;
        } else {
            p_u32 b = f2bits(t[at / 4u]);

            out[i] = (unsigned char)((b >> (8u * (unsigned)(at % 4u))) & 0xFFu);
        }
    }
}

int ce_ltft_page_write(ce_ltft_state *s, size_t off, const unsigned char *in, size_t n)
{
    float *t = &s->trims[0][0][0];
    size_t first, last, e;
    int changed = 0, refused = 0;

    if (off >= (size_t)CE_LTFT_PAGE_SIZE || n == 0u)
        return 0;
    if (n > (size_t)CE_LTFT_PAGE_SIZE - off)
        n = (size_t)CE_LTFT_PAGE_SIZE - off;
    first = off / 4u;
    last = (off + n - 1u) / 4u;
    for (e = first; e <= last; e++) {
        unsigned char b[4];
        size_t k;
        int ok = 0;
        unsigned mask = 0u;
        float v;
        p_u32 u;

        if (s->hold_mask != 0u && (size_t)s->hold_e == e) {
            for (k = 0; k < 4u; k++)
                b[k] = s->hold[k];                           /* the element as the last chunk left it */
            mask = s->hold_mask;
        } else {
            ce_ltft_page_read(s, e * 4u, b, 4u);             /* the element's bytes, then the written ones over them */
        }
        for (k = 0; k < 4u; k++) {
            size_t at = e * 4u + k;

            if (at >= off && at < off + n) {
                b[k] = in[at - off];
                mask |= 1u << k;
            }
        }
        u = (p_u32)b[0] | ((p_u32)b[1] << 8) | ((p_u32)b[2] << 16) | ((p_u32)b[3] << 24);
        v = ce_f32_from_bits(u, &ok);
        if (ok && v >= -LTFT_LIMIT && v <= LTFT_LIMIT) {
            if (s->hold_mask != 0u && (size_t)s->hold_e == e)
                s->hold_mask = 0u;
            if (t[e] < v || t[e] > v) {
                t[e] = v;
                changed = 1;
            }
        } else if (mask == 0xFu) {
            if (s->hold_mask != 0u && (size_t)s->hold_e == e)
                s->hold_mask = 0u;
            refused = 1;                                     /* the whole element was written and is no value of the page */
        } else {
            for (k = 0; k < 4u; k++)
                s->hold[k] = b[k];                           /* wait for the rest of the element */
            s->hold_e = (p_u16)e;
            s->hold_mask = (p_u8)mask;
        }
    }
    return (changed ? CE_LTFT_W_CHANGED : 0) | (refused ? CE_LTFT_W_REFUSED : 0);
}

int ce_ltft_load_record(ce_ltft_state *s, const unsigned char *p, size_t n)
{
    size_t i;

    if (p != 0 && n > (size_t)CE_LTFT_PAGE_SIZE) {
        ce_ltft_state_reset(s);
        return 0;
    }
    /* validate the record first, then copy it: no copy of the state on the stack (2 KB at boot) */
    for (i = 0; p != 0 && i < n / 4u; i++) {
        int ok = 0;
        p_u32 u = (p_u32)p[4u * i] | ((p_u32)p[4u * i + 1u] << 8) | ((p_u32)p[4u * i + 2u] << 16) | ((p_u32)p[4u * i + 3u] << 24);
        float v = ce_f32_from_bits(u, &ok);

        if (!ok || v < -LTFT_LIMIT || v > LTFT_LIMIT) {
            ce_ltft_state_reset(s);
            return 0;
        }
    }
    ce_ltft_state_reset(s);
    for (i = 0; p != 0 && i < n / 4u; i++) {
        int ok = 0;
        p_u32 u = (p_u32)p[4u * i] | ((p_u32)p[4u * i + 1u] << 8) | ((p_u32)p[4u * i + 2u] << 16) | ((p_u32)p[4u * i + 3u] << 24);

        (&s->trims[0][0][0])[i] = ce_f32_from_bits(u, &ok);
    }
    return 1;
}

static size_t src_len(void *ctx, int id)
{
    (void)ctx;
    (void)id;
    return (size_t)CE_LTFT_PAGE_SIZE;
}

static void src_read(void *ctx, int id, size_t off, unsigned char *buf, size_t n)
{
    const ce_ltft_src *x = (const ce_ltft_src *)ctx;

    (void)id;
    ce_ltft_page_read(x->s, off, buf, n);
}

void ce_ltft_src_init(ce_ltft_src *x, const ce_ltft_state *s)
{
    x->s = s;
    x->src.ctx = x;
    x->src.len = src_len;
    x->src.read = src_read;
}
