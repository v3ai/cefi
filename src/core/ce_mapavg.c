/* ce_mapavg.c - MAP averaging over a crank-angle window per cylinder (universal C).
 * Translated from rusEFI firmware/controllers/modules/map_averaging/map_averaging.cpp (and
 * .h), util/efilib.cpp (isPhaseInRange), util/math/exp_average.h,
 * controllers/algo/engine_configuration.cpp (MAP window defaults),
 * controllers/trigger/decoders/trigger_structure.cpp (wrapAngle) and
 * controllers/algo/engine_cylinder.cpp (getAngleOffset), at 4185dc5, (C) rusEFI
 * contributors, GPL v3. The scheduler, the ADC and the sensor registry are the caller's
 * (ce_mapavg.h); deviations are marked "cefi:". */
#include <float.h>
#include "ce_mapavg.h"
#include "ce_fmath.h"
#include "ce_fuel.h"

/* rusEFI: assertAngleRange fails above this and wrapAngle then loops on; cefi: clamp so the
   wrapping loops below always end quickly */
#define ANGLE_LIMIT 1.0e6f

static int is_zero(float x)
{
    return !(x > 0.0f) && !(x < 0.0f);
}

void ce_mapavg_defaults(ce_mapavg_cfg *c, ce_mapavg_tabs *t)
{
    /* setRpmTableBin: 650, then 800 + 900 * (i - 1), the last bin 7000 */
    static const float bins[CE_MAPAVG_TAB] = {650.0f, 800.0f, 1700.0f, 2600.0f, 3500.0f, 4400.0f,
                                              5300.0f, 7000.0f};
    /* setLinearCurve(samplingAngle, 100, 130, 1): 100 + 30 * i / 7 rounded to a whole degree */
    static const float angle[CE_MAPAVG_TAB] = {100.0f, 104.0f, 109.0f, 113.0f, 117.0f, 121.0f,
                                               126.0f, 130.0f};
    int i;

    for (i = 0; i < CE_MAPAVG_TAB; i++) {
        t->angle_bins[i] = bins[i];
        t->angle_vals[i] = angle[i];
        t->win_bins[i] = bins[i];
        t->win_vals[i] = 50.0f;            /* setLinearCurve(samplingWindow, 50, 50, 1) */
    }
    c->enabled = 1;                        /* isMapAveragingEnabled */
    c->one_cylinder = 0;
    c->cylinders = 4;
    c->min_buf_len = 1;                    /* mapMinBufferLength */
    c->exp_alpha = 1.0f;                   /* mapExpAverageAlpha, after the default fixup */
    c->angle_bins = t->angle_bins;
    c->angle_vals = t->angle_vals;
    c->win_bins = t->win_bins;
    c->win_vals = t->win_vals;
    c->n_angle = CE_MAPAVG_TAB;
    c->n_win = CE_MAPAVG_TAB;
}

void ce_mapavg_apply_cfg(ce_mapavg *M)
{
    int n, i;

    /* applyMapMinBufferLength: range check, reset the index, fill with the maximum */
    n = M->cfg->min_buf_len;
    if (n > CE_MAPAVG_MAX_CYL)
        n = CE_MAPAVG_MAX_CYL;
    if (n < 1)
        n = 1;
    M->buf_len = (p_u8)n;
    M->buf_idx = 0;
    for (i = 0; i < n; i++)
        M->buf[i] = FLT_MAX;
}

void ce_mapavg_init(ce_mapavg *M, const ce_mapavg_cfg *cfg, ce_conv *conv, ce_sens *out)
{
    int i;

    M->cfg = cfg;
    M->conv = conv;
    M->out = out;
    for (i = 0; i < CE_MAPAVG_MAX_CYL; i++) {
        M->start[i] = 0.0f;
        M->per_cyl[i] = 0;
        M->buf[i] = FLT_MAX;
    }
    M->duration = 0.0f;
    M->cycle = 720.0f;
    M->is_averaging = 0;
    M->is_valid = 0;
    M->instant = 0.0f;
    M->warn_instant = 0;
    M->warn_no_samples = 0;
    M->active = 0;
    M->cyl = 0;
    M->counter = 0;
    M->last_counter = 0;
    M->sum = 0.0f;
    ce_expavg_init(&M->filt);
    /* rusEFI applies the buffer length only when averaging is enabled; the cost is nil */
    ce_mapavg_apply_cfg(M);
}

void ce_mapavg_offsets(float *out, int cylinders, const p_u8 *firing_order, float cycle,
                       const float *adjust)
{
    int k;

    /* m_baseAngleOffset = engineCycle * index / cylindersCount, plus timing_offset_cylinder */
    for (k = 0; k < cylinders && k < CE_MAPAVG_MAX_CYL; k++) {
        int c = firing_order[k];
        float base = cycle * (float)k / (float)cylinders;

        if (c >= 0 && c < CE_MAPAVG_MAX_CYL)
            out[c] = adjust ? base + adjust[c] : base;
    }
}

/* wrapAngle */
static float wrap_angle(float angle, float cycle)
{
    if (ce_fisnan(angle))
        return 0.0f;                       /* rusEFI: firmwareError, angle = 0 */
    angle = ce_fclamp(angle, -ANGLE_LIMIT, ANGLE_LIMIT);
    while (angle < 0.0f)
        angle += cycle;
    while (angle >= cycle)
        angle -= cycle;
    return angle;
}

void ce_mapavg_update(ce_mapavg *M, float rpm, float cycle, const float *cyl_offset)
{
    const ce_mapavg_cfg *c = M->cfg;
    float start, dur, period, hi;
    int i, n;

    n = c->cylinders;
    if (n < 1)
        n = 1;                             /* cefi: rusEFI divides by cylindersCount */
    if (n > CE_MAPAVG_MAX_CYL)
        n = CE_MAPAVG_MAX_CYL;
    if (!(cycle > 0.0f))
        cycle = 720.0f;                    /* cefi: engineCycle is never zero in rusEFI */
    M->cycle = cycle;

    start = ce_fx_interp(c->angle_bins, c->angle_vals, c->n_angle, rpm);
    for (i = 0; i < n; i++)
        M->start[i] = wrap_angle(start + cyl_offset[i], cycle);

    dur = ce_fx_interp(c->win_bins, c->win_vals, c->n_win, rpm);
    /* clamp the duration to slightly less than one cylinder period; clampF(10, d, period - 10) */
    period = cycle / (float)n;
    hi = period - 10.0f;
    if (ce_fisnan(dur) || dur < 10.0f)     /* cefi: a NaN window is the minimum, not NaN */
        dur = 10.0f;
    else if (dur > hi)
        dur = hi;
    M->duration = dur;
}

/* isPhaseInRange */
static int phase_in_range(float test, float current, float next)
{
    int after_current = test >= current;
    int before_next = test < next;

    if (next > current)
        return after_current && before_next;
    /* near the end of the cycle: wrap-around */
    return after_current || before_next;
}

int ce_mapavg_phase(const ce_mapavg *M, float cur_phase, float next_phase, ce_mapavg_ev *ev)
{
    const ce_mapavg_cfg *c = M->cfg;
    int n, count, i, k = 0;

    if (!c->enabled)
        return 0;
    n = c->cylinders;
    if (n > CE_MAPAVG_MAX_CYL)
        n = CE_MAPAVG_MAX_CYL;
    count = c->one_cylinder ? 1 : n;
    for (i = 0; i < count; i++) {
        float s = M->start[i];
        float off;

        if (!phase_in_range(s, cur_phase, next_phase))
            continue;
        off = s - cur_phase;
        if (off < 0.0f)
            off += M->cycle;
        ev[k].angle = off;
        ev[k].cyl = (p_u8)i;
        k++;
    }
    return k;
}

int ce_mapavg_start(ce_mapavg *M, int cyl)
{
    if (is_zero(M->duration))
        return 0;                          /* zero duration: the engine was not spinning, abort */
    CE_MAPAVG_LOCK();
    M->counter = 0;
    M->sum = 0.0f;
    M->active = 1;
    M->cyl = (p_u8)cyl;
    CE_MAPAVG_UNLOCK();
    M->is_averaging = 1;
    return 1;
}

float ce_mapavg_filter(ce_mapavg *M, float v)
{
    float a = M->cfg->exp_alpha;

    if (!(a > 0.0f && a <= 1.0f))
        a = 1.0f;                          /* default_base_engine.cpp fixup */
    ce_expavg_alpha(&M->filt, a);
    return ce_expavg_init_or_avg(&M->filt, v);
}

void ce_mapavg_stop(ce_mapavg *M, p_u32 now_us)
{
    CE_MAPAVG_LOCK();
    M->active = 0;
    if (M->counter > 0) {
        float avg = M->sum / (float)M->counter;
        float mn;
        p_u32 u;
        int i;

        M->last_counter = M->counter;
        /* TODO in rusEFI: this should be per sensor, not one for all MAP sensors */
        M->buf[M->buf_idx] = avg;
        M->buf_idx = (p_u8)((M->buf_idx + 1) % M->buf_len);
        /* the minimum (only works for pressure values, not raw voltages) */
        mn = M->buf[0];
        for (i = 1; i < M->buf_len; i++)
            if (M->buf[i] < mn)
                mn = M->buf[i];
        u = ce_f2u(mn);                    /* cefi: clamped, rusEFI's cast overflows above 255 kPa */
        M->per_cyl[M->cyl] = (p_u8)(u > 255u ? 255u : u);
        if (M->out)
            ce_sens_set_valid(M->out, ce_mapavg_filter(M, mn), now_us);
    } else {
        M->warn_no_samples++;              /* "No MAP values to average" */
    }
    CE_MAPAVG_UNLOCK();
}

void ce_mapavg_end(ce_mapavg *M, p_u32 now_us)
{
    ce_mapavg_stop(M, now_us);
    M->is_averaging = 0;
}

ce_sres ce_mapavg_submit(ce_mapavg *M, float volts)
{
    ce_sres r;

    if (M->conv)
        r = ce_conv_run(M->conv, volts);
    else
        r = ce_sres_bad(CE_SC_UNKNOWN);
    if (M->active && r.ok) {
        CE_MAPAVG_LOCK();
        M->counter++;
        M->sum += r.v;
        CE_MAPAVG_UNLOCK();
    }
    return r;
}

void ce_mapavg_adc(ce_mapavg *M, float volts, int channel_ready)
{
    ce_sres r;

    /* hardware starts ADC callbacks before the channel token and the converter are ready;
       that is not a sensor fault */
    if (!channel_ready || !M->conv) {
        M->is_valid = 0;
        M->instant = 0.0f;
        return;
    }
    r = ce_mapavg_submit(M, volts);
    if (!r.ok) {
        M->warn_instant++;                 /* "Invalid MAP at ..." */
        M->is_valid = 0;
    } else {
        M->is_valid = 1;
    }
    M->instant = ce_sres_or(r, 0.0f);
}
