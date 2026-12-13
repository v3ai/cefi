/* ce_hist.c - histograms for CPU performance analysis (universal C).
 * Translated from rusEFI firmware/util/histogram.cpp and histogram.h at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 * Changes: the bounds and the small-value index live in a caller's ce_hist_ctx instead
 * of statics; the 5 % step is the integer prev / 20 (rusEFI: (int64)((double)prev * 0.05),
 * which differs only above 2^53 where the double loses integers); the overflow guard
 * is done before the addition (rusEFI relies on a signed overflow); the report's int64
 * entries are clamped to p_s32 and its float-to-int conversion uses ce_f2i; the
 * confidence points are computed in float as rusEFI's initializer does. */
#include "ce_hist.h"
#include "ce_fmath.h"
#include "ce_str.h"

/* 0x7fffffffffffffff without a 64-bit literal suffix */
static p_s64 s64_max(void)
{
    return (p_s64)((P_U64_C(1) << 63) - 1u);
}

void ce_hist_ctx_init(ce_hist_ctx *x)
{
    int i, j;
    p_s64 maxv = s64_max();

    x->bounds[0] = 0;
    for (i = 1; i < CE_HIST_BOUND_LENGTH; i++) {
        p_s64 prev = x->bounds[i - 1];
        p_s64 step = prev / 20;                  /* H_ACCURACY 0.05 */
        p_s64 next;
        if (prev > maxv - step)
            next = maxv;                         /* "overflow over Long.MAX_VALUE occurred" */
        else
            next = prev + step;
        if (next == prev && prev < maxv)
            next = prev + 1;                     /* minimum step for small numbers */
        x->bounds[i] = next;
    }
    x->bounds[CE_HIST_BOUND_LENGTH - 1] = maxv;

    for (i = 0, j = 0; j < CE_HIST_SBI_SIZE; i++)
        while (j < x->bounds[i + 1] && j < CE_HIST_SBI_SIZE)
            x->small_index[j++] = (p_s32)i;

    /* H_CONFIDENCE 0.8f */
    x->conf[0] = 0.5f - 0.8f * 0.5f;
    x->conf[1] = 0.5f;
    x->conf[2] = 0.5f + 0.8f * 0.5f;
    x->ready = P_TRUE;
}

int ce_hist_index(const ce_hist_ctx *x, p_s64 value)
{
    int l, r;
    if (!x->ready)
        return 0;                                /* rusEFI: efiAssert "histo initialized" */
    if (value < 0)
        return 0;
    if (value < CE_HIST_SBI_SIZE)
        return (int)x->small_index[(int)value];
    l = (int)x->small_index[CE_HIST_SBI_SIZE - 1];
    r = CE_HIST_BOUND_LENGTH - 1;
    while (l < r) {
        int m = (l + r) >> 1;
        if (x->bounds[m] > value)
            r = m - 1;
        else if (x->bounds[m + 1] <= value)
            l = m + 1;
        else
            return m;
    }
    return l;
}

p_bool ce_hist_init(ce_hist *h, const char *name)
{
    size_t n = ce_strnlen(name, CE_HIST_NAME + 1), i;
    p_bool ok = n <= CE_HIST_NAME - 1 ? P_TRUE : P_FALSE;
    if (!ok)
        n = CE_HIST_NAME - 1;
    for (i = 0; i < n; i++)
        h->name[i] = name[i];
    h->name[n] = '\0';
    h->total_value = 0;
    h->total_count = 0;
    for (i = 0; i < CE_HIST_BOUND_LENGTH; i++)
        h->values[i] = 0;
    return ok;
}

void ce_hist_add(const ce_hist_ctx *x, ce_hist *h, p_s64 value)
{
    int index = ce_hist_index(x, value);
    /* deviation: saturate (rusEFI overflows a signed value here) */
    if (value > 0 && h->total_value > s64_max() - value)
        h->total_value = s64_max();
    else if (value < 0 && h->total_value < -s64_max() - value)
        h->total_value = -s64_max();
    else
        h->total_value += value;
    h->total_count += 1;
    if (index >= CE_HIST_BOUND_LENGTH)
        return;                                  /* rusEFI: efiAssertVoid "histogram issue" */
    h->values[index] += 1;
}

static p_s32 clamp32(p_s64 v)
{
    if (v > 2147483647)
        return 2147483647L;
    if (v < -2147483647L - 1L)
        return -2147483647L - 1L;
    return (p_s32)v;
}

/* float to int64, clamped (a cast of an out-of-range float is undefined) */
static p_s64 f2s64(float f)
{
    if (f >= 9.0e18f)
        return s64_max();
    if (f <= -9.0e18f)
        return -s64_max();
    return (p_s64)f;
}

/* the middle of bucket j. Deviation: rusEFI's (b[j] + b[j+1]) / 2 overflows int64 for high
   buckets and reads one past the array for the last one; here lo + (hi - lo) / 2, and the
   last bucket (open on top) is represented by its lower bound. */
static p_s64 mid(const ce_hist_ctx *x, int j)
{
    if (j >= CE_HIST_BOUND_LENGTH - 1)
        return x->bounds[CE_HIST_BOUND_LENGTH - 1];
    return x->bounds[j] + (x->bounds[j + 1] - x->bounds[j]) / 2;
}

int ce_hist_report(const ce_hist_ctx *x, const ce_hist *h, p_s32 *report)
{
    int index = 0, j, k2;
    int min_index = 0, max_index;
    p_s64 acc = 0, max_value;

    if (h->total_count <= 5) {
        for (j = 0; j < CE_HIST_BOUND_LENGTH; j++)
            for (k2 = 0; k2 < h->values[j]; k2++)
                report[index++] = clamp32(mid(x, j));
        return index;
    }

    while (h->values[min_index] == 0)
        min_index++;
    report[index++] = h->values[min_index];

    /* 'acc' is the accumulated number of samples in [0, min - 1] */
    for (j = 0; j < 3; j++) {
        p_s64 k = f2s64(x->conf[j] * (float)h->total_count);
        float d;
        if (k == 0)
            k = 1;                               /* always drop at least 1 'non-confident' sample */
        if (k == h->total_count)
            k = h->total_count - 1;
        /* 'k' is the desired number of samples */
        while (acc + h->values[min_index] < k)
            acc += h->values[min_index++];
        if (k < h->total_count / 2)              /* converge to the median (from the left) */
            while (acc + h->values[min_index] <= k)
                acc += h->values[min_index++];
        /* now acc <= k <= acc + values[min]; the wanted sample is within [min, min + 1) */
        d = (float)x->bounds[min_index];
        if (acc != k && min_index + 1 < CE_HIST_BOUND_LENGTH) {
            p_s64 w = x->bounds[min_index + 1] - 1 - x->bounds[min_index];
            if (w != 0 && k - acc > s64_max() / w)   /* deviation: product would overflow */
                d += (float)w * ((float)(k - acc) / (float)h->values[min_index]);
            else
                d += (float)(w * (k - acc) / h->values[min_index]);
        }
        report[index++] = ce_f2i(d);
    }

    max_index = CE_HIST_BOUND_LENGTH - 1;
    while (h->values[max_index] == 0)
        max_index--;
    max_value = (max_index + 1 < CE_HIST_BOUND_LENGTH ? x->bounds[max_index + 1] : s64_max()) - 1;
    report[index++] = clamp32(max_value);
    return index;
}
