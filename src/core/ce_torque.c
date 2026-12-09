/* ce_torque.c - indicated torque table and its estimate from the VE model (universal C).
 * Translated from rusEFI firmware/controllers/math/torque_estimator.cpp and
 * firmware/libfirmware/util/include/rusefi/interpolation.h (getBin, interpolate3d) at
 * 4185dc5, (C) rusEFI contributors, GPL v3.
 * Changes: plain float arrays instead of page4_s and scaled channels; the VE lookup is a
 * callback; the efiPrintf of the first estimate is the return value. */
#include "ce_torque.h"
#include "ce_fmath.h"

typedef struct {
    int idx;
    float frac;
} bin_result;

/* priv::getBin: the bin to the left of value and how far to the next one */
static bin_result get_bin(float value, const float *bins, int size)
{
    bin_result r;
    int idx;
    r.idx = 0;
    r.frac = 0.0f;
    if (ce_fisnan(value))
        return r;
    if (value <= bins[0])
        return r;
    if (value >= bins[size - 1]) {
        r.idx = size - 2;
        r.frac = 1.0f;
        return r;
    }
    for (idx = 0; idx < size - 1; idx++)
        if (bins[idx + 1] > value)
            break;
    r.idx = idx;
    r.frac = (value - bins[idx]) / (bins[idx + 1] - bins[idx]);
    return r;
}

static float linterp(float low, float high, float frac)
{
    return high * frac + low * (1.0f - frac);
}

float ce_torque_indicated(const ce_torque *t, float map_kpa, float rpm)
{
    bin_result row = get_bin(map_kpa, t->load_bins, CE_TORQUE_SIZE);
    bin_result col = get_bin(rpm, t->rpm_bins, CE_TORQUE_RPM_SIZE);
    float lower_left = t->table[row.idx][col.idx];
    float upper_left = t->table[row.idx + 1][col.idx];
    float lower_right = t->table[row.idx][col.idx + 1];
    float upper_right = t->table[row.idx + 1][col.idx + 1];
    float left = linterp(lower_left, upper_left, row.frac);
    float right = linterp(lower_right, upper_right, row.frac);
    return linterp(left, right, col.frac);
}

float ce_torque_estimate(ce_torque *t, const ce_torque_ref *ref, ce_torque_ve_fn ve, void *ctx)
{
    int rpm_index, load_index;
    float first = 0.0f;
    for (rpm_index = 0; rpm_index < CE_TORQUE_RPM_SIZE; rpm_index++) {
        for (load_index = 0; load_index < CE_TORQUE_SIZE; load_index++) {
            float rpm_value = t->rpm_bins[rpm_index];
            /* speed density: the load is MAP */
            float map_value = t->load_bins[load_index];
            float ve_value = ve(ctx, map_value, rpm_value);
            float estimated = ref->torque_nm * ve_value / ref->ve_percent * map_value /
                              ref->map_kpa;
            t->table[load_index][rpm_index] = estimated;
            if (load_index == 0 && rpm_index == 0)
                first = estimated;
        }
    }
    return first;
}
