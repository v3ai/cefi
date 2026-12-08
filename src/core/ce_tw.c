/* ce_tw.c - a trigger waveform (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_structure.cpp,
 * firmware/controllers/core/state_sequence.cpp and TriggerFormDetails::prepareEventAngles
 * (firmware/controllers/trigger/trigger_decoder.cpp) at 4185dc5, (C) rusEFI contributors,
 * GPL v3. rusEFI's firmwareError() and warning() on a bad shape become def_error; NaN sync
 * ratios become ratio_set = 0. */
#include <string.h>
#include "ce_tw.h"
#include "ce_fmath.h"

/* trigger_central.h */
#define SYM_CRANK_DIV      (2 * 2)
#define THREE_TIMES_DIV    (3 * 2)
#define SIX_TIMES_DIV      (6 * 2)
#define FIVE_TIMES_DIV     (5 * 2)
#define TWELVE_TIMES_DIV   (12 * 2)

#define GAP_DEVIATION      0.25f       /* TRIGGER_GAP_DEVIATION */

float ce_tw_engine_cycle(int mode)
{
    return mode == CE_OM_TWO_STROKE ? 360.0f : CE_TW_CYCLE;
}

float ce_tw_wrap(float angle, float cycle)
{
    if (ce_fisnan(angle))
        return 0.0f;
    while (angle < 0.0f)
        angle += cycle;
    while (angle >= cycle)
        angle -= cycle;
    return angle;
}

void ce_tw_reset(ce_tw *s)
{
    memset(s, 0, sizeof(*s));
    ce_tw_initialize(s, CE_OM_NONE, CE_SE_RISE);
}

void ce_tw_initialize(ce_tw *s, int mode, int sync_edge)
{
    int i;

    s->mode = mode;
    s->sync_edge = sync_edge;
    s->sync_needed = P_TRUE;
    s->second_wheel_cam = P_FALSE;
    s->need_second = P_FALSE;
    s->without_tdc = P_FALSE;
    s->only_rising = sync_edge == CE_SE_RISE_ONLY;
    ce_tw_gap(s, 2.0f);
    for (i = 1; i < CE_TW_GAPS; i++)
        ce_tw_gap_unset(s, i, 100000.0f);
    s->gap_len = 1;
    s->tdc_position = 0.0f;
    s->def_error = P_FALSE;
    s->only_primary_for_sync = P_FALSE;
    s->sync_index = 0;
    for (i = 0; i < CE_TW_WHEELS; i++)
        s->expected[i] = 0u;
    memset(s->switch_time, 0, sizeof(s->switch_time));
    memset(s->wave, 0, sizeof(s->wave));
    s->wave_count = CE_TW_WHEELS;     /* TRIGGER_INPUT_PIN_COUNT */
    s->phase_count = 0;
    s->prev_angle = 0.0f;
    memset(s->is_rise, 0, sizeof(s->is_rise));
    memset(s->sig_wheel, 0, sizeof(s->sig_wheel));
    memset(s->sig_state, 0, sizeof(s->sig_state));
    s->known_mode = P_TRUE;
}

int ce_tw_size(const ce_tw *s)
{
    return s->phase_count;
}

float ce_tw_cycle_duration(const ce_tw *s)
{
    switch (s->mode) {
    case CE_OM_SYM_CRANK:
        return CE_TW_CYCLE / (float)SYM_CRANK_DIV;
    case CE_OM_THREE_TIMES:
        return CE_TW_CYCLE / (float)THREE_TIMES_DIV;
    case CE_OM_FIVE_TIMES:
        return CE_TW_CYCLE / (float)FIVE_TIMES_DIV;
    case CE_OM_SIX_TIMES:
        return CE_TW_CYCLE / (float)SIX_TIMES_DIV;
    case CE_OM_TWELVE_TIMES:
        return CE_TW_CYCLE / (float)TWELVE_TIMES_DIV;
    case CE_OM_CRANK:
    case CE_OM_TWO_STROKE:
        return 360.0f;
    default:                           /* OM_NONE, FOUR_STROKE_CAM_SENSOR */
        return CE_TW_CYCLE;
    }
}

p_bool ce_tw_needs_disambiguation(const ce_tw *s)
{
    switch (s->mode) {
    case CE_OM_CRANK:
    case CE_OM_SYM_CRANK:
    case CE_OM_THREE_TIMES:
    case CE_OM_FIVE_TIMES:
    case CE_OM_SIX_TIMES:
    case CE_OM_TWELVE_TIMES:
        return P_TRUE;
    default:
        return P_FALSE;
    }
}

int ce_tw_length(const ce_tw *s)
{
    int multiplier = (int)ce_f2i(ce_tw_engine_cycle(s->mode) / ce_tw_cycle_duration(s));
    return multiplier * ce_tw_size(s);
}

float ce_tw_switch_angle(const ce_tw *s, int index)
{
    return ce_tw_cycle_duration(s) * s->switch_time[index];
}

float ce_tw_angle(const ce_tw *s, int index)
{
    int crank_cycle, remainder;
    float start, within;

    if (s->phase_count == 0)
        return 0.0f;
    crank_cycle = index / s->phase_count;
    remainder = index % s->phase_count;
    start = ce_tw_cycle_duration(s) * (float)crank_cycle;
    within = ce_tw_switch_angle(s, remainder);
    return start + within;
}

int ce_tw_wheel(const ce_tw *s, int index)
{
    return s->sig_wheel[index];
}

unsigned ce_tw_expected(const ce_tw *s, int wheel)
{
    return s->expected[wheel];
}

int ce_tw_channel_state(const ce_tw *s, int wheel, int phase)
{
    return (s->wave[phase] >> wheel) & 1 ? CE_TV_RISE : CE_TV_FALL;
}

static void set_channel_state(ce_tw *s, int wheel, int phase, int state)
{
    unsigned v = s->wave[phase];
    v = (v & ~(1u << wheel)) | ((state == CE_TV_RISE ? 1u : 0u) << wheel);
    s->wave[phase] = (p_u8)v;
}

void ce_tw_calc_expected(ce_tw *s)
{
    p_bool single;
    int i;

    if (!s->only_rising)
        for (i = 0; i < CE_TW_WHEELS; i++)
            if (ce_tw_expected(s, i) % 2u != 0u)
                s->def_error = P_TRUE;       /* an odd number of edges */
    single = s->only_rising ? ce_tw_expected(s, CE_TW_PRIMARY) == 1u
                            : ce_tw_expected(s, CE_TW_PRIMARY) == 2u;
    if (!s->without_tdc && single != !s->sync_needed)
        s->def_error = P_TRUE;
    if (single)
        s->only_primary_for_sync = P_TRUE;
    else if (ce_tw_expected(s, CE_TW_SECONDARY) == 0u && s->only_primary_for_sync)
        s->def_error = P_TRUE;
}

static int find_angle_match(const ce_tw *s, float fraction)
{
    int i;
    for (i = 0; i < s->phase_count; i++)
        if (ce_fabs(s->switch_time[i] - fraction) < 1.0e-4f)   /* isSameF */
            return i;
    return -1;
}

static int find_insertion(const ce_tw *s, float fraction)
{
    int i;
    for (i = s->phase_count - 1; i >= 0; i--)
        if (fraction > s->switch_time[i])
            return i + 1;
    return 0;
}

void ce_tw_add(ce_tw *s, float fraction, int state, int wheel)
{
    int i, index;

    if (s->mode == CE_OM_NONE) {
        s->def_error = P_TRUE;
        return;
    }
    if (wheel == CE_TW_SECONDARY)
        s->need_second = P_TRUE;
    if (s->phase_count >= CE_TW_MAX_PHASE) {
        s->def_error = P_TRUE;               /* trigger shape overflow */
        return;
    }
    s->sig_wheel[s->phase_count] = (p_u8)wheel;
    s->sig_state[s->phase_count] = (p_u8)state;
    if (!s->only_rising || state == CE_TV_RISE)
        s->expected[wheel]++;
    if (!(fraction > 0.0f) || fraction > 1.0f) {
        s->def_error = P_TRUE;               /* angle should be in (0, 1] */
        return;
    }
    if (s->phase_count > 0 && fraction <= s->prev_angle) {
        s->def_error = P_TRUE;               /* invalid angle order */
        return;
    }
    s->prev_angle = fraction;
    if (s->phase_count == 0) {
        s->phase_count = 1;
        for (i = 0; i < CE_TW_WHEELS; i++)
            set_channel_state(s, i, 0, CE_TV_FALL);
        s->is_rise[0] = state == CE_TV_RISE;
        s->switch_time[0] = fraction;
        set_channel_state(s, wheel, 0, state);
        return;
    }
    if (find_angle_match(s, fraction) >= 0) {
        s->def_error = P_TRUE;               /* same angle: not supported */
        return;
    }
    index = find_insertion(s, fraction);
    s->is_rise[index] = state == CE_TV_RISE;
    if (index != s->phase_count)
        s->def_error = P_TRUE;               /* "are we ever here?" */
    s->phase_count++;
    for (i = 0; i < CE_TW_WHEELS; i++)
        set_channel_state(s, i, index, ce_tw_channel_state(s, i, index - 1));
    s->switch_time[index] = fraction;
    set_channel_state(s, wheel, index, state);
}

void ce_tw_add720(ce_tw *s, float angle, int state, int wheel)
{
    ce_tw_add(s, angle / CE_TW_CYCLE, state, wheel);
}

void ce_tw_add360(ce_tw *s, float angle, int state, int wheel)
{
    if (s->mode != CE_OM_CAM && s->mode != CE_OM_CRANK) {
        s->def_error = P_TRUE;               /* "Not a mode for 360" */
        return;
    }
    ce_tw_add(s, 2.0f * angle / CE_TW_CYCLE, state, wheel);
}

void ce_tw_add_angle(ce_tw *s, float angle, int state, int wheel)
{
    ce_tw_add(s, angle / ce_tw_cycle_duration(s), state, wheel);
}

void ce_tw_add_clamped(ce_tw *s, float angle, int state, int wheel, float left, float right)
{
    if (angle > left && angle < right)
        ce_tw_add(s, angle / ce_tw_engine_cycle(s->mode), state, wheel);
}

void ce_tw_tooth_rise_fall(ce_tw *s, float angle, float width, int wheel)
{
    ce_tw_add360(s, angle - width, CE_TV_RISE, wheel);
    ce_tw_add360(s, angle, CE_TV_FALL, wheel);
}

void ce_tw_tooth_fall_rise(ce_tw *s, float angle, float width, int wheel)
{
    ce_tw_add360(s, angle - width, CE_TV_FALL, wheel);
    ce_tw_add360(s, angle, CE_TV_RISE, wheel);
}

void ce_tw_gap3(ce_tw *s, int index, float from, float to)
{
    s->sync_needed = P_TRUE;
    if (index < 0 || index >= CE_TW_GAPS) {
        s->def_error = P_TRUE;
        return;
    }
    s->ratio_from[index] = from;
    s->ratio_to[index] = to;
    s->ratio_set[index] = P_TRUE;
    if (index == 0)
        s->sync_ratio_avg = (int)ce_f2i_round((from + to) * 0.5f);   /* efiRound(x, 1) */
    if (1 + index > s->gap_len)
        s->gap_len = 1 + index;
}

void ce_tw_gap_unset(ce_tw *s, int index, float to)
{
    ce_tw_gap3(s, index, 0.0f, to);
    if (index >= 0 && index < CE_TW_GAPS)
        s->ratio_set[index] = P_FALSE;
    /* rusEFI's NaN "from" also makes syncRatioAvg NaN for index 0; not used by any shape */
}

void ce_tw_gap4(ce_tw *s, int index, float ratio)
{
    ce_tw_gap3(s, index, ratio * (1.0f - GAP_DEVIATION), ratio * (1.0f + GAP_DEVIATION));
}

void ce_tw_gap(ce_tw *s, float ratio)
{
    ce_tw_gap4(s, 0, ratio);
}

void ce_tw_gap2(ce_tw *s, float from, float to)
{
    ce_tw_gap3(s, 0, from, to);
}

void ce_tw_second_gap(ce_tw *s, float ratio)
{
    ce_tw_gap4(s, 1, ratio);
}

void ce_tw_second_gap2(ce_tw *s, float from, float to)
{
    ce_tw_gap3(s, 1, from, to);
}

void ce_tw_third_gap(ce_tw *s, float ratio)
{
    ce_tw_gap4(s, 2, ratio);
}

void ce_tw_prepare_angles(const ce_tw *s, ce_tw_angles *d)
{
    int sync = s->sync_index, length, size, i, wrapped, def;
    float first, last_primary = 0.0f, last_secondary = 0.0f, angle, cycle;

    if (sync < 0)
        return;
    first = ce_tw_angle(s, sync);
    length = ce_tw_length(s);
    size = ce_tw_size(s);
    cycle = ce_tw_engine_cycle(s->mode);
    memset(d->a, 0, sizeof(d->a));
    if (size == 0)
        return;
    for (i = 0; i < length; i++) {
        if (i == 0) {
            d->a[0] = 0.0f;
            d->a[1] = 0.0f;
            continue;
        }
        wrapped = (sync + i) % length;
        def = wrapped % size;
        angle = ce_tw_wrap(ce_tw_angle(s, wrapped) - first, cycle);
        if (s->only_rising) {
            p_bool primary = ce_tw_wheel(s, def) == CE_TW_PRIMARY;
            if (s->is_rise[def]) {
                d->a[i] = angle;
                if (primary)
                    last_primary = angle;
                else
                    last_secondary = angle;
            } else {
                d->a[i] = primary ? last_primary : last_secondary;
            }
        } else {
            d->a[i] = angle;
        }
    }
}

int ce_tw_find_angle_index(const ce_tw *s, const ce_tw_angles *d, float angle)
{
    int n = ce_tw_length(s);
    p_u32 left = 0u, right, middle;

    if (n <= 0 || n > 0xFFFF)
        return 0;
    right = (p_u32)n - 1u;
    do {
        middle = (left + right) / 2u;
        if (d->a[middle] <= angle)
            left = middle + 1u;
        else
            right = middle - 1u;   /* never at middle 0: a[0] is 0 and angles are >= 0 */
    } while (left <= right);
    left -= 1u;
    if (s->only_rising)
        left &= ~(p_u32)1u;
    return (int)left;
}
