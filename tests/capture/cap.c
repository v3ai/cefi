/* cap.c - capture replay around cefi's trigger library (host test program, portable C).
 * See cap.h for what is translated from which rusEFI file (4185dc5, (C) rusEFI
 * contributors, GPL v3). Comments marked "rusEFI:" name the C++ they stand for. */
#include <stdlib.h>
#include <string.h>
#include "cap.h"
#include "ce_tws_init.h"
#include "ce_tt.h"

#define NT_PER_US 100                     /* US_TO_NT_MULTIPLIER in rusEFI's unit tests */
#define TICKS_PER_S 100000000UL
#define TWO32 4294967296.0
#define RPM_LOW_THRESHOLD 25              /* trigger_central.h */
#define MAX_ALLOWED_RPM 30000             /* rpm_calculator.h */
#define NO_RPM_EVENTS_TIMEOUT_SECS 2      /* rpm_calculator.cpp */

/* float a == b without the operator (the core's -Wfloat-equal rule); NaN never equal */
static p_bool feq(float a, float b)
{
    return !(a < b) && !(a > b) && a >= b;
}

void cap_cfg_default(cap_cfg *c, int engine)
{
    memset(c, 0, sizeof(*c));
    /* rusEFI's setDefaultBaseEngine / setDefaultEngineConfiguration values these tests
       see (read back from rusEFI's EngineTestHelper for each engine type) */
    c->trigger_type = CE_TT_TOOTHED_WHEEL_60_2;
    c->skipped_wheel_on_cam = P_TRUE;
    c->cranking_rpm = 550.0f;
    c->fast_spin_up = P_TRUE;
    switch (engine) {
    case CAP_ET_MIATA_NA6:                 /* FRANKENSO_MIATA_NA6_MAP */
        c->trigger_type = CE_TT_MAZDA_MIATA_NA;
        c->skipped_wheel_on_cam = P_FALSE;
        c->cranking_rpm = 400.0f;
        break;
    case CAP_ET_MIATA_NB2:                 /* MAZDA_MIATA_NB2 */
        c->trigger_type = CE_TT_MIATA_VVT;
        c->skipped_wheel_on_cam = P_FALSE;
        c->cranking_rpm = 400.0f;
        break;
    case CAP_ET_VW_ABA:
        c->trigger_type = CE_TT_60_2_WRONG_POLARITY;
        c->skipped_wheel_on_cam = P_FALSE;
        c->trigger_offset = 93.0f;
        break;
    case CAP_ET_BOSCH_QS:                  /* ET_BOSCH_QUICK_START */
        c->trigger_type = CE_TT_VVT_BOSCH_QUICK_START;
        c->skipped_wheel_on_cam = P_FALSE;
        break;
    case CAP_ET_HONDA_K:
        c->trigger_type = CE_TT_HONDA_K_CRANK_12_1;
        c->skipped_wheel_on_cam = P_FALSE;
        c->trigger_offset = 303.0f;
        break;
    case CAP_ET_NISSAN_VQ:
        c->trigger_type = CE_TT_NISSAN_VQ35;
        c->skipped_wheel_on_cam = P_FALSE;
        break;
    default:
        break;
    }
}

/* ---- Timer ------------------------------------------------------------------------ */

static void timer_reset(cap_timer *t, double now)
{
    t->set = P_TRUE;
    t->at = now;
}

static void timer_init(cap_timer *t)
{
    t->set = P_FALSE;                      /* rusEFI: InitialState, long ago */
    t->at = 0.0;
}

/* rusEFI: getElapsedNt, clamped to 0..UINT32_MAX */
static p_u32 timer_nt(const cap_timer *t, double now)
{
    double d;
    if (!t->set)
        return 0xFFFFFFFFUL;
    d = now - t->at;
    if (d < 0.0)
        return 0u;
    if (d >= 4294967295.0)
        return 0xFFFFFFFFUL;
    return (p_u32)d;
}

/* rusEFI: getElapsedUs: float, through double above 2^24 us */
static float timer_us(const cap_timer *t, double now)
{
    p_u32 d = timer_nt(t, now);
    if (d > 16777216UL * NT_PER_US)
        return (float)((double)d / NT_PER_US);
    return (float)d / (float)NT_PER_US;
}

static float timer_s(const cap_timer *t, double now)
{
    return 1.0f / 1000000.0f * timer_us(t, now);
}

/* the decoder's p_u32 time: ticks modulo 2^32 (rusEFI truncates efitick_t the same way
   where it keeps 32 bits) */
static p_u32 ticks32(double t)
{
    double q = (double)(long)(t / TWO32);
    if (q * TWO32 > t)
        q -= 1.0;
    return (p_u32)(t - q * TWO32);
}

/* ---- warnings ---------------------------------------------------------------------- */

static void warn(cap_engine *e, int code)
{
    int i;
    for (i = 0; i < e->warn_n; i++)
        if (e->warn[i] == code)
            return;
    if (e->warn_n < CAP_MAX_WARN)
        e->warn[e->warn_n++] = code;
}

p_bool cap_has_warning(const cap_engine *e, int code)
{
    int i;
    for (i = 0; i < e->warn_n; i++)
        if (e->warn[i] == code)
            return P_TRUE;
    return P_FALSE;
}

long cap_rpm_round(const cap_engine *e)
{
    /* std::round: half away from zero; rpm is never negative */
    return (long)((double)e->rpm + 0.5);
}

/* ---- shape and engine set-up --------------------------------------------------------- */

/* rusEFI: doesTriggerImplyOperationMode */
static p_bool implies_mode(int type)
{
    switch (type) {
    case CE_TT_TOOTHED_WHEEL:
    case CE_TT_HALF_MOON:
    case CE_TT_3_1_CAM:
    case CE_TT_36_2_2_2:
    case CE_TT_TOOTHED_WHEEL_60_2:
    case CE_TT_TOOTHED_WHEEL_36_1:
        return P_FALSE;
    default:
        return P_TRUE;
    }
}

/* rusEFI: lookupOperationMode */
static int lookup_mode(const cap_cfg *c)
{
    if (c->two_stroke)
        return CE_OM_TWO_STROKE;
    return c->skipped_wheel_on_cam ? CE_OM_CAM : CE_OM_CRANK;
}

/* rusEFI: getCrankDivider */
static int crank_divider(int mode)
{
    switch (mode) {
    case CE_OM_CRANK: return 2;
    case CE_OM_SYM_CRANK: return 2 * 2;
    case CE_OM_THREE_TIMES: return 3 * 2;
    case CE_OM_FIVE_TIMES: return 5 * 2;
    case CE_OM_SIX_TIMES: return 6 * 2;
    case CE_OM_TWELVE_TIMES: return 12 * 2;
    default: return 1;
    }
}

static void inst_reset(cap_engine *e)
{
    memset(e->time_of_last, 0, sizeof(e->time_of_last));
    memset(e->spin_events, 0, sizeof(e->spin_events));
    e->spin_index = 0;
    e->prev_inst = 0.0f;
    e->inst = 0.0f;
    e->cycle_min = 0.0f;
    e->cycle_max = 0.0f;
    e->range_last = 0.0f;
    e->last_range_index = 0u;
}

void cap_engine_init(cap_engine *e, const cap_cfg *c)
{
    static ce_tdec init_state;             /* rusEFI: initState */
    int i, mode;

    memset(e, 0, sizeof(*e));
    e->cfg = *c;
    /* rusEFI: TriggerCentral::applyShapesConfiguration */
    ce_tw_reset(&e->shape);
    ce_tws_init(&e->shape, c->trigger_type, lookup_mode(c), c->custom_total,
                c->custom_skipped);
    if (c->gap_override > 0) {             /* applyTriggerGapOverride */
        e->shape.gap_len = c->gap_override;
        for (i = 0; i < c->gap_override && i < CE_TW_GAPS; i++)
            ce_tw_gap3(&e->shape, i, c->gap_from[i], c->gap_to[i]);
        for (; i < CE_TW_GAPS; i++)
            e->shape.ratio_set[i] = P_FALSE;
    }
    if (!e->shape.def_error) {
        memset(&init_state, 0, sizeof(init_state));
        init_state.ticks_per_s = TICKS_PER_S;
        init_state.trigger_type = c->trigger_type;
        (void)ce_tdec_find_sync(&init_state, &e->shape);
        e->init_too_many_teeth = init_state.too_many_teeth;
        e->too_many_teeth = init_state.too_many_teeth;
    }
    if (!e->shape.def_error)
        ce_tw_prepare_angles(&e->shape, &e->angles);
    /* rusEFI: engineState.engineCycle = getEngineCycle(rpmCalculator.getOperationMode()) */
    mode = implies_mode(c->trigger_type) ? e->shape.mode : lookup_mode(c);
    e->engine_cycle = mode == CE_OM_TWO_STROKE ? 360.0f : 720.0f;

    e->dec.ticks_per_s = TICKS_PER_S;
    e->dec.trigger_type = c->trigger_type;
    ce_tdec_reset(&e->dec);
    timer_init(&e->last_event);
    timer_init(&e->last_tooth);
    timer_init(&e->prev_event);
    timer_init(&e->last_tdc);
    e->state = CAP_STOPPED;
    inst_reset(e);
}

/* ---- rpm calculator ------------------------------------------------------------------- */

/* rusEFI: RpmCalculator::assignRpmValue */
static void assign_rpm(cap_engine *e, float value)
{
    e->prev_rpm = e->rpm;
    e->rpm = value;
    if (e->rpm <= 0.0f) {
        e->one_degree_set = P_FALSE;      /* NAN */
    } else {
        /* getOneDegreeTimeUs(rpm): 1000000.0f * 60 / 360 / rpm */
        e->one_degree_us = 1000000.0f * 60.0f / 360.0f / value;
        e->one_degree_set = P_TRUE;
    }
}

/* rusEFI: RpmCalculator::setRpmValue */
static void set_rpm(cap_engine *e, float value)
{
    if (value > (float)MAX_ALLOWED_RPM)
        value = 0.0f;
    assign_rpm(e, value);
    if (feq(e->rpm, 0.0f)) {
        e->min_cranking_rpm = 0.0f;
        e->state = CAP_STOPPED;
    } else if (e->rpm >= e->cfg.cranking_rpm) {
        e->state = CAP_RUNNING;
    } else if (e->state == CAP_STOPPED || e->state == CAP_SPINNING_UP) {
        if (value < e->min_cranking_rpm || feq(e->min_cranking_rpm, 0.0f))
            e->min_cranking_rpm = value;
        e->state = CAP_CRANKING;
    }
}

static p_bool is_stopped(const cap_engine *e)
{
    return e->state == CAP_STOPPED || (e->state == CAP_SPINNING_UP && feq(e->rpm, 0.0f));
}

/* rusEFI: RpmCalculator::setStopSpinning (engine->onEngineStopped: engine modules only) */
static void stop_spinning(cap_engine *e)
{
    e->spinning = P_FALSE;
    e->revolutions = 0u;
    if (!feq(e->rpm, 0.0f))
        assign_rpm(e, 0.0f);
    e->state = CAP_STOPPED;
}

/* rusEFI: InstantRpmCalculator::setLastEventTimeForInstantRpm */
static void inst_spin_event(cap_engine *e, p_u32 now32)
{
    if (e->spin_index >= CAP_SPIN_EVENTS)
        return;
    e->spin_events[e->spin_index] = now32;
    e->spin_index += e->shape.only_rising ? 2 : 1;
}

/* rusEFI: RpmCalculator::setSpinningUp (Engine::OnTriggerStateProperState) */
static void set_spinning_up(cap_engine *e, p_u32 now32)
{
    if (!e->cfg.fast_spin_up)
        return;
    if (is_stopped(e) && !e->spinning) {
        e->state = CAP_SPINNING_UP;
        e->spin_index = 0;
        e->spinning = P_TRUE;
    }
    if (e->state == CAP_SPINNING_UP && !e->dec.synced)
        inst_spin_event(e, now32);
}

/* rusEFI: InstantRpmCalculator::movePreSynchTimestamps */
static void inst_move_presync(cap_engine *e)
{
    int size = ce_tw_length(&e->shape);
    int n = e->spin_index < size ? e->spin_index : size;
    int src, dst;

    if (n >= size) {
        src = e->spin_index - size;
        dst = 0;
    } else {
        src = 0;
        dst = size - e->spin_index;
    }
    if (n > 0)
        memcpy(e->time_of_last + dst, e->spin_events + src, (size_t)n * sizeof(e->time_of_last[0]));
}

/* rusEFI: InstantRpmCalculator::calculateInstantRpm */
static float inst_calc(cap_engine *e, p_u32 index, p_u32 now32)
{
    p_u32 prev_at_index = e->time_of_last[index], time90ago, t;
    float current = e->angles.a[index], previous, angle_diff, rpm;
    int prev_index;

    e->time_of_last[index] = now32;
    previous = ce_tw_wrap(current - 90.0f, e->engine_cycle);
    prev_index = ce_tw_find_angle_index(&e->shape, &e->angles, previous);
    time90ago = e->time_of_last[prev_index];
    angle_diff = ce_tw_wrap(current - e->angles.a[prev_index], e->engine_cycle);
    if (prev_index == (int)index) {        /* single-tooth trigger: one cycle back */
        time90ago = prev_at_index;
        angle_diff = e->engine_cycle;
    }
    if (time90ago == 0u)
        return e->prev_inst;
    t = now32 - time90ago;
    if (t == 0u)
        return e->prev_inst;
    rpm = (60000000.0f / 360.0f * (float)NT_PER_US) * angle_diff / (float)t;
    e->inst_value[index] = rpm;
    if (rpm < (float)RPM_LOW_THRESHOLD)
        return e->prev_inst;
    e->prev_inst = rpm;
    if (index <= e->last_range_index) {
        e->range_last = e->cycle_min > 0.0f ? e->cycle_max - e->cycle_min : 0.0f;
        e->cycle_min = rpm;
        e->cycle_max = rpm;
    } else {
        /* std::min(a, b) is (b < a) ? b : a, std::max(a, b) is (a < b) ? b : a */
        e->cycle_min = feq(e->cycle_min, 0.0f) ? rpm : (rpm < e->cycle_min ? rpm : e->cycle_min);
        e->cycle_max = e->cycle_max < rpm ? rpm : e->cycle_max;
    }
    e->last_range_index = index;
    return rpm;
}

/* rusEFI: TriggerCentral::engineMovedRecently */
static p_bool moved_recently(const cap_engine *e)
{
    float limit = 60.0f / (float)RPM_LOW_THRESHOLD;
    float gap = limit / (float)ce_tw_size(&e->shape) * 10.0f;
    if (e->cfg.events_timeout_ms > 0.0f &&
        (double)timer_nt(&e->last_event, e->now) > (double)(e->cfg.events_timeout_ms * 1000.0f) * NT_PER_US)
        return P_FALSE;
    if (gap < 0.1f)
        gap = 0.1f;
    if (gap > limit)
        gap = limit;
    return timer_s(&e->last_event, e->now) < gap;
}

void cap_slow_callback(cap_engine *e)
{
    if (!moved_recently(e))
        stop_spinning(e);
}

/* rusEFI: rpmShaftPositionCallback */
static void rpm_callback(cap_engine *e, p_u32 index, p_u32 now32)
{
    if (index == 0u) {
        /* checkIfSpinning */
        p_bool had = !(timer_s(&e->last_tdc, e->now) > (float)NO_RPM_EVENTS_TIMEOUT_SECS) &&
                     moved_recently(e);
        float period = timer_s(&e->last_tdc, e->now);
        timer_reset(&e->last_tdc, e->now);
        if (had) {
            if (!e->cfg.instant_rpm) {
                if (feq(period, 0.0f)) {
                    set_rpm(e, 0.0f);
                } else {
                    int mult = (int)e->engine_cycle / 360;
                    set_rpm(e, (float)(60 * mult) / period);
                }
            }
        } else {
            inst_move_presync(e);
        }
        e->revolutions++;
    }
    e->inst = inst_calc(e, index, now32);
    if (e->cfg.instant_rpm)
        set_rpm(e, e->inst);
    else if (e->state == CAP_SPINNING_UP)
        assign_rpm(e, e->inst);
}

/* ---- trigger central -------------------------------------------------------------------- */

static float tdc_position(const cap_engine *e)
{
    return e->shape.tdc_position + e->cfg.trigger_offset;
}

/* rusEFI: TriggerCentral::isToothExpectedNow */
static p_bool tooth_expected(cap_engine *e)
{
    if (e->expected_set && e->one_degree_set) {
        float est = e->last_tooth_phase + timer_us(&e->last_tooth, e->now) / e->one_degree_us;
        float error = e->expected_phase - est;
        if (error < -e->engine_cycle / 2.0f)
            error += e->engine_cycle;
        e->angle_error = error;
        if (e->rpm > 1000.0f) {
            float since = est - e->last_tooth_phase, abs_error;
            if (since < 0.5f) {
                warn(e, CAP_W_DOUBLED_EDGE);
                return P_FALSE;
            }
            abs_error = error < 0.0f ? -error : error;
            if (abs_error > 10.0f && abs_error < 180.0f)
                warn(e, error > 0.0f ? CAP_W_TIMING_EARLY : CAP_W_TIMING_LATE);
        }
    } else {
        e->angle_error = 0.0f;
    }
    return P_TRUE;
}

/* rusEFI: PrimaryTriggerDecoder::onTriggerError (engine part) */
static void trigger_error(cap_engine *e)
{
    inst_reset(e);
    timer_init(&e->last_tdc);
}

/* rusEFI: decodeTriggerEvent with the engine as listener. Returns 1 and the index when
   the decoder is synchronized. */
static int decode(cap_engine *e, int signal, p_u32 now32, p_u32 *index)
{
    float since = timer_s(&e->prev_event, e->now);
    p_bool was;
    p_u32 tmt;
    int r;

    timer_reset(&e->prev_event, e->now);
    if (since > 1.0f) {
        /* setShaftSynchronized(false); Engine::OnTriggerSynchronizationLost */
        stop_spinning(e);
        ce_tdec_reset(&e->dec);
        inst_reset(e);
    }
    was = e->dec.synced;
    e->dec.rpm = e->rpm;
    tmt = e->dec.too_many_teeth;
    r = ce_tdec_event(&e->dec, &e->shape, signal, now32, index);
    e->too_many_teeth += e->dec.too_many_teeth - tmt;
    if (was && !e->dec.synced) {
        if (!(e->dec.index < (p_u32)ce_tw_size(&e->shape))) {
            /* too many teeth: the warning only while turning, then onTriggerError,
               and no OnTriggerStateProperState */
            if (!feq(e->rpm, 0.0f))
                warn(e, CAP_W_TOO_MANY_TEETH);
            trigger_error(e);
            return 0;
        }
        /* a sync point with the wrong tooth count: onNotEnoughTeeth, onTriggerError */
        warn(e, CAP_W_NOT_ENOUGH_TEETH);
        trigger_error(e);
    }
    set_spinning_up(e, now32);
    return r;
}

/* rusEFI: TriggerCentral::findNextTriggerToothAngle */
static float next_tooth_angle(const cap_engine *e, int index)
{
    int n = ce_tw_length(&e->shape), cur = index, allowance = 2 * n + 1000;
    float next;
    do {
        cur = (cur + 1) % n;
        next = ce_tw_wrap(e->angles.a[cur] - tdc_position(e), e->engine_cycle);
    } while (feq(next, e->decoded_phase) && --allowance > 0);
    return next;
}

/* rusEFI: handleShaftSignal + TriggerCentral::handleShaftSignal */
static void shaft_signal(cap_engine *e, int channel, p_bool rising)
{
    p_bool primary = channel == 0;
    int signal;
    p_u32 now32 = ticks32(e->now), index = 0u;

    if (!primary && !e->shape.need_second)
        return;
    if (rising)
        signal = primary ? (e->cfg.invert1 ? CE_EV_PRIMARY_FALL : CE_EV_PRIMARY_RISE)
                         : (e->cfg.invert2 ? CE_EV_SECONDARY_FALL : CE_EV_SECONDARY_RISE);
    else
        signal = primary ? (e->cfg.invert1 ? CE_EV_PRIMARY_RISE : CE_EV_PRIMARY_FALL)
                         : (e->cfg.invert2 ? CE_EV_SECONDARY_RISE : CE_EV_SECONDARY_FALL);
    if (e->shape.only_rising && !(signal & 1))
        return;                            /* isUsefulSignal */
    if (e->shape.def_error) {
        warn(e, CAP_W_UNEXPECTED_SHAFT_EVENT);
        return;
    }
    if (!tooth_expected(e)) {
        e->ignored_teeth++;
        return;
    }
    timer_reset(&e->last_event, e->now);
    if (decode(e, signal, now32, &index)) {
        int div = crank_divider(e->shape.mode);
        p_u32 idx = index + (p_u32)(e->dec.sync_counter % div) * (p_u32)ce_tw_size(&e->shape);
        float phase = e->angles.a[idx], next;
        e->decoded_phase = ce_tw_wrap(phase - tdc_position(e), e->engine_cycle);
        timer_reset(&e->last_tooth, e->now);
        e->last_tooth_phase = phase;
        rpm_callback(e, idx, now32);
        next = next_tooth_angle(e, (int)idx);
        e->expected_phase = ce_tw_wrap(next + tdc_position(e), e->engine_cycle);
        e->expected_set = P_TRUE;
    } else {
        e->expected_set = P_FALSE;
    }
}

void cap_edge_us(cap_engine *e, long now_us, int channel, p_bool rising)
{
    e->now = (double)now_us * NT_PER_US;
    shaft_signal(e, channel, rising);
}

/* ---- CsvReader ---------------------------------------------------------------------------- */

int cap_open(cap_reader *r, const char *path, int trigger_count, int vvt_count,
    p_bool reverse, double offset)
{
    memset(r, 0, sizeof(*r));
    r->line = -1;
    r->trigger_count = trigger_count;
    r->vvt_count = vvt_count;
    r->order[0] = reverse ? 1 : 0;
    r->order[1] = reverse ? 0 : 1;
    r->ts_column = -1;
    r->ts_scale = 1.0;
    r->ts_offset = offset;
    r->fp = fopen(path, "r");
    return r->fp != NULL;
}

void cap_close(cap_reader *r)
{
    if (r->fp)
        fclose(r->fp);
    r->fp = NULL;
}

/* rusEFI: teethCsvHeaderHasPhase (logicdata.h) */
static p_bool header_has_phase(const char *line)
{
    return strncmp(line, "Time[s], Phase,", 15) == 0;
}

p_bool cap_more(cap_reader *r)
{
    p_bool result;
    for (;;) {
        result = r->fp != NULL && fgets(r->buf, (int)sizeof(r->buf), r->fp) != NULL;
        r->line++;
        if (r->line != 0)
            return result;
        if (result && header_has_phase(r->buf))
            r->reading_offset++;
    }
}

/* strtok(..., ",") and trim(): leading spaces only */
static char *token(char *s, char **save)
{
    char *p = s ? s : *save, *start;
    if (p == NULL)
        return NULL;
    while (*p == ',')
        p++;
    if (*p == '\0') {
        *save = p;
        return NULL;
    }
    start = p;
    while (*p != '\0' && *p != ',')
        p++;
    if (*p == ',')
        *p++ = '\0';
    *save = p;
    while (*start == ' ')
        start++;
    return start;
}

static p_bool numeric_start(const char *s)
{
    return (*s >= '0' && *s <= '9') || *s == '-' || *s == '+' || *s == '.';
}

static void process_row(cap_reader *r, cap_engine *e)
{
    p_bool next[2];
    char *ts_str, *save = NULL;
    double ts;
    int i;

    next[0] = P_FALSE;
    next[1] = P_FALSE;
    if (r->ts_column < 0) {
        char *t;
        ts_str = token(r->buf, &save);
        for (i = 0; i < r->reading_offset; i++)
            (void)token(NULL, &save);
        for (i = 0; i < r->trigger_count; i++) {
            t = token(NULL, &save);
            next[r->order[i]] = t != NULL && t[0] == '1';
        }
        /* the cam columns: read (rusEFI fails on a missing one) and not decoded here */
        for (i = 0; i < r->vvt_count; i++)
            (void)token(NULL, &save);
    } else {
        char *col[32];
        int n = 0;
        char *t = token(r->buf, &save);
        while (t != NULL && n < 32) {
            col[n++] = t;
            t = token(NULL, &save);
        }
        if (r->ts_column >= n || r->reading_offset + r->trigger_count + r->vvt_count > n)
            return;                        /* not a data row */
        ts_str = col[r->ts_column];
        if (!numeric_start(ts_str))
            return;                        /* a header or units row */
        for (i = 0; i < r->trigger_count; i++)
            next[r->order[i]] = col[r->reading_offset + i][0] == '1';
    }
    if (ts_str == NULL)
        return;
    ts = atof(ts_str) * r->ts_scale;
    if (r->normalize) {
        if (!r->have_base) {
            r->ts_base = ts;
            r->have_base = P_TRUE;
        }
        ts -= r->ts_base;
    }
    ts += r->ts_offset;
    /* rusEFI: setTimeAndInvokeEventsUs(static_cast<int>(1'000'000 * timeStamp)) */
    e->now = (double)(long)(1000000.0 * ts) * NT_PER_US;
    for (i = 0; i < r->trigger_count; i++) {
        if (r->state[i] == next[i])
            continue;
        shaft_signal(e, i, next[i] ^ r->flip);
        r->state[i] = next[i];
    }
}

void cap_process(cap_reader *r, cap_engine *e)
{
    int i;

    process_row(r, e);
    if (e->trace) {
        fprintf(e->trace, "%d s=%d i=%d c=%d e=%d o=%d r=%.4f st=%d a=%.3f tmt=%lu w=",
                r->line, e->dec.synced ? 1 : 0, (int)e->dec.index, e->dec.sync_counter,
                (int)e->dec.total_errors, (int)e->dec.ordering_errors, (double)e->rpm,
                e->state, (double)e->angle_error, (unsigned long)e->too_many_teeth);
        for (i = 0; i < e->warn_n; i++)
            fprintf(e->trace, "%d,", e->warn[i]);
        fprintf(e->trace, " rr=%.4f\n", (double)e->range_last);
    }
}

void cap_run(cap_reader *r, cap_engine *e)
{
    while (cap_more(r))
        cap_process(r, e);
}
