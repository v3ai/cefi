/* ce_dtc.c - diagnostic trouble codes (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3, from
 * controllers/gauges/malfunction_central.cpp, controllers/gauges/past_codes.cpp,
 * controllers/modules/malfunction_indicator/malfunction_indicator.cpp,
 * controllers/modules/dtc_manager/dtc_manager.cpp and controllers/core/error_handling.cpp
 * (warningVA). What it is and where it differs from rusEFI: ce_dtc.h. Comments marked
 * "rusEFI:" name the C++ they stand for. */
#include <string.h>
#include "ce_dtc.h"

void ce_dtc_cfg_defaults(ce_dtc_cfg *c)
{
    c->warning_period = 10;       /* rusEFI: default_base_engine.cpp */
}

/* ------------------------------------------------------------ timer */

void ce_dtc_timer_init(ce_dtc_timer *t)
{
    t->last = 0u;
    t->set = P_FALSE;
}

void ce_dtc_timer_reset(ce_dtc_timer *t, p_u64 now_us)
{
    t->last = now_us;
    t->set = P_TRUE;
}

p_bool ce_dtc_timer_elapsed_ms(const ce_dtc_timer *t, p_u64 now_us, float ms)
{
    p_u64 limit;

    if (ms <= 0.0f)
        return P_TRUE;                  /* like past has already passed */
    if (!t->set)
        return P_TRUE;                  /* a new Timer was reset in the far past */
    if (now_us < t->last)
        return P_FALSE;                 /* reset into the future */
    /* ms is a period setting, never near 2^32 ms; the limit is whole microseconds */
    limit = (p_u64)(ms * 1000.0f);
    return (now_us - t->last) > limit;
}

/* ------------------------------------------------------------ small formatting */

/* value in decimal, at least `width` digits (zero padded), at out[*pos]; false if it
   does not fit (a NUL is always left) */
static p_bool put_dec(char *out, size_t size, size_t *pos, p_u32 v, int width)
{
    char tmp[12];
    int n = 0, i;

    do {
        tmp[n++] = (char)('0' + (int)(v % 10u));
        v /= 10u;
    } while (v != 0u);
    while (n < width && n < 11)
        tmp[n++] = '0';
    if (*pos + (size_t)n + 1u > size)
        return P_FALSE;
    for (i = n - 1; i >= 0; i--)
        out[(*pos)++] = tmp[i];
    out[*pos] = '\0';
    return P_TRUE;
}

static p_bool put_str(char *out, size_t size, size_t *pos, const char *s)
{
    size_t n = strlen(s);

    if (*pos + n + 1u > size)
        return P_FALSE;
    memcpy(out + *pos, s, n + 1u);
    *pos += n;
    return P_TRUE;
}

/* ------------------------------------------------------------ past codes */

void ce_dtc_past_init(ce_dtc_past *h)
{
    memset(h, 0, sizeof(*h));
}

p_bool ce_dtc_past_contains(const ce_dtc_past *h, p_u16 code)
{
    int i;

    for (i = 0; i < h->count; i++)
        if (h->entries[i].code == code)
            return P_TRUE;
    return P_FALSE;
}

/* rusEFI: addLocked */
static p_bool past_add(ce_dtc_past *h, p_u16 code, p_u32 timestamp)
{
    int i;

    if (code == CE_OBD_None)
        return P_FALSE;
    for (i = 0; i < h->count; i++)
        if (h->entries[i].code == code)
            return P_FALSE;
    if (h->count == CE_DTC_PAST_CAP) {
        /* the oldest goes */
        for (i = 1; i < CE_DTC_PAST_CAP; i++)
            h->entries[i - 1] = h->entries[i];
        h->count--;
    }
    h->entries[h->count].code = code;
    h->entries[h->count].timestamp = timestamp;
    h->count++;
    h->revision++;
    return P_TRUE;
}

p_bool ce_dtc_past_add(ce_dtc_past *h, p_u16 code, p_u32 timestamp)
{
    return past_add(h, code, timestamp);
}

/* rusEFI: parseNumber; limit is the largest value allowed */
static p_bool parse_number(const char **cursor, const char *end, p_u32 limit, p_u32 *value)
{
    const char *start = *cursor;

    *value = 0u;
    while (*cursor != end && **cursor >= '0' && **cursor <= '9') {
        p_u32 digit = (p_u32)(**cursor - '0');
        (*cursor)++;
        if (*value > (limit - digit) / 10u)
            return P_FALSE;
        *value = *value * 10u + digit;
    }
    return *cursor != start;
}

p_bool ce_dtc_past_load(ce_dtc_past *h, const char *csv, size_t size)
{
    ce_dtc_past loaded, pending;
    const char *cursor = csv, *end = csv + size;
    int i, j;

    ce_dtc_past_init(&loaded);
    while (cursor != end) {
        p_u32 code, timestamp = 0u;

        if (loaded.count == CE_DTC_PAST_CAP || !parse_number(&cursor, end, 65535u, &code) || code == 0u)
            return P_FALSE;
        if (cursor != end && *cursor == ',') {
            cursor++;
            if (cursor != end && *cursor >= '0' && *cursor <= '9' &&
                !parse_number(&cursor, end, 4294967295UL, &timestamp))
                return P_FALSE;
        }
        if (cursor != end && *cursor == '\r')
            cursor++;
        if (cursor != end) {
            if (*cursor != '\n')
                return P_FALSE;
            cursor++;
        }
        for (i = 0; i < loaded.count; i++)
            if (loaded.entries[i].code == (p_u16)code)
                return P_FALSE;
        loaded.entries[loaded.count].code = (p_u16)code;
        loaded.entries[loaded.count].timestamp = timestamp;
        loaded.count++;
    }

    pending = *h;
    *h = loaded;
    h->saved_revision = h->revision;
    /* the codes seen this boot that the disk does not have come after the disk's */
    for (i = 0; i < pending.count; i++) {
        p_bool on_disk = P_FALSE;

        for (j = 0; j < loaded.count; j++)
            if (loaded.entries[j].code == pending.entries[i].code)
                on_disk = P_TRUE;
        if (!on_disk)
            (void)past_add(h, pending.entries[i].code, pending.entries[i].timestamp);
    }
    return P_TRUE;
}

p_bool ce_dtc_past_dirty(const ce_dtc_past *h, ce_dtc_past *snapshot)
{
    if (h->revision == h->saved_revision)
        return P_FALSE;
    *snapshot = *h;
    return P_TRUE;
}

void ce_dtc_past_mark_saved(ce_dtc_past *h, const ce_dtc_past *snapshot)
{
    /* codes that came while the file was written still cause another write */
    h->saved_revision = snapshot->revision;
}

size_t ce_dtc_past_format(const ce_dtc_past *snapshot, char *csv)
{
    size_t size = 0u;
    int i;

    csv[0] = '\0';
    for (i = 0; i < snapshot->count; i++) {
        const ce_dtc_past_entry *e = &snapshot->entries[i];

        /* at most 5 + 1 + 10 + 1 characters an entry, 8 entries: CE_DTC_CSV_SIZE holds them */
        (void)put_dec(csv, CE_DTC_CSV_SIZE, &size, e->code, 1);
        (void)put_str(csv, CE_DTC_CSV_SIZE, &size, ",");
        if (e->timestamp != 0u)
            (void)put_dec(csv, CE_DTC_CSV_SIZE, &size, e->timestamp, 1);
        (void)put_str(csv, CE_DTC_CSV_SIZE, &size, "\n");
    }
    return size;
}

/* ------------------------------------------------------------ codes in force */

void ce_dtc_configure(ce_dtc *d, const ce_cfg *c)
{
    d->cfg.warning_period = (p_s16)c->warningPeriod;
}

void ce_dtc_init(ce_dtc *d, const ce_dtc_cfg *cfg)
{
    memset(d, 0, sizeof(*d));
    if (cfg != 0)
        d->cfg = *cfg;
    else
        ce_dtc_cfg_defaults(&d->cfg);
    d->msg_idx = -1;
    ce_dtc_timer_init(&d->since_last);
    ce_dtc_past_init(&d->past);
    ce_dtc_clear(d);
}

void ce_dtc_clear(ce_dtc *d)
{
    d->warning_counter = 0;
    d->last_code = CE_OBD_None;
    d->nrecent = 0;
    d->msg_idx = -1;
    d->msg[0] = '\0';
}

/* rusEFI: recentWarnings.find(code) */
static int find_slot(const ce_dtc *d, p_u16 code)
{
    int i;

    for (i = 0; i < d->nrecent; i++)
        if (d->recent[i].code == code)
            return i;
    return -1;
}

void ce_dtc_add(ce_dtc *d, p_u16 code, const char *text, p_u64 now_us, p_u32 rtc_epoch)
{
    int slot;

    if (code == CE_OBD_None)
        return;
    /* rusEFI: the history of first occurrences (EFI_FILE_LOGGING); rtc_epoch is the
       caller's, 0 without a valid RTC */
    if (!ce_dtc_past_contains(&d->past, code))
        (void)ce_dtc_past_add(&d->past, code, rtc_epoch);

    d->last_code = code;
    ce_dtc_timer_reset(&d->since_last, now_us);     /* the "any warning" timer too */

    slot = find_slot(d, code);
    if (slot < 0) {
        /* removal or expiry clears a slot without shrinking the vector: reuse it in
           place, so the message slot of the others stays valid */
        slot = find_slot(d, CE_OBD_None);
        if (slot < 0 && d->nrecent < CE_DTC_MAX_STORED)
            slot = d->nrecent++;
        if (slot >= 0) {
            d->recent[slot].code = code;
            ce_dtc_timer_init(&d->recent[slot].last);
            d->warning_counter++;
        }
    }
    if (slot >= 0) {
        ce_dtc_timer_reset(&d->recent[slot].last, now_us);
        /* no message pending? then take this one */
        if (d->msg_idx < 0 && text != 0) {
            size_t n = strlen(text);

            if (n > CE_DTC_MSG_SIZE - 1u)
                n = CE_DTC_MSG_SIZE - 1u;
            memcpy(d->msg, text, n);
            d->msg[n] = '\0';
            d->msg_idx = slot;
        }
    }
}

static void remove_slot(ce_dtc *d, int slot)
{
    if (d->msg_idx == slot) {
        d->msg[0] = '\0';
        d->msg_idx = -1;
    }
    d->recent[slot].code = CE_OBD_None;
    d->warning_counter--;
}

void ce_dtc_remove(ce_dtc *d, p_u16 code)
{
    int slot = find_slot(d, code);

    if (code != CE_OBD_None && slot >= 0)
        remove_slot(d, slot);
}

void ce_dtc_get(const ce_dtc *d, ce_dtc_set *out, ce_dtc_filter filter)
{
    int i;

    out->count = 0;
    memset(out->codes, 0, sizeof(out->codes));
    for (i = 0; i < d->nrecent && out->count < CE_DTC_MAX_CODES; i++) {
        p_u16 c = d->recent[i].code;

        if (c == CE_OBD_None)
            continue;
        if (filter == 0 || filter(c))
            out->codes[out->count++] = c;
    }
}

p_bool ce_dtc_has(const ce_dtc *d, ce_dtc_filter filter)
{
    int i;

    for (i = 0; i < d->nrecent; i++) {
        p_u16 c = d->recent[i].code;

        if (c == CE_OBD_None)
            continue;
        if (filter == 0 || filter(c))
            return P_TRUE;
    }
    return P_FALSE;
}

static float period_ms(const ce_dtc *d)
{
    int p = d->cfg.warning_period;

    return 1000.0f * (float)(p > 3 ? p : 3);
}

void ce_dtc_refresh(ce_dtc *d, p_u64 now_us)
{
    int j;
    float ms = period_ms(d);

    for (j = 0; j < d->nrecent; j++)
        if (d->recent[j].code != CE_OBD_None && ce_dtc_timer_elapsed_ms(&d->recent[j].last, now_us, ms))
            remove_slot(d, j);              /* outdated: stop showing it */
}

p_bool ce_dtc_warning_now(const ce_dtc *d, p_u64 now_us)
{
    return !ce_dtc_timer_elapsed_ms(&d->since_last, now_us, period_ms(d));
}

p_bool ce_dtc_code_now(const ce_dtc *d, p_u16 code, p_u64 now_us)
{
    int slot = find_slot(d, code);

    if (slot < 0)
        return P_FALSE;
    return !ce_dtc_timer_elapsed_ms(&d->recent[slot].last, now_us, period_ms(d));
}

p_bool ce_dtc_has_message(const ce_dtc *d)
{
    return d->msg_idx >= 0;
}

const char *ce_dtc_message(const ce_dtc *d)
{
    return d->msg;
}

p_bool ce_dtc_warning(ce_dtc *d, p_u16 code, const char *text, p_bool report_ts,
                      p_u64 now_us, p_u32 rtc_epoch)
{
    char buf[CE_DTC_MSG_SIZE];
    size_t pos = 0u;

    if (d->critical)
        return P_TRUE;
    if (ce_dtc_code_now(d, code, now_us)) {
        /* known: only its timer is renewed, and no spam (rusEFI does this in the
           firmware and the simulator; its unit tests go on to add it again) */
        ce_dtc_add(d, code, 0, now_us, rtc_epoch);
        return P_TRUE;
    }
    /* "Pnnnn: " for a standard OBD code, "Cnnnn: " for a custom one */
    buf[0] = '\0';
    (void)put_str(buf, sizeof(buf), &pos, CE_OBD_IS_CUSTOM(code) ? "C" : "P");
    (void)put_dec(buf, sizeof(buf), &pos, code, 4);
    (void)put_str(buf, sizeof(buf), &pos, ": ");
    if (text != 0)
        (void)put_str(buf, sizeof(buf), &pos, text);
    ce_dtc_add(d, code, report_ts ? buf : 0, now_us, rtc_epoch);
    /* rusEFI: DtcTriggerEvent(warningBuffer, code): the freeze frame */
    if (d->on_event != 0)
        d->on_event(d->on_event_ctx, buf, code, now_us);
    return P_FALSE;
}

int ce_dtc_channels(ce_dtc *d, p_u64 now_us, p_u16 *recent, int n, p_u16 *last_code)
{
    int i = 0, j;

    ce_dtc_refresh(d, now_us);
    *last_code = d->last_code;
    for (j = 0; j < d->nrecent; j++) {
        if (d->recent[j].code == CE_OBD_None)
            continue;
        if (i < n)
            recent[i] = d->recent[j].code;
        i++;
    }
    j = i;
    for (; i < n; i++)
        recent[i] = 0u;
    return j;
}

/* ------------------------------------------------------------ blink codes */

void ce_mil_init(ce_mil *m, const ce_mil_cfg *cfg)
{
    memset(m, 0, sizeof(*m));
    if (cfg != 0)
        m->cfg = *cfg;
    m->lamp = CE_LAMP_OFF;
    m->phase = CE_MIL_IDLE;
    m->divisor = 1;
    ce_dtc_timer_init(&m->phase_timer);
}

p_bool ce_mil_lamp_on(const ce_mil *m)
{
    return m->lamp == CE_LAMP_ON || m->lamp == CE_LAMP_DIAG_ON;
}

p_bool ce_mil_diag_on(const ce_mil *m)
{
    return m->lamp == CE_LAMP_DIAG_ON;
}

p_bool ce_mil_blinking(const ce_mil *m)
{
    return m->lamp == CE_LAMP_DIAG_ON || m->lamp == CE_LAMP_DIAG_OFF;
}

p_bool ce_mil_error(const ce_mil *m)
{
    return m->active_obd != CE_OBD_None;
}

static void set_lamp(ce_mil *m, p_bool on, p_bool diag)
{
    m->lamp = diag ? (on ? CE_LAMP_DIAG_ON : CE_LAMP_DIAG_OFF) : (on ? CE_LAMP_ON : CE_LAMP_OFF);
}

void ce_mil_ignition(ce_mil *m, p_bool on)
{
    m->ignition_on = on;
}

static void start_pulse(ce_mil *m, p_u64 now)
{
    set_lamp(m, P_TRUE, P_TRUE);
    m->phase = CE_MIL_PULSE;
    ce_dtc_timer_reset(&m->phase_timer, now);
}

static void start_digit(ce_mil *m, p_u64 now)
{
    /* blinking is driven by the translated (displayed) number, not by the raw OBD code */
    p_u32 digit = (m->active_code / (p_u32)m->divisor) % 10u;

    if (m->cfg.translate != 0)
        m->pulses_remaining = (int)digit;         /* a translated code has no zero in the middle */
    else
        m->pulses_remaining = (int)digit + 1;     /* a raw OBD code can: 0 is one pulse */
    start_pulse(m, now);
}

static void start_prelude(ce_mil *m, p_u64 now)
{
    /* a new round starts from the first code of the set */
    m->active_obd = CE_OBD_None;
    m->phase = CE_MIL_PRELUDE;
    ce_dtc_timer_reset(&m->phase_timer, now);
    set_lamp(m, P_TRUE, P_TRUE);
}

static void start_code(ce_mil *m, p_u16 code, p_u64 now)
{
    p_u32 v;

    /* active_obd is the identity of the code, matched against the set; active_code is
       only the number we blink out */
    m->active_obd = code;
    m->divisor = 1;
    m->digit_place = 0;
    m->active_code = m->cfg.translate != 0 ? m->cfg.translate(code) : (p_u32)code;
    /* the highest decimal place, so that digits are blinked from the most significant */
    for (v = m->active_code; v >= 10u; v /= 10u) {
        m->divisor *= 10;
        m->digit_place++;
    }
    start_digit(m, now);
}

static p_bool active_present(const ce_mil *m, const ce_dtc_set *s)
{
    int i;

    for (i = 0; i < s->count; i++)
        if (s->codes[i] == m->active_obd)
            return P_TRUE;
    return P_FALSE;
}

static p_bool is_last(const ce_mil *m, const ce_dtc_set *s)
{
    return s->count == 0 || s->codes[s->count - 1] == m->active_obd;
}

static void start_next(ce_mil *m, const ce_dtc_set *s, p_u64 now)
{
    int i, next = 0;

    if (s->count == 0) {
        m->phase = CE_MIL_IDLE;
        m->active_obd = CE_OBD_None;
        return;
    }
    for (i = 0; i < s->count; i++)
        if (s->codes[i] == m->active_obd) {
            next = (i + 1) % s->count;
            break;
        }
    start_code(m, s->codes[next], now);
}

void ce_mil_slow(ce_mil *m, const ce_dtc *d, p_u64 now, p_bool stopped, int bench)
{
    ce_dtc_set codes;
    float dur;

    if (bench >= 0) {
        m->was_bench = P_TRUE;
        m->lamp = bench ? CE_LAMP_ON : CE_LAMP_OFF;
        return;
    }
    if (m->was_bench) {
        m->was_bench = P_FALSE;
        m->phase = CE_MIL_IDLE;
        m->active_obd = CE_OBD_None;
    }
    if (!m->ignition_on) {
        m->phase = CE_MIL_IDLE;
        m->active_obd = CE_OBD_None;
        set_lamp(m, P_FALSE, P_FALSE);
        return;
    }

    switch (m->phase) {
    case CE_MIL_IDLE:
        /* one filtered snapshot for the presence check and the rotation, so a rejected
           code can never start or keep a sequence alive */
        ce_dtc_get(d, &codes, m->cfg.filter);
        if (codes.count == 0) {
            m->active_obd = CE_OBD_None;
            set_lamp(m, stopped, P_FALSE);       /* the lamp check with the engine stopped */
            return;
        }
        start_prelude(m, now);                   /* codes: start with the steady lamp */
        break;

    case CE_MIL_PRELUDE:
        if (!ce_dtc_timer_elapsed_ms(&m->phase_timer, now, (float)CE_MIL_PRELUDE_MS))
            return;
        /* the steady lamp is followed by the same pause as between two codes */
        set_lamp(m, P_FALSE, P_TRUE);
        m->phase = CE_MIL_CODEGAP;
        ce_dtc_timer_reset(&m->phase_timer, now);
        break;

    case CE_MIL_CODEGAP:
        if (!ce_dtc_timer_elapsed_ms(&m->phase_timer, now, (float)CE_MIL_CODEGAP_MS))
            return;
        ce_dtc_get(d, &codes, m->cfg.filter);
        start_next(m, &codes, now);
        break;

    case CE_MIL_PULSE:
        dur = m->digit_place % 2 == 0 ? (float)CE_MIL_SHORT_MS : (float)CE_MIL_LONG_MS;
        if (ce_dtc_timer_elapsed_ms(&m->phase_timer, now, dur)) {
            set_lamp(m, P_FALSE, P_TRUE);
            m->phase = CE_MIL_GAP;
            ce_dtc_timer_reset(&m->phase_timer, now);
        }
        break;

    case CE_MIL_GAP:
        if (!ce_dtc_timer_elapsed_ms(&m->phase_timer, now, (float)CE_MIL_GAP_MS))
            return;
        if (--m->pulses_remaining > 0) {
            start_pulse(m, now);
        } else if (m->divisor > 1) {
            m->divisor /= 10;
            m->digit_place--;
            start_digit(m, now);
        } else {
            /* the whole code is out: a pause before the next one, or the steady lamp
               again when we wrap round to the first */
            ce_dtc_get(d, &codes, m->cfg.filter);
            set_lamp(m, P_FALSE, P_TRUE);
            if (!active_present(m, &codes) || is_last(m, &codes)) {
                m->phase = CE_MIL_CODEGAP_LAST;
                m->active_obd = CE_OBD_None;
            } else {
                m->phase = CE_MIL_CODEGAP;      /* the timer runs on: the gap is part of the pause */
            }
        }
        break;

    case CE_MIL_CODEGAP_LAST:
        if (!ce_dtc_timer_elapsed_ms(&m->phase_timer, now, (float)CE_MIL_CODEGAP_MS))
            return;
        m->phase = CE_MIL_IDLE;
        break;

    default:
        m->phase = CE_MIL_IDLE;
        break;
    }
}

/* ------------------------------------------------------------ freeze frame */

void ce_dtcm_init(ce_dtcm *m, p_u32 iteration)
{
    memset(m, 0, sizeof(*m));
    m->iteration = iteration;
    m->state = CE_DTCM_IDLE;
}

p_bool ce_dtcm_start(ce_dtcm *m)
{
    m->started = P_TRUE;
    return P_TRUE;
}

void ce_dtcm_stop(ce_dtcm *m)
{
    /* both semaphores are reset and the thread ends: nothing is left pending */
    m->started = P_FALSE;
    m->trigger = P_FALSE;
    m->buffer_ready = P_FALSE;
    m->pending = P_FALSE;
    m->state = CE_DTCM_IDLE;
}

int ce_dtcm_event(ce_dtcm *m, const char *reason, p_u16 code, p_u64 now_us, p_u32 tooth_entries)
{
    size_t n;

    if (!m->started)
        return -1;
    if (m->pending)
        return -2;                      /* already pending */
    if (reason == 0)
        reason = "UNKNOWN";
    n = strlen(reason);
    if (n > CE_DTCM_REASON_SIZE - 1u)
        n = CE_DTCM_REASON_SIZE - 1u;   /* strlncpy */
    memcpy(m->reason, reason, n);
    m->reason[n] = '\0';
    m->code = code;
    m->trigger_us = now_us;
    m->trigger = P_TRUE;
    m->pending = P_TRUE;
    /* the trigger point is 50%: half the ring after the event, half before */
    m->tooth_limit = tooth_entries / 2u;
    return 0;
}

int ce_dtcm_buffer_filled(ce_dtcm *m, p_u64 now_us)
{
    (void)now_us;
    if (!m->started || !m->pending)
        return -1;
    m->buffer_ready = P_TRUE;
    return 0;
}

int ce_dtcm_step(ce_dtcm *m, p_u64 now_us)
{
    if (!m->started)
        return CE_DTCM_IDLE;
    if (m->state == CE_DTCM_IDLE) {
        if (!m->trigger)
            return CE_DTCM_IDLE;
        m->trigger = P_FALSE;
        m->state = CE_DTCM_WRITE_MLG;
        return CE_DTCM_WRITE_MLG;
    }
    if (m->state == CE_DTCM_WAIT_BUFFER) {
        if (m->buffer_ready) {
            m->buffer_ready = P_FALSE;
            m->state = CE_DTCM_WRITE_CSV;
            return CE_DTCM_WRITE_CSV;
        }
        if (now_us - m->wait_start_us >= (p_u64)CE_DTCM_WAIT_MS * 1000u) {
            /* "timeout waiting circle buffer to fill" */
            m->state = CE_DTCM_IDLE;
            m->pending = P_FALSE;
            return CE_DTCM_TIMEOUT;
        }
    }
    return CE_DTCM_IDLE;                /* an action is being done, or we are waiting */
}

void ce_dtcm_mlg_done(ce_dtcm *m, p_u64 now_us)
{
    if (m->state != CE_DTCM_WRITE_MLG)
        return;
    m->state = CE_DTCM_WAIT_BUFFER;
    m->wait_start_us = now_us;
}

void ce_dtcm_csv_done(ce_dtcm *m)
{
    if (m->state != CE_DTCM_WRITE_CSV)
        return;
    m->state = CE_DTCM_IDLE;
    m->pending = P_FALSE;
}

/* "/DTC/%04d/%05d_%c%04d/": iteration, seconds of uptime, P or C, the code */
size_t ce_dtcm_dir(const ce_dtcm *m, char *out, size_t size)
{
    size_t pos = 0u;

    if (size == 0u)
        return 0u;
    out[0] = '\0';
    if (put_str(out, size, &pos, "/DTC/") &&
        put_dec(out, size, &pos, m->iteration, 4) &&
        put_str(out, size, &pos, "/") &&
        put_dec(out, size, &pos, (p_u32)(m->trigger_us / 1000000u), 5) &&
        put_str(out, size, &pos, "_") &&
        put_str(out, size, &pos, CE_OBD_IS_CUSTOM(m->code) ? "C" : "P") &&
        put_dec(out, size, &pos, m->code, 4) &&
        put_str(out, size, &pos, "/"))
        return pos;
    out[0] = '\0';
    return 0u;
}

size_t ce_dtcm_file(const ce_dtcm *m, int kind, char *out, size_t size)
{
    size_t pos = ce_dtcm_dir(m, out, size);

    if (pos == 0u || !put_str(out, size, &pos, kind == 0 ? "freeze.mlg" : "trigger.csv")) {
        if (size > 0u)
            out[0] = '\0';
        return 0u;
    }
    return pos;
}

size_t ce_dtcm_csv_comment(const ce_dtcm *m, char *out, size_t size)
{
    size_t pos = 0u;
    p_u32 s = (p_u32)(m->trigger_us / 1000000u), us = (p_u32)(m->trigger_us % 1000000u);

    if (size == 0u)
        return 0u;
    out[0] = '\0';
    /* rusEFI prints the uptime with %.6f; here seconds and microseconds as integers */
    if (put_str(out, size, &pos, "# this is event logger file created because of reason ") &&
        put_str(out, size, &pos, m->reason) &&
        put_str(out, size, &pos, "\r\n# event happened at ") &&
        put_dec(out, size, &pos, s, 1) &&
        put_str(out, size, &pos, ".") &&
        put_dec(out, size, &pos, us, 6) &&
        put_str(out, size, &pos, " S uptime\r\n"))
        return pos;
    out[0] = '\0';
    return 0u;
}
