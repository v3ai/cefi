/* ce_tlog.c - tooth logger and composite logger (universal C).
 * Translated from rusEFI firmware/console/binary/tooth_logger.cpp, tooth_logger.h,
 * tooth_logger_buffer.cpp and tooth_logger_buffer.h at 4185dc5, (C) rusEFI contributors,
 * GPL v3.
 *
 * Deviations from rusEFI, each also marked where it happens:
 * - the ChibiOS mailboxes (free and filled queues) are FIFO rings of buffer numbers; the
 *   consumer never blocks (rusEFI's SD writer waits 3 s on the filled mailbox: here the
 *   SD logger polls);
 * - the buffers are static (rusEFI: EFI_TOOTH_LOGGER_STATICBUFFER_COUNT), there is no big
 *   buffer to share, so enabling never fails for that reason;
 * - times are microseconds kept in 64 bits from the 32-bit clock (rusEFI: efitick_t);
 * - the CSV writer prints fixed point from the stored integers (no printf of floats), so a
 *   phase value that falls exactly half way between two hundredths rounds up where
 *   rusEFI's float printf may round either way;
 * - the board hooks custom_board_toothLogCsv* / TOOTH_LOG_BOARD_PAYLOAD_SIZE are not
 *   translated (a cefi board edits this file).
 */
#include <string.h>
#include "ce_tlog.h"
#include "ce_bigbuf.h"
#include "ce_engine.h"
#include "p_util.h"

#define BS_FREE   0
#define BS_CUR    1
#define BS_FILLED 2
#define BS_HELD   3
#define BS_LENT   4      /* out with ce_tlog_lend: a stop takes it back */

/* ---------------------------------------------------------------- rings */

static void q_push(int *q, int *h, int *n, int v)
{
    q[(*h + *n) % CE_TL_BUFS] = v;
    (*n)++;
}

static int q_pop(int *q, int *h, int *n)
{
    int v = q[*h];
    *h = (*h + 1) % CE_TL_BUFS;
    (*n)--;
    return v;
}

static unsigned lock(ce_tlog *t)
{
    return t->lock ? t->lock() : 0u;
}

static void unlock(ce_tlog *t, unsigned s)
{
    if (t->unlock)
        t->unlock(s);
}

/* ToothLoggerBufferPool::startI: every buffer on the free list, nothing filled. keep: the memory
   was not let go since the stop, and a buffer a consumer still holds stays out of the pool until
   it is returned */
static void pool_start(ce_tlog *t, int keep)
{
    int i;

    t->gen++;
    t->free_h = t->free_n = t->fill_h = t->fill_n = 0;
    for (i = 0; i < CE_TL_BUFS; i++) {
        if (keep && t->buf[i].state == BS_HELD)
            continue;
        t->buf[i].n = 0;
        t->buf[i].state = BS_FREE;
        q_push(t->freeq, &t->free_h, &t->free_n, i);
    }
    t->cur = -1;
}

/* ToothLoggerBufferPool::stopI: both queues emptied; a buffer a consumer holds stays its own
   until it is returned (the big buffer is kept until then, see ce_tlog_return), and its
   return does not put it back on a queue. A lent one is taken back at once: its borrower finds
   out by ce_tlog_lent */
static void pool_stop(ce_tlog *t)
{
    int i;

    t->gen++;
    t->free_h = t->free_n = t->fill_h = t->fill_n = 0;
    for (i = 0; i < CE_TL_BUFS; i++)
        if (t->buf[i].state != BS_HELD)
            t->buf[i].state = BS_FREE;
    t->cur = -1;
}

void ce_tlog_init(ce_tlog *t)
{
    unsigned char *p = (unsigned char *)t;
    size_t i;

    for (i = 0; i < sizeof(*t); i++)
        p[i] = 0;
    /* there is one logger per controller: a new one starts without what an old one held */
    ce_bigbuf_give(CE_BB_TOOTH);
    ce_bigbuf_give(CE_BB_COMPOSITE);
    t->cur = -1;
    t->sniffer = 1;
}

/* ---------------------------------------------------------------- enable / disable */

/* the logger lets go of the big buffer */
static void drop_buf(ce_tlog *t)
{
    t->buf = 0;
    t->release = 0;
    ce_bigbuf_give(t->user);
}

int ce_tlog_enable(ce_tlog *t, int mode)
{
    unsigned s = lock(t);
    int user = mode == CE_TLM_PRIMARY ? CE_BB_TOOTH : CE_BB_COMPOSITE;
    int keep = t->release;                  /* off, with a buffer still out: the memory is still the logger's */
    ce_bigbuf *bb;

    if (t->enabled) {
        unlock(t, s);
        return 0;
    }
    if (keep)                               /* (the user id can change with the mode) */
        drop_buf(t);
    bb = ce_bigbuf_take(user);
    if (!bb) {                              /* the script editor or the scope has it */
        unlock(t, s);
        return 0;
    }
    t->buf = bb->tl;
    t->user = user;
    pool_start(t, keep);
    t->mode = mode;
    t->circular = mode == CE_TLM_BACKGROUND;
    t->enabled = 1;
    /* deviation: the 64-bit time keeps its epoch across enables */
    t->ready = 0;
    unlock(t, s);
    return 1;
}

int ce_tlog_disable(ce_tlog *t, int mode)
{
    unsigned s = lock(t);

    if (mode != t->mode || !t->enabled) {
        unlock(t, s);
        return 0;
    }
    pool_stop(t);
    t->enabled = 0;
    t->ready = 0;
    if (t->held > 0)                        /* a consumer is still reading one: the last return frees */
        t->release = 1;
    else
        drop_buf(t);
    unlock(t, s);
    return 1;
}

int ce_tlog_enable_if_not(ce_tlog *t, int mode)
{
    if (t->enabled)
        return mode == t->mode;
    return ce_tlog_enable(t, mode);
}

int ce_tlog_is_enabled(const ce_tlog *t)
{
    return t->enabled;
}

/* ---------------------------------------------------------------- producers */

/* 64-bit time from the 32-bit microsecond clock (rusEFI's efitick_t is 64 bit) */
static p_u64 ext_time(ce_tlog *t, p_u32 now)
{
    p_u32 d;

    if (!t->t_init) {                       /* the first event ever */
        t->t_init = 1;
        t->hi = 0u;
        t->last_us = now;
        return now;
    }
    d = now - t->last_us;

    if (d < 0x80000000UL) {                 /* forward */
        if (now < t->last_us)
            t->hi++;
        t->last_us = now;
        return ((p_u64)t->hi << 32) | now;
    }
    /* a small step back (events from two interrupts): same epoch unless it crossed a wrap */
    if (now > t->last_us && t->hi > 0u)
        return ((p_u64)(t->hi - 1u) << 32) | now;
    return ((p_u64)t->hi << 32) | now;
}

/* Every event passes the clock, enabled or not, so the epoch keeps up with the 32-bit wrap.
   Deviation: the 64-bit time counts from the first event, rusEFI's is since boot. */
static void touch(ce_tlog *t, p_u32 now_us)
{
    (void)ext_time(t, now_us);
}

void ce_tlog_slow(ce_tlog *t, const ce_cfg *c, p_u32 rpm, p_u32 now_us)
{
    unsigned s;

    /* rusEFI engine.cpp: isEngineSnifferEnabled = rpm < engineSnifferRpmThreshold */
    t->sniffer = rpm < (p_u32)c->engineSnifferRpmThreshold;
    /* Deviation: keep the 64-bit time following the clock while no edge or output arrives.
       Without this a silence longer than 2^31 us (35.8 min), e.g. a parked engine with the
       ECU on, looks like a step backwards and the epoch and the 5 s stale rule are lost.
       rusEFI reads a 64-bit tick counter. The main loop is not a producer: it locks. */
    s = lock(t);
    (void)ext_time(t, now_us);
    unlock(t, s);
}

/* a stall (ce_engine_stall / ce_trig_timeout) clears the decoder's sync without an edge:
   log that drop. Call from the main loop; takes the lock. rusEFI logs every change of
   shaft_is_synchronized in setShaftSynchronized(). */
void ce_tlog_stall(ce_tlog *t, const struct ce_trig *tr, p_u32 now_us)
{
    unsigned s = lock(t);

    if (t->last_sync && tr->sync == CE_SYNC_NONE) {
        t->last_sync = 0;
        ce_tlog_sync(t, now_us, 0);
    }
    unlock(t, s);
}

/* ToothLoggerBufferPool::postCurrentI */
static void post_current(ce_tlog *t)
{
    if (t->cur < 0)
        return;
    t->buf[t->cur].start = t->cur_start;
    t->buf[t->cur].state = BS_FILLED;
    q_push(t->fillq, &t->fill_h, &t->fill_n, t->cur);
    t->cur = -1;
    t->posted++;
}

/* ToothLoggerBufferPool::findBufferI */
static ce_tl_buf *find_buffer(ce_tlog *t, p_u64 now)
{
    int i;

    if (t->cur < 0) {
        if (t->free_n > 0) {
            i = q_pop(t->freeq, &t->free_h, &t->free_n);
        } else if (t->circular && t->fill_n > 0) {
            i = q_pop(t->fillq, &t->fill_h, &t->fill_n);     /* the oldest, reused */
        } else {
            return 0;
        }
        t->cur_start = now;
        t->buf[i].n = 0;
        t->buf[i].state = BS_CUR;
        t->cur = i;
    }
    return &t->buf[t->cur];
}

static void put_snap_default(ce_tl_snap *s)
{
    s->vbatt = 0;
    s->map = 0;
    s->phase = -40;
    s->et = 0;
    s->tps = 0;
}

/* ToothLoggerBufferPool::appendI with the current state */
static void append(ce_tlog *t, p_u32 now_us)
{
    ce_tl_buf *b;
    unsigned char *e;
    p_u64 now = ext_time(t, now_us);
    p_u32 ts, idx;

    if (!t->circular) {
        /* more than 5 seconds gap in events: start a new buffer */
        if (t->cur >= 0 && t->buf[t->cur].n > 0u && now > t->cur_start &&
            now - t->cur_start >= (p_u64)CE_TL_STALE_US) {
            post_current(t);
            t->ready = 1;
        }
    }
    b = find_buffer(t, now);
    if (!b) {
        t->dropped++;                       /* all buffers are full */
        return;
    }
    idx = b->n;
    b->n = idx + 1u;
    if (idx < CE_TL_ENTRIES) {
        /* an event stamped before the buffer's start (interrupt order) gets offset 0 */
        ts = now > t->cur_start ? (p_u32)(now - t->cur_start) : 0u;
        e = b->ent + (size_t)idx * CE_TL_PACKET;
        /* rusEFI swaps the whole 64-bit record: ACR byte first, the time last, big-endian */
        e[0] = (unsigned char)(t->acr & 1u);
        e[1] = t->inj;
        e[2] = t->coil;
        e[3] = t->flags;
        p_store_u32be(e + 4, ts);
        if (t->sample)
            t->sample(t->sctx, &b->snap[idx], now_us);
        else
            put_snap_default(&b->snap[idx]);
    }
    if (b->n >= CE_TL_ENTRIES) {
        post_current(t);
        if (!t->circular)
            t->ready = 1;
    }
}

/* LogTriggerTooth */
static void log_tooth(ce_tlog *t, p_u32 now_us)
{
    if (!t->enabled && !t->circular)
        return;
    if (!t->buf || ce_bigbuf_owner() != t->user)     /* write only into the buffer we hold */
        return;
    if (!t->sniffer)                        /* not at significant engine speed */
        return;
    append(t, now_us);
}

static void set_flag(ce_tlog *t, unsigned f, int on)
{
    if (on)
        t->flags = (unsigned char)(t->flags | f);
    else
        t->flags = (unsigned char)(t->flags & ~f);
}

void ce_tlog_primary(ce_tlog *t, p_u32 now_us, int level)
{
    touch(t, now_us);
    set_flag(t, CE_TLF_TRIG, 0);
    set_flag(t, CE_TLF_PRI, level);
    /* in tooth mode we are interested in rising edges of primary only */
    if (t->mode == CE_TLM_PRIMARY && !level)
        return;
    log_tooth(t, now_us);
}

void ce_tlog_cam(ce_tlog *t, p_u32 now_us, int cam, int level)
{
    static const unsigned bit[4] = { CE_TLF_CAM1, CE_TLF_CAM2, CE_TLF_CAM3, CE_TLF_CAM4 };

    touch(t, now_us);
    if (cam < 0 || cam >= 4)
        return;
    set_flag(t, CE_TLF_TRIG, 1);
    set_flag(t, bit[cam], level);
    if (t->mode == CE_TLM_PRIMARY)
        return;
    log_tooth(t, now_us);
}

void ce_tlog_tdc(ce_tlog *t, p_u32 now_us)
{
    touch(t, now_us);
    if (t->mode == CE_TLM_PRIMARY)
        return;
    set_flag(t, CE_TLF_TDC, !(t->flags & CE_TLF_TDC));   /* just toggle: looks good on a graph */
    log_tooth(t, now_us);
}

void ce_tlog_sync(ce_tlog *t, p_u32 now_us, int is_sync)
{
    touch(t, now_us);
    set_flag(t, CE_TLF_SYNC, is_sync);
    log_tooth(t, now_us);
}

void ce_tlog_coil(ce_tlog *t, p_u32 now_us, int index, int state)
{
    touch(t, now_us);
    if (index < 0 || index >= 8)
        return;
    if (state)
        t->coil = (unsigned char)(t->coil | (1u << index));
    else
        t->coil = (unsigned char)(t->coil & ~(1u << index));
    if (t->mode == CE_TLM_PRIMARY)
        return;
    log_tooth(t, now_us);
}

void ce_tlog_inj(ce_tlog *t, p_u32 now_us, int index, int state)
{
    touch(t, now_us);
    if (index < 0 || index >= 8)
        return;
    if (state)
        t->inj = (unsigned char)(t->inj | (1u << index));
    else
        t->inj = (unsigned char)(t->inj & ~(1u << index));
    if (t->mode == CE_TLM_PRIMARY)
        return;
    log_tooth(t, now_us);
}

void ce_tlog_acr(ce_tlog *t, p_u32 now_us, int state)
{
    touch(t, now_us);
    if ((t->acr != 0) == (state != 0))
        return;
    t->acr = (unsigned char)(state ? 1 : 0);
    if (t->mode == CE_TLM_PRIMARY)
        return;
    log_tooth(t, now_us);
}

void ce_tlog_edge(ce_tlog *t, const struct ce_trig *tr, int ch, int level, int result,
                  p_u32 now_us)
{
    int sync;

    /* the level after the decoder's inversion, as rusEFI logs it (signal == SHAFT_PRIMARY_RISING).
       The state is tracked while the logger is off too: only the append is gated. */
    level = (level ? 1 : 0) ^ (tr->invert[ch ? 1 : 0] ? 1 : 0);
    if (ch == 0)
        ce_tlog_primary(t, now_us, level);
    else
        ce_tlog_cam(t, now_us, 0, level);
    /* every edge, not only decoded teeth: the decoder drops sync on an edge that returns
       CE_TRIG_NOTHING, and rusEFI logs each change of shaft_is_synchronized */
    sync = tr->sync != CE_SYNC_NONE;
    if (sync != t->last_sync) {
        t->last_sync = sync;
        ce_tlog_sync(t, now_us, sync);
    }
    if (result != 1)                        /* CE_TRIG_TOOTH */
        return;
    /* rusEFI: LogTriggerTopDeadCenter at trigger index 0 (onTdcCallback, scheduled once per
       trigger cycle at tdcPosition). Deviation: here the first decoded tooth after the tooth
       angle wraps, stamped with that tooth's time, so the marker is up to one tooth later than
       rusEFI's, and on a crank-only wheel (angle wraps every 360 degrees) it toggles once per
       revolution instead of once per 720 degree cycle. */
    if (tr->angle < t->last_angle)
        ce_tlog_tdc(t, now_us);
    t->last_angle = tr->angle;
}

void ce_tlog_out(ce_tlog *t, int out, int on, p_u32 now_us)
{
    if (out >= 0 && out < CE_NCYL_MAX)
        ce_tlog_inj(t, now_us, out, on);
    else if (out >= CE_NCYL_MAX && out < 2 * CE_NCYL_MAX)
        ce_tlog_coil(t, now_us, out - CE_NCYL_MAX, on);
}

/* ---------------------------------------------------------------- consumers */

ce_tl_buf *ce_tlog_fetch(ce_tlog *t)
{
    ce_tl_buf *b = 0;
    unsigned s = lock(t);

    if (t->fill_n > 0) {
        b = &t->buf[q_pop(t->fillq, &t->fill_h, &t->fill_n)];
        b->state = BS_HELD;
        t->held++;
    }
    unlock(t, s);
    return b;
}

ce_tl_buf *ce_tlog_get(ce_tlog *t)
{
    ce_tl_buf *b = ce_tlog_fetch(t);

    if (!b) {
        unsigned s = lock(t);
        t->ready = 0;                       /* getFilled: timeout clears the indication */
        unlock(t, s);
    }
    return b;
}

void ce_tlog_return(ce_tlog *t, ce_tl_buf *b)
{
    unsigned s = lock(t);

    if (b->state == BS_HELD) {
        b->state = BS_FREE;
        if (t->held > 0)
            t->held--;
        if (t->release) {                   /* stopped while it was out: the memory goes back now */
            if (t->held == 0)
                drop_buf(t);
        } else {
            q_push(t->freeq, &t->free_h, &t->free_n, (int)(b - t->buf));
            if (t->fill_n == 0 && !t->circular)
                t->ready = 0;
        }
    }
    unlock(t, s);
}

ce_tl_buf *ce_tlog_lend(ce_tlog *t, p_u32 *stamp)
{
    ce_tl_buf *b = ce_tlog_get(t);
    unsigned s = lock(t);

    if (b) {
        b->state = BS_LENT;
        t->held--;
    }
    *stamp = t->gen;
    unlock(t, s);
    return b;
}

int ce_tlog_lent(const ce_tlog *t, p_u32 stamp)
{
    return t->gen == stamp;
}

void ce_tlog_lent_back(ce_tlog *t, ce_tl_buf *b, p_u32 stamp)
{
    unsigned s = lock(t);

    if (t->gen == stamp && b->state == BS_LENT) {
        b->state = BS_FREE;
        q_push(t->freeq, &t->free_h, &t->free_n, (int)(b - t->buf));
        if (t->fill_n == 0 && !t->circular)
            t->ready = 0;
    }
    unlock(t, s);
}

ce_tl_buf *ce_tlog_flush(ce_tlog *t)
{
    ce_tl_buf *b = 0;
    unsigned s = lock(t);

    if (t->cur >= 0) {
        b = &t->buf[t->cur];
        b->start = t->cur_start;
        b->state = BS_HELD;
        t->held++;
        t->cur = -1;
    }
    unlock(t, s);
    return b;
}

int ce_tlog_has_data(ce_tlog *t)
{
    int r;
    unsigned s = lock(t);

    r = t->cur >= 0 || t->fill_n > 0;
    unlock(t, s);
    return r;
}

int ce_tlog_ready(const ce_tlog *t)
{
    return t->ready;
}

/* ---------------------------------------------------------------- CSV */

static const char csv_head[] =
    "Time[s], Phase, Primary, Cam 1, Cam 2, Cam 3, Cam 4, Sync, TDC, Coils, Injectors, ACR, "
    "VBatt, ET, InstantMAP, TPS";

int ce_tlog_csv_header(char *out, size_t cap)
{
    size_t n = sizeof(csv_head) - 1u;

    if (cap < n + 2u)
        return -1;
    memcpy(out, csv_head, n);
    out[n] = '\r';
    out[n + 1u] = '\n';
    return (int)(n + 2u);
}

/* decimal digits of v at out; returns the count */
static size_t put_u(char *out, p_u64 v, size_t min_digits)
{
    char tmp[24];
    size_t n = 0, i;

    do {
        tmp[n++] = (char)('0' + (int)(v % 10u));
        v /= 10u;
    } while (v != 0u);
    while (n < min_digits)
        tmp[n++] = '0';
    for (i = 0; i < n; i++)
        out[i] = tmp[n - 1u - i];
    return n;
}

/* "%.2f" of hundredths */
static size_t put_h(char *out, p_s32 h)
{
    size_t n = 0;
    p_u32 a;

    if (h < 0) {
        out[n++] = '-';
        a = (p_u32)(-(h + 1)) + 1u;
    } else {
        a = (p_u32)h;
    }
    n += put_u(out + n, a / 100u, 1);
    out[n++] = '.';
    n += put_u(out + n, a % 100u, 2);
    return n;
}

static size_t put_sep(char *out)
{
    out[0] = ',';
    out[1] = ' ';
    return 2;
}

int ce_tlog_csv_row(const ce_tl_buf *b, unsigned i, char *out, size_t cap)
{
    char tmp[160];
    const unsigned char *e;
    const ce_tl_snap *sn;
    p_u32 fl, ts;
    p_u64 us;
    p_s32 ph;
    size_t n = 0;
    int k;
    static const unsigned flag[5] = { CE_TLF_PRI, CE_TLF_CAM1, CE_TLF_CAM2, CE_TLF_CAM3, CE_TLF_CAM4 };

    if (i >= CE_TL_ENTRIES)
        return -1;
    e = b->ent + (size_t)i * CE_TL_PACKET;
    sn = &b->snap[i];
    fl = e[3];
    ts = p_load_u32be(e + 4);
    us = b->start + ts;                     /* recover the time: startTime + offset */

    n += put_u(tmp + n, us / 1000000u, 1);
    tmp[n++] = '.';
    n += put_u(tmp + n, us % 1000000u, 6);
    n += put_sep(tmp + n);
    /* phase: raw / 40 degrees, in hundredths = raw * 5 / 2 (half up) */
    ph = (p_s32)sn->phase;
    ph = ph < 0 ? -(p_s32)(((p_u32)(-ph) * 5u + 1u) / 2u) : (p_s32)(((p_u32)ph * 5u + 1u) / 2u);
    n += put_h(tmp + n, ph);
    for (k = 0; k < 5; k++) {
        n += put_sep(tmp + n);
        tmp[n++] = (fl & flag[k]) ? '1' : '0';
    }
    n += put_sep(tmp + n);
    tmp[n++] = (fl & CE_TLF_SYNC) ? '1' : '0';
    n += put_sep(tmp + n);
    tmp[n++] = (fl & CE_TLF_TDC) ? '1' : '0';
    n += put_sep(tmp + n);
    n += put_u(tmp + n, e[2], 1);           /* coils */
    n += put_sep(tmp + n);
    n += put_u(tmp + n, e[1], 1);           /* injectors */
    n += put_sep(tmp + n);
    n += put_u(tmp + n, e[0] & 1u, 1);      /* ACR */
    n += put_sep(tmp + n);
    n += put_h(tmp + n, (p_s32)sn->vbatt);
    n += put_sep(tmp + n);
    n += put_h(tmp + n, ((p_s32)sn->et - 40) * 100);
    n += put_sep(tmp + n);
    n += put_h(tmp + n, (p_s32)sn->map);
    n += put_sep(tmp + n);
    n += put_h(tmp + n, ((p_s32)sn->tps * 5 - 175) * 10);
    tmp[n++] = '\r';
    tmp[n++] = '\n';
    if (n > cap)
        return -1;
    memcpy(out, tmp, n);
    return (int)n;
}

int ce_tlog_csv_buffer(const ce_tl_buf *b, char *out, size_t cap)
{
    size_t total = 0;
    p_u32 i;
    int r;

    for (i = 0; i < b->n && i < CE_TL_ENTRIES; i++) {
        r = ce_tlog_csv_row(b, i, out + total, cap - total);
        if (r < 0)
            return -1;
        total += (size_t)r;
    }
    return (int)total;
}

/* ---------------------------------------------------------------- snapshot */

/* offset_scaled_u8<-400, 10>: steps = (value*10 + 400) / 10 + 0.5, saturating; value*10 = clt10 */
p_u8 ce_tl_enc_et(p_s32 clt10)
{
    p_s32 x = clt10 + 400;

    if (x + 5 <= 0)
        return 0;
    return (p_u8)ce_clamp((x + 5) / 10, 0, 255);
}

/* offset_scaled_u8<-175, 5>: steps = (value*10 + 175) / 5 + 0.5; value*10 = tps10 */
p_u8 ce_tl_enc_tps(p_s32 tps10)
{
    p_s32 x = tps10 + 175;

    if (2 * x + 5 <= 0)
        return 0;
    return (p_u8)ce_clamp((2 * x + 5) / 10, 0, 255);
}

void ce_tlog_engine_sample(void *ctx, ce_tl_snap *s, p_u32 now_us)
{
    const ce_engine *e = (const ce_engine *)ctx;
    p_s32 ph, v;
    p_u32 dt;

    s->vbatt = (p_s16)ce_clamp(ce_muldiv(e->vbat, 1L, 10L), -32768L, 32767L);
    s->map = (p_u16)ce_clamp(e->map10 * 10L, 0L, 65535L);
    s->et = ce_tl_enc_et(e->clt10);
    s->tps = ce_tl_enc_tps(e->tps10);
    /* getToothLogEnginePhase: degrees after cylinder 1 TDC wrapped to the cycle, -1 when unknown */
    if (e->trig.sync == CE_SYNC_NONE || e->trig.rev_us == 0u) {
        s->phase = -40;
        return;
    }
    dt = ce_time_age(now_us, e->trig.t_tooth);
    if (dt > 2u * e->trig.rev_us)
        dt = 2u * e->trig.rev_us;
    ph = e->trig.angle + (p_s32)ce_mul_div_round(dt, 36000u, e->trig.rev_us);
    ph = ce_wrap(ph, CE_CYCLE);
    v = ce_muldiv(ph, 2L, 5L);              /* centidegrees to degrees x 40 */
    s->phase = (p_s16)ce_clamp(v, -32768L, 32767L);
}
