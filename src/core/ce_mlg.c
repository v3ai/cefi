/* ce_mlg.c - MLG v2 log format and the SD logger (universal C). See ce_mlg.h. */
#include "ce_mlg.h"
#include "ce_cfg.h"
#include "p_util.h"

p_u32 ce_float_bits(const char *s)
{
    p_u64 num = 0, den = 1;
    p_u32 sign = 0, q;
    int frac = -1, e2 = 0, digits = 0;

    if (*s == '-') {
        sign = 0x80000000UL;
        s++;
    }
    for (; *s; s++) {
        if (*s == '.') {
            frac = 0;
            continue;
        }
        if (*s < '0' || *s > '9' || digits >= 9)
            break;
        num = num * 10u + (p_u64)(*s - '0');
        digits++;
        if (frac >= 0) {
            frac++;
            den *= 10u;
        }
    }
    if (num == 0u)
        return sign;
    /* scale num/den into [2^23, 2^24) */
    while (num < (den << 23)) {
        num <<= 1;
        e2--;
    }
    while (num >= (den << 24)) {
        den <<= 1;
        e2++;
    }
    q = ce_udiv_round(num, den);
    if (q >= 0x1000000UL) {
        q >>= 1;
        e2++;
    }
    return sign | ((p_u32)(e2 + 23 + 127) << 23) | (q & 0x7FFFFFUL);
}

static int type_code(const char *t, int *size)
{
    int sz = t[1] == '0' ? 1 : (t[1] == '1' ? 2 : 4);
    *size = sz;
    if (t[0] == 'U')
        return sz == 1 ? 0 : (sz == 2 ? 2 : 4);
    return sz == 1 ? 1 : (sz == 2 ? 3 : 5);
}

int ce_mlg_rec_len(void)
{
    int i, n = 0, sz;
    for (i = 0; i < ce_och_nfields; i++) {
        (void)type_code(ce_och_fields[i].type, &sz);
        n += sz;
    }
    return n;
}

static void put_str(unsigned char *p, const char *s, int n)
{
    int i;
    for (i = 0; i < n; i++)
        p[i] = 0;
    for (i = 0; i < n - 1 && s[i]; i++)
        p[i] = (unsigned char)s[i];
}

int ce_mlg_hdr(int i, unsigned char *out)
{
    int k, sz;
    const ce_och_field *f;

    if (i < 0) {
        for (k = 0; k < CE_MLG_HDR; k++)
            out[k] = 0;
        put_str(out, "MLVLG", 6);
        ce_wr16be(out + 6, 2u);
        p_store_u32be(out + 16, (p_u32)(CE_MLG_HDR + CE_MLG_FIELD * ce_och_nfields));
        ce_wr16be(out + 20, (p_u32)ce_mlg_rec_len());
        ce_wr16be(out + 22, (p_u32)ce_och_nfields);
        return CE_MLG_HDR;
    }
    if (i >= ce_och_nfields)
        return 0;
    f = &ce_och_fields[i];
    for (k = 0; k < CE_MLG_FIELD; k++)
        out[k] = 0;
    out[0] = (unsigned char)type_code(f->type, &sz);
    put_str(out + 1, f->name, 34);
    put_str(out + 35, f->units, 10);
    out[45] = 0;                                 /* display style: float */
    p_store_u32be(out + 46, ce_float_bits(f->scale));
    p_store_u32be(out + 50, 0u);                 /* offset 0.0 */
    out[54] = (unsigned char)(f->digits & 0x7F);
    put_str(out + 55, "cefi", 34);
    return CE_MLG_FIELD;
}

void ce_mlg_rec_begin(ce_mlg_rec *r, unsigned counter, p_u32 t_us)
{
    r->i = -1;
    r->sum = 0;
    r->counter = counter;
    r->t_us = t_us;
}

int ce_mlg_piece(ce_mlg_rec *r, unsigned char *out, int cap, const unsigned char *och)
{
    int k, sz, n = 0;
    const ce_och_field *f;

    if (r->i < 0) {
        out[0] = 0;
        out[1] = (unsigned char)(r->counter & 0xFFu);
        ce_wr16be(out + 2, (r->t_us / 10u) & 0xFFFFu);
        n = 4;
        r->i = 0;
    }
    for (; r->i < ce_och_nfields; r->i++) {
        f = &ce_och_fields[r->i];
        (void)type_code(f->type, &sz);
        if (n + sz > cap)
            return n;
        /* the channel block is little-endian; the log big-endian */
        for (k = 0; k < sz; k++) {
            unsigned char v = och[f->offset + sz - 1 - k];
            out[n++] = v;
            r->sum += v;
        }
    }
    if (r->i == ce_och_nfields && n < cap) {
        out[n++] = (unsigned char)(r->sum & 0xFFu);
        r->i++;
    }
    return n;
}

int ce_mlg_record(unsigned char *out, const unsigned char *och, unsigned counter, p_u32 t_us)
{
    ce_mlg_rec r;

    ce_mlg_rec_begin(&r, counter, t_us);
    return ce_mlg_piece(&r, out, CE_OCH_SIZE + 8, och);
}

/* ---------------------------------------------------------------- logger */

static int fat_state(int r)
{
    if (r == CE_FAT_ENOFS)
        return CE_LOG_NOFS;
    if (r == CE_FAT_EFULL)
        return CE_LOG_FULL;
    return CE_LOG_IOERR;
}

static void set_state(ce_log *l, ce_engine *e, int st)
{
    l->state = st;
    e->log_status = (unsigned char)st;
    if (st == CE_LOG_ON)
        e->ext_status |= CE_ST_LOGGING;
    else
        e->ext_status &= ~(p_u32)CE_ST_LOGGING;
}

/* The logger is a state machine (phase) that does one block transfer at a time, so a slow
   card never holds the caller: every ce_fat call that answers CE_FAT_BUSY is repeated
   at the next ce_log_poll. With a card that is never busy, ce_log_start and ce_log_stop
   finish in one call. */
#define LP_OFF    0
#define LP_MOUNT  1
#define LP_CREATE 2
#define LP_HDR    3                /* writing the header, field hdr_i */
#define LP_SYNC0  4                /* the first sync, after the header */
#define LP_ON     5
#define LP_STOP   6                /* finish the record, sync, close */

/* ---- options */

void ce_logopt_configure(ce_logopt *o, const ce_cfg *c)
{
    o->mode = (int)c->sdLoggerMode;
    o->rate_hz = (p_u32)c->sdCardLogFrequency;
    o->cond = CE_B(c, sdCardConditionalLogging);
    o->start_rpm = (p_u32)c->sdLogStartRpm;
    o->stop_rpm = (p_u32)c->sdLogStopRpm;
    o->stop_delay_s = (p_u32)c->sdLogStopDelay;
    o->min_tps = (p_u32)c->sdLogMinTps;
    o->min_map = (p_u32)c->sdLogMinMap;
    o->min_vss = (p_u32)c->sdLogMinVss;
}

/* the options of a library without a tune: the tune's factory values */
void ce_logopt_defaults(ce_logopt *o)
{
    /* NOT rusEFI's default: rusEFI never sets sdLoggerMode, so it is 0 (Off). MLG keeps
       cefi's existing behaviour of logging when sd_log is on. */
    o->mode = CE_SDM_MLG;
    o->rate_hz = 50u;               /* engine_configuration.cpp: sdCardLogFrequency */
    o->cond = 0;                    /* sdCardConditionalLogging = false */
    o->start_rpm = 800u;            /* default_base_engine.cpp */
    o->stop_rpm = 700u;
    o->stop_delay_s = 30u;
    o->min_tps = 0u;
    o->min_map = 0u;
    o->min_vss = 0u;
}

void ce_log_options(ce_log *l, const ce_logopt *o)
{
    l->opt = *o;
    l->have_opt = 1;
}

void ce_log_tooth(ce_log *l, ce_tlog *tl)
{
    l->tl = tl;
}

void ce_log_pause(ce_log *l, int paused)
{
    l->paused = paused;
}

/* the period of one record, ms: 1000 / sdCardLogFrequency clamped to 1..250 Hz */
static p_u32 period_ms(const ce_log *l)
{
    p_u32 hz = l->have_opt ? l->opt.rate_hz : 20u;   /* no options: the 50 ms of before */

    if (hz > 250u)
        hz = 250u;
    else if (hz < 1u)
        hz = 1u;
    return 1000u / hz;
}

static int tooth_mode(const ce_log *l)
{
    return l->have_opt && l->tl &&
           (l->opt.mode == CE_SDM_TOOTH_BIN || l->opt.mode == CE_SDM_TOOTH_CSV);
}

/* sdLoggerStop's DisableToothLogger, and a buffer still in hand goes back */
static void tooth_release(ce_log *l)
{
    if (l->tb) {
        ce_tlog_return(l->tl, l->tb);
        l->tb = 0;
    }
}

static void tooth_stop(ce_log *l)
{
    /* also when the file was not begun in a tooth mode (tl_on 0): sdLoggerMode is live, and the
       writer takes a buffer as soon as it is a tooth mode and the log runs */
    tooth_release(l);
    if (l->tl_on) {
        ce_tlog_disable(l->tl, l->tl->mode);
        l->tl_on = 0;
    }
}

/* ---- SdLogTrigger */

void ce_logtrig_init(ce_logtrig *t)
{
    t->state = CE_SDL_DISABLED;
    t->logging = 0;
    t->last_button = 0;
    t->stop_ms = 0u;
}

int ce_logtrig_update(ce_logtrig *t, const ce_logopt *o, p_u32 ms, p_u32 rpm, p_s32 tps10,
                      p_s32 map10, p_s32 speed10, int button)
{
    p_u32 start = o->start_rpm, stop = o->stop_rpm;
    int secondary_ok;

    /* conditional logging disabled: always log, and forget the latch */
    if (!o->cond) {
        t->logging = 0;
        t->state = CE_SDL_UNCONDITIONAL;
        return 1;
    }
    /* a toggle button takes precedence over the sensor conditions */
    if (button >= 0) {
        if (button && !t->last_button)         /* toggle on the press */
            t->logging = !t->logging;
        t->last_button = button;
        t->state = t->logging ? CE_SDL_ACTIVE : CE_SDL_BUTTON_OFF;
        return t->logging;
    }
    /* guard against an invalid (non-hysteresis) config: a single threshold */
    if (stop >= start)
        stop = start;
    /* secondary conditions gate the start only (0 = ignore that condition) */
    secondary_ok = (o->min_tps == 0u || tps10 >= (p_s32)(o->min_tps * 10u)) &&
                   (o->min_map == 0u || map10 >= (p_s32)(o->min_map * 10u)) &&
                   (o->min_vss == 0u || speed10 >= (p_s32)(o->min_vss * 10u));
    if (rpm >= start && secondary_ok)
        t->logging = 1;
    /* the stop delay counts from when rpm fell below the stop threshold */
    if (rpm >= stop)
        t->stop_ms = ms;
    else if (ce_time_since(ms, t->stop_ms) >= o->stop_delay_s * 1000u)
        t->logging = 0;
    if (t->logging)
        t->state = rpm < stop ? CE_SDL_STOP_DELAY : CE_SDL_ACTIVE;
    else
        t->state = (rpm >= start && !secondary_ok) ? CE_SDL_WAIT_COND : CE_SDL_WAIT_RPM;
    return t->logging;
}

static void fail(ce_log *l, ce_engine *e, int r)
{
    set_state(l, e, r == CE_FAT_EIO && !l->fat.mounted ? CE_LOG_NOCARD : fat_state(r));
    l->phase = LP_OFF;
    l->pend = 0;
    tooth_stop(l);
}

/* write the MLG record in hand to its end, a piece at a time (n == 0: the next piece is to be
   made). The channels are read once a call, when a piece needs them. */
static int rec_pieces(ce_log *l, const ce_engine *e)
{
    unsigned char och[CE_OCH_SIZE];
    int r, have = 0;

    for (;;) {
        if (l->n == 0) {
            if (!have)
                ce_engine_och(e, och);
            have = 1;
            l->n = ce_mlg_piece(&l->rec, l->buf, (int)sizeof(l->buf), och);
            if (l->n == 0)
                return CE_FAT_OK;
        }
        r = ce_fat_write(&l->fat, l->buf, (p_u32)l->n);
        if (r)
            return r;
        l->n = 0;
    }
}

/* finish the record in hand: pend 3 an MLG record in pieces, 1 writing what wp and n say,
   2 syncing after it */
static int rec_step(ce_log *l, const ce_engine *e)
{
    int r;

    if (l->pend == 3) {
        r = rec_pieces(l, e);
        if (r)
            return r;
        l->pend = l->do_sync ? 2 : 0;
    }
    if (l->pend == 1) {
        r = ce_fat_write(&l->fat, l->wp, (p_u32)l->n);
        if (r)
            return r;
        l->pend = l->do_sync ? 2 : 0;
        if (l->wp != l->buf)            /* a whole tooth buffer went out: give it back */
            tooth_release(l);
    }
    if (l->pend == 2) {
        r = ce_fat_sync(&l->fat);
        if (r)
            return r;
        l->pend = 0;
    }
    return CE_FAT_OK;
}

/* The tooth modes: ToothLoggerWriter() of rusEFI, as steps. Takes filled buffers from the
   tooth logger and appends them, as raw entries or CSV rows (a row a record; up to 32
   records a call). After 3 s without a filled buffer the part-filled one is flushed (rusEFI
   does that on its 3 s wait timeout and also starts a new file there; this keeps one). */
static void tooth_on(ce_log *l, ce_engine *e, p_u32 ms)
{
    int r, budget = 32, csv = l->opt.mode == CE_SDM_TOOTH_CSV;

    for (;;) {
        if (!l->pend) {
            if (l->paused) {
                /* nothing is written while paused: a buffer in hand goes back (the rest of its rows with
                   it), so the trigger check and the script editor can have the big buffer meanwhile.
                   rusEFI writes a whole buffer a call and closes the file on a pause. */
                tooth_release(l);
                return;
            }
            if (l->csv_hdr) {
                r = ce_tlog_csv_header((char *)l->buf, sizeof(l->buf));
                l->n = r < 0 ? 0 : r;
                l->csv_hdr = 0;
                l->wp = l->buf;
                l->do_sync = 0;
                l->pend = 1;
            } else {
                if (!l->tb) {
                    l->tb = ce_tlog_fetch(l->tl);   /* not _get: rusEFI fetchFilled() keeps the TS ready flag */
                    if (!l->tb && ce_time_since(ms, l->data_ms) >= 3000u)
                        l->tb = ce_tlog_flush(l->tl);
                    if (!l->tb)
                        return;
                    l->data_ms = ms;
                    l->ti = 0;
                }
                if (l->tb->n == 0u || (csv && l->ti >= l->tb->n)) {
                    tooth_release(l);
                    continue;
                }
                if (csv) {
                    r = ce_tlog_csv_row(l->tb, l->ti++, (char *)l->buf, sizeof(l->buf));
                    if (r < 0)
                        continue;           /* an unprintable row is skipped */
                    l->n = r;
                    l->wp = l->buf;
                } else {
                    l->n = (int)(l->tb->n * CE_TL_PACKET);
                    l->wp = l->tb->ent;
                }
                l->do_sync = !ce_time_before(ms, l->sync_ms);
                if (l->do_sync)
                    l->sync_ms = ms + 1000u;
                l->pend = 1;
            }
        }
        r = rec_step(l, e);
        if (r == CE_FAT_BUSY)
            return;
        if (r != CE_FAT_OK) {
            set_state(l, e, fat_state(r));
            l->phase = LP_OFF;
            l->pend = 0;
            tooth_stop(l);
            return;
        }
        if (--budget <= 0)
            return;
    }
}

/* run the logger until it has to wait for the card, has nothing to do, or is off */
static void log_step(ce_log *l, ce_engine *e, p_u32 ms, p_u32 now_us, int start_only)
{
    int r;

    for (;;) {
        switch (l->phase) {
        case LP_MOUNT:
            r = ce_fat_mount(&l->fat, l->rd, l->wr, l->ctx);
            if (r == CE_FAT_BUSY)
                return;
            if (r != CE_FAT_OK) {
                fail(l, e, r);
                return;
            }
            /* the file extension tells the tool: .TTB / .TTH for the tooth modes */
            l->fat.ext[0] = l->fat.ext[1] = l->fat.ext[2] = 0;
            if (tooth_mode(l)) {
                l->fat.ext[0] = 'T';
                l->fat.ext[1] = 'T';
                l->fat.ext[2] = l->opt.mode == CE_SDM_TOOTH_CSV ? 'H' : 'B';
            }
            l->phase = LP_CREATE;
            break;
        case LP_CREATE:
            r = ce_fat_create(&l->fat);
            if (r == CE_FAT_BUSY)
                return;
            if (r != CE_FAT_OK) {
                fail(l, e, r);
                return;
            }
            l->phase = LP_HDR;
            l->hdr_i = -1;
            l->pend = 0;
            if (tooth_mode(l)) {
                /* sdLoggerStart: EnableToothLogger() for the tooth modes; no MLG header */
                l->tl_on = ce_tlog_enable(l->tl, CE_TLM_FULL) || ce_tlog_is_enabled(l->tl);
                l->data_ms = ms;            /* the 3 s idle rule counts from the start */
                l->csv_hdr = l->opt.mode == CE_SDM_TOOTH_CSV;
                l->hdr_i = ce_och_nfields;
            }
            break;
        case LP_HDR:
            if (!l->pend) {
                if (l->hdr_i >= ce_och_nfields) {
                    l->phase = LP_SYNC0;
                    break;
                }
                l->n = ce_mlg_hdr(l->hdr_i, l->buf);
                l->wp = l->buf;
                l->pend = 1;
                l->do_sync = 0;
            }
            r = rec_step(l, e);
            if (r == CE_FAT_BUSY)
                return;
            if (r != CE_FAT_OK) {
                fail(l, e, r);
                return;
            }
            l->hdr_i++;
            break;
        case LP_SYNC0:
            r = ce_fat_sync(&l->fat);
            if (r == CE_FAT_BUSY)
                return;
            if (r != CE_FAT_OK) {
                fail(l, e, r);
                return;
            }
            set_state(l, e, CE_LOG_ON);
            l->phase = l->want_stop ? LP_STOP : LP_ON;
            break;
        case LP_ON:
            if (start_only)
                return;                 /* the first record is for ce_log_poll */
            if (tooth_mode(l)) {
                tooth_on(l, e, ms);
                return;
            }
            /* sdLoggerMode is live: a tooth log that became an MLG log gives its buffer back once no write
               of the buffer's own entries is pending (a CSV row is a copy in buf) */
            if (l->tb && !(l->pend == 1 && l->wp != l->buf))
                tooth_release(l);
            if (!l->pend) {
                if (l->paused || ce_time_before(ms, l->next_ms))
                    return;
                l->next_ms = ms + period_ms(l);     /* sdCardLogFrequency */
                ce_mlg_rec_begin(&l->rec, l->counter++, now_us);
                l->n = 0;
                l->do_sync = !ce_time_before(ms, l->sync_ms);
                if (l->do_sync)
                    l->sync_ms = ms + 1000u;
                l->pend = 3;
            }
            r = rec_step(l, e);
            if (r == CE_FAT_BUSY)
                return;
            if (r != CE_FAT_OK) {
                set_state(l, e, fat_state(r));
                l->phase = LP_OFF;
                l->pend = 0;
                tooth_stop(l);
            }
            return;                     /* one record a call */
        case LP_STOP:
            if (l->pend) {
                r = rec_step(l, e);
                if (r == CE_FAT_BUSY)
                    return;
                l->pend = 0;            /* a failed record is dropped; the sync follows */
            }
            r = ce_fat_sync(&l->fat);
            if (r == CE_FAT_BUSY)
                return;
            tooth_stop(l);
            set_state(l, e, CE_LOG_OFF);
            l->phase = LP_OFF;
            return;
        default:
            return;
        }
    }
}

int ce_log_start(ce_log *l, ce_engine *e, ce_blk_rd rd, ce_blk_wr wr, void *ctx)
{
    l->counter = 0;
    l->next_ms = 0;
    l->sync_ms = 0;
    l->pend = 0;
    l->want_stop = 0;
    l->tb = 0;
    l->tl_on = 0;
    l->csv_hdr = 0;
    l->data_ms = 0;
    l->wp = l->buf;
    if (!e->cfg->sd_log || (l->have_opt && l->opt.mode == CE_SDM_NONE)) {
        l->phase = LP_OFF;
        set_state(l, e, CE_LOG_OFF);
        return 0;
    }
    l->rd = rd;
    l->wr = wr;
    l->ctx = ctx;
    l->phase = LP_MOUNT;
    /* up to the file being open and the header written; records wait for ce_log_poll */
    log_step(l, e, 0u, 0u, 1);
    return l->phase == LP_ON;
}

void ce_log_poll(ce_log *l, ce_engine *e, p_u32 ms, p_u32 now_us)
{
    if (l->phase != LP_OFF)
        log_step(l, e, ms, now_us, 0);
}

void ce_log_stop(ce_log *l, ce_engine *e)
{
    if (l->phase == LP_OFF)
        return;
    if (l->phase == LP_ON)
        l->phase = LP_STOP;
    else if (l->phase != LP_STOP)
        l->want_stop = 1;               /* the start is finished first */
    log_step(l, e, 0u, 0u, 1);
}

int ce_log_idle(const ce_log *l)
{
    return l->phase == LP_OFF;
}
