/* ce_tune.c - the one decoded tune, and the codec to and from the tuner's pages (universal C).
   See ce_tune.h for the rules this implements. */
#include <float.h>
#include <string.h>
#include "ce_tune.h"
#include "ce_bigbuf.h"
#include "p_util.h"

/* ---------------------------------------------------------------- field search */

typedef void (*field_cb)(void *st, int fi, const ce_field *f);

/* Call cb for every field of page pg that may overlap bytes [off, off+n): page 1 scans its
   fields, page 4 its; page 2 scans the fields of the areas whose byte range overlaps the window. */
static void scan_fields(int pg, size_t off, size_t n, field_cb cb, void *st)
{
    int i, a;

    if (pg == CE_PG_SET1) {
        for (i = 0; i < ce_cfg_nfields1; i++)
            cb(st, i, &ce_cfg_fields[i]);
        return;
    }
    if (pg == CE_PG_SECOND) {
        for (i = ce_cfg_nfields2; i < ce_cfg_nfields; i++)
            cb(st, i, &ce_cfg_fields[i]);
        return;
    }
    for (a = 0; a < CE_P2_NAREAS; a++) {
        if ((size_t)ce_p2_areas[a].off >= off + n || (size_t)(ce_p2_areas[a].off + ce_p2_areas[a].size) <= off)
            continue;
        for (i = ce_p2_areas[a].f_first; i < ce_p2_areas[a].f_end; i++)
            cb(st, i, &ce_cfg_fields[i]);
        for (i = ce_p2_areas[a].a_first; i < ce_p2_areas[a].a_end; i++)
            cb(st, i, &ce_cfg_fields[i]);
        for (i = ce_p2_areas[a].b_first; i < ce_p2_areas[a].b_end; i++)
            cb(st, i, &ce_cfg_fields[i]);
    }
}

/* the elements k0..k1 of f that overlap [off, off+n); 0 if none */
static int elems(const ce_field *f, size_t off, size_t n, int *k0, int *k1)
{
    size_t sz = (size_t)ce_ty_size(f->ty), fo = (size_t)f->offset, cnt = (size_t)ce_field_count(f);
    size_t a, b;

    if (off + n <= fo || off >= fo + cnt * sz)
        return 0;
    a = off > fo ? (off - fo) / sz : 0;
    b = (off + n - 1 - fo) / sz;
    if (b >= cnt)
        b = cnt - 1;
    *k0 = (int)a;
    *k1 = (int)b;
    return 1;
}

typedef struct {
    size_t pos;
    int fi, k;
} loc_st;

static void loc_cb(void *st, int fi, const ce_field *f)
{
    loc_st *l = (loc_st *)st;
    int k0, k1;

    if (l->fi < 0 && elems(f, l->pos, 1, &k0, &k1)) {
        l->fi = fi;
        l->k = k0;
    }
}

/* the field and element covering byte pos of page pg; -1 if no field does */
static int locate(int pg, size_t pos, int *k)
{
    loc_st l;

    l.pos = pos;
    l.fi = -1;
    l.k = 0;
    scan_fields(pg, pos, 1, loc_cb, &l);
    *k = l.k;
    return l.fi;
}

/* ---------------------------------------------------------------- the hold */

/* the range holding byte `off` of page pg, or -1 */
static int hold_at(const ce_tune_hold *h, int pg, unsigned off)
{
    int i;

    for (i = 0; i < h->nr; i++)
        if (h->r[i].pg == pg && off >= h->r[i].off && off < (unsigned)h->r[i].off + h->r[i].n)
            return i;
    return -1;
}

/* the held bytes [off, off+n) of page pg if one range holds all of them; 1 if so */
static int hold_get(const ce_tune_hold *h, int pg, unsigned off, unsigned n, unsigned char *out)
{
    int i = hold_at(h, pg, off);

    if (i < 0 || off + n > (unsigned)h->r[i].off + h->r[i].n)
        return 0;
    memcpy(out, h->b + h->r[i].at + (off - h->r[i].off), n);
    return 1;
}

/* Take bytes [off, off+n) out of the hold (they lie in one range). 0 if that would split a
   range and all slots are taken (nothing is changed then). */
static int hold_remove(ce_tune_hold *h, int pg, unsigned off, unsigned n)
{
    int i = hold_at(h, pg, off), j;
    unsigned pos, left;

    if (i < 0)
        return 1;
    left = off - h->r[i].off;
    if (left != 0u && off + n < (unsigned)h->r[i].off + h->r[i].n && h->nr >= CE_HOLD_RANGES)
        return 0;
    pos = (unsigned)h->r[i].at + left;
    memmove(h->b + pos, h->b + pos + n, (size_t)h->used - pos - n);
    h->used = (p_u16)(h->used - n);
    for (j = 0; j < h->nr; j++)
        if (j != i && h->r[j].at > h->r[i].at)
            h->r[j].at = (p_u16)(h->r[j].at - n);
    if (left == 0u && n == h->r[i].n) {
        for (j = i; j + 1 < h->nr; j++)
            h->r[j] = h->r[j + 1];
        h->nr--;
    } else if (left == 0u) {
        h->r[i].off = (p_u16)(h->r[i].off + n);
        h->r[i].n = (p_u16)(h->r[i].n - n);
    } else if (off + n == (unsigned)h->r[i].off + h->r[i].n) {
        h->r[i].n = (p_u16)left;
    } else {
        j = h->nr++;
        h->r[j].pg = h->r[i].pg;
        h->r[j].why = h->r[i].why;
        h->r[j].off = (p_u16)(off + n);
        h->r[j].n = (p_u16)((unsigned)h->r[i].off + h->r[i].n - (off + n));
        h->r[j].at = (p_u16)pos;
        h->r[i].n = (p_u16)left;
    }
    return 1;
}

/* Hold bytes [off, off+n) of page pg (not held yet): appended to the range before them when
   that is the last in b, else a new range. 0 if there is no room. */
static int hold_add(ce_tune_hold *h, int pg, unsigned off, unsigned n, const unsigned char *b, int why)
{
    int i, j;

    if ((unsigned)h->used + n > CE_HOLD_BYTES)
        return 0;
    for (i = 0; i < h->nr; i++)
        if (h->r[i].pg == pg && h->r[i].why == why && (unsigned)h->r[i].off + h->r[i].n == off &&
            (unsigned)h->r[i].at + h->r[i].n == h->used) {
            memcpy(h->b + h->used, b, n);
            h->used = (p_u16)(h->used + n);
            h->r[i].n = (p_u16)(h->r[i].n + n);
            return 1;
        }
    if (h->nr >= CE_HOLD_RANGES)
        return 0;
    j = h->nr++;
    h->r[j].pg = (p_u8)pg;
    h->r[j].why = (p_u8)why;
    h->r[j].off = (p_u16)off;
    h->r[j].n = (p_u16)n;
    h->r[j].at = h->used;
    memcpy(h->b + h->used, b, n);
    h->used = (p_u16)(h->used + n);
    return 1;
}

/* hold the element bytes (replacing what was held for them); 0 if there is no room */
static int hold_set(ce_tune_hold *h, int pg, unsigned off, unsigned n, const unsigned char *b, int why)
{
    int i = hold_at(h, pg, off);

    if (i >= 0 && h->r[i].why == why) {
        memcpy(h->b + h->r[i].at + (off - h->r[i].off), b, n);
        return 1;
    }
    if (!hold_remove(h, pg, off, n))
        return 0;
    return hold_add(h, pg, off, n, b, why);
}

static int hold_any(const ce_tune_hold *h, int why)
{
    int i;

    for (i = 0; i < h->nr; i++)
        if (h->r[i].why == why)
            return 1;
    return 0;
}

/* ---------------------------------------------------------------- init, read */

void ce_tune_init(ce_tune *t, ce_cfg *c)
{
    memset(t, 0, sizeof(*t));
    t->c = c;
}

typedef struct {
    const ce_tune *t;
    size_t off, n;
    unsigned char *out;
} read_st;

static void read_cb(void *st, int fi, const ce_field *f)
{
    read_st *r = (read_st *)st;
    unsigned char e[4];
    size_t sz = (size_t)ce_ty_size(f->ty), eo, b, p;
    int k, k0, k1;

    (void)fi;
    if (!elems(f, r->off, r->n, &k0, &k1))
        return;
    for (k = k0; k <= k1; k++) {
        ce_field_enc(r->t->c, f, k, e);
        eo = (size_t)f->offset + (size_t)k * sz;
        for (b = 0; b < sz; b++) {
            p = eo + b;
            if (p >= r->off && p < r->off + r->n) {
                if (f->ty == CE_T_BIT)               /* a byte of up to eight bits */
                    r->out[p - r->off] = (unsigned char)(r->out[p - r->off] | e[b]);
                else
                    r->out[p - r->off] = e[b];
            }
        }
    }
}

/* a page of the tune: the three that are fields of ce_cfg */
static int tune_page(int pg)
{
    return pg == CE_PG_SET1 || pg == CE_PG_SET2 || pg == CE_PG_SECOND;
}

/* the bytes ce_tune_read gives of a page: the TunerStudio page, and for page 4 the record's two
   revision stamps after it (the flash record is 4 bytes longer than the page TunerStudio has) */
static size_t read_len(int pg)
{
    return pg == CE_PG_SECOND ? (size_t)CE_P4_RECORD_SIZE : (size_t)ce_cfg_page_size(pg);
}

void ce_tune_read(const ce_tune *t, int pg, size_t off, unsigned char *out, size_t n)
{
    read_st r;
    const ce_tune_hold *h = &t->hold;
    size_t lo, hi;
    int i;

    memset(out, 0, n);
    if (!tune_page(pg) || off >= read_len(pg))
        return;
    if (n > read_len(pg) - off)
        n = read_len(pg) - off;
    r.t = t;
    r.off = off;
    r.n = n;
    r.out = out;
    scan_fields(pg, off, n, read_cb, &r);
    for (i = 0; i < h->nr; i++) {
        if (h->r[i].pg != pg)
            continue;
        lo = h->r[i].off > off ? h->r[i].off : off;
        hi = (size_t)h->r[i].off + h->r[i].n;
        if (hi > off + n)
            hi = off + n;
        if (lo < hi)
            memcpy(out + (lo - off), h->b + h->r[i].at + (lo - h->r[i].off), hi - lo);
    }
}

/* ---------------------------------------------------------------- write */

#define ELEM_REFUSED 2     /* no room to hold it */

/* One element of page pg: its stored bytes e (the whole element, already merged with what
   was there). r is f's limits, rs says f is a restart field. Returns CE_TUNE_APPLIED,
   CE_TUNE_HELD or ELEM_REFUSED. */
static int apply_elem(ce_tune *t, int pg, const ce_field *f, int k, const unsigned char *e,
                      const ce_range *r, int rs, p_u32 ms)
{
    ce_tune_hold *h = &t->hold;
    unsigned char cur[4];
    unsigned sz = (unsigned)ce_ty_size(f->ty), eo = (unsigned)f->offset + (unsigned)k * sz;
    int held = hold_at(h, pg, eo) >= 0, same;

    ce_field_enc(t->c, f, k, cur);
    same = memcmp(cur, e, sz) == 0;
    if (ce_field_bytes_outside(f, r, e)) {
        /* (I1): out of range is held, never stored */
        if (!hold_set(h, pg, eo, sz, e, CE_HOLD_RANGE)) {
            t->holds_full++;
            return ELEM_REFUSED;
        }
        t->bad = 1;
        t->dirty = 1;
        t->dirty_ms = ms;
        return CE_TUNE_HELD;
    }
    if (rs) {
        /* (I2): a restart field changes only when the engine has stopped (ce_tune_tick) */
        if (same) {
            if (held && !hold_remove(h, pg, eo, sz))
                return ELEM_REFUSED;
            if (held) {
                t->dirty = 1;
                t->dirty_ms = ms;
            }
            return CE_TUNE_APPLIED;
        }
        if (!hold_set(h, pg, eo, sz, e, CE_HOLD_RESTART)) {
            t->holds_full++;
            return ELEM_REFUSED;
        }
        t->dirty = 1;
        t->dirty_ms = ms;
        return CE_TUNE_HELD;
    }
    if (held) {
        if (!hold_remove(h, pg, eo, sz)) {
            t->holds_full++;
            return ELEM_REFUSED;
        }
        t->dirty = 1;               /* the tune may be good again */
        t->dirty_ms = ms;
    }
    if (!same) {
        ce_field_dec(t->c, f, k, e);
        t->live_ver++;
        t->dirty = 1;
        t->dirty_ms = ms;
    }
    return CE_TUNE_APPLIED;
}

typedef struct {
    ce_tune *t;
    int pg;
    size_t off, n;
    const unsigned char *in;
    p_u32 ms;
    int busy;
} write_st;

static void write_cb(void *st, int fi, const ce_field *f)
{
    write_st *w = (write_st *)st;
    ce_range r;
    unsigned char e[4];
    size_t sz = (size_t)ce_ty_size(f->ty), eo, b, p;
    int k, k0, k1, rs;

    if (w->busy || ce_field_readonly(fi) || !elems(f, w->off, w->n, &k0, &k1))
        return;
    ce_field_range(f, &r);
    rs = ce_field_restart(fi);
    for (k = k0; k <= k1; k++) {
        eo = (size_t)f->offset + (size_t)k * sz;
        /* what the element is now: held bytes, else the live value; then the bytes written */
        if (!hold_get(&w->t->hold, w->pg, (unsigned)eo, (unsigned)sz, e))
            ce_field_enc(w->t->c, f, k, e);
        for (b = 0; b < sz; b++) {
            p = eo + b;
            if (p >= w->off && p < w->off + w->n)
                e[b] = w->in[p - w->off];
        }
        if (f->ty == CE_T_BIT)                 /* the written byte holds other bits too: this one only */
            e[0] = (unsigned char)(e[0] & (1u << f->bit));
        if (apply_elem(w->t, w->pg, f, k, e, &r, rs, w->ms) == ELEM_REFUSED) {
            w->busy = 1;
            return;
        }
    }
}

int ce_tune_write(ce_tune *t, int pg, size_t off, const unsigned char *in, size_t n, p_u32 ms)
{
    write_st w;

    if (!tune_page(pg) || off >= (size_t)ce_cfg_page_size(pg))
        return CE_TS_OK;                 /* (page 4's revision stamps, past its page, are not writable) */
    if (n > (size_t)ce_cfg_page_size(pg) - off)
        n = (size_t)ce_cfg_page_size(pg) - off;
    w.t = t;
    w.pg = pg;
    w.off = off;
    w.n = n;
    w.in = in;
    w.ms = ms;
    w.busy = 0;
    scan_fields(pg, off, n, write_cb, &w);
    if (t->dirty)
        t->dirty_ms = ms;              /* an upload in progress: quiet is measured from its last write */
    return w.busy ? CE_TS_BUSY : CE_TS_OK;
}

/* ---------------------------------------------------------------- by name */

int ce_tune_find(const char *name)
{
    int i;

    for (i = 0; i < ce_cfg_nfields; i++)
        if (strcmp(ce_cfg_fields[i].name, name) == 0)
            return i;
    return -1;
}

/* limits and scale: value = raw * sm / 10^dd (ce_field_range scales sm to dd digits) */
static float scale_of(const ce_range *r)
{
    float d = 1.0f;
    int i;

    for (i = 0; i < r->dd; i++)
        d *= 10.0f;
    return (float)r->sm / d;
}

int ce_tune_get(const ce_tune *t, int field, int idx, float *v)
{
    const ce_field *f;
    ce_range r;

    if (field < 0 || field >= ce_cfg_nfields)
        return 0;
    f = &ce_cfg_fields[field];
    if (idx < 0 || idx >= ce_field_count(f))
        return 0;
    ce_field_range(f, &r);
    if (f->ty == CE_T_F32) {
        *v = ce_field_getf(t->c, f, idx);
        return 1;
    }
    if (!r.on)
        return 0;
    *v = (float)ce_field_get(t->c, f, idx) * scale_of(&r);
    return 1;
}

int ce_tune_set(ce_tune *t, int field, int idx, float v, p_u32 ms)
{
    const ce_field *f;
    ce_range r;
    unsigned char e[4];
    float x;
    p_s32 raw;
    int res;

    if (field < 0 || field >= ce_cfg_nfields)
        return CE_TUNE_REFUSED;
    f = &ce_cfg_fields[field];
    if (idx < 0 || idx >= ce_field_count(f) || ce_field_readonly(field))
        return CE_TUNE_REFUSED;
    ce_field_range(f, &r);
    if (f->ty == CE_T_F32) {
        /* a float is stored as it is; NaN and Inf are no value */
        if (!(v >= -FLT_MAX && v <= FLT_MAX))
            return CE_TUNE_REFUSED;
        p_store_u32le(e, ce_f32_to_bits(v));
        res = apply_elem(t, f->page, f, idx, e, &r, ce_field_restart(field), ms);
        return res == ELEM_REFUSED ? CE_TUNE_REFUSED : res;
    }
    if (!r.on)
        return CE_TUNE_REFUSED;
    x = v / scale_of(&r);
    if (!(x > -2000000000.0f && x < 2000000000.0f))      /* also refuses NaN */
        return CE_TUNE_REFUSED;
    raw = (p_s32)(x < 0.0f ? x - 0.5f : x + 0.5f);
    /* a count the stored type cannot hold is no value at all (it must not wrap into range) */
    switch (f->ty) {
    case CE_T_BIT: if (raw < 0 || raw > 1) return CE_TUNE_REFUSED; break;
    case CE_T_U08: if (raw < 0 || raw > 255) return CE_TUNE_REFUSED; break;
    case CE_T_S08: if (raw < -128 || raw > 127) return CE_TUNE_REFUSED; break;
    case CE_T_U16: if (raw < 0 || raw > 65535L) return CE_TUNE_REFUSED; break;
    case CE_T_S16: if (raw < -32768L || raw > 32767L) return CE_TUNE_REFUSED; break;
    default: if (raw < 0) return CE_TUNE_REFUSED; break;
    }
    ce_field_raw_bytes(f, raw, e);
    res = apply_elem(t, f->page, f, idx, e, &r, ce_field_restart(field), ms);
    return res == ELEM_REFUSED ? CE_TUNE_REFUSED : res;
}

/* ---------------------------------------------------------------- tick, burn */

/* swap the held restart elements with the live ones (a second call undoes it) */
static void swap_restart(ce_tune *t)
{
    ce_tune_hold *h = &t->hold;
    unsigned char cur[4];
    int i, fi, k;
    size_t p, sz;
    const ce_field *f;

    for (i = 0; i < h->nr; i++) {
        if (h->r[i].why != CE_HOLD_RESTART)
            continue;
        p = h->r[i].off;
        while (p < (size_t)h->r[i].off + h->r[i].n) {
            fi = locate(h->r[i].pg, p, &k);
            if (fi < 0) {
                p++;
                continue;
            }
            f = &ce_cfg_fields[fi];
            sz = (size_t)ce_ty_size(f->ty);
            if (p + sz > (size_t)h->r[i].off + h->r[i].n)
                break;
            ce_field_enc(t->c, f, k, cur);
            ce_field_dec(t->c, f, k, h->b + h->r[i].at + (p - h->r[i].off));
            memcpy(h->b + h->r[i].at + (p - h->r[i].off), cur, sz);
            p += sz;
        }
    }
}

static void drop_holds(ce_tune_hold *h, int why)
{
    int i;

    for (i = 0; i < h->nr;)
        if (h->r[i].why == why)
            (void)hold_remove(h, h->r[i].pg, h->r[i].off, h->r[i].n);
        else
            i++;
}

/* ce_cfg_check, with the big buffer for the trigger shape (ce_trigrf_check builds it there). With
   `steal` (the engine stopped: a tooth log or scope may be stopped for it) a holder that can
   be stopped lets go; the script editor never does, and then the answer may be
   ce_trigrf_busy: the check is repeated later. */
static const char *check(const ce_cfg *c, int steal)
{
    int held = ce_bigbuf_owner() == CE_BB_TRIGCHECK;
    const char *why;

    if (steal && !held)
        (void)ce_bigbuf_steal(CE_BB_TRIGCHECK);   /* NULL: ce_cfg_check tries to take it itself */
    why = ce_cfg_check(c);
    if (!held)
        ce_bigbuf_give(CE_BB_TRIGCHECK);
    return why;
}

int ce_tune_tick(ce_tune *t, p_u32 ms, int engine_stopped)
{
    int ret = CE_TUNE_IDLE;
    const char *why;

    if (t->dirty && ce_time_since(ms, t->dirty_ms) >= 2u) {
        t->dirty = 0;
        why = check(t->c, 0);
        if (why == ce_trigrf_busy) {       /* the big buffer is not free: ask again in 2 ms */
            t->dirty = 1;
            t->dirty_ms = ms;
        } else if (why == 0) {
            t->bad = hold_any(&t->hold, CE_HOLD_RANGE) ? 1 : 0;
            t->ok_ver++;
        } else {
            t->bad = 1;
        }
        /* after any edit that has settled, a restart hold gets another try */
        if (hold_any(&t->hold, CE_HOLD_RESTART))
            t->rs_try = 1;
        else
            t->rs_bad = t->rs_try = 0;
    }
    /* never in the middle of an upload (the quiet time above), and only with the engine stopped */
    if (engine_stopped && t->rs_try && !t->dirty && ce_time_since(ms, t->rs_ms) >= 2u) {
        t->rs_try = 0;
        if (hold_any(&t->hold, CE_HOLD_RESTART)) {
            swap_restart(t);
            why = check(t->c, 1);
            if (why == ce_trigrf_busy) {   /* the script editor holds the big buffer */
                swap_restart(t);           /* nothing changed: no ok_ver, no dirty, just ask again */
                t->rs_ms = ms;
                t->rs_try = 1;
            } else if (why == 0) {
                drop_holds(&t->hold, CE_HOLD_RESTART);
                t->rs_bad = 0;
                t->bad = hold_any(&t->hold, CE_HOLD_RANGE) ? 1 : 0;
                t->act_ver++;
                t->ok_ver++;
                t->live_ver++;
                ret = CE_TUNE_RESTART;
            } else {
                swap_restart(t);           /* back: the held values stay, the tune is bad */
                t->rs_bad = 1;
            }
        }
    }
    if (t->rs_bad)
        t->bad = 1;                        /* a held restart value that does not fit */
    return ret;
}

const char *ce_tune_burn_check(const ce_tune *t)
{
    if (hold_any(&t->hold, CE_HOLD_RANGE))
        return "a value is out of range";
    if (hold_any(&t->hold, CE_HOLD_RESTART))
        return "a restart setting waits for the engine to stop";
    return check(t->c, 1);                 /* burns happen with the engine stopped */
}

void ce_tune_replaced(ce_tune *t)
{
    t->hold.used = 0;
    t->hold.nr = 0;
    t->live_ver++;
    t->act_ver++;
    t->rs_try = t->rs_bad = 0;
    t->dirty = 1;
    t->dirty_ms = 0;
}

/* ---------------------------------------------------------------- load */

/* the revision a record carries, in the 16 bits at byte `at` (0 when the record is too short for it) */
static int rec_rev(const unsigned char *rec, size_t n, size_t at)
{
    return rec != 0 && n >= at + 2u ? (int)ce_rd16le(rec + at) : 0;
}

/* decode the fields of page pg from a stored record of n bytes (short: the rest is zero); the fields
   a later revision than `rev` added keep what the struct holds (the factory default) */
static void decode_record(ce_cfg *c, int pg, const unsigned char *rec, size_t n, int rev)
{
    p_u8 since[CE_SINCE_MAXF];
    int i, k, i0 = pg == CE_PG_SET1 ? 0 : (pg == CE_PG_SET2 ? ce_cfg_nfields1 : ce_cfg_nfields2);
    int i1 = pg == CE_PG_SET1 ? ce_cfg_nfields1 : (pg == CE_PG_SET2 ? ce_cfg_nfields2 : ce_cfg_nfields);
    unsigned char e[4];
    size_t sz, eo;
    const ce_field *f;

    if (rev < CE_TUNE_REV)
        (void)ce_since_fill(since);
    for (i = i0; i < i1; i++) {
        f = &ce_cfg_fields[i];
        if (rev < CE_TUNE_REV && since[i] > rev)
            continue;
        sz = (size_t)ce_ty_size(f->ty);
        for (k = 0; k < ce_field_count(f); k++) {
            eo = (size_t)f->offset + (size_t)k * sz;
            if (eo + sz <= n) {
                ce_field_dec(c, f, k, rec + eo);
            } else {
                memset(e, 0, sizeof(e));
                if (eo < n)
                    memcpy(e, rec + eo, n - eo);
                ce_field_dec(c, f, k, e);
            }
        }
    }
}

/* the stored page 1 into c (a tune saved before the layout was recorded reads layout 1) */
static void decode_p1(ce_cfg *c, const unsigned char *r1)
{
    decode_record(c, 0, r1, CE_PAGE_SIZE, rec_rev(r1, CE_PAGE_SIZE, CE_TUNE1_REV_OFF));
    if (c->tune_layout == 0u)
        c->tune_layout = 1u;
}

/* the factory tune for this board, with the year preset of a refused tune (0: none);
   returns 1 if the preset applied. Page 2 gets the defaults and the preset's changes. */
static int factory(ce_cfg *c, void (*board)(ce_cfg *), int year)
{
    ce_cfg_defaults(c);
    if (board)
        board(c);
    if (year >= 1 && year <= CE_NPRESETS && ce_cfg_preset(c, year)) {
        /* the preset keeps page 1's board settings but restarts page 2 from its defaults:
           the board's hook (pins, scaling: nothing about the car) goes on again */
        if (board)
            board(c);
        return 1;
    }
    return 0;
}

/* 0.1 C to whole degrees C, rounded half away from zero, clamped */
static p_s16 fan_whole(int tenths, int lo, int hi)
{
    int v = tenths >= 0 ? (tenths + 5) / 10 : -((-tenths + 5) / 10);

    return (p_s16)(v < lo ? lo : v > hi ? hi : v);
}

int ce_tune_load(ce_cfg *c, const ce_rec rec[CE_STORE_NPAGES], void (*board)(ce_cfg *))
{
    int flags = CE_LOAD_DEFAULTS, year = 0, p2 = 0;
    const unsigned char *r1 = rec[CE_PG_SET1].p, *r2 = rec[CE_PG_SET2].p, *r4 = rec[CE_PG_SECOND].p;
    size_t n2 = rec[CE_PG_SET2].n, n4 = rec[CE_PG_SECOND].n;
    int have1 = r1 != 0 && rec[CE_PG_SET1].n == (size_t)CE_PAGE_SIZE;
    int have2 = r2 != 0 && n2 > 0u && n2 <= (size_t)CE_PAGE2_SIZE;
    int have4 = r4 != 0 && n4 > 0u && n4 <= (size_t)CE_P4_RECORD_SIZE, p4 = 0;

    if (have1) {
        decode_p1(c, r1);
        year = c->year_preset;            /* its offset is the same in every layout */
        /* page 1 alone is judged with the factory page 2 beside it: the board's and,
           for the car page 1 names, the year preset's */
        (void)factory(c, board, year);
        decode_p1(c, r1);
        if (c->tune_layout == CE_CFG_LAYOUT && ce_cfg_check(c) == 0)
            flags = 0;
        else
            flags |= CE_LOAD_BAD;
    }
    if (flags != 0 && factory(c, board, year))
        flags |= CE_LOAD_PRESET;
    /* page 2 on its own: the stored one if it is this layout and the whole tune passes.
       When it is refused c gets back the page 2 it had (the factory's, with the year
       preset's changes), and page 1 is the stored one again if that was used. */
    if (have2) {
        decode_record(c, 1, r2, n2, rec_rev(r2, n2, CE_TUNE2_REV_OFF));
        if (c->tune2_layout == CE_CFG2_LAYOUT && ce_cfg_check(c) == 0) {
            p2 = 1;
        } else {
            flags |= CE_LOAD_P2_BAD;
            (void)factory(c, board, year);
            if (!(flags & CE_LOAD_DEFAULTS))
                decode_p1(c, r1);
        }
    }
    if (!p2)
        flags |= CE_LOAD_P2_DEFAULTS;
    /* retired page-1 byte wbo_idx (rev 19): the rusEFI wideband id is canWbo1_reId now. It is gated on the stored
       settings page alone: a page 2 of rev < 19 (or none) takes the id from the byte, and the byte stays in RAM,
       so a burn of page 1 alone keeps it and the next boot migrates again until a rev-19 page 2 is stored.
       A rev-19 page 2 holds the id itself and the byte is a gap. */
    if (p2 && rec_rev(r2, n2, CE_TUNE2_REV_OFF) >= 19)
        c->wbo_idx = 0;
    else if (!(flags & CE_LOAD_DEFAULTS) && c->wbo_idx != 0u)
        c->canWbo1_reId = c->wbo_idx;
    else
        c->wbo_idx = 0;
    /* retired page-1 fan thresholds fan_on, fan_off, fan2_on, fan2_off (0.1 C) became the page-2 whole-degree
       fanOnTemperature, fanOffTemperature, fan2OnTemperature, fan2OffTemperature (rev 21). Same rule as wbo_idx:
       gated on the stored settings page alone, so a page 2 of rev < 21 (or none) takes the stored page 1's values
       (rounded to whole degrees, kept in the field's limits) and the page-1 fields stay in RAM, which keeps them
       through a burn of page 1 alone until a rev-21 page 2 is stored. */
    if (!(p2 && rec_rev(r2, n2, CE_TUNE2_REV_OFF) >= 21) && !(flags & CE_LOAD_DEFAULTS)) {
        c->fanOnTemperature = fan_whole(c->fan_on, -40, 250);
        c->fanOffTemperature = fan_whole(c->fan_off, -40, 250);
        c->fan2OnTemperature = fan_whole(c->fan2_on, -40, 250);
        c->fan2OffTemperature = fan_whole(c->fan2_off, -40, 250);
    }
    /* page 4 last: its defaults copy the page 1 that is in c now (rusEFI's loadExtraPages runs after
       loadConfiguration, so a valid second-table record survives a refused page 1 and a refused
       settings page) */
    ce_p4_defaults(c);
    if (have4) {
        decode_record(c, CE_PG_SECOND, r4, n4, rec_rev(r4, n4, CE_TUNE4_REV_OFF));
        if (c->tune4_layout == CE_P4_LAYOUT && ce_cfg_check(c) == 0) {
            p4 = 1;
        } else {
            flags |= CE_LOAD_P4_BAD;
            ce_p4_defaults(c);
        }
    }
    if (!p4)
        flags |= CE_LOAD_P4_DEFAULTS;
    c->tune1_rev = CE_TUNE_REV;           /* what a burn writes: the revision of this firmware */
    c->tune2_rev = CE_TUNE_REV;
    c->tune4_rev = CE_TUNE_REV;
    c->tune4_layout = CE_P4_LAYOUT;
    return flags;
}

/* ---------------------------------------------------------------- flash source */

static size_t src_len(void *ctx, int id)
{
    ce_tune_src *s = (ce_tune_src *)ctx;

    if (id == CE_PG_SET1)
        return (size_t)CE_PAGE_SIZE;
    if (id == CE_PG_SET2)
        return ce_store_trim_src(&s->src, CE_PG_SET2, (size_t)CE_PAGE2_SIZE);
    if (id == CE_PG_SECOND)
        return (size_t)CE_P4_RECORD_SIZE;          /* whole: the revision stamps end it */
    if (id == CE_PG_LUA)
        return s->p3 != 0 ? ce_store_trim(s->p3, (size_t)CE_PAGE3_SIZE) : (s->empty3 ? 4u : 0u);
    return 0u;                                     /* the LTFT trims are not the tune's (the firmware saves them) */
}

static void src_read(void *ctx, int id, size_t off, unsigned char *buf, size_t n)
{
    ce_tune_src *s = (ce_tune_src *)ctx;

    if (id == CE_PG_SET1 || id == CE_PG_SET2 || id == CE_PG_SECOND)
        ce_tune_read(s->t, id, off, buf, n);
    else if (id == CE_PG_LUA && s->p3 != 0)
        memcpy(buf, s->p3 + off, n);
    else
        memset(buf, 0, n);
}

void ce_tune_src_init(ce_tune_src *s, const ce_tune *t, const unsigned char *p3)
{
    s->t = t;
    s->p3 = p3;
    s->empty3 = 0;
    s->src.ctx = s;
    s->src.len = src_len;
    s->src.read = src_read;
}
