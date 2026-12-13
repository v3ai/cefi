/* ce_stim.c - trigger patterns and their playback; see ce_stim.h. Universal C. */
#include <string.h>
#include "ce_stim.h"
#include "p_util.h"

/* ---- pattern geometry (the engine tests' simulator plays these) -------------- */

static void add(ce_stim_pat *p, p_s32 ang, int ch, int lvl)
{
    p->e[p->n].ang = ang;
    p->e[p->n].ch = ch;
    p->e[p->n].lvl = lvl;
    p->n++;
}

static void sort_pat(ce_stim_pat *p)
{
    int i, j;

    for (i = 1; i < p->n; i++) {
        ce_stim_edge x = p->e[i];
        j = i;
        while (j > 0 && p->e[j - 1].ang > x.ang) {
            p->e[j] = p->e[j - 1];
            j--;
        }
        p->e[j] = x;
    }
}

void ce_stim_pat_na(ce_stim_pat *p)
{
    static const ce_stim_edge na[12] = {
        {   865L, 0, 0 }, { 11845L, 0, 1 }, { 18882L, 0, 0 }, { 28304L, 1, 1 },
        { 29888L, 0, 1 }, { 36890L, 0, 0 }, { 42600L, 1, 0 }, { 47896L, 0, 1 },
        { 54864L, 0, 0 }, { 64290L, 1, 1 }, { 65864L, 0, 1 }, { 71482L, 1, 0 }
    };
    int i;

    for (i = 0; i < 12; i++)
        p->e[i] = na[i];
    p->n = 12;
}

void ce_stim_pat_nb(ce_stim_pat *p, p_s32 cam_sync, p_s32 vvt)
{
    static const p_s32 teeth[8] = { 10000L, 17000L, 28000L, 35000L, 46000L, 53000L, 64000L, 71000L };
    p_s32 cam[3];
    int i;

    p->n = 0;
    for (i = 0; i < 8; i++) {
        add(p, teeth[i] - 400, 0, 0);
        add(p, teeth[i], 0, 1);
    }
    cam[0] = cam_sync - 3800 + vvt;
    cam[1] = cam_sync + vvt;
    cam[2] = cam_sync + CE_REV + vvt;
    for (i = 0; i < 3; i++) {
        add(p, ce_wrap(cam[i], CE_CYCLE), 1, 1);
        add(p, ce_wrap(cam[i] + 2000, CE_CYCLE), 1, 0);
    }
    sort_pat(p);
}

int ce_stim_pat_wheel(ce_stim_pat *p, int n, int m, int on_cam, p_s32 off, p_s32 cam, p_s32 vvt)
{
    p_s32 turn = on_cam ? CE_CYCLE : CE_REV, a;
    int k, r;

    p->n = 0;
    if (n < 3 || n > 200 || m < 1 || m > n - 2)
        return -1;
    if ((on_cam ? 1 : 2) * (n - m) * 2 + (cam >= 0 ? 2 : 0) > CE_STIM_MAXEDGE)
        return -1;
    for (r = 0; r < (on_cam ? 1 : 2); r++)
        for (k = 0; k < n - m; k++) {
            a = off + (p_s32)k * turn / (p_s32)n + (p_s32)r * CE_REV;
            add(p, ce_wrap(a, CE_CYCLE), 0, 1);
            add(p, ce_wrap(a + turn / (p_s32)n / 2, CE_CYCLE), 0, 0);
        }
    if (cam >= 0) {
        add(p, ce_wrap(cam + vvt, CE_CYCLE), 1, 1);
        add(p, ce_wrap(cam + vvt + 2000, CE_CYCLE), 1, 0);
    }
    sort_pat(p);
    return 0;
}

/* ---- player ------------------------------------------------------------------ */

void ce_stim_init(ce_stim *s, p_u32 clk)
{
    memset(s, 0, sizeof(*s));
    s->clk = clk;
    s->kind = CE_STIM_WHEEL;
    s->wn = 36;
    s->wm = 1;
    s->w_cam = -1;
    s->rpm10 = 6000u;
    p_strlcpy(s->name, "36-1", sizeof(s->name));
}

static int build(ce_stim *s)
{
    int r = 0;

    if (s->kind == CE_STIM_NA)
        ce_stim_pat_na(&s->pat);
    else if (s->kind == CE_STIM_NB)
        ce_stim_pat_nb(&s->pat, CE_STIM_NB_CAM, s->vvt);
    else
        r = ce_stim_pat_wheel(&s->pat, s->wn, s->wm, s->w_on_cam, s->w_off, s->w_cam, s->vvt);
    s->pending = 0;
    return r;
}

int ce_stim_start(ce_stim *s, p_u32 now)
{
    int i;

    s->run = 0;
    if (build(s) != 0 || s->pat.n == 0)
        return -1;
    /* before the first edge each pin sits at the level its last edge leaves */
    s->level[0] = s->level[1] = 0;
    for (i = 0; i < s->pat.n; i++)
        s->level[s->pat.e[i].ch] = s->pat.e[i].lvl;
    s->pi = 0;
    s->rem = 0;
    s->ramp_el = 0;
    s->t_next = now + s->clk / 100u;
    s->run = 1;
    return 0;
}

void ce_stim_stop(ce_stim *s)
{
    s->run = 0;
}

/* rpm x 10 at the point of the ramp reached */
static p_u32 ramp_rpm(const ce_stim *s)
{
    p_u64 f;

    if (s->ramp_el >= s->ramp_len)
        return s->ramp_to10;
    if (s->ramp_to10 >= s->ramp_from10) {
        f = (p_u64)(s->ramp_to10 - s->ramp_from10) * s->ramp_el / s->ramp_len;
        return s->ramp_from10 + (p_u32)f;
    }
    f = (p_u64)(s->ramp_from10 - s->ramp_to10) * s->ramp_el / s->ramp_len;
    return s->ramp_from10 - (p_u32)f;
}

void ce_stim_step(ce_stim *s, int *ch, int *lvl)
{
    const ce_stim_edge *e = &s->pat.e[s->pi];
    p_s32 dang, ang = e->ang;                    /* build() below rewrites pat */
    p_u32 rpm10 = s->rpm10;
    p_u64 num, den, dt;
    int j = s->pi + 1;

    *ch = e->ch;
    *lvl = e->lvl;
    s->level[e->ch] = e->lvl;
    if (j >= s->pat.n) {
        j = 0;
        if (s->pending && build(s) != 0) {      /* the new pattern is unusable: stop */
            s->run = 0;
            return;
        }
        dang = s->pat.e[0].ang + CE_CYCLE - ang;
    } else {
        dang = s->pat.e[j].ang - ang;
    }
    if (s->ramp_len != 0) {
        s->rpm10 = ramp_rpm(s);
        if (s->ramp_el >= s->ramp_len)
            s->ramp_len = 0;
    }
    /* the remainder is in parts of the old rpm's denominator: at a new rpm, drop it
       (under one tick) rather than add it as up to den_old / den_new ticks */
    if (s->rpm10 != rpm10)
        s->rem = 0;
    /* dang / 72000 of a cycle of clk * 1200 / rpm10 ticks, as an exact fraction; the
       part of a tick left over is carried to the next edge */
    den = (p_u64)CE_CYCLE * (p_u64)s->rpm10;
    num = (p_u64)dang * (p_u64)s->clk * 1200u + s->rem;
    dt = num / den;
    s->rem = num % den;
    s->t_next += (p_u32)dt;
    s->ramp_el += dt;
    s->pi = j;
}

/* ---- text protocol ------------------------------------------------------------ */

static const char *skip(const char *p)
{
    while (*p == ' ' || *p == '\t')
        p++;
    return p;
}

static int is_end(const char *p)
{
    return *skip(p) == 0;
}

/* [-]digits[.digits] scaled by 10^dec (extra fraction digits are dropped); returns the
   end of the number, 0 if there is none */
static const char *num(const char *p, int dec, p_s32 *out)
{
    p_s32 v = 0, sc = 1;
    int neg = 0, nd = 0, i;

    p = skip(p);
    if (*p == '-') {
        neg = 1;
        p++;
    }
    for (i = 0; i < dec; i++)
        sc *= 10;
    for (; *p >= '0' && *p <= '9'; p++, nd++) {
        if (v > 100000L)
            return 0;
        v = v * 10 + (*p - '0');
    }
    v *= sc;
    if (*p == '.') {
        for (p++; *p >= '0' && *p <= '9'; p++, nd++) {
            sc /= 10;
            v += (*p - '0') * sc;
        }
    }
    if (nd == 0)
        return 0;
    *out = neg ? -v : v;
    return p;
}

static char *put_str(char *d, const char *e, const char *s)
{
    while (*s && d < e)
        *d++ = *s++;
    return d;
}

/* v / 10^dec, the fraction only if it is not zero */
static char *put_fix(char *d, const char *e, p_s32 v, int dec)
{
    char t[P_INT_DEC_BUF + 2];
    p_u32 u, sc = 1u, w, fr;
    int n = 0, i;

    if (v < 0) {
        d = put_str(d, e, "-");
        u = (p_u32)(-v);
    } else {
        u = (p_u32)v;
    }
    for (i = 0; i < dec; i++)
        sc *= 10u;
    w = u / sc;
    fr = u % sc;
    do {
        t[n++] = (char)('0' + (int)(w % 10u));
        w /= 10u;
    } while (w);
    while (n && d < e)
        *d++ = t[--n];
    if (fr) {
        d = put_str(d, e, ".");
        while (fr && d < e) {
            sc /= 10u;
            *d++ = (char)('0' + (int)(fr / sc));
            fr %= sc;
        }
    }
    return d;
}

/* "na", "nb", "N-M", "N-M cam off" or "N-Mc off" */
static const char *cmd_pattern(ce_stim *s, const char *p)
{
    const char *q;
    p_s32 n = 0, m = 0, cam = -1, off = 0;
    int on_cam = 0, kind, i;
    char name[sizeof(s->name)] = { 0 };

    p = skip(p);
    for (i = 0; p[i] && p[i] != ' ' && p[i] != '\t'; i++)
        ;
    if (i == 0 || i >= (int)sizeof(name))
        return "err pattern";
    memcpy(name, p, (size_t)i);
    q = p + i;
    if (strcmp(name, "na") == 0) {
        kind = CE_STIM_NA;
    } else if (strcmp(name, "nb") == 0) {
        kind = CE_STIM_NB;
    } else {
        kind = CE_STIM_WHEEL;
        p = num(p, 0, &n);
        if (!p || *p != '-')
            return "err pattern";
        p = num(p + 1, 0, &m);
        if (!p)
            return "err pattern";
        if (*p == 'c') {
            on_cam = 1;
            p++;
        }
        if (p != q)
            return "err pattern";
        if (n < 3 || n > 200 || m < 1 || m > n - 2)
            return "err wheel";
        if (!is_end(q) && !on_cam) {
            q = num(q, 2, &cam);
            if (!q || cam < 0 || cam >= CE_CYCLE)
                return "err cam";
        }
        if (!is_end(q)) {
            q = num(q, 2, &off);
            if (!q || off <= -CE_CYCLE || off >= CE_CYCLE)
                return "err off";
        }
    }
    if (!is_end(q))
        return "err pattern";
    if (kind == CE_STIM_WHEEL) {
        ce_stim_pat t;

        if (ce_stim_pat_wheel(&t, (int)n, (int)m, on_cam, off, cam, 0) != 0)
            return "err wheel";
        s->wn = (int)n;
        s->wm = (int)m;
    }
    s->kind = kind;
    s->w_on_cam = on_cam;
    s->w_cam = cam;
    s->w_off = off;
    memcpy(s->name, name, sizeof(s->name));
    s->pending = s->run;                /* a running player switches at its next cycle */
    return "ok";
}

static const char *command(ce_stim *s, const char *l, char *reply, size_t cap, p_u32 now)
{
    p_s32 a, b, c;
    const char *q;
    char *d = reply;
    const char *e = reply + cap - 1;

    l = skip(l);
    switch (*l) {
    case 'p':
        return cmd_pattern(s, l + 1);
    case 'r':
        q = num(l + 1, 1, &a);
        if (!q || !is_end(q) || a < CE_STIM_RPM_MIN10 || a > CE_STIM_RPM_MAX10)
            return "err rpm";
        s->rpm10 = (p_u32)a;
        s->rem = 0;                     /* in parts of the old rpm's cycle: see ce_stim_step */
        s->ramp_len = 0;
        return "ok";
    case 'n':
        q = num(l + 1, 2, &a);
        if (!q || !is_end(q) || a < -36000L || a > 36000L)
            return "err phase";
        s->vvt = a;
        s->pending = s->run;
        return "ok";
    case 'g':
        if (!is_end(l + 1))
            return "err cmd";
        return ce_stim_start(s, now) == 0 ? "ok" : "err pattern";
    case 's':
        if (!is_end(l + 1))
            return "err cmd";
        ce_stim_stop(s);
        return "ok";
    case 'a':
        q = num(l + 1, 1, &a);
        if (q)
            q = num(q, 1, &b);
        if (q)
            q = num(q, 0, &c);
        if (!q || !is_end(q) || a < CE_STIM_RPM_MIN10 || a > CE_STIM_RPM_MAX10 ||
            b < CE_STIM_RPM_MIN10 || b > CE_STIM_RPM_MAX10 || c < 1 || c > 3600)
            return "err ramp";
        s->ramp_from10 = (p_u32)a;
        s->ramp_to10 = (p_u32)b;
        s->rpm10 = (p_u32)a;
        s->rem = 0;
        s->ramp_len = (p_u64)c * (p_u64)s->clk;
        s->ramp_el = 0;
        return "ok";
    case '?':
        d = put_str(d, e, "p ");
        d = put_str(d, e, s->name);
        d = put_str(d, e, " r ");
        d = put_fix(d, e, (p_s32)s->rpm10, 1);
        d = put_str(d, e, " n ");
        d = put_fix(d, e, s->vvt, 2);
        d = put_str(d, e, s->run ? " run" : " stop");
        *d = 0;
        return reply;
    default:
        return "err cmd";
    }
}

int ce_stim_putc(ce_stim *s, int c, char *reply, size_t cap, p_u32 now)
{
    const char *r;

    if (c == 0)
        return 0;                                    /* would end the line early */
    if (c != '\n' && c != '\r') {
        if (s->nline < (int)sizeof(s->line) - 1)
            s->line[s->nline++] = (char)(c & 0x7F);   /* ASCII protocol: a byte of 128..255 would make (char) implementation-defined */
        else
            s->nline = (int)sizeof(s->line);        /* too long: refused at the newline */
        return 0;
    }
    if (s->nline == 0)
        return 0;
    if (s->nline >= (int)sizeof(s->line)) {
        s->nline = 0;
        p_strlcpy(reply, "err long", cap);
        return 1;
    }
    s->line[s->nline] = 0;
    s->nline = 0;
    r = command(s, s->line, reply, cap, now);
    if (r != reply)
        p_strlcpy(reply, r, cap);
    return 1;
}
