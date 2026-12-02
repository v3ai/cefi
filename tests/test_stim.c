/* test_stim.c - the trigger patterns shared by the simulator and the stim firmware:
 * edge counts and angles, the player's edge times, and the text protocol. */
#include <string.h>
#include "t.h"
#include "ce_stim.h"

static int count_ch(const ce_stim_pat *p, int ch)
{
    int i, n = 0;

    for (i = 0; i < p->n; i++)
        n += p->e[i].ch == ch;
    return n;
}

/* index of the n-th edge (from 0) of a channel, -1 if there is none */
static int nth(const ce_stim_pat *p, int ch, int n)
{
    int i;

    for (i = 0; i < p->n; i++)
        if (p->e[i].ch == ch && n-- == 0)
            return i;
    return -1;
}

/* sorted, inside the cycle, and each channel alternates high and low */
static void check_shape(const ce_stim_pat *p)
{
    int i, ch, last[2];

    last[0] = last[1] = -1;
    for (i = 0; i < p->n; i++) {
        CHECK(p->e[i].ang >= 0 && p->e[i].ang < CE_CYCLE);
        if (i)
            CHECK(p->e[i].ang >= p->e[i - 1].ang);
        ch = p->e[i].ch;
        if (last[ch] >= 0)
            CHECK(p->e[i].lvl != last[ch]);
        last[ch] = p->e[i].lvl;
    }
}

static void test_patterns(void)
{
    static const p_s32 want[3] = { 5200L + 1500L, 9000L + 1500L, 45000L + 1500L };
    ce_stim_pat p, q;
    int i, n;

    ce_stim_pat_na(&p);
    EQ(p.n, 12);
    EQ(count_ch(&p, 0), 8);
    EQ(count_ch(&p, 1), 4);
    EQ(p.e[0].ang, 865);
    EQ(p.e[11].ang, 71482);
    check_shape(&p);

    ce_stim_pat_nb(&p, 9000, 0);
    EQ(p.n, 22);
    EQ(count_ch(&p, 0), 16);
    EQ(count_ch(&p, 1), 6);
    check_shape(&p);
    /* the first crank tooth: low 4 deg, high at 100 deg */
    i = nth(&p, 0, 0);
    EQ(p.e[i].ang, 9600);
    EQ(p.e[i].lvl, 0);
    EQ(p.e[i + 1].ang, 10000);
    EQ(p.e[i + 1].lvl, 1);
    /* cam rising edges at 52 deg, 90 deg and 450 deg, 20 deg wide; vvt +15 deg */
    ce_stim_pat_nb(&q, 9000, 1500);
    EQ(q.n, 22);
    check_shape(&q);
    for (i = 0, n = 0; i < q.n; i++)
        if (q.e[i].ch == 1 && q.e[i].lvl == 1)
            EQ(q.e[i].ang, want[n++]);
    EQ(n, 3);

    /* 36-1 on the crank: 35 teeth per turn, 2 turns, 10 deg apart, 5 deg high */
    EQ(ce_stim_pat_wheel(&p, 36, 1, 0, 0, -1, 0), 0);
    EQ(p.n, 140);
    EQ(count_ch(&p, 1), 0);
    check_shape(&p);
    EQ(p.e[0].ang, 0);
    EQ(p.e[1].ang, 500);
    EQ(p.e[2].ang, 1000);
    EQ(p.e[68].ang, 34000);
    EQ(p.e[69].ang, 34500);
    EQ(p.e[70].ang, 36000);             /* the gap: tooth 35 is missing */

    /* with a cam tooth at 100 deg, 20 deg late, and tooth 0 80 deg BTDC */
    EQ(ce_stim_pat_wheel(&p, 36, 1, 0, -8000, 10000, 2000), 0);
    EQ(p.n, 142);
    EQ(count_ch(&p, 1), 2);
    for (i = 0; i < p.n; i++)
        if (p.e[i].ch == 1)
            EQ(p.e[i].ang, p.e[i].lvl ? 12000 : 14000);
    check_shape(&p);
    EQ(p.e[0].ang, 0);

    /* 60-2 */
    EQ(ce_stim_pat_wheel(&p, 60, 2, 0, 0, -1, 0), 0);
    EQ(p.n, 4 * 58);
    /* on the cam: one 720-degree turn, 20 deg pitch, 10 deg high */
    EQ(ce_stim_pat_wheel(&p, 36, 1, 1, 0, -1, 0), 0);
    EQ(p.n, 70);
    EQ(p.e[1].ang, 1000);
    EQ(p.e[2].ang, 2000);
    check_shape(&p);
    /* 4-1, the smallest */
    EQ(ce_stim_pat_wheel(&p, 4, 1, 0, 0, 20000, 0), 0);
    EQ(p.n, 14);

    /* unusable wheels */
    EQ(ce_stim_pat_wheel(&p, 2, 1, 0, 0, -1, 0), -1);
    EQ(ce_stim_pat_wheel(&p, 36, 0, 0, 0, -1, 0), -1);
    EQ(ce_stim_pat_wheel(&p, 36, 35, 0, 0, -1, 0), -1);
    EQ(ce_stim_pat_wheel(&p, 201, 1, 0, 0, -1, 0), -1);
    EQ(ce_stim_pat_wheel(&p, 200, 1, 0, 0, -1, 0), -1);     /* 796 edges: too many */
}

/* run the player for `cycles` cycles at a constant rate: every edge must come at
   angle * cycle / 720 from the first, to a tick, with no drift */
static void check_timing(ce_stim *s, p_u32 clk, p_u32 rpm10, int cycles, p_u32 t0)
{
    ce_stim_pat want;
    int k, i, ch, lvl;
    p_u32 base = t0 + clk / 100u;
    p_u64 cyc_num = (p_u64)clk * 1200u;     /* ticks per cycle = this / rpm10 */

    EQ(ce_stim_start(s, t0), 0);
    want = s->pat;
    for (k = 0; k < cycles; k++)
        for (i = 0; i < want.n; i++) {
            p_u64 a = (p_u64)(want.e[i].ang - want.e[0].ang) + (p_u64)k * (p_u64)CE_CYCLE;
            p_u32 exp = base + (p_u32)(a * cyc_num / ((p_u64)CE_CYCLE * rpm10));
            p_u32 d = s->t_next - exp;

            if (d > 0x80000000UL)
                d = 0u - d;
            if (d > 1u) {
                CHECK(d <= 1u);
                return;
            }
            ce_stim_step(s, &ch, &lvl);
            EQ(ch, want.e[i].ch);
            EQ(lvl, want.e[i].lvl);
        }
    CHECK(s->run);
}

static void test_player(void)
{
    ce_stim s;
    char r[48];
    int ch, lvl, i, n;
    p_s32 a0;
    p_u32 t0, d;

    /* 36-1 at 6000 rpm on an 84 MHz timer; the timer wraps during the run */
    ce_stim_init(&s, 84000000UL);
    s.rpm10 = 60000u;
    check_timing(&s, 84000000UL, 60000u, 200, 0xFFF00000UL);
    /* a rate that does not divide the clock: 1234.5 rpm on a 1 MHz timer */
    ce_stim_init(&s, 1000000UL);
    s.rpm10 = 12345u;
    check_timing(&s, 1000000UL, 12345u, 500, 12345u);
    /* NA at 10 rpm and 20000 rpm */
    ce_stim_init(&s, 84000000UL);
    s.kind = CE_STIM_NA;
    s.rpm10 = 100u;
    check_timing(&s, 84000000UL, 100u, 3, 0u);
    s.rpm10 = 200000u;
    check_timing(&s, 84000000UL, 200000u, 2000, 5u);
    /* NB */
    ce_stim_init(&s, 84000000UL);
    s.kind = CE_STIM_NB;
    s.rpm10 = 8500u;
    check_timing(&s, 84000000UL, 8500u, 50, 0u);

    /* pins before the first edge hold what the last edge leaves */
    ce_stim_init(&s, 1000000UL);
    s.kind = CE_STIM_NA;
    EQ(ce_stim_start(&s, 0), 0);
    EQ(s.level[0], 1);
    EQ(s.level[1], 0);
    ce_stim_stop(&s);
    EQ(s.run, 0);

    /* a pattern change while running waits for the cycle end, and the new pattern's
       first edge comes where it belongs in the next cycle (600 rpm: 200000 us a cycle) */
    ce_stim_init(&s, 1000000UL);
    EQ(ce_stim_start(&s, 0), 0);
    n = s.pat.n;
    a0 = s.pat.e[0].ang;
    t0 = s.t_next;
    ce_stim_putc(&s, 'p', r, sizeof(r), 0);
    ce_stim_putc(&s, ' ', r, sizeof(r), 0);
    ce_stim_putc(&s, 'n', r, sizeof(r), 0);
    ce_stim_putc(&s, 'b', r, sizeof(r), 0);
    EQ(ce_stim_putc(&s, '\n', r, sizeof(r), 0), 1);
    EQ(strcmp(r, "ok"), 0);
    for (i = 0; i < n - 1; i++)
        ce_stim_step(&s, &ch, &lvl);
    EQ(s.pat.n, n);
    ce_stim_step(&s, &ch, &lvl);
    EQ(s.pat.n, 22);
    EQ(s.pi, 0);
    d = s.t_next - (t0 + (p_u32)((p_u64)(s.pat.e[0].ang - a0 + CE_CYCLE) * 200000u / CE_CYCLE));
    CHECK(d + 1u <= 2u);                    /* within a tick either way */

    /* and to a longer pattern (NB -> 36-1), where the old last edge's slot is
       overwritten by the rebuild: the wrap gap must use the old edge's angle */
    ce_stim_init(&s, 1000000UL);
    s.kind = CE_STIM_NB;
    EQ(ce_stim_start(&s, 0), 0);
    n = s.pat.n;
    a0 = s.pat.e[0].ang;
    t0 = s.t_next;
    for (i = 0; i < 6; i++)
        ce_stim_putc(&s, "p 36-1"[i], r, sizeof(r), 0);
    EQ(ce_stim_putc(&s, '\n', r, sizeof(r), 0), 1);
    EQ(strcmp(r, "ok"), 0);
    for (i = 0; i < n; i++)
        ce_stim_step(&s, &ch, &lvl);
    CHECK(s.pat.n > n);
    EQ(s.pi, 0);
    d = s.t_next - (t0 + (p_u32)((p_u64)(s.pat.e[0].ang - a0 + CE_CYCLE) * 200000u / CE_CYCLE));
    CHECK(d + 1u <= 2u);
}

/* send a line, return the reply ("" if none) */
static const char *cmd(ce_stim *s, const char *line, p_u32 now)
{
    static char r[64];
    const char *c;

    r[0] = 0;
    for (c = line; *c; c++)
        if (ce_stim_putc(s, *c, r, sizeof(r), now))
            return "early reply";
    return ce_stim_putc(s, '\n', r, sizeof(r), now) ? r : "";
}

#define SAYS(s, line, want) CHECK(strcmp(cmd((s), (line), 0), (want)) == 0)

static void test_protocol(void)
{
    ce_stim s;
    ce_stim_pat want;
    char big[80];
    int i, n, ch, lvl;

    ce_stim_init(&s, 1000000UL);
    SAYS(&s, "?", "p 36-1 r 600 n 0 stop");
    SAYS(&s, "p na", "ok");
    SAYS(&s, "r 850.5", "ok");
    SAYS(&s, "n -12.5", "ok");
    SAYS(&s, "?", "p na r 850.5 n -12.5 stop");
    SAYS(&s, "n 0", "ok");
    SAYS(&s, "p nb", "ok");
    SAYS(&s, "p 60-2 100", "ok");
    SAYS(&s, "?", "p 60-2 r 850.5 n 0 stop");
    EQ(s.kind, CE_STIM_WHEEL);
    EQ(s.wn, 60);
    EQ(s.wm, 2);
    EQ(s.w_cam, 10000);
    SAYS(&s, "p 36-1 90 -80", "ok");
    EQ(s.w_cam, 9000);
    EQ(s.w_off, -8000);
    SAYS(&s, "p 36-1c", "ok");
    EQ(s.w_on_cam, 1);
    SAYS(&s, "p 36-1c 5", "ok");
    EQ(s.w_off, 500);
    SAYS(&s, "p 36-1", "ok");
    EQ(s.w_cam, -1);
    EQ(s.w_off, 0);
    EQ(s.w_on_cam, 0);
    SAYS(&s, "  r   2000  ", "ok");
    SAYS(&s, "r 10", "ok");
    SAYS(&s, "r 20000", "ok");
    SAYS(&s, "r 2000", "ok");

    /* refused */
    SAYS(&s, "r 9.9", "err rpm");
    SAYS(&s, "r 20000.1", "err rpm");
    SAYS(&s, "r", "err rpm");
    SAYS(&s, "r abc", "err rpm");
    SAYS(&s, "r 100 200", "err rpm");
    SAYS(&s, "n 361", "err phase");
    SAYS(&s, "p 5-5", "err wheel");
    SAYS(&s, "p 2-1", "err wheel");
    SAYS(&s, "p 36-0", "err wheel");
    SAYS(&s, "p 200-1", "err wheel");
    SAYS(&s, "p 36", "err pattern");
    SAYS(&s, "p", "err pattern");
    SAYS(&s, "p xyz", "err pattern");
    SAYS(&s, "p na extra", "err pattern");
    SAYS(&s, "p 36-1 800", "err cam");
    SAYS(&s, "p 36-1 100 200 300", "err pattern");
    SAYS(&s, "p 36-1x", "err pattern");
    SAYS(&s, "a 100 200", "err ramp");
    SAYS(&s, "a 1000 3000 0", "err ramp");
    SAYS(&s, "a 1000 3000 3601", "err ramp");
    SAYS(&s, "a 5 3000 10", "err ramp");
    SAYS(&s, "g now", "err cmd");
    SAYS(&s, "x", "err cmd");
    for (i = 0; i < 79; i++)
        big[i] = 'a';
    big[79] = 0;
    SAYS(&s, big, "err long");
    SAYS(&s, "?", "p 36-1 r 2000 n 0 stop");      /* the refusals changed nothing */
    /* a blank line and CR LF give no reply */
    EQ(ce_stim_putc(&s, '\r', big, sizeof(big), 0), 0);
    EQ(ce_stim_putc(&s, '\n', big, sizeof(big), 0), 0);

    /* go and stop */
    SAYS(&s, "p 36-1 100", "ok");
    CHECK(strcmp(cmd(&s, "g", 1000u), "ok") == 0);
    EQ(s.run, 1);
    EQ(s.t_next, 1000u + 10000u);
    ce_stim_step(&s, &ch, &lvl);
    SAYS(&s, "?", "p 36-1 r 2000 n 0 run");
    SAYS(&s, "s", "ok");
    EQ(s.run, 0);

    /* the phase offset moves the cam edges at the next cycle start */
    SAYS(&s, "g", "ok");
    SAYS(&s, "n 12.5", "ok");
    n = s.pat.n;
    EQ(ce_stim_pat_wheel(&want, 36, 1, 0, 0, 10000, 1250), 0);
    EQ(want.n, n);
    for (i = 0; i < n; i++)
        ce_stim_step(&s, &ch, &lvl);
    EQ(s.pat.n, n);
    for (i = 0; i < n; i++) {
        EQ(s.pat.e[i].ang, want.e[i].ang);
        EQ(s.pat.e[i].ch, want.e[i].ch);
    }

    /* a pattern that cannot be built does not start */
    ce_stim_init(&s, 1000000UL);
    s.wn = 2;
    SAYS(&s, "g", "err pattern");
    EQ(s.run, 0);
}

/* an rpm change mid-run: the next gap is the new rate's, to a tick. The fraction of a
   tick left over at the old rate is in parts of the old cycle and must not be carried
   into the new one as whole ticks (20000 -> 10 rpm would add up to 2000). */
static void test_rpm_change(void)
{
    ce_stim s;
    int i, n, ch, lvl;
    p_u32 t0, d;
    p_s32 dang;

    for (i = 0; i < 2; i++) {
        ce_stim_init(&s, 84000000UL);
        s.rpm10 = 200000u;
        EQ(ce_stim_start(&s, 0), 0);
        for (n = 0; n < 7; n++)
            ce_stim_step(&s, &ch, &lvl);
        s.rem = (p_u64)CE_CYCLE * 200000u - 1u;     /* the largest left-over at 20000 */
        if (i == 0) {
            EQ(strcmp(cmd(&s, "r 10", 0), "ok"), 0);
        } else {
            /* a ramp whose next step lands on 10 rpm: changed inside ce_stim_step */
            s.ramp_from10 = 200000u;
            s.ramp_to10 = 100u;
            s.ramp_len = 1u;
            s.ramp_el = 1u;
        }
        t0 = s.t_next;
        dang = s.pat.e[s.pi + 1].ang - s.pat.e[s.pi].ang;
        ce_stim_step(&s, &ch, &lvl);
        EQ(s.rpm10, 100u);
        d = s.t_next - t0 - (p_u32)((p_u64)dang * 84000000UL * 1200u / ((p_u64)CE_CYCLE * 100u));
        CHECK(d <= 1u);
    }
}

static void test_ramp(void)
{
    ce_stim s;
    int ch, lvl, cycles = 0, wrapped;
    p_u32 t0 = 777u, prev, gap, gap_first = 0;

    /* 1000 -> 3000 rpm over 10 s on a 1 MHz timer, 36-1 */
    ce_stim_init(&s, 1000000UL);
    CHECK(strcmp(cmd(&s, "a 1000 3000 10", 0), "ok") == 0);
    EQ(s.rpm10, 10000u);
    EQ(ce_stim_start(&s, t0), 0);
    prev = s.t_next;
    while (s.t_next - t0 < 10050000UL) {
        wrapped = s.pi == s.pat.n - 1;
        ce_stim_step(&s, &ch, &lvl);
        gap = s.t_next - prev;
        prev = s.t_next;
        if (wrapped)
            cycles++;
        if (!gap_first)
            gap_first = gap;
        CHECK(gap <= 200000u);
    }
    /* the average rate is 2000 rpm for 10 s: 333.3 turns = 166.7 cycles, plus the
       10 ms past the end at 3000 rpm */
    NEAR(cycles, 167, 1);
    EQ(s.rpm10, 30000u);
    /* the first tooth (5 deg high) at 1000 rpm: 833 us */
    NEAR(gap_first, 833, 2);

    /* a downward ramp ends at its target; 'r' cancels a ramp */
    ce_stim_init(&s, 1000000UL);
    CHECK(strcmp(cmd(&s, "a 5000 1000 2", 0), "ok") == 0);
    EQ(ce_stim_start(&s, 0), 0);
    while (s.t_next < 3000000UL)
        ce_stim_step(&s, &ch, &lvl);
    EQ(s.rpm10, 10000u);
    EQ(s.ramp_len, 0);
    CHECK(strcmp(cmd(&s, "a 5000 1000 2", 0), "ok") == 0);
    CHECK(strcmp(cmd(&s, "r 700", 0), "ok") == 0);
    EQ(s.ramp_len, 0);
    EQ(s.rpm10, 7000u);
}

void test_stim(void)
{
    test_patterns();
    test_player();
    test_protocol();
    test_ramp();
    test_rpm_change();
}
