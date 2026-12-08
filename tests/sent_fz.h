/* sent_fz.h - deterministic pseudo-random SENT pulse generator shared by tests/test_sent.c
 * and the C++ harness that produced the expected hashes from rusEFI's sent_decoder.cpp
 * (4185dc5). C89 and C++ compatible. */
#ifndef SENT_FZ_H
#define SENT_FZ_H
typedef struct sent_fz { unsigned long s; unsigned long tpu; } sent_fz;
static unsigned long sent_fz_rnd(sent_fz *g)
{
    g->s = (g->s * 1103515245UL + 12345UL) & 0xFFFFFFFFUL;
    return g->s >> 8;
}
static void sent_fz_start(sent_fz *g, int mode, int run)
{
    unsigned long r;
    g->s = 12345UL + (unsigned long)run * 7919UL + (unsigned long)mode * 104729UL;
    r = sent_fz_rnd(g);
    g->tpu = 1UL + r % (mode == 0 ? 200UL : 5UL);
}
static unsigned long sent_fz_pulse(sent_fz *g, int mode)
{
    /* one generator call per statement: the order of calls inside an expression is
     * unspecified and would make the stream compiler dependent */
    unsigned long clk, r1, r2, t = g->tpu, k = sent_fz_rnd(g) % 100UL;
    if (mode == 2) {
        clk = sent_fz_rnd(g) % 60UL;
    } else if (k < 10) {
        r1 = sent_fz_rnd(g);
        clk = 56UL * t + r1 % (t * 12UL + 1UL) - t * 6UL;
    } else if (k < 15) {
        r1 = sent_fz_rnd(g);
        clk = r1 % (t * 12UL + 1UL);
    } else if (k < 18) {
        r1 = sent_fz_rnd(g);
        clk = r1 % (t * 200UL + 1UL);
    } else {
        r1 = sent_fz_rnd(g);
        r2 = sent_fz_rnd(g);
        clk = (12UL + r1 % 16UL) * t + r2 % (t / 3UL + 1UL);
    }
    return clk == 0 ? 1UL : clk;
}
#define SENT_FZ_RUNS 200
#define SENT_FZ_PULSES 400
#define SENT_FZ_MODES 3
/* hash step over the observable state after a pulse */
static unsigned long sent_fz_mix(unsigned long h, unsigned long v)
{
    return ((h ^ (v & 0xFFFFFFFFUL)) * 16777619UL) & 0xFFFFFFFFUL;
}
#endif
