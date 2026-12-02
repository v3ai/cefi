/* test_wbf.c - the wideband flasher against a simulated STM32F103 ROM bootloader,
 * and the bench-test commands. */
#include <string.h>
#include "t.h"
#include "ce_wbf.h"
#include "ce_engine.h"

typedef struct fake {
    int v3;                 /* bootloader with extended erase only */
    int deaf;               /* syncs to ignore (still starting) */
    int dead;               /* never answers */
    int prev_nrst, in_boot, phase, ncmd;
    p_u32 waddr;
    unsigned char flash[2048];
    int erased, jumped, corrupt;
    unsigned char q[300];          /* reply bytes not yet delivered */
    int qn;
} fake;

static fake F;
static unsigned char img[1001];

static unsigned char xorsum(const unsigned char *p, int n)
{
    unsigned char x = 0;
    int i;
    for (i = 0; i < n; i++)
        x = (unsigned char)(x ^ p[i]);
    return x;
}

/* one message from the flasher; returns the reply byte or -1 (data replies go to f->q) */
static int fake_msg(fake *f, const unsigned char *m, int n)
{
    p_u32 a;
    int k;

    if (!f->in_boot || f->dead)
        return -1;
    switch (f->phase) {
    case 0:                                     /* auto-baud */
        if (n != 1 || m[0] != 0x7F)
            return -1;
        if (f->deaf > 0) {
            f->deaf--;
            return -1;
        }
        f->phase = 1;
        return 0x79;
    case 1:                                     /* a command */
        if (n != 2 || (m[0] ^ m[1]) != 0xFF)
            return 0x1F;
        f->ncmd++;
        if (m[0] == 0x43)
            return f->v3 ? 0x1F : (f->phase = 2, 0x79);
        if (m[0] == 0x44)
            return f->v3 ? (f->phase = 3, 0x79) : 0x1F;
        if (m[0] == 0x31)
            return f->erased ? (f->phase = 4, 0x79) : 0x1F;
        if (m[0] == 0x11)
            return (f->phase = 7, 0x79);
        if (m[0] == 0x21)
            return (f->phase = 6, 0x79);
        return 0x1F;
    case 2:
        f->phase = 1;
        if (n == 2 && m[0] == 0xFF && m[1] == 0x00) {
            memset(f->flash, 0xFF, sizeof(f->flash));
            f->erased = 1;
            return 0x79;
        }
        return 0x1F;
    case 3:
        f->phase = 1;
        if (n == 3 && m[0] == 0xFF && m[1] == 0xFF && m[2] == 0x00) {
            memset(f->flash, 0xFF, sizeof(f->flash));
            f->erased = 1;
            return 0x79;
        }
        return 0x1F;
    case 4:
    case 6:
    case 7:
        if (n != 5 || xorsum(m, 4) != m[4]) {
            f->phase = 1;
            return 0x1F;
        }
        a = ((p_u32)m[0] << 24) | ((p_u32)m[1] << 16) | ((p_u32)m[2] << 8) | m[3];
        if (f->phase == 6) {
            f->phase = 1;
            f->jumped = a == 0x08000000UL;
            return f->jumped ? 0x79 : 0x1F;
        }
        f->waddr = a - (p_u32)0x08000000UL;
        f->phase = f->phase == 4 ? 5 : 8;
        return 0x79;
    case 5:
        f->phase = 1;
        k = m[0] + 1;
        if (n != k + 2 || xorsum(m, k + 1) != m[k + 1] || (k & 3) != 0 ||
            f->waddr + (p_u32)k > sizeof(f->flash))
            return 0x1F;
        memcpy(f->flash + f->waddr, m + 1, (size_t)k);
        if (f->corrupt && f->waddr == 256u)
            f->flash[300] ^= 0x10;         /* a bad flash cell */
        return 0x79;
    case 8:                                     /* read: N - 1 and its complement */
        f->phase = 1;
        k = m[0] + 1;
        if (n != 2 || (m[0] ^ m[1]) != 0xFF || f->waddr + (p_u32)k > sizeof(f->flash))
            return 0x1F;
        memcpy(f->q, f->flash + f->waddr, (size_t)k);
        f->qn = k;
        return 0x79;
    default:
        return -1;
    }
}

/* run the flasher against the fake for up to `limit` ms */
static int run(ce_wbf *w, fake *f, p_u32 limit)
{
    p_u32 ms = 0;
    int rx = -1, i;

    ce_wbf_start(w, img, sizeof(img), 0);
    f->prev_nrst = 1;
    for (ms = 0; ms < limit && w->result == CE_WBF_BUSY; ms++) {
        /* everything received since the last millisecond, then the tick */
        if (rx >= 0)
            ce_wbf_poll(w, rx, ms);
        for (i = 0; i < f->qn; i++)
            ce_wbf_poll(w, f->q[i], ms);
        f->qn = 0;
        ce_wbf_poll(w, -1, ms);
        rx = -1;
        /* reset released: the bootloader starts if BOOT0 is high */
        if (w->nrst && !f->prev_nrst) {
            f->in_boot = w->boot0;
            f->phase = 0;
        }
        f->prev_nrst = w->nrst;
        if (w->outn) {
            rx = fake_msg(f, w->out, w->outn);
            w->outn = 0;
        }
    }
    return w->result;
}

static void test_flasher(void)
{
    static ce_wbf w;
    p_u32 i;

    for (i = 0; i < sizeof(img); i++)
        img[i] = (unsigned char)((i * 13u + 5u) & 0xFFu);

    memset(&F, 0, sizeof(F));
    F.deaf = 3;
    EQ(run(&w, &F, 60000u), CE_WBF_DONE);
    CHECK(memcmp(F.flash, img, sizeof(img)) == 0);
    EQ(F.flash[sizeof(img)], 0xFF);              /* padding */
    CHECK(F.jumped);
    EQ(w.boot0, 0);
    EQ(w.nrst, 1);
    EQ(w.percent, 100);
    t_mix(F.flash, sizeof(img));

    memset(&F, 0, sizeof(F));
    F.v3 = 1;
    EQ(run(&w, &F, 60000u), CE_WBF_DONE);
    CHECK(memcmp(F.flash, img, sizeof(img)) == 0);

    memset(&F, 0, sizeof(F));
    F.corrupt = 1;
    EQ(run(&w, &F, 60000u), CE_WBF_EVERIFY);
    CHECK(w.verifying);
    EQ(w.boot0, 0);

    memset(&F, 0, sizeof(F));
    F.dead = 1;
    EQ(run(&w, &F, 60000u), CE_WBF_ENOSYNC);
    EQ(w.boot0, 0);                               /* left to run its old firmware */

    ce_wbf_start(&w, img, 0u, 0u);
    EQ(w.result, CE_WBF_EIMAGE);
}

static void test_cmds(void)
{
    static ce_cfg c;
    static ce_engine e;
    static p_u16 adc[CE_NAN];
    p_u32 ms;

    ce_cfg_defaults(&c);
    ce_engine_init(&e, &c);
    EQ(ce_engine_cmd(&e, CE_CMD_INJ, 1u), 0);       /* drivers not enabled yet */
    for (ms = 0; ms < 300u; ms += 10u) {
        ce_engine_slow(&e, ms, ms * 1000u, adc);
        (void)ce_engine_publish(&e, ms * 1000u);
    }
    EQ(ce_engine_cmd(&e, CE_CMD_INJ, 3u), 1);
    EQ(e.bench.out, CE_OUT_INJ3);
    EQ(ce_engine_cmd(&e, CE_CMD_INJ, 5u), 0);
    EQ(ce_engine_cmd(&e, CE_CMD_COIL, 2u), 1);
    EQ(e.bench.out, CE_OUT_IGN2);
    EQ(ce_engine_cmd(&e, CE_CMD_AUX, CE_AUX_FAN), 1);
    EQ(e.bench.out, 100 + CE_AUX_FAN);
    EQ(ce_engine_cmd(&e, CE_CMD_AUX, 10u), 1);
    EQ(e.bench.out, CE_OUT_TACH);
    EQ(ce_engine_cmd(&e, CE_CMD_PRESET, 1u), -1);
}

void test_wbf(void)
{
    test_flasher();
    test_cmds();
}
