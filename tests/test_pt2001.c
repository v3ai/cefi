/* test_pt2001.c - the MC33816 / PT2001 driver (ce_pt2001.c) against an emulated chip.
 *
 * The chip model here is a scripted responder (it answers the id read, the status
 * reads and the flash check, and notes the pins). The same model, the same ten
 * scenarios and the same transcript format are in the reference harness that runs
 * rusEFI's own libfirmware pt2001.cpp (4185dc5), compiled unchanged against the same
 * kind of fake: the expected CRC-32 of each scenario's transcript below is that
 * program's output, so every SPI word, block, pin change and sleep of cefi's
 * state machine equals rusEFI's blocking restart(). (That harness is tests/ref/pt2001_harness.cpp;
 * see tests/ref/README.) */
#include <stdio.h>
#include <string.h>
#include "t.h"
#include "ce_pt2001.h"
#include "ce_math.h"
#include "ce_fmath.h"

typedef struct scn {
    int id;
    float vbatt;
    int uv5, bad_id, no_flash, uv7, no_driven, uv_after, err_flag, flag_bad;
} scn;

typedef struct fake {
    scn s;
    p_u16 last;
    int driven, read_count, flag_reads;
    char *t;                    /* transcript */
    size_t n, cap;
    int acquired, selected;
    int cs_errors;              /* a transfer outside select/deselect */
    int logs;
    unsigned long words;        /* 16-bit words clocked out so far */
} fake;

static void ln(fake *f, const char *s)
{
    size_t l = strlen(s);

    if (f->n + l + 2 < f->cap) {
        memcpy(f->t + f->n, s, l);
        f->n += l;
        f->t[f->n++] = '\n';
        f->t[f->n] = 0;
    }
}

/* "<prefix><decimal>" */
static void ln_dec(fake *f, const char *prefix, unsigned long v)
{
    char buf[48];
    char d[16];
    int n = 0;

    do {
        d[n++] = (char)('0' + (int)(v % 10UL));
        v /= 10UL;
    } while (v && n < 15);
    strcpy(buf, prefix);
    {
        size_t l = strlen(buf);

        while (n > 0)
            buf[l++] = d[--n];
        buf[l] = 0;
    }
    ln(f, buf);
}

static void f_acquire(void *c)
{
    fake *f = (fake *)c;

    f->acquired++;
    ln(f, "ACQ");
}

static void f_release(void *c)
{
    fake *f = (fake *)c;

    f->acquired--;
    ln(f, "REL");
}

static void f_select(void *c)
{
    fake *f = (fake *)c;

    f->selected = 1;
    ln(f, "SEL");
}

static void f_deselect(void *c)
{
    fake *f = (fake *)c;

    f->selected = 0;
    ln(f, "DESEL");
}

static p_u16 f_xfer(void *c, p_u16 tx)
{
    fake *f = (fake *)c;
    p_u16 rx = 0;

    if (!f->selected)
        f->cs_errors++;
    f->words++;
    if (f->last == 0xBAA1u) {
        rx = f->s.bad_id ? 0x1234u : 0x9D12u;
    } else if (f->last == 0xBA41u) {            /* read of 0x1D2, 1 word */
        f->read_count++;
        rx = f->driven ? 0x10u : 0u;
        if (f->s.no_driven)
            rx = 0;
        if (f->read_count == 1 && f->s.uv5)
            rx = (p_u16)(rx | 0x2u);
        if (f->s.uv7 && !f->driven && f->read_count >= 2)
            rx = (p_u16)(rx | 0x1u);
        if (f->s.uv_after && f->driven && f->read_count >= 4)
            rx = (p_u16)(rx | 0x1u);
    } else if (f->last == 0xA001u || f->last == 0xA401u) {   /* flash check, 0x100 and 0x120 */
        rx = f->s.no_flash ? 0u : 0x20u;
    }
    {
        char b[16];

        sprintf(b, "X %04lx", (unsigned long)tx);
        ln(f, b);
    }
    f->last = tx;
    return rx;
}

static void f_block(void *c, const p_u16 *data, size_t count)
{
    fake *f = (fake *)c;
    p_u32 h = 2166136261UL;
    size_t i;

    if (!f->selected)
        f->cs_errors++;
    f->words += (unsigned long)count;
    for (i = 0; i < count; i++) {
        h ^= (p_u32)data[i];
        h = (h * 16777619UL) & 0xFFFFFFFFUL;
    }
    {
        char b[48];

        sprintf(b, "B %lu %08lx", (unsigned long)count, (unsigned long)h);
        ln(f, b);
    }
}

static void f_resetb(void *c, int level)
{
    ln_dec((fake *)c, "RST ", (unsigned long)level);
}

static void f_driven(void *c, int level)
{
    fake *f = (fake *)c;

    f->driven = level;
    ln_dec(f, "DRV ", (unsigned long)level);
}

static int f_flag0(void *c)
{
    fake *f = (fake *)c;
    int v;

    f->flag_reads++;
    v = (f->flag_reads == 1) ? f->s.flag_bad : 1;
    ln_dec(f, "F ", (unsigned long)v);
    return v;
}

static void f_log(void *c, const char *msg)
{
    (void)msg;
    ((fake *)c)->logs++;
}

static void bus_of(fake *f, ce_pt2001_bus *b)
{
    b->ctx = f;
    b->acquire = f_acquire;
    b->release = f_release;
    b->select = f_select;
    b->deselect = f_deselect;
    b->xfer = f_xfer;
    b->send_block = f_block;
    b->set_resetb = f_resetb;
    b->set_driven = f_driven;
    b->read_flag0 = f_flag0;
    b->log = f_log;
}

static void cfg_of_harness(ce_pt2001_cfg *c)
{
    c->boost_voltage = 65.0f;
    c->boost_current = 13.0f;
    c->peak_current = 9.4f;
    c->hold_current = 3.7f;
    c->pump_peak_current = 5.0f;
    c->pump_hold_current = 3.0f;
    c->t_peak_off = 10;
    c->t_peak_tot = 700;
    c->t_bypass = 10;
    c->t_hold_off = 60;
    c->t_hold_tot = 10000;
    c->t_boost_min = 100;
    c->t_boost_max = 400;
    c->pump_t_hold_off = 10;
    c->pump_t_hold_tot = 10;
    c->error_on_unexpected_flag = 0;
}

static const scn SCN[10] = {
    /* id vbatt uv5 bad_id no_flash uv7 no_driven uv_after err_flag flag_bad */
    { 0, 12.0f, 0, 0, 0, 0, 0, 0, 0, 0 },
    { 1, 12.0f, 1, 0, 0, 0, 0, 0, 0, 0 },
    { 2, 12.0f, 0, 1, 0, 0, 0, 0, 0, 0 },
    { 3, 12.0f, 0, 0, 1, 0, 0, 0, 0, 0 },
    { 4, 12.0f, 0, 0, 0, 1, 0, 0, 0, 0 },
    { 5, 12.0f, 0, 0, 0, 0, 1, 0, 0, 0 },
    { 6, 12.0f, 0, 0, 0, 0, 0, 1, 0, 0 },
    { 7, 12.0f, 0, 0, 0, 0, 0, 0, 1, 1 },
    { 8, 5.0f, 0, 0, 0, 0, 0, 0, 0, 0 },
    { 9, 12.0f, 0, 0, 0, 0, 0, 0, 0, 1 }
};

/* what rusEFI's harness printed: crc, lines, and the sleeps (ms) it asked for */
static const p_u32 WANT_CRC[10] = {
    0xea877915UL, 0x4dab2d93UL, 0x409adcefUL, 0x51509193UL, 0xc9f9703eUL,
    0x6458bee2UL, 0xd458f54dUL, 0xbd525af4UL, 0xd56419b3UL, 0xcffd952aUL };
static const int WANT_LINES[10] = { 257, 38, 42, 214, 237, 249, 259, 87, 4, 257 };
static const int WANT_SLEEPS[10][5] = {
    { 1, 1, 10, 5, 10 }, { 1, 1, 0, 0, 0 }, { 1, 1, 0, 0, 0 }, { 1, 1, 10, 0, 0 },
    { 1, 1, 10, 5, 0 }, { 1, 1, 10, 5, 10 }, { 1, 1, 10, 5, 10 }, { 1, 1, 0, 0, 0 },
    { 0, 0, 0, 0, 0 }, { 1, 1, 10, 5, 10 } };

static char TBUF[16384];

/* run one scenario to its end, stepping once a millisecond; builds the transcript in the
   rusEFI harness's format (with its SLEEP lines where cefi starts a wait) */
static int pt_transcript(int id, char *buf, size_t cap, int *sleeps, int *ok_out)
{
    fake f;
    ce_pt2001 p;
    ce_pt2001_bus bus;
    ce_pt2001_cfg cfg;
    p_u32 now = 0, wait_at = 0;
    int ns = 0, last_step, st, chunks = 0;
    char tail[64];

    memset(&f, 0, sizeof f);
    f.s = SCN[id];
    f.t = buf;
    f.cap = cap;
    buf[0] = 0;
    bus_of(&f, &bus);
    cfg_of_harness(&cfg);
    cfg.error_on_unexpected_flag = f.s.err_flag;
    ce_pt2001_init(&p, &bus, &cfg);
    p.vbatt = f.s.vbatt;

    ce_pt2001_begin(&p, now);
    last_step = p.step;
    if (p.state == CE_PT2001_BUSY) {
        ln_dec(&f, "SLEEP ", (unsigned long)p.wait_ms);
        sleeps[ns++] = (int)p.wait_ms;
        wait_at = now;
    }
    st = p.state;
    while (st == CE_PT2001_BUSY && now < 200) {
        now++;
        st = ce_pt2001_step(&p, now);
        if (p.step != last_step && st == CE_PT2001_BUSY) {
            if (p.wait_start != now) {
                /* cefi: a download sub-step: the step changes, no wait starts, and the
                   call took one more millisecond of the harness's clock */
                chunks++;
            } else {
                /* the previous wait lasted exactly as asked (plus the sub-steps): we step
                   once a ms */
                sleeps[ns] = (int)p.wait_ms;
                ln_dec(&f, "SLEEP ", (unsigned long)p.wait_ms);
                if ((now - wait_at) != (p_u32)sleeps[ns > 0 ? ns - 1 : 0] + (p_u32)chunks)
                    f.cs_errors += 100;
                chunks = 0;
                ns++;
                wait_at = now;
            }
            last_step = p.step;
        }
    }
    sprintf(tail, "RESULT %d fault %d status %04x", st == CE_PT2001_READY ? 1 : 0, p.fault,
            (unsigned)p.status);
    ln(&f, tail);
    *ok_out = st == CE_PT2001_READY;
    if (f.cs_errors || f.acquired != 0 || f.selected)
        return -1;
    return ns;
}

static int count_lines(const char *s)
{
    int n = 0;

    for (; *s; s++)
        if (*s == '\n')
            n++;
    return n;
}

static void test_sequences(void)
{
    int i, k, ok, ns, sleeps[8];
    p_u32 crc;

    for (i = 0; i < 10; i++) {
        memset(sleeps, 0, sizeof sleeps);
        ns = pt_transcript(i, TBUF, sizeof TBUF, sleeps, &ok);
        crc = ce_crc32(0, (const unsigned char *)TBUF, strlen(TBUF));
        if (crc != WANT_CRC[i])
            printf("scenario %d: crc %08lx want %08lx\n", i, (unsigned long)crc,
                   (unsigned long)WANT_CRC[i]);
        CHECK(crc == WANT_CRC[i]);
        EQ(count_lines(TBUF), WANT_LINES[i]);
        CHECK(ns >= 0);                       /* bus released, chip deselected, waits exact */
        for (k = 0; k < 5; k++)
            EQ(k < ns ? sleeps[k] : 0, WANT_SLEEPS[i][k]);
        t_mix_u32(crc);
    }
    /* the successful start, spelled out: scenario 0 */
    pt_transcript(0, TBUF, sizeof TBUF, sleeps, &ok);
    CHECK(ok);
    CHECK(strncmp(TBUF, "DRV 0\nRST 0\nDESEL\nSLEEP 1\nRST 1\nSLEEP 1\nF 0\nACQ\n", 41) == 0);
    CHECK(strstr(TBUF, "X 7fe1\nX 0004\nX 3901\nX 009f\n") != NULL);   /* setupSpi */
    CHECK(strstr(TBUF, "X baa1\nX ffff\n") != NULL);                     /* the id read */
    CHECK(strstr(TBUF, "X 2001\nX 0018\nX 2401\nX 0018\n") != NULL);     /* enableFlash */
    CHECK(strstr(TBUF, "DRV 1\nSLEEP 10\n") != NULL);
    CHECK(strstr(TBUF, "RESULT 1 fault 0 status 0010") != NULL);
}

static void test_dac(void)
{
    /* dacEquation: the defaults give the words in rusEFI's data RAM image (PT2001_data_RAM
       words 0, 1, 2 are Iboost 0xC0, Ipeak 0x92, Ihold 0x49 for 13 A, 9.4 A, 3.7 A) */
    EQ(ce_pt2001_dac(13.0f), 0xC0);
    EQ(ce_pt2001_dac(9.4f), 0x92);
    EQ(ce_pt2001_dac(3.7f), 0x49);
    EQ(ce_pt2001_dac(0.0f), 25);              /* the 250 mV bias */
    EQ(ce_pt2001_dac(-5.0f), 0);              /* cefi: clamped */
    EQ(ce_pt2001_dac(1.0e9f), 0xFFFF);        /* cefi: clamped (rusEFI: undefined) */
    EQ(ce_pt2001_boost_word(65.0f), 212);     /* 65 * 3.25 + 1.584 */
    EQ(ce_pt2001_data_ram[0], 0xC0);
    EQ(ce_pt2001_data_ram[1], 0x92);
    EQ(ce_pt2001_data_ram[2], 0x49);
}

static void test_images(void)
{
    /* the image sizes and a checksum of every word, from the generated PT2001_LoadData.c */
    EQ(sizeof ce_pt2001_code_ram1 / sizeof ce_pt2001_code_ram1[0], 114);
    EQ(sizeof ce_pt2001_code_ram2 / sizeof ce_pt2001_code_ram2[0], 43);
    EQ(sizeof ce_pt2001_data_ram / sizeof ce_pt2001_data_ram[0], 128);
    EQ(sizeof ce_pt2001_main_config / sizeof ce_pt2001_main_config[0], 29);
    EQ(sizeof ce_pt2001_ch1_config / sizeof ce_pt2001_ch1_config[0], 19);
    EQ(sizeof ce_pt2001_ch2_config / sizeof ce_pt2001_ch2_config[0], 19);
    EQ(sizeof ce_pt2001_io_config / sizeof ce_pt2001_io_config[0], 53);
    EQ(sizeof ce_pt2001_diag_config / sizeof ce_pt2001_diag_config[0], 44);
    EQ(ce_pt2001_code_ram1[0], 0x7612);
    EQ(ce_pt2001_code_ram1[113], 0x01B5);
    EQ(ce_pt2001_code_ram2[42], 0x03AF);
    EQ(ce_pt2001_io_config[39], 0x0C0C);
    EQ(ce_pt2001_diag_config[43], 0x0001);
}

/* One ce_pt2001_step call must not clock out the whole download: count the SPI words per
   call over a full start and bound the largest (rusEFI's download is ~570 words;
   the largest chunk is the 128 word data RAM image plus its command words). */
static void test_chunks(void)
{
    fake f;
    ce_pt2001 p;
    ce_pt2001_bus bus;
    ce_pt2001_cfg cfg;
    p_u32 now = 1000;
    unsigned long worst = 0, before;
    int st = CE_PT2001_BUSY, i, big = 0;

    memset(&f, 0, sizeof f);
    f.s = SCN[0];
    f.t = TBUF;
    f.cap = sizeof TBUF;
    TBUF[0] = 0;
    bus_of(&f, &bus);
    ce_pt2001_cfg_defaults(&cfg);
    ce_pt2001_init(&p, &bus, &cfg);
    p.vbatt = 12.0f;
    ce_pt2001_begin(&p, now);
    for (i = 0; i < 100; i++) {
        now++;
        before = f.words;
        st = ce_pt2001_step(&p, now);
        if (f.words - before > worst)
            worst = f.words - before;
        if (f.words - before > 140)      /* the data RAM image is 128 words + its command */
            big++;
        if (st != CE_PT2001_BUSY)
            break;
    }
    EQ(st, CE_PT2001_READY);
    CHECK(f.words > 500);
    t_mix_u32((p_u32)f.words);
    t_mix_u32((p_u32)worst);
    EQ(big, 0);
}

static void test_supervisor(void)
{
    fake f;
    ce_pt2001 p;
    ce_pt2001_bus bus;
    ce_pt2001_cfg cfg;
    p_u32 now = 1000;
    int st, i, nreset;

    memset(&f, 0, sizeof f);
    f.s = SCN[0];
    f.t = TBUF;
    f.cap = sizeof TBUF;
    TBUF[0] = 0;
    bus_of(&f, &bus);
    ce_pt2001_cfg_defaults(&cfg);
    ce_pt2001_init(&p, &bus, &cfg);

    /* no ignition voltage: nothing is touched */
    p.vbatt = 12.0f;
    EQ(ce_pt2001_poll(&p, now, 0), CE_PT2001_IDLE);
    EQ(f.n, 0);
    /* low battery: tried, not started, retried only every 100 ms */
    p.vbatt = 5.0f;
    EQ(ce_pt2001_poll(&p, now, 1), CE_PT2001_IDLE);
    nreset = count_lines(TBUF);
    EQ(nreset, 3);                                  /* DRV 0, RST 0, DESEL */
    for (i = 1; i < 100; i++)
        ce_pt2001_poll(&p, now + (p_u32)i, 1);
    EQ(count_lines(TBUF), nreset);
    p.vbatt = 12.0f;
    now += 100;
    EQ(ce_pt2001_poll(&p, now, 1), CE_PT2001_BUSY);
    for (i = 0; i < 100; i++) {
        now++;
        st = ce_pt2001_poll(&p, now, 1);
        if (st == CE_PT2001_READY)
            break;
    }
    EQ(st, CE_PT2001_READY);
    EQ(p.fault, CE_MC_NONE);
    /* running: further polls do nothing */
    nreset = count_lines(TBUF);
    EQ(ce_pt2001_poll(&p, now + 500, 1), CE_PT2001_READY);
    EQ(count_lines(TBUF), nreset);
    /* power loss: the chip is shut down and re-initialised when the power returns */
    EQ(ce_pt2001_poll(&p, now + 600, 0), CE_PT2001_IDLE);
    CHECK(!f.driven);
    f.driven = 0;
    f.read_count = 0;
    f.flag_reads = 0;
    now += 700;
    EQ(ce_pt2001_poll(&p, now, 1), CE_PT2001_BUSY);
    for (i = 0; i < 100; i++) {
        now++;
        st = ce_pt2001_poll(&p, now, 1);
        if (st == CE_PT2001_READY)
            break;
    }
    EQ(st, CE_PT2001_READY);
    CHECK(strcmp(ce_pt2001_fault_name(CE_MC_NOCOMM), "NoComm") == 0);
    CHECK(strcmp(ce_pt2001_fault_name(CE_MC_UNDERVOLTAGE_AFTER), "UnderVoltageAfter") == 0);
    CHECK(strcmp(ce_pt2001_fault_name(CE_MC_NONE), "TODO") == 0);
}

void test_pt2001(void)
{
    test_sequences();
    test_dac();
    test_images();
    test_chunks();
    test_supervisor();
}
