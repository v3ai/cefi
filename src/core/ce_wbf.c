/* ce_wbf.c - STM32 ROM bootloader client for the wideband controller (universal C).
 * See ce_wbf.h; the protocol is ST application note AN3155. */
#include "ce_wbf.h"

#define ACK  0x79
#define NACK 0x1F

enum {
    S_RST0, S_RST1, S_SYNC, S_ER, S_ER_ARG, S_WR, S_WR_ADDR, S_WR_DATA,
    S_RD, S_RD_ADDR, S_RD_LEN, S_RD_DATA, S_GO, S_GO_ADDR, S_RUN0, S_RUN1, S_END
};

void ce_wbf_init(ce_wbf *w)
{
    w->img = 0;
    w->len = 0;
    w->pos = 0;
    w->step = S_END;
    w->result = CE_WBF_IDLE;
    w->tries = 0;
    w->waiting = 0;
    w->extended = 0;
    w->deadline = 0;
    w->wait_until = 0;
    w->boot0 = 0;
    w->nrst = 1;
    w->outn = 0;
    w->percent = 0;
    w->verifying = 0;
    w->rd_n = 0;
    w->rd_got = 0;
}

static p_u32 block(const ce_wbf *w)
{
    p_u32 k = w->len - w->pos;
    return k > 256u ? 256u : k;
}

/* the image byte at i, padded with erased flash (0xFF) to a multiple of 4 */
static unsigned char img_at(const ce_wbf *w, p_u32 i)
{
    return i < w->len ? w->img[i] : 0xFFu;
}

void ce_wbf_start(ce_wbf *w, const unsigned char *img, p_u32 len, p_u32 ms)
{
    ce_wbf_init(w);
    if (img == 0 || len == 0u || len > 0x20000UL) {    /* 128 KB at most */
        w->result = CE_WBF_EIMAGE;
        return;
    }
    w->img = img;
    w->len = len;
    w->result = CE_WBF_BUSY;
    w->step = S_RST0;
    w->boot0 = 1;
    w->nrst = 0;
    w->wait_until = ms + 20u;
}

static void put(ce_wbf *w, unsigned char b)
{
    if (w->outn < (int)sizeof(w->out))
        w->out[w->outn++] = b;
}

static void cmd(ce_wbf *w, unsigned char c)
{
    put(w, c);
    put(w, (unsigned char)(c ^ 0xFFu));
}

static void addr(ce_wbf *w, p_u32 a)
{
    unsigned char b[4];
    int i;
    b[0] = (unsigned char)(a >> 24);
    b[1] = (unsigned char)((a >> 16) & 0xFFu);
    b[2] = (unsigned char)((a >> 8) & 0xFFu);
    b[3] = (unsigned char)(a & 0xFFu);
    for (i = 0; i < 4; i++)
        put(w, b[i]);
    put(w, (unsigned char)(b[0] ^ b[1] ^ b[2] ^ b[3]));
}

/* send what step `w->step` sends, and wait for the ACK */
static void enter(ce_wbf *w, p_u32 ms)
{
    p_u32 timeout = 1000u, k, i;
    unsigned char x;

    switch (w->step) {
    case S_SYNC:
        put(w, 0x7F);
        timeout = 100u;
        break;
    case S_ER:
        cmd(w, w->extended ? 0x44u : 0x43u);
        break;
    case S_ER_ARG:
        if (w->extended) {
            put(w, 0xFF);                 /* 0xFFFF: mass erase */
            put(w, 0xFF);
            put(w, 0x00);
        } else {
            put(w, 0xFF);                 /* 0xFF: global erase */
            put(w, 0x00);
        }
        timeout = 20000u;                 /* a mass erase takes a while */
        break;
    case S_WR:
        cmd(w, 0x31u);
        break;
    case S_WR_ADDR:
        addr(w, CE_WBF_BASE + w->pos);
        break;
    case S_WR_DATA:
        /* N - 1, the data padded to a multiple of 4 with 0xFF, the XOR of all */
        k = (block(w) + 3u) & ~(p_u32)3u;
        x = (unsigned char)(k - 1u);
        put(w, x);
        for (i = 0; i < k; i++) {
            unsigned char b = img_at(w, w->pos + i);
            put(w, b);
            x = (unsigned char)(x ^ b);
        }
        put(w, x);
        break;
    case S_RD:
        cmd(w, 0x11u);
        break;
    case S_RD_ADDR:
        addr(w, CE_WBF_BASE + w->pos);
        break;
    case S_RD_LEN:
        w->rd_n = (block(w) + 3u) & ~(p_u32)3u;
        cmd(w, (unsigned char)(w->rd_n - 1u));
        break;
    case S_RD_DATA:
        w->rd_got = 0;                    /* nothing to send: the data comes */
        break;
    case S_GO:
        cmd(w, 0x21u);
        break;
    case S_GO_ADDR:
        addr(w, CE_WBF_BASE);
        break;
    default:
        return;
    }
    w->waiting = 1;
    w->deadline = ms + timeout;
}

static void fail(ce_wbf *w, int why)
{
    w->result = why;
    w->step = S_END;
    w->waiting = 0;
    w->boot0 = 0;                         /* leave the F103 to start whatever it has */
    w->nrst = 1;
}

static void acked(ce_wbf *w, p_u32 ms)
{
    w->waiting = 0;
    w->tries = 0;
    switch (w->step) {
    case S_WR_DATA:
    case S_RD_DATA:
        w->pos += block(w);
        w->percent = (int)ce_udiv_round((p_u64)w->pos * 100u, (p_u64)w->len);
        if (w->pos < w->len) {
            w->step = w->step == S_WR_DATA ? S_WR : S_RD;
        } else if (w->step == S_WR_DATA) {
            w->step = S_RD;               /* written: now read it all back */
            w->pos = 0;
            w->percent = 0;
            w->verifying = 1;
        } else {
            w->step = S_GO;
        }
        break;
    case S_GO_ADDR:
        /* the jump works, but leave BOOT0 low and reset, so it also starts that way */
        w->step = S_RUN0;
        w->boot0 = 0;
        w->nrst = 0;
        w->wait_until = ms + 20u;
        return;
    default:
        w->step++;
        break;
    }
    enter(w, ms);
}

void ce_wbf_poll(ce_wbf *w, int rx, p_u32 ms)
{
    if (w->result != CE_WBF_BUSY)
        return;
    switch (w->step) {
    case S_RST0:
        if (!ce_time_before(ms, w->wait_until)) {
            w->nrst = 1;
            w->step = S_RST1;
            w->wait_until = ms + 100u;    /* the bootloader's start-up */
        }
        return;
    case S_RST1:
        if (!ce_time_before(ms, w->wait_until)) {
            w->step = S_SYNC;
            enter(w, ms);
        }
        return;
    case S_RUN0:
        if (!ce_time_before(ms, w->wait_until)) {
            w->nrst = 1;
            w->step = S_RUN1;
        }
        return;
    case S_RUN1:
        w->step = S_END;
        w->result = CE_WBF_DONE;
        return;
    default:
        break;
    }
    if (!w->waiting)
        return;
    if (w->step == S_RD_DATA && rx >= 0) {
        if ((unsigned char)rx != img_at(w, w->pos + w->rd_got)) {
            fail(w, CE_WBF_EVERIFY);
            return;
        }
        if (++w->rd_got == w->rd_n)
            acked(w, ms);
        return;
    }
    if (rx == ACK) {
        acked(w, ms);
        return;
    }
    if (rx == NACK) {
        if (w->step == S_SYNC) {
            acked(w, ms);                 /* already synchronised from an earlier try */
            return;
        }
        if (w->step == S_ER && !w->extended) {
            w->extended = 1;              /* bootloader v3: extended erase only */
            w->waiting = 0;
            enter(w, ms);
            return;
        }
        fail(w, CE_WBF_ENACK);
        return;
    }
    if (!ce_time_before(ms, w->deadline)) {
        if (w->step == S_SYNC && ++w->tries < 10) {
            w->waiting = 0;
            enter(w, ms);
            return;
        }
        fail(w, w->step == S_SYNC ? CE_WBF_ENOSYNC : CE_WBF_ETIME);
    }
}
