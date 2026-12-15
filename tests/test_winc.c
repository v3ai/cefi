/* test_winc.c - the ATWINC1500 driver (ce_winc) against a simulated module, and the WiFi
 * firmware updater protocol (ce_winc_upd). rusEFI has no unit test for either (they need the
 * module and USB). The simulated module follows Microchip's public Software Design Guide (SPI
 * protocol chapter 14 and HIF chapter 13); the wire transcripts below follow the steps of its
 * examples 14.3.1 TX and 14.3.2 RX, with the differences listed in docs/WIFI.md item 8.
 *
 * The socket messages (group 0x7E, ops below) are the TEST's OWN encoding, not Microchip's:
 * the public pages do not give the real ones (docs/WIFI.md), so the simulator and the
 * test profile agree on an invented layout to exercise the service end to end. */
#include <string.h>
#include "t.h"
#include "ce_winc.h"
#include "ce_winc_upd.h"
#include "ce_math.h"
#include "p_util.h"

#define MEMSZ 0x40000u

typedef struct sim {
    unsigned char mem[MEMSZ];
    p_u32 regs[0x20];
    int crc, lsb;               /* the sim's idea of the link: CRC on, read data LSB first */
    int packet;                 /* DATA_PACKET_SIZE */
    int silent;                 /* never answer */
    int err_state;              /* answer commands with this error state */
    int bad_crc16;              /* corrupt the CRC16 of read data */
    int ctrl2_stuck;            /* bit 1 of RCV_CTRL_2 never clears */
    int ctrl2_delay, ctrl2_left;
    /* byte stream */
    int phase;                  /* 0 command start, 1 command, 2 data packets */
    unsigned char cmd[16];
    size_t cn, want;
    unsigned char out[4400];
    size_t oh, ot;
    p_u32 addr, count, done;
    unsigned char pk[8300];
    size_t pn, pwant;
    int in_pk;
    /* transcript: one hex line per command frame / data packet header */
    char log[4096];
    int sel, n_sel;
    int irq;
    /* HIF */
    p_u32 rx_hdr_addr;
    unsigned char msgq[8][700];
    size_t msgq_n[8];
    int mq_h, mq_t;
    /* the fake TCP side (the test's own message encoding) */
    int ap_seen, bind_port, listening, accept_wait, rx_want, closed, n_sends, n_recv_req;
    char ssid[34];
    int channel;
    unsigned char client_got[4096];
    size_t client_n;
    int bind_status;
    int resets;
    int mute;                   /* 1: no bind event, 2: no listen event, 4: no send-done event */
} sim;

static sim S;

static void lg(const char *s)
{
    size_t l = strlen(S.log);

    if (l + strlen(s) + 2u < sizeof S.log) {
        strcpy(S.log + l, s);
        S.log[l + strlen(s)] = '\n';
        S.log[l + strlen(s) + 1u] = 0;
    }
}

static void lg_hex(const unsigned char *p, size_t n)
{
    static const char hx[] = "0123456789ABCDEF";
    char b[64];
    size_t i, k = 0;

    for (i = 0; i < n && k + 4u < sizeof b; i++) {
        if (i)
            b[k++] = ' ';
        b[k++] = hx[p[i] >> 4];
        b[k++] = hx[p[i] & 15u];
    }
    b[k] = 0;
    lg(b);
}

static unsigned sim_crc7(const unsigned char *p, size_t n)
{
    /* byte-wise with a table and the register kept left-aligned (crc << 1): another route
       to the same polynomial x^7 + x^3 + 1 and seed 0x7F as the driver's bit loop */
    static unsigned char tab[256];
    static int have;
    unsigned crc = 0x7Fu << 1, i, j;

    if (!have) {
        for (i = 0; i < 256u; i++) {
            unsigned c = i;

            for (j = 0; j < 8u; j++)
                c = ((c & 0x80u) ? ((c << 1) ^ 0x12u) : (c << 1)) & 0xFFu;
            tab[i] = (unsigned char)c;
        }
        have = 1;
    }
    for (i = 0; i < n; i++)
        crc = tab[(crc ^ p[i]) & 0xFFu];
    return crc | 1u;
}

static unsigned sim_crc16(const unsigned char *p, size_t n)
{
    unsigned crc = 0xFFFFu;
    size_t i;
    int j;

    for (i = 0; i < n; i++) {
        crc ^= (unsigned)p[i] << 8;
        for (j = 0; j < 8; j++)
            crc = (crc & 0x8000u) ? (((crc << 1) ^ 0x1021u) & 0xFFFFu) : ((crc << 1) & 0xFFFFu);
    }
    return crc;
}

static void push(unsigned char b)
{
    if (S.ot < sizeof S.out)
        S.out[S.ot++] = b;
}

static void push_resp(unsigned type, unsigned state)
{
    push(0);
    push(0);
    push((unsigned char)type);
    push((unsigned char)state);
}

static p_u32 rd32(p_u32 a)
{
    if (a == 0x150400UL)
        return 0x037AA0UL;
    return ((p_u32)S.mem[a] << 24) | ((p_u32)S.mem[a + 1] << 16) | ((p_u32)S.mem[a + 2] << 8) |
           (p_u32)S.mem[a + 3];
}

static void wr32mem(p_u32 a, p_u32 v)
{
    S.mem[a] = (unsigned char)(v >> 24);
    S.mem[a + 1] = (unsigned char)(v >> 16);
    S.mem[a + 2] = (unsigned char)(v >> 8);
    S.mem[a + 3] = (unsigned char)v;
}

static void push_word(p_u32 v, int with_crc)
{
    unsigned char d[4];
    unsigned c;

    if (S.lsb) {
        d[0] = (unsigned char)v; d[1] = (unsigned char)(v >> 8);
        d[2] = (unsigned char)(v >> 16); d[3] = (unsigned char)(v >> 24);
    } else {
        d[0] = (unsigned char)(v >> 24); d[1] = (unsigned char)(v >> 16);
        d[2] = (unsigned char)(v >> 8); d[3] = (unsigned char)v;
    }
    push(0xF3);
    push(d[0]); push(d[1]); push(d[2]); push(d[3]);
    if (S.crc && with_crc) {
        c = sim_crc16(d, 4) ^ (S.bad_crc16 ? 1u : 0u);
        push((unsigned char)(c >> 8));
        push((unsigned char)c);
    }
}

/* the module's firmware reacting to a HIF message from the host */
static void to_host(unsigned char group, unsigned char op, const unsigned char *pl, size_t n)
{
    unsigned char *m = S.msgq[S.mq_t & 7];

    memset(m, 0, 700);
    m[0] = group;
    m[1] = op;
    m[2] = (unsigned char)((n + 8u) & 0xFFu);
    m[3] = (unsigned char)((n + 8u) >> 8);
    if (n)
        memcpy(m + 8, pl, n);
    S.msgq_n[S.mq_t & 7] = n + 8u;
    S.mq_t++;
}

static void present(void)
{
    if (S.mq_h != S.mq_t) {
        size_t n = S.msgq_n[S.mq_h & 7];

        memcpy(S.mem + 0x037AB0u, S.msgq[S.mq_h & 7], n);
        S.regs[0] = 1u | ((p_u32)n << 2);
        wr32mem(0x1070u, S.regs[0]);
        wr32mem(0x1084u, 0x037AB0UL);
        S.irq = 1;
    } else {
        S.irq = 0;
    }
}

static void fw_message(unsigned char group, unsigned char op, const unsigned char *pl, size_t n)
{
    /* the test's profile encoding: ctrl = sock, arg lo, arg hi (3 bytes), data follows */
    (void)group;
    switch (op) {
    case 1:                                              /* AP: channel, ssid */
        S.ap_seen = 1;
        S.channel = pl[0];
        memcpy(S.ssid, pl + 1, 33);
        break;
    case 2: {                                            /* BIND: port */
        unsigned char r[3];

        S.bind_port = (int)(pl[1] | (pl[2] << 8));
        r[0] = pl[0];
        r[1] = (unsigned char)S.bind_status;
        r[2] = 0;
        if (!(S.mute & 1))
            to_host(0x7E, 0x82, r, 3);
        break;
    }
    case 3: {
        unsigned char r[3];

        S.listening = 1;
        r[0] = pl[0];
        r[1] = 0;
        r[2] = 0;
        if (!(S.mute & 2))
            to_host(0x7E, 0x83, r, 3);
        break;
    }
    case 4:
        S.accept_wait = 1;
        break;
    case 5:
        S.rx_want = (int)(pl[1] | (pl[2] << 8));
        S.n_recv_req++;
        break;
    case 6: {                                            /* SEND: ctrl 3, data */
        unsigned char r[3];
        size_t k = n - 3u;

        if (S.client_n + k < sizeof S.client_got)
            memcpy(S.client_got + S.client_n, pl + 3, k);
        S.client_n += k;
        S.n_sends++;
        r[0] = pl[0];
        r[1] = 0;
        r[2] = 0;
        if (!(S.mute & 4))
            to_host(0x7E, 0x86, r, 3);
        break;
    }
    case 7:
        S.closed++;
        break;
    default:
        break;
    }
}

static void do_command(void)
{
    unsigned type = S.cmd[0];
    const unsigned char *c = S.cmd + 1;
    p_u32 a, v;
    unsigned st = (unsigned)S.err_state;
    size_t i;

    lg_hex(S.cmd, S.want - (S.crc ? 1u : 0u));
    if (S.crc) {
        unsigned x = sim_crc7(S.cmd, S.want - 1u);

        if ((unsigned)S.cmd[S.want - 1u] != x) {
            push_resp(type, 3);                          /* command CRC7 error */
            return;
        }
    }
    if (st) {
        push_resp(type, st);
        return;
    }
    switch (type) {
    case 0xC4: {                                         /* clockless read */
        unsigned r = ((unsigned)(c[0] & 0x7Fu) << 8) | c[1];

        push_resp(type, 0);
        if (r == 0x0F)
            v = (S.regs[0x01 & 0x1F] & 2u) ? 7u : 0u;
        else
            v = (r < 0x20u) ? S.regs[r] : 0u;
        if (r == 0x01)
            v = S.regs[1];
        push_word(v, 0);
        break;
    }
    case 0xC3: {
        unsigned r = ((unsigned)(c[0] & 0x7Fu) << 8) | c[1];

        v = ((p_u32)c[2] << 24) | ((p_u32)c[3] << 16) | ((p_u32)c[4] << 8) | c[5];
        if (r < 0x20u)
            S.regs[r] = v;
        push_resp(type, 0);
        break;
    }
    case 0xCA:
        a = ((p_u32)c[0] << 16) | ((p_u32)c[1] << 8) | c[2];
        push_resp(type, 0);
        if (a == 0x1078UL && S.ctrl2_left > 0 && !S.ctrl2_stuck) {
            S.ctrl2_left--;
            if (S.ctrl2_left == 0)
                wr32mem(0x1078u, 0);
        }
        push_word(rd32(a), 1);
        break;
    case 0xC9:
        a = ((p_u32)c[0] << 16) | ((p_u32)c[1] << 8) | c[2];
        v = ((p_u32)c[3] << 24) | ((p_u32)c[4] << 16) | ((p_u32)c[5] << 8) | c[6];
        push_resp(type, 0);
        wr32mem(a, v);
        if (a == 0x1078UL && (v & 2u))
            S.ctrl2_left = S.ctrl2_delay + 1;
        if (a == 0x106CUL) {                             /* TX done: the message is in memory */
            p_u32 d = (v >> 2);
            unsigned len = (unsigned)(S.mem[d + 2] | (S.mem[d + 3] << 8));

            if (S.mem[d] != 1u || S.mem[d + 1] != 0x30u)
                fw_message(S.mem[d], S.mem[d + 1], S.mem + d + 8, len - 8u);
        }
        if (a == 0x1070UL) {
            if (v & 2u) {                                /* RX done */
                S.mq_h++;
                present();
            }
        }
        break;
    case 0xC7:
    case 0xC8:
        S.addr = ((p_u32)c[0] << 16) | ((p_u32)c[1] << 8) | c[2];
        S.count = ((p_u32)c[3] << 16) | ((p_u32)c[4] << 8) | c[5];
        S.done = 0;
        push_resp(type, 0);
        if (type == 0xC8) {
            while (S.done < S.count) {
                size_t k = S.count - S.done;
                unsigned x;

                if (k > (size_t)S.packet)
                    k = (size_t)S.packet;
                push(0);
                push((unsigned char)(S.done + k >= S.count ? 0xF3 : (S.done == 0 ? 0xF1 : 0xF2)));
                for (i = 0; i < k; i++)
                    push(S.mem[S.addr + S.done + i]);
                if (S.crc) {
                    x = sim_crc16(S.mem + S.addr + S.done, k);
                    if (S.bad_crc16)
                        x ^= 1u;
                    push((unsigned char)(x >> 8));
                    push((unsigned char)x);
                }
                S.done += (p_u32)k;
            }
        } else {
            S.phase = 2;
            S.in_pk = 0;
        }
        break;
    case 0xCF:
        push(0);
        push(0);
        for (i = 0; i < 6; i++)
            push(0xFF);
        break;
    default:
        push_resp(type, 1);                              /* unsupported command */
        break;
    }
}

static size_t cmd_len(unsigned type)
{
    switch (type) {
    case 0xC4: case 0xCA: case 0xC5: case 0xC6: case 0xCF: return 4;
    case 0xC1: case 0xC2: return 6;
    case 0xC3: case 0xC7: case 0xC8: return 7;
    case 0xC9: return 8;
    default: return 4;
    }
}

static void sim_byte(unsigned char b)
{
    if (S.phase == 2) {
        if (!S.in_pk) {
            if ((b & 0xF0u) != 0xF0u)
                return;
            S.in_pk = 1;
            S.pn = 0;
            S.pwant = S.count - S.done;
            if (S.pwant > (size_t)S.packet)
                S.pwant = (size_t)S.packet;
            S.pk[0] = b;
            lg_hex(&b, 1);
            return;
        }
        S.pk[1u + S.pn++] = b;
        if (S.pn == S.pwant + (S.crc ? 2u : 0u)) {
            size_t k = S.pwant;
            unsigned order = (S.done + k >= S.count) ? 3u : (S.done == 0 ? 1u : 2u);
            int ok = 1;

            if (S.crc && (((unsigned)S.pk[1u + k] << 8) | S.pk[2u + k]) != sim_crc16(S.pk + 1, k))
                ok = 0;
            memcpy(S.mem + S.addr + S.done, S.pk + 1, k);
            S.done += (p_u32)k;
            S.in_pk = 0;
            push_resp(0xC0u | order, ok ? 0u : 4u);
            if (S.done >= S.count)
                S.phase = 0;
        }
        return;
    }
    if (S.phase == 0) {
        if ((b & 0xF0u) == 0xC0u) {
            S.cmd[0] = b;
            S.cn = 1;
            S.want = cmd_len(b) + (S.crc ? 1u : 0u);
            S.phase = 1;
        }
        return;
    }
    S.cmd[S.cn++] = b;
    if (S.cn == S.want) {
        S.phase = 0;
        do_command();
    }
}

static void sp_select(void *ctx, int on)
{
    (void)ctx;
    S.sel = on;
    if (on) {
        S.n_sel++;
    } else {                                             /* chip select released: the chip drops */
        S.phase = 0;                                     /* a half-received command and its answer */
        S.in_pk = 0;
        S.oh = S.ot = 0;
    }
}

static void sp_xfer(void *ctx, const unsigned char *tx, unsigned char *rx, size_t n)
{
    size_t i;
    unsigned char o;

    (void)ctx;
    for (i = 0; i < n; i++) {
        o = (S.oh < S.ot && !S.silent) ? S.out[S.oh++] : 0;
        if (S.oh == S.ot)
            S.oh = S.ot = 0;
        if (rx)
            rx[i] = o;
        if (!S.silent)
            sim_byte(tx ? tx[i] : 0);
    }
}

static void hw_reset(void *ctx, int level)
{
    (void)ctx;
    if (!level)
        S.resets++;
}

static int hw_irq(void *ctx)
{
    (void)ctx;
    return S.irq;
}

static void sim_reset(int crc, int lsb, int packet)
{
    memset(&S, 0, sizeof S);
    S.crc = crc;
    S.lsb = lsb;
    S.packet = packet;
    S.regs[1] = 1u;
    S.mq_h = S.mq_t = 0;
}

static ce_winc W;

static void setup(int crc, int lsb, int packet)
{
    ce_winc_cfg c;
    ce_winc_spi sp;
    ce_winc_hw hw;
    ce_winc_profile pr;

    sim_reset(crc, lsb, packet);
    ce_winc_cfg_defaults(&c);
    c.crc = (unsigned char)crc;
    c.rd_lsb_first = (unsigned char)lsb;
    c.data_packet = (unsigned)packet;
    c.poll_max = 50;
    memset(&sp, 0, sizeof sp);
    sp.select = sp_select;
    sp.xfer = sp_xfer;
    memset(&hw, 0, sizeof hw);
    hw.reset = hw_reset;
    hw.irq = hw_irq;
    memset(&pr, 0, sizeof pr);
    ce_winc_init(&W, &c, &sp, &hw, &pr);
}

/* ---------------------------------------------------------------- the tests */

static void t_crc(void)
{
    unsigned char m[9];
    unsigned char f[4];

    memcpy(m, "123456789", 9);
    EQ(ce_winc_crc16(m, 9), 0x29B1);                     /* CRC-16/CCITT-FALSE check value */
    EQ(ce_winc_crc16(m, 0), 0xFFFF);
    /* CRC7 with seed 0x7F, polynomial x^7+x^3+1, sent as crc<<1|1: bit 0 is always 1 */
    f[0] = 0xC4; f[1] = 0x80; f[2] = 0x01; f[3] = 0x00;
    EQ(ce_winc_crc7(f, 4) & 1u, 1);
    CHECK(ce_winc_crc7(f, 4) < 256u);
    /* a message followed by its own CRC byte does not give a fixed residue (the seed is
       not zero), but a flipped bit must change the result */
    f[1] = 0x81;
    CHECK(ce_winc_crc7(f, 4) != ce_winc_crc7((const unsigned char *)"\xC4\x80\x01\x00", 4));
    t_mix_u32(ce_winc_crc7(m, 9));
    t_mix_u32(ce_winc_crc16(m, 9));
}

static void t_spi_basic(void)
{
    p_u32 v = 0;
    unsigned char d[16];
    int i;

    setup(0, 0, 1024);
    S.regs[1] = 1u;
    EQ(ce_winc_reg_read(&W, 0x01u, &v), 0);
    EQ(v, 1);
    EQ(ce_winc_reg_write(&W, 0x01u, 3u), 0);
    EQ(S.regs[1], 3);
    EQ(ce_winc_write32(&W, 0x1074UL, 0x5678UL), 0);
    EQ(rd32(0x1074UL), 0x5678);
    EQ(ce_winc_read32(&W, 0x1074UL, &v), 0);
    EQ(v, 0x5678);
    CHECK(strcmp(S.log, "C4 80 01 00\nC3 80 01 00 00 00 03\nC9 00 10 74 00 00 56 78\n"
                        "CA 00 10 74\n") == 0);
    for (i = 0; i < 16; i++)
        d[i] = (unsigned char)(i * 3 + 1);
    memset(S.log, 0, sizeof S.log);
    EQ(ce_winc_dma_write(&W, 0x037AA0UL, d, 8), 0);
    CHECK(strcmp(S.log, "C7 03 7A A0 00 00 08\nF3\n") == 0);
    CHECK(memcmp(S.mem + 0x037AA0u, d, 8) == 0);
    memset(d, 0, sizeof d);
    EQ(ce_winc_dma_read(&W, 0x037AA0UL, d, 8), 0);
    EQ(d[0], 1);
    EQ(d[7], 22);
    t_mix(d, 8);
    /* byte order of read data */
    setup(0, 1, 1024);
    wr32mem(0x2000u, 0x11223344UL);
    S.mem[0x2000] = 0x11;
    EQ(ce_winc_read32(&W, 0x2000UL, &v), 0);
    EQ(v, 0x11223344UL);                                 /* sim sends LSB first, driver set so */
    setup(0, 0, 1024);
    wr32mem(0x2000u, 0x11223344UL);
    EQ(ce_winc_read32(&W, 0x2000UL, &v), 0);
    EQ(v, 0x11223344UL);
}

static void t_spi_crc_multi(void)
{
    static unsigned char a[2000], b[2000];
    int i, pk[3];
    int k;

    pk[0] = 256; pk[1] = 1024; pk[2] = 8192;
    for (k = 0; k < 3; k++) {
        setup(1, 0, pk[k]);
        for (i = 0; i < 2000; i++)
            a[i] = (unsigned char)(i * 7 + (i >> 8));
        EQ(ce_winc_dma_write(&W, 0x10000UL, a, 2000), 0);
        CHECK(memcmp(S.mem + 0x10000u, a, 2000) == 0);
        memset(b, 0, sizeof b);
        EQ(ce_winc_dma_read(&W, 0x10000UL, b, 2000), 0);
        CHECK(memcmp(a, b, 2000) == 0);
        if (k == 0)
            t_mix(b, 2000);
    }
    /* packet order nibbles on a 3-packet write: first, middle, last */
    setup(0, 0, 256);
    EQ(ce_winc_dma_write(&W, 0x10000UL, a, 600), 0);
    CHECK(strcmp(S.log, "C7 01 00 00 00 02 58\nF1\nF2\nF3\n") == 0);
    /* a corrupted data CRC16 is reported */
    setup(1, 0, 1024);
    S.bad_crc16 = 1;
    EQ(ce_winc_dma_read(&W, 0x10000UL, b, 100), CE_WINC_ERR_CRC);
    S.bad_crc16 = 1;
    {
        p_u32 v;

        EQ(ce_winc_read32(&W, 0x10000UL, &v), CE_WINC_ERR_CRC);
    }
}

static void t_spi_errors(void)
{
    p_u32 v;
    unsigned char d[4];

    setup(0, 0, 1024);
    S.silent = 1;
    EQ(ce_winc_read32(&W, 0x1000UL, &v), CE_WINC_ERR_RSP);
    EQ(ce_winc_write32(&W, 0x1000UL, 1), CE_WINC_ERR_RSP);
    setup(0, 0, 1024);
    S.err_state = 1;                                    /* unsupported command */
    EQ(ce_winc_read32(&W, 0x1000UL, &v), CE_WINC_ERR_STATE);
    EQ(ce_winc_dma_read(&W, 0x1000UL, d, 4), CE_WINC_ERR_STATE);
    EQ(S.sel, 0);                                       /* chip select released on errors */
    setup(0, 0, 1024);
    EQ(ce_winc_dma_read(&W, 0x1000UL, d, 0), CE_WINC_ERR_SIZE);
    /* the module checks the command CRC7: a driver without CRC against a module with it
       gets no valid answer (the sim reads the wrong byte as CRC and answers state 3) */
    setup(1, 0, 1024);
    W.cfg.crc = 0;
    {
        int r = ce_winc_read32(&W, 0x1000UL, &v);

        CHECK(r != 0);
    }
    setup(0, 0, 1024);
    EQ(ce_winc_soft_reset(&W), 0);
    CHECK(strcmp(S.log, "CF FF FF FF\n") == 0);
    setup(0, 0, 1024);
    S.silent = 1;
    EQ(ce_winc_soft_reset(&W), CE_WINC_ERR_RSP);
    setup(0, 0, 1024);
    W.spi.xfer = 0;
    EQ(ce_winc_read32(&W, 0x1000UL, &v), CE_WINC_ERR_BUS);
}

/* the scan request of the documentation's example 14.3.1 (group 1, opcode 0x30, 4 control
   bytes), as the driver does it */
static void t_hif_send(void)
{
    ce_winc_req r;
    static const char expect[] =
        "C4 80 01 00\n"                       /* wake: read reg 1 */
        "C3 80 01 00 00 00 03\n"              /* set bit 1 */
        "C4 80 0F 00\n"                       /* clock status */
        "C9 00 10 74 00 00 56 78\n"           /* WAKE_REG = 0x5678 */
        "C9 00 10 8C 00 0C 30 01\n"           /* NMI_STATE_REG: length 12, op 0x30, group 1 */
        "C9 00 10 78 00 00 00 02\n"           /* interrupt the chip */
        "CA 00 10 78\n"                       /* poll for the DMA address */
        "CA 15 04 00\n"                       /* the DMA address register */
        "C7 03 7A A0 00 00 08\n"
        "F3\n"
        "C7 03 7A A8 00 00 04\n"
        "F3\n"
        "C9 00 10 6C 00 0D EA 82\n"           /* TX done: (0x037AA0 << 2) | 2 */
        "C9 00 10 74 00 00 43 21\n"           /* sleep */
        "C4 80 01 00\n"
        "C3 80 01 00 00 00 01\n";

    setup(0, 0, 1024);
    memset(&r, 0, sizeof r);
    r.group = 1;
    r.op = 0x30;
    r.ctrl[0] = 0xAA; r.ctrl[1] = 0xBB; r.ctrl[2] = 0xCC; r.ctrl[3] = 0xDD;
    r.ctrl_n = 4;
    EQ(ce_winc_hif_send(&W, &r), 0);
    CHECK(strcmp(S.log, expect) == 0);
    EQ(S.mem[0x037AA0], 1);
    EQ(S.mem[0x037AA1], 0x30);
    EQ(S.mem[0x037AA2], 12);
    EQ(S.mem[0x037AA8], 0xAA);
    EQ(S.mem[0x037AAB], 0xDD);
    EQ(S.regs[1], 1);                                    /* the chip may sleep again */
    EQ(W.n_tx, 1);
    t_mix((const unsigned char *)S.log, strlen(S.log));
    /* a control length beyond the buffer is refused */
    r.ctrl_n = CE_WINC_CTRL_MAX + 1u;
    EQ(ce_winc_hif_send(&W, &r), CE_WINC_ERR_SIZE);
    r.ctrl_n = 4;
    /* a data buffer that starts beyond the control buffer: header length 8 + 12 + 3 = 23 */
    setup(0, 0, 1024);
    r.data = (const unsigned char *)"xyz";
    r.data_n = 3;
    r.data_off = 12;
    EQ(ce_winc_hif_send(&W, &r), 0);
    EQ(S.mem[0x037AA2], 23);
    EQ(S.mem[0x037AA3], 0);
    EQ(S.mem[0x037AA8], 0xAA);                           /* control buffer at +8 */
    EQ(S.mem[0x037AAB], 0xDD);
    EQ(S.mem[0x037AAC], 0);                              /* the gap stays untouched */
    EQ(S.mem[0x037AB3], 0);
    EQ(S.mem[0x037AB4], 'x');                            /* data at +8 + 12 */
    EQ(S.mem[0x037AB6], 'z');
    CHECK(strstr(S.log, "C9 00 10 8C 00 17 30 01\n") != 0);      /* the length word */
    CHECK(strstr(S.log, "C7 03 7A B4 00 00 03\n") != 0);
    /* data_off below ctrl_n is not an overlap: the data follows the control buffer */
    setup(0, 0, 1024);
    r.data_off = 2;
    EQ(ce_winc_hif_send(&W, &r), 0);
    EQ(S.mem[0x037AA2], 15);
    EQ(S.mem[0x037AAC], 'x');
    r.data = 0;
    r.data_n = 0;
    r.data_off = 0;
    /* the chip never clears the request bit */
    setup(0, 0, 1024);
    S.ctrl2_stuck = 1;
    S.ctrl2_delay = 1000;
    EQ(ce_winc_hif_send(&W, &r), CE_WINC_ERR_TIMEOUT);
    CHECK(strstr(S.log, "C9 00 10 74 00 00 43 21") != 0);   /* it still goes back to sleep */
    /* the chip needs a few polls */
    setup(0, 0, 1024);
    S.ctrl2_delay = 3;
    EQ(ce_winc_hif_send(&W, &r), 0);
    /* too long */
    r.data = S.mem;
    r.data_n = 70000;
    EQ(ce_winc_hif_send(&W, &r), CE_WINC_ERR_SIZE);
}

/* the receive of the documentation's example 14.3.2: a 12 byte message from the firmware */
static void t_hif_recv(void)
{
    static const unsigned char pl[4] = { 1, 2, 3, 4 };
    ce_winc_msg m;

    setup(0, 0, 1024);
    EQ(ce_winc_hif_recv(&W, &m), 0);                     /* irq line idle */
    CHECK(strlen(S.log) == 0);
    to_host(1, 0x31, pl, 4);
    present();
    memset(&m, 0, sizeof m);
    EQ(ce_winc_hif_recv(&W, &m), 1);
    EQ(m.group, 1);
    EQ(m.op, 0x31);
    EQ(m.len, 12);
    EQ(m.payload_n, 4);
    CHECK(memcmp(m.payload, pl, 4) == 0);
    CHECK(strstr(S.log, "C9 00 10 70 00 00 00 30\n"          /* clear the interrupt bit */
                        "CA 00 10 84\n"                      /* the message address */
                        "C8 03 7A B0 00 00 08\n"             /* the header */
                        "C8 03 7A B8 00 00 04\n"             /* the payload at +8 */
                        "CA 00 10 70\n"
                        "C9 00 10 70 00 00 00 32\n") != 0);  /* RX done */
    EQ(S.irq, 0);
    EQ(W.n_rx, 1);
    t_mix((const unsigned char *)S.log, strlen(S.log));
    /* a message without payload, and two in a row */
    to_host(1, 0x40, pl, 0);
    to_host(1, 0x41, pl, 2);
    present();
    EQ(ce_winc_hif_recv(&W, &m), 1);
    EQ(m.op, 0x40);
    EQ(m.payload_n, 0);
    EQ(S.irq, 1);
    EQ(ce_winc_hif_recv(&W, &m), 1);
    EQ(m.op, 0x41);
    EQ(m.payload_n, 2);
    EQ(S.irq, 0);
    /* too long for the buffer: refused but acknowledged, the chip does not stall */
    {
        static unsigned char big[690];

        setup(0, 0, 1024);
        S.msgq_n[0] = 0;
        to_host(2, 9, big, 650);
        memcpy(S.mem + 0x037AB0u, S.msgq[0], 700);
        S.regs[0] = 1u | (658u << 2);
        wr32mem(0x1070u, S.regs[0]);
        wr32mem(0x1084u, 0x037AB0UL);
        S.irq = 1;
        EQ(ce_winc_hif_recv(&W, &m), CE_WINC_RECV_SKIPPED);
        CHECK(strstr(S.log, "C9 00 10 70 00 00 0A 4A") != 0);
        EQ(W.n_drop, 1);
        EQ(W.n_rx, 0);
    }
}

/* ---- the socket service with the test's own message layout */

static int pr_no_accept, pr_no_close;

static int pr_build(void *ctx, int kind, const ce_winc_cfg *c, int sock, unsigned arg,
                    ce_winc_req *r)
{
    (void)ctx;
    r->group = 0x7E;
    r->op = (unsigned char)kind;
    if (kind == CE_WINC_RQ_CLOSE && pr_no_close)
        return 0;
    if (kind == CE_WINC_RQ_ACCEPT && pr_no_accept)
        return 2;                                        /* a real profile has no such message */
    switch (kind) {
    case CE_WINC_RQ_AP:
        r->ctrl[0] = c->channel;
        memcpy(r->ctrl + 1, c->ssid, 33);
        r->ctrl_n = 34;
        break;
    case CE_WINC_RQ_BIND:
        r->ctrl[0] = (unsigned char)sock;
        r->ctrl[1] = (unsigned char)(c->port & 0xFFu);
        r->ctrl[2] = (unsigned char)(c->port >> 8);
        r->ctrl_n = 3;
        break;
    default:
        r->ctrl[0] = (unsigned char)sock;
        r->ctrl[1] = (unsigned char)(arg & 0xFFu);
        r->ctrl[2] = (unsigned char)(arg >> 8);
        r->ctrl_n = 3;
        break;
    }
    return 1;
}

/* two's complement decoding without out-of-range conversions */
static int sbyte(unsigned char b)
{
    return b >= 0x80u ? (int)b - 0x100 : (int)b;
}

static int s16(unsigned char lo, unsigned char hi)
{
    unsigned v = (unsigned)lo | ((unsigned)hi << 8);

    return v >= 0x8000u ? (int)v - 0x10000 : (int)v;
}

static void pr_parse(void *ctx, const ce_winc_msg *m, ce_winc_ev *ev)
{
    (void)ctx;
    ev->kind = CE_WINC_EV_NONE;
    if (m->group != 0x7E)
        return;
    switch (m->op) {
    case 0x82: ev->kind = CE_WINC_EV_BIND; ev->status = m->payload[1]; break;
    case 0x83: ev->kind = CE_WINC_EV_LISTEN; ev->status = m->payload[1]; break;
    case 0x84:
        ev->kind = CE_WINC_EV_ACCEPT;
        ev->sock = sbyte(m->payload[0]);
        break;
    case 0x85:                                           /* recv: sock, n(2), remaining(2), data */
        ev->kind = CE_WINC_EV_RECV;
        ev->sock = sbyte(m->payload[0]);
        ev->n = s16(m->payload[1], m->payload[2]);
        ev->remaining = (unsigned)(m->payload[3] | (m->payload[4] << 8));
        ev->data = m->payload + 5;
        break;
    case 0x86: ev->kind = CE_WINC_EV_SEND; ev->sock = sbyte(m->payload[0]); break;
    default: break;
    }
}

static int pr_check_calls, pr_check_result;

static int pr_check(void *ctx, ce_winc *w)
{
    (void)ctx;
    (void)w;
    pr_check_calls++;
    return pr_check_result;
}

static p_u32 now;

static void run(unsigned ms)
{
    unsigned i;

    for (i = 0; i < ms; i++) {
        now++;
        ce_winc_poll(&W, now);
        present();
        /* a pending accept is answered by the test through client_connect() */
    }
}

static void setup_service(void)
{
    ce_winc_cfg c;
    ce_winc_spi sp;
    ce_winc_hw hw;
    ce_winc_profile pr;

    sim_reset(0, 0, 1024);
    now = 100;
    ce_winc_cfg_defaults(&c);
    c.poll_max = 50;
    memset(&sp, 0, sizeof sp);
    sp.select = sp_select;
    sp.xfer = sp_xfer;
    memset(&hw, 0, sizeof hw);
    hw.reset = hw_reset;
    hw.irq = hw_irq;
    memset(&pr, 0, sizeof pr);
    pr.build = pr_build;
    pr.parse = pr_parse;
    pr.check = pr_check;
    pr_check_calls = 0;
    pr_check_result = 0;
    ce_winc_init(&W, &c, &sp, &hw, &pr);
}

static void client_connect(int sock)
{
    unsigned char r[1];

    r[0] = (unsigned char)sock;
    S.accept_wait = 0;
    to_host(0x7E, 0x84, r, 1);
    present();
}

/* the client sends bytes: delivered as receive events limited by the outstanding recv size */
static void client_send(const unsigned char *p, size_t n)
{
    unsigned char r[5 + 600];
    size_t k;
    size_t left = n;

    while (left) {
        k = left;
        if (k > (size_t)S.rx_want)
            k = (size_t)S.rx_want;
        if (k == 0)
            break;
        r[0] = 3;
        r[1] = (unsigned char)(k & 0xFFu);
        r[2] = (unsigned char)(k >> 8);
        r[3] = (unsigned char)((left - k) & 0xFFu);
        r[4] = (unsigned char)((left - k) >> 8);
        memcpy(r + 5, p + (n - left), k);
        S.rx_want = 0;
        to_host(0x7E, 0x85, r, 5 + k);
        present();
        left -= k;
        run(3);
        if (S.rx_want == 0)
            break;
    }
}

static void client_close(void)
{
    unsigned char r[5];

    r[0] = 3; r[1] = 0xFF; r[2] = 0xFF; r[3] = 0; r[4] = 0;
    to_host(0x7E, 0x85, r, 5);
    present();
}

static void ts_frame(unsigned char *f, size_t *fn, const unsigned char *pl, size_t n)
{
    p_u32 c = ce_crc32(0, pl, n);

    ce_wr16be(f, (p_u32)n);
    memcpy(f + 2, pl, n);
    p_store_u32be(f + 2 + n, c);
    *fn = n + 6;
}

static void och(void *ctx, unsigned char *buf, size_t off, size_t n)
{
    size_t i;

    (void)ctx;
    for (i = 0; i < n; i++)
        buf[i] = (unsigned char)(off + i);
}

static unsigned char page[64];

static void page_rd(void *ctx, int pg, size_t off, unsigned char *out, size_t n)
{
    (void)ctx;
    (void)pg;
    memcpy(out, page + off, n);
}

static int page_wr(void *ctx, int pg, size_t off, const unsigned char *in, size_t n)
{
    (void)ctx;
    (void)pg;
    memcpy(page + off, in, n);
    return CE_TS_OK;
}

static void recv_event(int sock, const unsigned char *p, size_t n, unsigned remaining);

static void t_service(void)
{
    static ce_ts ts;
    ce_ts_hooks h;
    unsigned char fr[64], q[1];
    size_t fn;
    int i;

    setup_service();
    ce_winc_start(&W, now);
    EQ(W.state, CE_WINC_ST_RST_LOW);
    EQ(S.resets, 1);
    run(9);
    EQ(W.state, CE_WINC_ST_RST_LOW);                     /* 10 ms low */
    run(1);
    EQ(W.state, CE_WINC_ST_RST_HIGH);
    run(10);
    EQ(W.state, CE_WINC_ST_BOOT);
    run(W.cfg.boot_ms);
    EQ(pr_check_calls, 1);
    EQ(W.state, CE_WINC_ST_BIND);
    /* rusEFI's access point: open, channel 1, "FOME EFI"; listener on port 17999 */
    EQ(S.ap_seen, 1);
    EQ(S.channel, 1);
    CHECK(strcmp(S.ssid, "FOME EFI") == 0);
    EQ(S.bind_port, 17999);
    run(6);
    EQ(S.listening, 1);
    EQ(W.state, CE_WINC_ST_ACCEPT);
    EQ(S.accept_wait, 1);
    EQ(ce_winc_connected(&W), 0);
    client_connect(3);
    run(5);
    EQ(W.state, CE_WINC_ST_UP);
    EQ(ce_winc_connected(&W), 1);
    EQ(S.rx_want, 1);                                    /* rusEFI: the first recv is 1 byte */

    memset(&h, 0, sizeof h);
    h.page_size[0] = sizeof page;
    h.page_read = page_rd;
    h.page_write = page_wr;
    h.signature = "cefi test";
    h.och = och;
    ce_ts_init(&ts, &h);
    q[0] = 'Q';
    ts_frame(fr, &fn, q, 1);
    client_send(fr, fn);
    for (i = 0; i < 20; i++) {
        run(1);
        ce_winc_ts_service(&W, &ts, now);
    }
    /* the signature answer: length, status 0, text, CRC32 */
    EQ(S.client_n, 2 + 10 + 4);
    EQ(ce_rd16be(S.client_got), 10);
    EQ(S.client_got[2], 0);
    CHECK(memcmp(S.client_got + 3, "cefi test", 9) == 0);
    EQ(p_load_u32be(S.client_got + 12), ce_crc32(0, S.client_got + 2, 10));
    t_mix(S.client_got, S.client_n);
    EQ(S.rx_want, 1);                                    /* remaining 0: "always try to read at least 1 byte" */

    /* a long answer goes out in pieces of send_max, one send outstanding at a time */
    W.cfg.send_max = 8;
    S.client_n = 0;
    S.n_sends = 0;
    {
        unsigned char big[300];
        size_t k;

        for (k = 0; k < sizeof big; k++)
            big[k] = (unsigned char)k;
        memcpy(ts.tx, big, 100);
        ts.txn = 100;
        for (i = 0; i < 100; i++) {
            run(1);
            ce_winc_ts_service(&W, &ts, now);
        }
        EQ(ts.txn, 0);
        EQ(S.client_n, 100);
        EQ(S.n_sends, 13);                               /* 12 x 8 + 4 */
        CHECK(memcmp(S.client_got, big, 100) == 0);
        t_mix(S.client_got, 100);
    }
    EQ(ce_winc_write(&W, (const unsigned char *)"x", 0), 0);

    /* the client goes away: the socket is closed, the queue dropped, and we accept again */
    client_close();
    run(5);
    EQ(S.closed, 1);
    EQ(W.state, CE_WINC_ST_ACCEPT);
    EQ(W.rx_n, 0);
    EQ(S.accept_wait, 1);
    ce_winc_ts_service(&W, &ts, now);
    EQ(ts.rxn, 0);
    EQ(ce_winc_write(&W, (const unsigned char *)"x", 1), 0);
    client_connect(4);
    run(5);
    EQ(ce_winc_connected(&W), 1);

    /* client 4 sends half a frame, then client 5 replaces it (a reconnect without FIN):
       the half frame is gone, client 5's 'Q' gets the signature */
    ce_winc_ts_service(&W, &ts, now);
    recv_event(4, fr, 3, 0);
    ce_winc_ts_service(&W, &ts, now);
    EQ(ts.rxn, 3);
    client_connect(5);
    run(5);
    EQ(W.csock, 5);
    ce_winc_ts_service(&W, &ts, now);
    EQ(ts.rxn, 0);
    S.client_n = 0;
    recv_event(5, fr, fn, 0);
    for (i = 0; i < 20; i++) {
        run(1);
        ce_winc_ts_service(&W, &ts, now);
    }
    EQ(S.client_n, 2 + 10 + 4);
    EQ(ce_rd16be(S.client_got), 10);
    EQ(S.client_got[2], 0);
    CHECK(memcmp(S.client_got + 3, "cefi test", 9) == 0);
    EQ(p_load_u32be(S.client_got + 12), ce_crc32(0, S.client_got + 2, 10));

    /* a response half sent to client 5 is not continued to client 6 */
    W.cfg.send_max = 8;
    for (fn = 0; fn < 100; fn++)
        ts.tx[fn] = (unsigned char)fn;
    ts.txn = 100;
    ce_winc_ts_service(&W, &ts, now);
    EQ(W.sending, 1);
    client_connect(6);
    run(5);
    EQ(W.csock, 6);
    S.client_n = 0;
    S.n_sends = 0;
    for (i = 0; i < 60; i++) {
        run(1);
        ce_winc_ts_service(&W, &ts, now);
    }
    EQ(S.client_n, 0);
    EQ(S.n_sends, 0);
    EQ(ts.txn, 0);
    EQ(W.link.off, 0);

    /* a late send-done of the old socket does not release client 7's outstanding send */
    S.mute |= 4;
    client_connect(7);
    run(5);
    EQ(W.csock, 7);
    EQ(ce_winc_write(&W, (const unsigned char *)"x", 1), 1);
    EQ(W.sending, 1);
    fr[0] = 6; fr[1] = 0; fr[2] = 0;
    to_host(0x7E, 0x86, fr, 3);
    present();
    run(3);
    EQ(W.sending, 1);
    EQ(ce_winc_write(&W, (const unsigned char *)"y", 1), 0);
    fr[0] = 7;
    to_host(0x7E, 0x86, fr, 3);
    present();
    run(3);
    EQ(W.sending, 0);
    EQ(W.n_err, 0);
    S.mute &= ~4;
}

static void bring_up(void);

static void t_service_fail(void)
{
    setup_service();
    S.bind_status = 1;
    ce_winc_start(&W, now);
    run(10 + 10 + W.cfg.boot_ms + 10);
    EQ(W.state, CE_WINC_ST_FAIL);
    EQ(W.last_err, CE_WINC_ERR_STATE);
    EQ(W.n_err, 1);
    run(W.cfg.retry_ms - 20);
    EQ(W.state, CE_WINC_ST_FAIL);
    run(30);
    CHECK(W.state != CE_WINC_ST_FAIL);                   /* started over: a second reset pulse */
    EQ(S.resets, 2);
    /* the firmware version check refuses */
    setup_service();
    pr_check_result = 1;
    ce_winc_start(&W, now);
    run(10 + 10 + W.cfg.boot_ms + 2);
    EQ(W.state, CE_WINC_ST_FAIL);
    EQ(W.last_err, CE_WINC_ERR_PROFILE);
    EQ(S.ap_seen, 0);
    /* no profile: nothing can be built */
    setup_service();
    W.prof.build = 0;
    ce_winc_start(&W, now);
    run(10 + 10 + W.cfg.boot_ms + 2);
    EQ(W.state, CE_WINC_ST_FAIL);
    EQ(W.last_err, CE_WINC_ERR_PROFILE);
    /* the module stops answering */
    setup_service();
    ce_winc_start(&W, now);
    run(10 + 10 + W.cfg.boot_ms + 2);
    S.silent = 1;
    S.irq = 1;
    run(3);
    EQ(W.state, CE_WINC_ST_FAIL);
    EQ(W.last_err, CE_WINC_ERR_RSP);
    /* the CLOSE request cannot be built: the link fails, whether a client closes or a new one
       replaces it */
    setup_service();
    bring_up();
    pr_no_close = 1;
    client_close();
    run(3);
    EQ(W.state, CE_WINC_ST_FAIL);
    EQ(W.last_err, CE_WINC_ERR_PROFILE);
    EQ(W.n_err, 1);
    setup_service();
    bring_up();
    pr_no_close = 1;
    client_connect(4);
    run(3);
    EQ(W.state, CE_WINC_ST_FAIL);
    EQ(W.last_err, CE_WINC_ERR_PROFILE);
    EQ(W.n_err, 1);
    pr_no_close = 0;
    /* not started: nothing happens */
    setup_service();
    run(100);
    EQ(W.state, CE_WINC_ST_OFF);
    EQ(S.n_sel, 0);
}


/* bring the service up to a connected client on socket 3 */
static void bring_up(void)
{
    ce_winc_start(&W, now);
    run(10 + 10 + W.cfg.boot_ms + 20);
    client_connect(3);
    run(5);
}

static void recv_event(int sock, const unsigned char *p, size_t n, unsigned remaining)
{
    unsigned char r[5 + 600];

    r[0] = (unsigned char)sock;
    r[1] = (unsigned char)(n & 0xFFu);
    r[2] = (unsigned char)(n >> 8);
    r[3] = (unsigned char)(remaining & 0xFFu);
    r[4] = (unsigned char)(remaining >> 8);
    if (n)
        memcpy(r + 5, p, n);
    to_host(0x7E, 0x85, r, 5 + n);
    present();
    run(3);
}

/* a profile without an accept message, a second client, big and odd events */
static void t_service_misc(void)
{
    static unsigned char buf[700];
    unsigned char r[1];
    size_t i;

    setup_service();
    pr_no_accept = 1;
    bring_up();
    EQ(W.state, CE_WINC_ST_UP);
    EQ(W.n_err, 0);
    EQ(S.accept_wait, 0);                                /* no accept request went out */
    EQ(S.rx_want, 1);

    /* an event for another socket is ignored, so is a send-done with nothing outstanding */
    buf[0] = 'a';
    recv_event(5, buf, 1, 0);
    EQ(W.rx_n, 0);
    EQ(S.n_recv_req, 1);
    to_host(0x7E, 0x86, buf, 3);
    present();
    run(3);
    EQ(W.state, CE_WINC_ST_UP);
    EQ(W.sending, 0);
    EQ(W.n_err, 0);

    /* remaining 1000: the next recv asks for 512 at most */
    recv_event(3, buf, 1, 1000);
    EQ(W.rx_n, 1);
    EQ(S.rx_want, 512);
    /* the queue holds 512 bytes, the rest is dropped (rusEFI: iqPutI on a full queue) */
    for (i = 0; i < 600; i++)
        buf[i] = (unsigned char)i;
    recv_event(3, buf, 500, 0);
    EQ(W.rx_n, 501);
    recv_event(3, buf, 100, 0);
    EQ(W.rx_n, 512);
    CHECK(memcmp(W.rxq + 501, buf, 11) == 0);
    EQ(W.state, CE_WINC_ST_UP);

    /* a message of 650 payload bytes is not fatal: acknowledged, counted, the link stays up */
    memset(buf, 7, sizeof buf);
    to_host(0x7E, 0x85, buf, 650);
    present();
    run(5);
    EQ(W.state, CE_WINC_ST_UP);
    EQ(W.n_drop, 1);
    EQ(W.n_err, 0);
    EQ(W.rx_n, 512);
    to_host(0x7E, 0x99, buf, 650);                       /* an unrelated big event too */
    present();
    run(5);
    EQ(W.state, CE_WINC_ST_UP);
    EQ(W.n_drop, 2);
    EQ(W.n_err, 0);
    recv_event(3, buf, 1, 0);                            /* and it still works */
    EQ(S.n_recv_req, 5);

    /* a second client replaces the first: the old socket is closed, the queue starts over */
    r[0] = 4;
    to_host(0x7E, 0x84, r, 1);
    present();
    run(5);
    EQ(W.csock, 4);
    EQ(S.closed, 1);
    EQ(W.rx_n, 0);
    EQ(W.state, CE_WINC_ST_UP);
    /* the new client goes away: back to waiting, still no accept message */
    r[0] = 4; buf[0] = 4; buf[1] = 0xFF; buf[2] = 0xFF; buf[3] = 0; buf[4] = 0;
    to_host(0x7E, 0x85, buf, 5);
    present();
    run(5);
    EQ(W.state, CE_WINC_ST_ACCEPT);
    EQ(S.accept_wait, 0);
    EQ(W.n_err, 0);
    client_connect(6);
    run(5);
    EQ(W.csock, 6);
    EQ(W.state, CE_WINC_ST_UP);
    pr_no_accept = 0;
}

/* the waits have a limit */
static void t_service_timeout(void)
{
    unsigned char r[1];

    setup_service();
    S.mute = 1;                                          /* no bind event */
    ce_winc_start(&W, now);
    run(10 + 10 + W.cfg.boot_ms + 20);
    EQ(W.state, CE_WINC_ST_BIND);
    run(W.cfg.event_ms - 100);
    EQ(W.state, CE_WINC_ST_BIND);
    run(150);
    EQ(W.state, CE_WINC_ST_FAIL);
    EQ(W.last_err, CE_WINC_ERR_TIMEOUT);

    setup_service();
    S.mute = 2;                                          /* no listen event */
    ce_winc_start(&W, now);
    run(10 + 10 + W.cfg.boot_ms + 20);
    EQ(W.state, CE_WINC_ST_LISTEN);
    run(W.cfg.event_ms + 20);
    EQ(W.state, CE_WINC_ST_FAIL);
    EQ(W.last_err, CE_WINC_ERR_TIMEOUT);

    setup_service();
    S.mute = 4;                                          /* a send-done event that never comes */
    bring_up();
    EQ(W.state, CE_WINC_ST_UP);
    EQ(ce_winc_write(&W, (const unsigned char *)"hi", 2), 2);
    EQ(ce_winc_tx_ready(&W), 0);
    run(W.cfg.event_ms - 100);
    EQ(W.state, CE_WINC_ST_UP);
    run(150);
    EQ(W.state, CE_WINC_ST_FAIL);
    EQ(W.last_err, CE_WINC_ERR_TIMEOUT);
    EQ(ce_winc_tx_ready(&W), 0);
    /* an idle connection never times out */
    setup_service();
    bring_up();
    run(3 * W.cfg.event_ms);
    EQ(W.state, CE_WINC_ST_UP);
    (void)r;
}

/* the CRC setting is probed at boot */
static void t_service_probe(void)
{
    setup_service();
    ce_winc_start(&W, now);
    run(10 + 10 + W.cfg.boot_ms + 20);
    EQ(W.crc_probe, 1);                                  /* the sim answers without CRC */
    EQ(W.cfg.crc, 0);
    EQ(W.state, CE_WINC_ST_ACCEPT);

    setup_service();
    S.crc = 1;                                           /* a module with CRC on */
    ce_winc_start(&W, now);
    run(10 + 10 + W.cfg.boot_ms + 20);
    EQ(W.crc_probe, 2);
    EQ(W.cfg.crc, 1);
    EQ(W.state, CE_WINC_ST_ACCEPT);                      /* and the whole bring-up works with it */
    client_connect(3);
    run(5);
    EQ(W.state, CE_WINC_ST_UP);

    setup_service();
    S.silent = 1;                                        /* no answer either way */
    ce_winc_start(&W, now);
    run(10 + 10 + W.cfg.boot_ms + 5);
    EQ(W.crc_probe, -1);
    EQ(W.state, CE_WINC_ST_FAIL);
    EQ(W.last_err, CE_WINC_ERR_RSP);
    EQ(W.cfg.crc, 0);
}

/* ---- the firmware updater protocol */

typedef struct ramflash {
    unsigned char m[4096];
    int fail;
    p_u32 erased;
} ramflash;

static ramflash RF;

static int rf_read(void *ctx, unsigned char *dst, p_u32 a, p_u32 n)
{
    (void)ctx;
    if (RF.fail || a + n > sizeof RF.m)
        return -1;
    memcpy(dst, RF.m + a, n);
    return 0;
}

static int rf_write(void *ctx, const unsigned char *src, p_u32 a, p_u32 n)
{
    (void)ctx;
    if (RF.fail || a + n > sizeof RF.m)
        return -1;
    memcpy(RF.m + a, src, n);
    return 0;
}

static int rf_erase(void *ctx, p_u32 a, p_u32 n)
{
    (void)ctx;
    if (RF.fail || a + n > sizeof RF.m)
        return -1;
    memset(RF.m + a, 0xFF, n);
    RF.erased += n;
    return 0;
}

static size_t upd_pkt(unsigned char *f, unsigned cmd, p_u32 a, p_u32 arg, const unsigned char *pl,
                      size_t n)
{
    f[0] = (unsigned char)cmd;
    p_store_u32be(f + 1, a);
    p_store_u32be(f + 5, arg);
    f[9] = (unsigned char)(n >> 8);
    f[10] = (unsigned char)n;
    if (n)
        memcpy(f + 11, pl, n);
    return 11 + n;
}

static void t_updater(void)
{
    static ce_wupd u;
    ce_wupd_flash fl;
    unsigned char f[400], pl[300];
    size_t n, i, took;

    memset(&RF, 0, sizeof RF);
    memset(&fl, 0, sizeof fl);
    fl.read = rf_read;
    fl.write = rf_write;
    fl.erase = rf_erase;
    ce_wupd_init(&u, &fl);

    n = upd_pkt(f, 0x99, 0x11223344UL, 0x55667788UL, 0, 0);
    EQ(ce_wupd_rx(&u, f, n), n);
    EQ(u.on, 6);
    CHECK(memcmp(u.out, "v10000", 6) == 0);
    u.on = 0;
    n = upd_pkt(f, 0x99, 1, 2, 0, 0);                    /* wrong magic: no answer */
    ce_wupd_rx(&u, f, n);
    EQ(u.on, 0);
    n = upd_pkt(f, 0x50, 0, 0, 0, 0);
    ce_wupd_rx(&u, f, n);
    EQ(u.on, 2);
    EQ(u.out[0], 1);
    EQ(u.out[1], 0);                                     /* 256, network order */
    u.on = 0;

    /* erase, write, read back */
    n = upd_pkt(f, 0x03, 0x100, 0x200, 0, 0);
    ce_wupd_rx(&u, f, n);
    CHECK(memcmp(u.out, "OK", 2) == 0);
    EQ(RF.erased, 0x200);
    EQ(RF.m[0x100], 0xFF);
    u.on = 0;
    for (i = 0; i < 200; i++)
        pl[i] = (unsigned char)(i ^ 0x5A);
    n = upd_pkt(f, 0x02, 0x120, 0, pl, 200);
    /* byte by byte, as a serial port delivers it */
    for (i = 0; i < n; i++)
        EQ(ce_wupd_rx(&u, f + i, 1), 1);
    CHECK(memcmp(u.out, "OK", 2) == 0);
    CHECK(memcmp(RF.m + 0x120, pl, 200) == 0);
    u.on = 0;
    n = upd_pkt(f, 0x01, 0x120, 200, 0, 0);
    ce_wupd_rx(&u, f, n);
    EQ(u.on, 202);
    CHECK(memcmp(u.out, pl, 200) == 0);
    CHECK(memcmp(u.out + 200, "OK", 2) == 0);
    t_mix(u.out, u.on);
    u.on = 0;

    /* a READ that carries a payload: rusEFI reads and discards it, the answer is the same */
    {
        unsigned char junk[4] = { 9, 9, 9, 9 };

        n = upd_pkt(f, 0x01, 0x120, 200, junk, 4);
        EQ(ce_wupd_rx(&u, f, n), n);
        EQ(u.on, 202);
        CHECK(memcmp(u.out, pl, 200) == 0);
        CHECK(memcmp(u.out + 200, "OK", 2) == 0);
        u.on = 0;
    }

    /* while a reply is pending no more input is taken */
    n = upd_pkt(f, 0x50, 0, 0, 0, 0);
    memcpy(f + n, f, n);
    took = ce_wupd_rx(&u, f, 2 * n);
    EQ(took, n);
    EQ(u.on, 2);
    u.on = 0;
    EQ(ce_wupd_rx(&u, f + took, n), n);
    EQ(u.on, 2);
    u.on = 0;

    /* failures answer ER; limits rusEFI would overflow on */
    RF.fail = 1;
    n = upd_pkt(f, 0x01, 0, 16, 0, 0);
    ce_wupd_rx(&u, f, n);
    CHECK(memcmp(u.out, "ER", 2) == 0);
    EQ(u.on, 2);
    u.on = 0;
    RF.fail = 0;
    n = upd_pkt(f, 0x01, 0, 300, 0, 0);
    ce_wupd_rx(&u, f, n);
    CHECK(memcmp(u.out, "ER", 2) == 0);
    u.on = 0;
    {
        static unsigned char big[300];

        n = upd_pkt(f, 0x02, 0, 0, big, 0);
        f[9] = 0x01; f[10] = 0x2C;                       /* announces 300 payload bytes */
        EQ(ce_wupd_rx(&u, f, n), n);
        for (i = 0; i < 300; i++)
            ce_wupd_rx(&u, big, 1);
        CHECK(memcmp(u.out, "ER", 2) == 0);
        u.on = 0;
    }
    n = upd_pkt(f, 0x77, 0, 0, 0, 0);                    /* unknown command: silent */
    ce_wupd_rx(&u, f, n);
    EQ(u.on, 0);
    EQ(u.n_cmd, 13);
}

void test_winc(void)
{
    t_crc();
    t_spi_basic();
    t_spi_crc_multi();
    t_spi_errors();
    t_hif_send();
    t_hif_recv();
    t_service();
    t_service_fail();
    t_service_misc();
    t_service_timeout();
    t_service_probe();
    t_updater();
}
