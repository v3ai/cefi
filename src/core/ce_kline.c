/* ce_kline.c - K-line, Honda SEFMJ protocol (universal C).
 * Translated from rusEFI firmware/hw_layer/kline.cpp, kline.h and
 * util/math/crc8hondak.cpp at 4185dc5, (C) rusEFI contributors, GPL v3. The ChibiOS
 * serial driver and thread are the caller's: it supplies the byte source and sink and
 * calls ce_kline_poll() in a loop. Deviation: the gauge value conversion is clamped
 * (ce_f2i), and the log lines are events passed to a hook. The short status packet
 * ("hack for now" branch) reads in[4] only when len > 4: rusEFI reads bufferIn[4] with no
 * length check, i.e. stale stack bytes for a shorter frame. */
#include "ce_kline.h"
#include "ce_fmath.h"

void ce_kline_defaults(ce_kline_cfg *cfg)
{
    cfg->enabled = 0;
    cfg->baud = CE_KLINE_BAUD;
    cfg->period_us = 300;       /* kLinePeriodUs, default_base_engine.cpp:367 */
    cfg->do_honda_send = 1;     /* kLineDoHondaSend = true, default_base_engine.cpp:368 (under EFI_KLINE) */
    cfg->verbose = 0;
    cfg->clt_gauge_adder = 50.0f;
}

void ce_kline_init(ce_kline *k, const ce_kline_cfg *cfg)
{
    int i;
    k->cfg = *cfg;
    if (k->cfg.baud < 100)
        k->cfg.baud = CE_KLINE_BAUD;      /* startKLine: kLineBaudRate < 100 uses the default */
    for (i = 0; i < 8; i++)
        k->kvalues[i] = 0;
    k->kvalues[0] = 0x2;
    k->ac_request = 0;
    k->total_bytes = 0;
    k->send_counter = 0;
    k->ignore_recent_transmit = 0;
    k->last_status1 = k->last_status2 = 0;
    k->on_log = 0;
    k->log_ctx = 0;
}

p_u8 ce_kline_crc(const p_u8 *data, size_t len)
{
    p_u8 crc = 0xFF;
    size_t n;
    int i;
    for (n = 0; n < len; n++) {
        crc = (p_u8)(crc ^ data[n]);
        for (i = 0; i < 8; i++) {
            p_u8 eor = (p_u8)((crc & 1u) ? 0xB8 : 0);
            crc = (p_u8)(crc >> 1);
            crc = (p_u8)(crc ^ eor);
        }
    }
    return (p_u8)~crc;
}

size_t ce_kline_read_while_gives(ce_byte_source src, void *ctx, p_u8 *buf, size_t size)
{
    size_t total = 0;
    while (total < size) {
        size_t n = src(ctx, &buf[total], size - total);
        if (n == 0)
            break;                    /* looks like an idle gap */
        total += n;
    }
    return total;
}

static void log_ev(ce_kline *k, int ev, int a, int b)
{
    if (k->cfg.verbose && k->on_log)
        k->on_log(k->log_ctx, ev, a, b);
}

static void handle_honda(ce_kline *k, const p_u8 *in)
{
    /* no headlights 0x40, with headlights 0x60 */
    p_u8 s1 = in[1];
    /* no cabin blower 0x06, with blower 0x86 */
    p_u8 s2 = in[2];
    k->last_status1 = s1;
    k->last_status2 = s2;
    k->ac_request = (s2 & 0x80u) != 0;
    log_ev(k, CE_KLINE_LOG_STATUS, s1, s2);
}

size_t ce_kline_poll(ce_kline *k, ce_byte_source src, void *src_ctx, ce_byte_sink sink,
                     void *sink_ctx, float clt, int clt_valid)
{
    p_u8 in[16];
    size_t len = ce_kline_read_while_gives(src, src_ctx, in, sizeof(in));

    if (len == 0)
        return 0;
    log_ev(k, CE_KLINE_LOG_GOT, (int)len, 0);
    k->total_bytes += (long)len;

    if (len > 1) {
        p_u8 crc = ce_kline_crc(in, len - 1);
        unsigned low = in[0] & 0xFu;
        if (crc == in[len - 1]) {
            log_ev(k, CE_KLINE_LOG_CRC_OK, crc, 0);
            if (low == CE_KLINE_HONDA_BCM_STATUS_NIBBLE)
                handle_honda(k, in);
            if (low == CE_KLINE_HONDA_BCM_REQ_NIBBLE)
                log_ev(k, CE_KLINE_LOG_BCM_REQ, in[0], 0);
        } else if (low == CE_KLINE_HONDA_BCM_STATUS_NIBBLE && len > 4 &&
                   in[4] == ce_kline_crc(in, 4)) {
            handle_honda(k, in);      /* "hack for now" in rusEFI: a short status packet */
        }
        if (k->cfg.do_honda_send && !k->ignore_recent_transmit) {
            float gauge;
            long v;
            p_u8 c;
            k->send_counter++;
            if (k->send_counter % 30 == 0) {
                /* no idea what this is, maybe "I am running"? */
                k->kvalues[0] = 0x82;
                k->kvalues[2] = 0x10;
            } else {
                k->kvalues[0] = 0x2;
                k->kvalues[2] = 0;
            }
            /* 125 about horizontal, 162 points at the red mark, 200 way above it */
            gauge = k->cfg.clt_gauge_adder + (clt_valid ? clt : 140.0f);
            v = (long)ce_f2i(gauge);
            if (v < 1)
                v = 1;                /* positive even when the sensor is bad */
            k->kvalues[3] = (p_u8)(v & 0xFF);
            if (sink)
                sink(sink_ctx, k->kvalues, CE_KLINE_OUT_SIZE);
            c = ce_kline_crc(k->kvalues, CE_KLINE_OUT_SIZE);
            if (sink)
                sink(sink_ctx, &c, 1);
            k->ignore_recent_transmit = 1;
        } else {
            k->ignore_recent_transmit = 0;
        }
    }
    return len;
}
