/* ce_winc_upd.c - rusEFI's WiFi firmware updater protocol. See ce_winc_upd.h.
 * Translated from rusEFI firmware/console/wifi_firmware_updater.cpp at 4185dc5, (C) rusEFI
 * contributors, GPL v3. */
#include <string.h>
#include "ce_winc_upd.h"

static p_u32 be32(const unsigned char *p)
{
    return ((p_u32)p[0] << 24) | ((p_u32)p[1] << 16) | ((p_u32)p[2] << 8) | (p_u32)p[3];
}

void ce_wupd_init(ce_wupd *u, const ce_wupd_flash *fl)
{
    memset(u, 0, sizeof *u);
    u->fl = *fl;
}

static void reply_str(ce_wupd *u, const char *s)
{
    size_t n = strlen(s);

    memcpy(u->out + u->on, s, n);
    u->on += n;
}

static void execute(ce_wupd *u)
{
    p_u32 addr = be32(u->hdr + 1), arg = be32(u->hdr + 5);
    unsigned cmd = u->hdr[0];
    int bad = u->skip;

    u->n_cmd++;
    u->on = 0;
    if (cmd == CE_WUPD_CMD_HELLO) {
        if (addr == CE_WUPD_HELLO_ADDR && arg == CE_WUPD_HELLO_ARG)
            reply_str(u, "v10000");
    } else if (cmd == CE_WUPD_CMD_MAXPAY) {
        u->out[0] = (unsigned char)(CE_WUPD_MAX_PAYLOAD >> 8);   /* toNetwork16(256) */
        u->out[1] = (unsigned char)(CE_WUPD_MAX_PAYLOAD & 0xFFu);
        u->on = 2;
    } else if (cmd == CE_WUPD_CMD_READ) {
        if (bad || arg > CE_WUPD_MAX_PAYLOAD || !u->fl.read ||
            u->fl.read(u->fl.ctx, u->out, addr, arg) != 0) {
            reply_str(u, "ER");
        } else {
            u->on = (size_t)arg;
            reply_str(u, "OK");
        }
    } else if (cmd == CE_WUPD_CMD_WRITE) {
        if (bad || !u->fl.write ||
            u->fl.write(u->fl.ctx, u->payload, addr, (p_u32)u->plen) != 0)
            reply_str(u, "ER");
        else
            reply_str(u, "OK");
    } else if (cmd == CE_WUPD_CMD_ERASE) {
        if (bad || !u->fl.erase || u->fl.erase(u->fl.ctx, addr, arg) != 0)
            reply_str(u, "ER");
        else
            reply_str(u, "OK");
    }
    /* other commands: rusEFI ignores them without a reply */
    u->hn = 0;
    u->pn = 0;
    u->plen = 0;
    u->skip = 0;
}

size_t ce_wupd_rx(ce_wupd *u, const unsigned char *p, size_t n)
{
    size_t i;

    for (i = 0; i < n; i++) {
        if (u->on)
            return i;                                 /* the reply has not been taken */
        if (u->hn < sizeof u->hdr) {
            u->hdr[u->hn++] = p[i];
            if (u->hn == sizeof u->hdr) {
                u->plen = ((size_t)u->hdr[9] << 8) | u->hdr[10];
                u->skip = u->plen > CE_WUPD_MAX_PAYLOAD;
                u->pn = 0;
                if (u->plen == 0)
                    execute(u);
            }
        } else {
            if (!u->skip)
                u->payload[u->pn] = p[i];
            u->pn++;
            if (u->pn == u->plen)
                execute(u);
        }
    }
    return n;
}
