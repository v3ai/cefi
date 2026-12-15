/* ce_wbc.c - rusEFI wideband controller firmware update over CAN (universal C).
 * Translated from rusEFI firmware/controllers/can/rusefi_wideband.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3. See ce_wbc.h. */
#include <string.h>
#include "ce_wbc.h"
#include "ce_math.h"

enum {
    S_IDLE, S_ENTER1, S_PAUSE1, S_ENTER2, S_PAUSE2, S_ERASE, S_DATA, S_REBOOT, S_END
};

void ce_wbc_cfg_defaults(ce_wbc_cfg *c)
{
    c->ack_ms = 1000u;
    c->reboot_ms = 200u;
}

void ce_wbc_init(ce_wbc *w, const ce_wbc_cfg *c)
{
    memset(w, 0, sizeof(*w));
    w->cfg = *c;
    w->step = S_IDLE;
    w->status = CE_WBC_IDLE;
}

static void begin(ce_wbc *w, p_u32 len, int hw_index)
{
    w->len = len;
    w->hw_index = hw_index;
    w->off = 0;
    w->sent = 0;
    w->error = CE_WBC_E_NONE;
    if (len == 0u || len > CE_WBC_IMG_MAX) {
        w->status = CE_WBC_FAILED;
        w->error = CE_WBC_E_IMAGE;
        w->step = S_IDLE;
        return;
    }
    w->status = CE_WBC_BUSY;             /* setStatus(WBO_RE_BUSY) */
    w->step = S_ENTER1;
}

void ce_wbc_start(ce_wbc *w, const unsigned char *img, p_u32 len, int hw_index, p_u32 ms)
{
    (void)ms;
    w->img = img;
    w->read = 0;
    w->ctx = 0;
    if (!img)
        len = 0u;
    begin(w, len, hw_index);
}

void ce_wbc_start_read(ce_wbc *w, int (*read)(void *, p_u32, unsigned char *), void *ctx,
                       p_u32 len, int hw_index, p_u32 ms)
{
    (void)ms;
    w->img = 0;
    w->read = read;
    w->ctx = ctx;
    if (!read)
        len = 0u;
    begin(w, len, hw_index);
}

static void fail(ce_wbc *w, int error)
{
    w->status = CE_WBC_FAILED;
    w->error = error;
    w->step = S_END;
}

void ce_wbc_rx(ce_wbc *w, const ce_can_frame *f, p_u32 ms)
{
    if (!f->ext || f->id != CE_WBC_ID_ACK)
        return;                          /* the bootloader acks with id "rus" */
    if (f->len == 8) {                   /* a ping answer: pongData */
        w->pong = 1;
        w->pong_hw = f->d[0];
        w->pong_version = f->d[1];
        w->pong_year = 2000 + f->d[2];
        w->pong_month = f->d[3];
        w->pong_day = f->d[4];
    } else if (f->len != 0) {
        return;                          /* unknown */
    }
    w->acks++;
    if (w->status != CE_WBC_BUSY || !w->sent)
        return;                          /* nobody is waiting */
    w->sent = 0;
    switch (w->step) {
    case S_ENTER1:
        w->step = S_PAUSE1;
        w->deadline = ms + w->cfg.reboot_ms;     /* let the controller reboot */
        break;
    case S_ENTER2:
        w->step = S_PAUSE2;
        w->deadline = ms + w->cfg.reboot_ms;
        break;
    case S_ERASE:
        w->step = S_DATA;
        break;
    case S_DATA:
        w->off += 8u;
        if (w->off >= w->len)
            w->step = S_REBOOT;
        break;
    case S_REBOOT:
        w->status = CE_WBC_DONE;         /* setStatus(WBO_RE_DONE) */
        w->step = S_END;
        break;
    default:
        break;
    }
}

int ce_wbc_poll(ce_wbc *w, p_u32 ms, ce_can_frame *out)
{
    int n, i;

    if (w->status != CE_WBC_BUSY)
        return 0;
    if (w->sent) {
        if (!ce_time_before(ms, w->deadline)) {   /* waitAck() timed out */
            switch (w->step) {
            case S_ENTER1: fail(w, CE_WBC_E_ENTER1); break;
            case S_ENTER2: fail(w, CE_WBC_E_ENTER2); break;
            case S_ERASE:  fail(w, CE_WBC_E_ERASE); break;
            case S_DATA:   fail(w, CE_WBC_E_DATA); break;
            default:       fail(w, CE_WBC_E_REBOOT); break;
            }
        }
        return 0;
    }
    if (w->step == S_PAUSE1 || w->step == S_PAUSE2) {
        if (ce_time_before(ms, w->deadline))
            return 0;
        w->step = w->step == S_PAUSE1 ? S_ENTER2 : S_ERASE;
    }
    out->ext = 1;
    memset(out->d, 0, sizeof(out->d));
    out->len = 0;
    switch (w->step) {
    case S_ENTER1:
        /* the first request reboots the chip (if need be), addressed to one controller if
           we know its hardware index; the second one has no payload */
        out->id = CE_WBC_ID_ENTER;
        if (w->hw_index != (int)CE_WBC_ANY) {
            out->len = 1;
            out->d[0] = (unsigned char)w->hw_index;
        }
        break;
    case S_ENTER2:
        out->id = CE_WBC_ID_ENTER;
        break;
    case S_ERASE:
        out->id = CE_WBC_ID_ERASE;
        break;
    case S_DATA:
        out->id = CE_WBC_ID_DATA | w->off;
        out->len = 8;
        for (i = 0; i < 8; i++)
            out->d[i] = 0xFFu;
        if (w->read) {
            n = w->read(w->ctx, w->off, out->d);
            if (n == CE_WBC_RD_BUSY)
                return 0;
            if (n < 0 || (n == 0 && w->off < w->len)) {
                fail(w, CE_WBC_E_IMAGE);
                return 0;
            }
            for (i = n; i < 8; i++)
                out->d[i] = 0xFFu;       /* the end of a file: erased flash */
        } else {
            for (i = 0; i < 8 && w->off + (p_u32)i < w->len; i++)
                out->d[i] = w->img[w->off + (p_u32)i];
        }
        break;
    case S_REBOOT:
        out->id = CE_WBC_ID_REBOOT;
        break;
    default:
        return 0;
    }
    w->sent = 1;
    w->deadline = ms + w->cfg.ack_ms;
    return 1;
}

int ce_wbc_percent(const ce_wbc *w)
{
    if (w->status == CE_WBC_DONE)
        return 100;
    if (w->status == CE_WBC_FAILED)
        return w->len == 0u ? 0 : (int)((w->off * 100u) / w->len);
    if (w->len == 0u || w->step < S_DATA)
        return 0;
    if (w->step > S_DATA)
        return 100;
    return (int)((w->off * 100u) / w->len);
}

void ce_wbc_ping_frame(ce_can_frame *out, int hw_index)
{
    out->id = CE_WBC_ID_PING;
    out->ext = 1;
    memset(out->d, 0, sizeof(out->d));
    out->len = 1;
    out->d[0] = (unsigned char)hw_index;
}
