/* ce_uds.c - UDS identity read (universal C). See ce_uds.h.
 * Translated from rusEFI firmware/controllers/can/uds.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3. rusEFI's check of the RTR flag has no counterpart:
 * ce_can_frame carries no remote frames. */
#include "ce_uds.h"

int ce_uds_rx(const ce_can_frame *f, ce_can_frame *reply)
{
    int i;
    /* only ReadDataByIdentifier for our own DID: not other services or DIDs, which a
       board's diagnostic hook may handle */
    if (f->ext || f->id != CE_UDS_REQUEST || f->len < 4 || f->len > 8 || (f->d[0] & 0xF0u) != 0u ||
        f->d[1] != 0x22u || f->d[2] != 0xF1u || f->d[3] != 0xA4u)
        return 0;
    reply->id = CE_UDS_RESPONSE;
    reply->ext = 0;
    reply->len = 8;
    for (i = 0; i < 8; i++)
        reply->d[i] = 0;
    if (f->d[0] != 3) {
        reply->d[0] = 3;                  /* invalid message length: negative response 0x13 */
        reply->d[1] = 0x7F;
        reply->d[2] = 0x22;
        reply->d[3] = 0x13;
        return 1;
    }
    /* private DID F1A4: exactly four ASCII bytes "rEFI", independent of version and state */
    reply->d[0] = 7;
    reply->d[1] = 0x62;
    reply->d[2] = 0xF1;
    reply->d[3] = 0xA4;
    reply->d[4] = 'r';
    reply->d[5] = 'E';
    reply->d[6] = 'F';
    reply->d[7] = 'I';
    return 1;
}



static void on_rx(void *user, int bus, const ce_can_frame *f, p_u32 now_ms)
{
    ce_can_frame r;
    (void)now_ms;
    if (user != NULL && ce_uds_rx(f, &r))
        (void)ce_cb_tx((ce_cb *)user, bus, CE_CB_CAT_OBD, &r);
}

int ce_uds_attach(ce_cb *cb)
{
    ce_cb_listener l;
    l.id = CE_UDS_REQUEST;
    l.bus_mask = 0;
    l.decode = on_rx;
    l.request = NULL;
    l.req_delay_ms = 0;
    l.user = cb;
    l.used = 0;
    return ce_cb_listen(cb, &l);
}
