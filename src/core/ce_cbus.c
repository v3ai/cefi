/* ce_cbus.c - multi-bus CAN layer (universal C). See ce_cbus.h.
 * Translated from rusEFI firmware/controllers/can/can.h, can_tx.cpp, can_rx.cpp,
 * can_listener.h, hw_layer/drivers/can/can_msg_tx.{h,cpp} and
 * hw_layer/ports/stm32/stm32_can.cpp at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Changes: no threads (the 1 kHz loop calls it), a fixed listener table instead of the
 * linked list, a ring buffer per bus instead of fifo_buffer<CANTxFrame>, ms time. */
#include "ce_cbus.h"
#include "ce_cfg.h"

int ce_cb_listen_mode(const ce_cfg *c, int bus)
{
    switch (bus) {
    case 0:  return CE_B(c, can1ListenMode);
    case 1:  return CE_B(c, can2ListenMode);
    case 2:  return CE_B(c, can3ListenMode);
    default: return 0;
    }
}

void ce_cb_init(ce_cb *s, int nbuses)
{
    int i;
    s->nbuses = (unsigned char)(nbuses < 1 ? 1 : nbuses > CE_CB_BUSES ? CE_CB_BUSES : nbuses);
    for (i = 0; i < CE_CB_BUSES; i++)
        s->baud[i] = CE_CB_B500K;
    for (i = 0; i < CE_CB_BUSES; i++) {
        s->qh[i] = 0;
        s->qn[i] = 0;
        s->drops[i] = 0;
        s->tx_ok[i] = 0;
        s->tx_err[i] = 0;
        s->rx[i] = 0;
    }
    for (i = 0; i < CE_CB_LISTENERS; i++)
        s->ls[i].used = 0;
    s->req_next = 0;
    s->req_last_ms = 0;
    s->req_delay_ms = 0;
    s->cycle = 0;
    s->next_cycle_ms = 0;
    s->cycle_started = 0;
}

/* ---------------------------------------------------------------- baud */

p_u32 ce_cb_bps(int baud)
{
    switch (baud) {
    case CE_CB_B33K:  return 33333u;
    case CE_CB_B50K:  return 50000u;
    case CE_CB_B83K:  return 83333u;
    case CE_CB_B100K: return 100000u;
    case CE_CB_B125K: return 125000u;
    case CE_CB_B250K: return 250000u;
    case CE_CB_B500K: return 500000u;
    case CE_CB_B666K: return 666666u;
    case CE_CB_B1M:   return 1000000u;
    default:          return 0u;
    }
}

/* CAN_BTR_SJW(0) | CAN_BTR_BRP(brp) | CAN_BTR_TS1(ts1) | CAN_BTR_TS2(ts2), values as
   passed to those macros (prescaler - 1, Seg - 1) */
static p_u32 btr(p_u32 brp, p_u32 ts1, p_u32 ts2)
{
    return brp | (ts1 << 16) | (ts2 << 20);
}

p_u32 ce_cb_btr_f4(int baud)
{
    switch (baud) {
    case CE_CB_B33K:  return btr(139u, 6u, 0u);    /* sample point 88.9 % */
    case CE_CB_B50K:  return btr(59u, 10u, 1u);    /* 85.7 % */
    case CE_CB_B83K:  return btr(35u, 10u, 1u);
    case CE_CB_B100K: return btr(29u, 10u, 1u);
    case CE_CB_B125K: return btr(23u, 10u, 1u);
    case CE_CB_B250K: return btr(11u, 10u, 1u);
    case CE_CB_B666K: return btr(2u, 15u, 3u);     /* 81.0 % */
    case CE_CB_B1M:   return btr(2u, 10u, 1u);
    case CE_CB_B500K:
    default:          return btr(5u, 10u, 1u);
    }
}

/* the F7's table: its APB1 is 54 MHz (rusEFI stm32_can.cpp, STM32F7XX; sample point 88.9 % but
   for 666 kbit/s) */
p_u32 ce_cb_btr_f7(int baud)
{
    switch (baud) {
    case CE_CB_B33K:  return btr(179u, 6u, 0u);
    case CE_CB_B50K:  return btr(59u, 14u, 1u);
    case CE_CB_B83K:  return btr(35u, 14u, 1u);
    case CE_CB_B100K: return btr(29u, 14u, 1u);
    case CE_CB_B125K: return btr(23u, 14u, 1u);
    case CE_CB_B250K: return btr(11u, 14u, 1u);
    case CE_CB_B666K: return btr(8u, 6u, 0u);
    case CE_CB_B1M:   return btr(2u, 14u, 1u);
    case CE_CB_B500K:
    default:          return btr(5u, 14u, 1u);
    }
}

int ce_cb_baud_from_bps(p_u32 bps)
{
    switch (bps) {
    case 33000u:   return CE_CB_B33K;
    case 50000u:   return CE_CB_B50K;
    case 83000u:
    case 83333u:   return CE_CB_B83K;
    case 100000u:  return CE_CB_B100K;
    case 125000u:  return CE_CB_B125K;
    case 250000u:  return CE_CB_B250K;
    case 500000u:  return CE_CB_B500K;
    case 666000u:
    case 666666u:  return CE_CB_B666K;
    case 1000000u: return CE_CB_B1M;
    default:       return -1;
    }
}

void ce_cb_configure(ce_cb *s, const ce_cfg *c)
{
    int i;

    for (i = 0; i < CE_CB_BUSES; i++) {
        unsigned r = i == 0 ? c->canBaudRate : i == 1 ? c->can2BaudRate : c->can3BaudRate;

        /* an out of range rate is the 500 kbps findCanConfig() falls back to */
        s->baud[i] = r < CE_CB_NBAUD ? (unsigned char)r : (unsigned char)CE_CB_B500K;
    }
}

int ce_cb_set_baud(ce_cb *s, int bus, int baud)
{
    if (bus < 0 || bus >= (int)s->nbuses || baud < 0 || baud >= CE_CB_NBAUD)
        return 0;
    if (s->baud[bus] == (unsigned char)baud)
        return 0;                          /* unchanged: nothing to restart */
    s->baud[bus] = (unsigned char)baud;
    return 1;
}

/* ---------------------------------------------------------------- TX queue */

int ce_cb_tx(ce_cb *s, int bus, int cat, const ce_can_frame *f)
{
    int k;
    if (bus < 0 || bus >= (int)s->nbuses)
        return 0;
    if (s->qn[bus] >= CE_CB_TXQ) {
        s->drops[bus]++;
        return 0;
    }
    k = (s->qh[bus] + s->qn[bus]) % CE_CB_TXQ;
    s->q[bus][k].f = *f;
    s->q[bus][k].bus = bus;
    s->q[bus][k].cat = cat;
    s->qn[bus]++;
    return 1;
}

int ce_cb_pop(ce_cb *s, int bus, ce_cb_frame *out)
{
    if (bus < 0 || bus >= CE_CB_BUSES || s->qn[bus] == 0)
        return 0;
    *out = s->q[bus][s->qh[bus]];
    s->qh[bus] = (s->qh[bus] + 1) % CE_CB_TXQ;
    s->qn[bus]--;
    return 1;
}

void ce_cb_tx_result(ce_cb *s, int bus, int ok)
{
    if (bus < 0 || bus >= CE_CB_BUSES)
        return;
    if (ok)
        s->tx_ok[bus]++;
    else
        s->tx_err[bus]++;
}

void ce_cb_flush(ce_cb *s, int bus)
{
    if (bus < 0 || bus >= CE_CB_BUSES)
        return;
    s->qh[bus] = 0;
    s->qn[bus] = 0;
}

/* ---------------------------------------------------------------- cycle */

unsigned ce_cb_cycle_flags(p_u32 n)
{
    unsigned m = CE_CB_5MS;
    if ((n % 2u) == 0u)   m |= CE_CB_10MS;
    if ((n % 4u) == 0u)   m |= CE_CB_20MS;
    if ((n % 10u) == 0u)  m |= CE_CB_50MS;
    if ((n % 20u) == 0u)  m |= CE_CB_100MS;
    if ((n % 40u) == 0u)  m |= CE_CB_200MS;
    if ((n % 50u) == 0u)  m |= CE_CB_250MS;
    if ((n % 100u) == 0u) m |= CE_CB_500MS;
    if ((n % 200u) == 0u) m |= CE_CB_1000MS;
    return m;
}

unsigned ce_cb_round_interval(unsigned period_ms)
{
    if (period_ms < 10u)   return CE_CB_5MS;
    if (period_ms < 20u)   return CE_CB_10MS;
    if (period_ms < 50u)   return CE_CB_20MS;
    if (period_ms < 100u)  return CE_CB_50MS;
    if (period_ms < 200u)  return CE_CB_100MS;
    if (period_ms < 250u)  return CE_CB_200MS;
    if (period_ms < 500u)  return CE_CB_250MS;
    if (period_ms < 1000u) return CE_CB_500MS;
    return CE_CB_1000MS;
}

unsigned ce_cb_cycle(ce_cb *s, const ce_cfg *c, p_u32 now_ms)
{
    unsigned fl;
    if (!CE_B(c, canWriteEnabled))
        return 0;                          /* canWriteEnabled off: no periodic traffic */
    if (!s->cycle_started) {
        s->cycle_started = 1;
        s->next_cycle_ms = now_ms;                 /* `previous`: the cycle that last ran */
    } else {
        if (ce_time_since(now_ms, s->next_cycle_ms) < CE_CB_CYCLE_PERIOD_MS)
            return 0;
        s->next_cycle_ms += CE_CB_CYCLE_PERIOD_MS;
        /* skip missed periods rather than emitting a burst after a long pause */
        if (ce_time_since(now_ms, s->next_cycle_ms) >= CE_CB_CYCLE_PERIOD_MS)
            s->next_cycle_ms = now_ms;
    }
    fl = ce_cb_cycle_flags(s->cycle);
    /* PeriodicTask: restart the count after the longest interval, then count */
    if (fl & CE_CB_1000MS)
        s->cycle = 0;
    s->cycle++;
    return fl;
}

void ce_cb_cycle_reset(ce_cb *s)
{
    s->cycle = 0;
}

/* ---------------------------------------------------------------- listeners */

int ce_cb_listen(ce_cb *s, const ce_cb_listener *l)
{
    int i, free_i = -1;
    for (i = 0; i < CE_CB_LISTENERS; i++) {
        if (!s->ls[i].used) {
            if (free_i < 0)
                free_i = i;
        } else if (s->ls[i].decode == l->decode && s->ls[i].user == l->user && s->ls[i].id == l->id) {
            return 1;                              /* already registered */
        }
    }
    if (free_i < 0)
        return 0;
    s->ls[free_i] = *l;
    s->ls[free_i].used = 1;
    return 1;
}

void ce_cb_unlisten(ce_cb *s, void *user)
{
    int i;
    for (i = 0; i < CE_CB_LISTENERS; i++)
        if (s->ls[i].used && s->ls[i].user == user)
            s->ls[i].used = 0;
}

void ce_cb_rx(ce_cb *s, const ce_cfg *c, int bus, const ce_can_frame *f, p_u32 now_ms)
{
    int i;
    if (bus < 0 || bus >= CE_CB_BUSES)
        return;
    if (!CE_B(c, canReadEnabled))
        return;
    s->rx[bus]++;
    for (i = 0; i < CE_CB_LISTENERS; i++) {
        const ce_cb_listener *l = &s->ls[i];
        if (!l->used || l->id != f->id || !l->decode)
            continue;
        if (l->bus_mask != 0u && (l->bus_mask & (1u << bus)) == 0u)
            continue;
        l->decode(l->user, bus, f, now_ms);
    }
}

/* rusEFI's registerCanListener() puts each listener at the head of its list, so the walk asks the newest
   listener first; the table is walked from the top slot down (the same order while no listener is removed).
   req_next is the slot to resume at plus one (0: start at the top, -1: the end of the list, which is rusEFI's null
   pending request: that call walks nothing and the next one starts again). */
void ce_cb_requests(ce_cb *s, p_u32 now_ms)
{
    int i;
    if (ce_time_since(now_ms, s->req_last_ms) < s->req_delay_ms)
        return;
    i = s->req_next > 0 ? s->req_next - 1 : s->req_next < 0 ? -1 : CE_CB_LISTENERS - 1;
    s->req_next = 0;
    s->req_delay_ms = 0;
    for (; i >= 0; i--) {
        const ce_cb_listener *l = &s->ls[i];
        if (!l->used)
            continue;
        if (l->request)
            l->request(l->user, s, now_ms);
        if (l->req_delay_ms) {
            /* leave the response window open without blocking: the walk resumes after this one */
            s->req_next = i > 0 ? i : -1;       /* slot i - 1, plus one; the end of the list after slot 0 */
            s->req_last_ms = now_ms;
            s->req_delay_ms = l->req_delay_ms;
            break;
        }
    }
}
