/* ce_can.c - wideband, broadcast and OBD-II over CAN (universal C). See ce_can.h. */
#include "ce_can.h"
#include "p_util.h"

void ce_can_init(ce_can *s)
{
    s->next_status = 0;
    s->next_bcast = 0;
    s->rx = 0;
    s->tx = 0;
    s->started = 0;
}

static void clear(ce_can_frame *f, p_u32 id, int ext, int len)
{
    int i;
    f->id = id;
    f->ext = ext;
    f->len = len;
    for (i = 0; i < 8; i++)
        f->d[i] = 0;
}

static unsigned char u8c(p_s32 v)
{
    return (unsigned char)ce_clamp(v, 0L, 255L);
}

static unsigned char s8c(p_s32 v)
{
    v = ce_clamp(v, -128L, 127L);
    return (unsigned char)(v < 0 ? v + 256L : v);
}

static void w16(unsigned char *p, p_s32 v, int is_signed)
{
    v = is_signed ? ce_clamp(v, -32768L, 32767L) : ce_clamp(v, 0L, 65535L);
    ce_wr16le(p, v < 0 ? (p_u32)(v + 65536L) : (p_u32)v);
}

/* ---------------------------------------------------------------- receive */

static int obd(const ce_engine *e, int pid, unsigned char *d)
{
    /* the PIDs answered; each table entry's support bitmap is built from this list */
    static const unsigned char pids[] = { 0x04, 0x05, 0x06, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x11,
                                          0x20, 0x40, 0x42, 0x52 };
    p_u32 bits = 0, v;
    int i, n = 1;

    if (pid == 0x00 || pid == 0x20 || pid == 0x40) {
        for (i = 0; i < (int)sizeof(pids); i++)
            if (pids[i] > pid && pids[i] <= pid + 0x20)
                bits |= 1UL << (31 - (pids[i] - pid - 1));
        p_store_u32be(d, bits);
        return 4;
    }
    switch (pid) {
    case 0x04:                                   /* calculated load, % of 255 */
        d[0] = u8c(ce_muldiv(e->map10, 255L, e->baro10 > 0 ? e->baro10 : 1013L));
        break;
    case 0x05:
        d[0] = u8c(ce_muldiv(e->clt10, 1L, 10L) + 40L);
        break;
    case 0x06:                                   /* short-term trim: (A - 128) * 100 / 128 % */
        d[0] = u8c(ce_muldiv(e->stft10, 128L, 1000L) + 128L);
        break;
    case 0x0B:
        d[0] = u8c(ce_muldiv(e->map10, 1L, 10L));
        break;
    case 0x0C:
        v = e->rpm * 4u;
        ce_wr16be(d, v > 65535u ? 65535u : v);
        n = 2;
        break;
    case 0x0D:
        d[0] = u8c(ce_muldiv(e->speed10, 1L, 10L));
        break;
    case 0x0E:                                   /* timing advance: A / 2 - 64 deg */
        d[0] = u8c(ce_muldiv(e->cur.adv, 2L, 100L) + 128L);
        break;
    case 0x0F:
        d[0] = u8c(ce_muldiv(e->iat10, 1L, 10L) + 40L);
        break;
    case 0x11:
        d[0] = u8c(ce_muldiv(e->tps10, 255L, 1000L));
        break;
    case 0x42:                                   /* control module voltage, mV */
        ce_wr16be(d, (p_u32)ce_clamp(e->vbat, 0L, 65535L));
        n = 2;
        break;
    case 0x52:
        d[0] = u8c(ce_muldiv(e->eth, 255L, 100L));
        break;
    default:
        return 0;
    }
    return n;
}

int ce_can_rx(ce_can *s, ce_engine *e, const ce_can_frame *f, ce_can_frame *reply)
{
    const ce_cfg *c = e->cfg;
    p_u32 base = CE_CAN_WBO_DATA + 2u * (p_u32)c->wbo_idx;
    int n;

    s->rx++;
    if (!f->ext && f->id == base && f->len >= 6 && f->d[0] == 0xA0u) {
        e->wbo_valid = (f->d[1] & 1u) != 0u;
        e->wbo_lam = (p_s32)ce_udiv_round((p_u64)ce_rd16le(f->d + 2), (p_u64)10u);   /* x10000 -> x1000 */
        e->wbo_temp = ce_rd16le_s(f->d + 4);
        e->wbo_ms = e->ms;
        e->wbo_seen = 1;
        return 0;
    }
    if (!f->ext && f->id == base + 1u && f->len >= 6) {
        e->wbo_status = f->d[5];
        return 0;
    }
    if (!f->ext && (f->id == CE_CAN_OBD_REQ || f->id == CE_CAN_OBD_REQ1) && f->len >= 3 &&
        f->d[0] >= 2u && f->d[1] == 0x01u) {
        clear(reply, CE_CAN_OBD_RESP, 0, 8);
        n = obd(e, f->d[2], reply->d + 3);
        if (n == 0)
            return 0;
        reply->d[0] = (unsigned char)(2 + n);
        reply->d[1] = 0x41u;
        reply->d[2] = f->d[2];
        return 1;
    }
    return 0;
}

/* ---------------------------------------------------------------- transmit */

void ce_can_bcast(const ce_engine *e, int k, ce_can_frame *f)
{
    const ce_cfg *c = e->cfg;
    unsigned char *d = f->d;
    p_u32 rev = e->trig.rev_us, cyc;
    int i;

    clear(f, (p_u32)c->can_base + (p_u32)k, 0, 8);
    switch (k) {
    case 0:                                      /* status */
        d[4] = (unsigned char)((e->revlim ? 0x01u : 0u) | (e->main_on ? 0x02u : 0u) |
                               (e->pump ? 0x04u : 0u) |
                               ((e->status & (CE_ST_MAP_FAIL | CE_ST_CLT_FAIL | CE_ST_IAT_FAIL |
                                              CE_ST_TPS_FAIL | CE_ST_TUNE_BAD)) ? 0x08u : 0u) |
                               (e->rpm ? 0x10u : 0u) | (e->lam_cut ? 0x20u : 0u) |
                               (e->fan ? 0x40u : 0u) | (e->fan2 ? 0x80u : 0u));
        break;
    case 1:                                      /* speeds */
        w16(d, (p_s32)(e->rpm > 65535u ? 65535u : e->rpm), 0);
        w16(d + 2, ce_muldiv(e->cur.adv, 50L, 100L), 1);
        /* duty: pulse per cycle (sequential) over the cycle time, x2 */
        /* the engine cycle: one turn on a two-stroke (getEngineCycleDuration) */
        cyc = (e->trig.type == CE_TRIG_RUSEFI && e->trig.rf.ok && e->trig.rf.cyc != CE_CYCLE ? 1u : 2u) * rev;
        /* injections per injector per cycle: 1 sequential, ncyl for single point (one
           injector serves every event), else 2 */
        d[4] = cyc ? u8c((p_s32)ce_udiv_round((p_u64)e->squirt_us *
                                               (e->cur.inj_mode == CE_INJ_SEQ ? 200u :
                                                e->cur.inj_mode == CE_INJ_POINT ?
                                                    /* an odd count without the cam runs the batch path: 2n half pulses */
                                                    ((e->cur.ncyl & 1) && e->trig.sync != CE_SYNC_FULL ? 400u : 200u) *
                                                        (p_u32)e->cur.ncyl : 400u),
                                               (p_u64)cyc)) : 0u;
        d[5] = cyc ? u8c((p_s32)ce_udiv_round((p_u64)e->cur.dwell_us * 400u, (p_u64)cyc)) : 0u;
        d[6] = u8c(ce_muldiv(e->speed10, 1L, 10L));
        d[7] = u8c(e->eth);
        break;
    case 2:                                      /* pedal (none), TPS 1, TPS 2 (none), wastegate */
        w16(d, ce_muldiv(e->tps10, 10L, 1L), 1);
        w16(d + 2, ce_muldiv(e->tps10, 10L, 1L), 1);
        break;
    case 3:                                      /* sensors 1 */
        w16(d, ce_muldiv(e->map10, 3L, 1L), 0);
        d[2] = u8c(ce_muldiv(e->clt10, 1L, 10L) + 40L);
        d[3] = u8c(ce_muldiv(e->iat10, 1L, 10L) + 40L);
        d[4] = u8c(e->aux[0] + 40L);
        d[5] = u8c(e->aux[1] + 40L);
        break;
    case 4:                                      /* sensors 2: battery */
        w16(d + 6, e->vbat, 0);
        break;
    case 5:                                      /* fueling: air mass mg, pulse ms x300, knock */
        w16(d, (p_s32)(e->air_ug > 65535000UL ? 65535UL : ce_udiv_round((p_u64)e->air_ug, (p_u64)1000u)), 0);
        w16(d + 2, ce_muldiv(e->maf10, 36L, 10L), 0);          /* g/s -> kg/h x100 */
        w16(d + 4, (p_s32)ce_udiv_round((p_u64)e->squirt_us * 3u, (p_u64)10u), 1);
        w16(d + 6, (p_s32)(e->knock_count & 0xFFFFu), 0);
        break;
    case 6:                                      /* fueling 2: trims, % x100 */
        w16(d + 4, ce_muldiv(e->stft10, 10L, 1L), 1);
        break;
    case 7:                                      /* fueling 3: lambda x10000 */
        w16(d, e->lam_ok ? ce_muldiv(e->lam_meas, 10L, 1L) : 0L, 0);
        break;
    case 8:                                      /* cams: intake 1 */
        d[0] = s8c(ce_muldiv(e->vvt_pos10, 1L, 10L));
        break;
    case 10:                                     /* knock retard per cylinder, deg */
        for (i = 0; i < 8; i++)                  /* cylinders 1-8 */
            d[i] = s8c(ce_muldiv(e->knock_ret[i], 1L, 100L));
        break;
    default:                                     /* EGTs and the rest: not fitted */
        break;
    }
}

int ce_can_tx(ce_can *s, ce_engine *e, p_u32 ms, ce_can_frame *out, int max)
{
    const ce_cfg *c = e->cfg;
    int n = 0, k;

    if (!c->can_on)
        return 0;
    if (!s->started) {
        s->started = 1;
        s->next_status = ms;
        s->next_bcast = ms;
    }
    e->ext_status |= CE_ST_CAN;      /* survives the slow loop rebuilding status */
    /* the wideband controller heats only when told to, and needs the battery voltage.
       Heating allowed once the engine has left cranking, as rusEFI (engine.cpp,
       heaterControlEnabled = rpmCalculator.isRunning()): water condensed in the exhaust
       while cranking can crack a hot sensor element. */
    if (c->lambda_src == CE_LAM_CAN && !ce_time_before(ms, s->next_status) && n < max) {
        clear(&out[n], CE_CAN_WBO_ECU, 1, 2);
        out[n].d[0] = u8c(ce_muldiv(e->vbat, 1L, 100L));
        out[n].d[1] = (e->run_ms != 0u && e->rpm > 0u) ? 1u : 0u;
        n++;
        s->next_status = ms + 100u;
    }
    if (c->can_bcast && !ce_time_before(ms, s->next_bcast)) {
        for (k = 0; k < CE_CAN_NBCAST && n < max; k++)
            ce_can_bcast(e, k, &out[n++]);
        s->next_bcast = ms + 50u;
    }
    s->tx += (p_u32)n;
    return n;
}
