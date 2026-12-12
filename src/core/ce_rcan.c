/* ce_rcan.c - sensors that get their value from CAN frames, in the sensor registry
 * (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3; the file list is in
 * ce_rcan.h. Deviations from rusEFI are marked "cefi:". */
#include "ce_rcan.h"
#include "ce_fmath.h"

#define MS2US(ms) ((p_u32)(ms) * 1000u)

#define AEM_BASE        0x180u        /* aem_base */
#define RUSEFI_BASE     0x190u        /* WB_DATA_BASE_ADDR */
#define AEM_EGT_BASE    0x000A0305UL  /* aem_egt_base */
#define AEM_EGT_PERIOD_MS 100u        /* AEM_EGT_DEFAULT_PERIOD_MS */
#define OBD_TEST_REQUEST  0x7DFu
#define OBD_TEST_RESPONSE 0x7E8u
#define OBD_CURRENT_DATA  1
#define OBD_2             2           /* _OBD_2 */

/* ObdCode values of the faults raised here (obd_error_codes.h) */
#define OBD_WB_FW_MISMATCH 2133
#define OBD_WIDEBAND_1_FAULT 2900
#define OBD_WIDEBAND_2_FAULT 2901

/* ================================================================ the listener list */

int ce_rcan_add(ce_rcan *H, ce_rcan_l *l)
{
    int i;

    for (i = 0; i < H->n; i++)
        if (H->list[i] == l)
            return 1;               /* already registered */
    if (H->n >= CE_RCAN_MAX)
        return 0;
    H->list[H->n++] = l;
    return 1;
}

static void rcan_remove(ce_rcan *H, const ce_rcan_l *l)
{
    int i;

    for (i = 0; i < H->n; i++) {
        if (H->list[i] == l) {
            for (; i + 1 < H->n; i++)
                H->list[i] = H->list[i + 1];
            H->n--;
            return;
        }
    }
}

int ce_rcan_register(ce_rcan *H, ce_rcan_l *l, ce_sens *s)
{
    int ok = ce_rcan_add(H, l);

    /* cefi: a sensor the registry refuses (e.g. its type is already provided, as when the
       analog Lambda owns it) gets no listener: two writers must never feed one sensor */
    if (!ce_sens_register(H->reg, s)) {
        rcan_remove(H, l);
        return 0;
    }
    return ok;
}

void ce_rcan_rx(ce_rcan *H, int bus, const ce_can_frame *f, p_u32 now_us)
{
    int i;

    /* processFrame for every listener, newest first (rusEFI inserts at the head) */
    for (i = H->n - 1; i >= 0; i--) {
        ce_rcan_l *l = H->list[i];
        int ok;

        if (l->accept)
            ok = l->accept(l, H, bus, f);
        else
            ok = f->id == l->id;
        if (ok)
            l->decode(l, H, f, now_us);
    }
}

int ce_rcan_request(ce_rcan *H, p_u32 now_ms, ce_can_frame *out)
{
    int cur, sent = 0;

    /* rusEFI runs CanWrite::PeriodicTask only while canWriteEnabled */
    if (H->cfg && !H->cfg->can_write)
        return 0;
    if ((p_u32)(now_ms - H->last_req_ms) < H->req_delay_ms)
        return 0;
    /* the walk resumes at the listener after the last one that asked and then waited */
    cur = H->has_pending ? H->pending : H->n - 1;
    H->has_pending = 0;
    H->req_delay_ms = 0;
    while (cur >= 0) {
        ce_rcan_l *l = H->list[cur];
        p_u32 delay = l->delay_ms;

        if (l->request && l->request(l, out))
            sent = 1;
        cur--;
        /* cefi: one output frame, so stop after a frame was produced (rusEFI queues each
           CanTxMessage); a listener without a delay resumes the walk on the next call */
        if (delay || sent) {
            H->pending = cur;
            H->has_pending = 1;
            H->last_req_ms = now_ms;
            H->req_delay_ms = delay;
            break;
        }
    }
    return sent;
}

/* ================================================================ CanSensor */

static void csens_decode(ce_rcan_l *l, ce_rcan *H, const ce_can_frame *f, p_u32 now_us)
{
    ce_rcan_sens *c = (ce_rcan_sens *)l;
    int size = (c->kind == CE_RC_U8 || c->kind == CE_RC_S8) ? 1 : 2;
    int i, o = c->offset;
    unsigned raw = 0;
    long v;

    /* cefi: a zero scale would divide by zero (undefined in universal C): no value, an error */
    if (c->scale == 0u) {
        H->errors++;
        H->last_error = "CAN sensor with scale 0";
        return;
    }
    /* cefi: bytes beyond the frame buffer read as 0 (rusEFI reads whatever is next in memory) */
    for (i = size - 1; i >= 0; i--)
        raw = (raw << 8) | (o + i < 8 ? (unsigned)f->d[o + i] : 0u);   /* little endian */
    switch (c->kind) {
    case CE_RC_S8:  v = raw >= 0x80u ? (long)raw - 0x100L : (long)raw; break;
    case CE_RC_S16: v = raw >= 0x8000u ? (long)raw - 0x10000L : (long)raw; break;
    default:        v = (long)raw; break;
    }
    /* scaled_channel: value * (float(div) / mul) */
    ce_sens_set_valid(&c->s, (float)v * (1.0f / (float)c->scale), now_us);
}

void ce_rcan_sens_init(ce_rcan_sens *c, p_u32 eid, int offset, int kind, p_u32 scale, int type,
                       p_u32 timeout_us)
{
    c->l.id = eid;
    c->l.accept = 0;
    c->l.decode = csens_decode;
    c->l.request = 0;
    c->l.delay_ms = 0;
    c->offset = (p_u8)offset;
    c->kind = (p_u8)kind;
    c->scale = scale;
    ce_sens_init_stored(&c->s, type, timeout_us);
}

/* ================================================================ ObdCanSensor */

static void obd_decode(ce_rcan_l *l, ce_rcan *H, const ce_can_frame *f, p_u32 now_us)
{
    ce_rcan_obd *c = (ce_rcan_obd *)l;
    long iv;

    if (f->d[2] != c->pid)
        return;
    /* cefi: a zero scale would divide by zero (undefined in universal C): no value, an error */
    if (!(c->scale > 0.0f || c->scale < 0.0f)) {
        H->errors++;
        H->last_error = "OBD sensor with scale 0";
        return;
    }
    if (c->size == 2)
        iv = (long)f->d[3] * 256L + (long)f->d[4];   /* cefi: long, int may be 16 bits */
    else
        iv = (long)f->d[3];
    /* cefi: single precision; rusEFI computes 1.0 * iValue / Scale - Offset in double (the
       same value for every byte the three OBD sensors can carry, see tests) */
    ce_sens_set_valid(&c->s, (float)iv / c->scale - (float)c->offset, now_us);
}

static int obd_request(ce_rcan_l *l, ce_can_frame *out)
{
    ce_rcan_obd *c = (ce_rcan_obd *)l;
    int i;

    out->id = OBD_TEST_REQUEST;
    out->ext = 0;
    out->len = 8;
    for (i = 0; i < 8; i++)
        out->d[i] = 0;
    out->d[0] = OBD_2;
    out->d[1] = OBD_CURRENT_DATA;
    out->d[2] = c->pid;
    return 1;
}

void ce_rcan_obd_init(ce_rcan_obd *c, int pid, int size, int offset, float scale, int type)
{
    c->l.id = OBD_TEST_RESPONSE;
    c->l.accept = 0;
    c->l.decode = obd_decode;
    c->l.request = obd_request;
    c->l.delay_ms = CE_OBD_REQUEST_DELAY_MS;
    c->pid = (p_u8)pid;
    c->size = (p_u8)size;
    c->offset = offset;
    c->scale = scale;
    ce_sens_init_stored(&c->s, type, 0);     /* never expires */
}

/* ================================================================ AEM X-Series EGT */

static void egt_decode(ce_rcan_l *l, ce_rcan *H, const ce_can_frame *f, p_u32 now_us)
{
    ce_rcan_egt *c = (ce_rcan_egt *)l;
    unsigned egt = ((unsigned)f->d[0] << 8) | f->d[1];      /* SWAP_UINT16(data16[0]) */

    (void)H;
    /* no status flags, just a value */
    ce_sens_set_valid(&c->s, (float)egt, now_us);
}

static void egt_init(ce_rcan_egt *c, int idx, int type)
{
    c->l.id = (p_u32)(AEM_EGT_BASE + (unsigned long)idx);
    c->l.accept = 0;
    c->l.decode = egt_decode;
    c->l.request = 0;
    c->l.delay_ms = 0;
    /* the sensor transmits at 10 Hz, allow a frame to be missed */
    ce_sens_init_stored(&c->s, type, MS2US(3u * AEM_EGT_PERIOD_MS));
}

/* ================================================================ AemXSeriesWideband */

#define WBO_TIMEOUT_US MS2US(3u * CE_WBO_TX_PERIOD_MS)    /* sensor_timeout: allow a frame to be missed */

static int wbo_type(const ce_rcan *H, const ce_rcan_wbo *w)
{
    return H->cfg ? H->cfg->wbo[w->idx].type : CE_WBO_DISABLED;
}

static int wbo_accept(const ce_rcan_l *l, const ce_rcan *H, int bus, const ce_can_frame *f)
{
    const ce_rcan_wbo *w = (const ce_rcan_wbo *)l;
    int type;

    if (!H->cfg)
        return 0;
    if (bus != (H->cfg->wbo_second_bus ? 1 : 0))      /* getWidebandBus() */
        return 0;
    if (f->len != 8)
        return 0;
    type = wbo_type(H, w);
    if (type == CE_WBO_DISABLED)
        return 0;
    /* rusEFI WBO uses standard CAN IDs: 0th sensor is 0x190 and 0x191, 1st is 0x192, 0x193 */
    if (!f->ext && type == CE_WBO_RUSEFI) {
        p_u32 base = RUSEFI_BASE + 2u * H->cfg->wbo[w->idx].re_id;

        return f->id == base || f->id == base + 1u;
    }
    /* AEM uses extended CAN ID: 0x00000180, 0x00000181, ... */
    if (f->ext && type == CE_WBO_AEM)
        return f->id == AEM_BASE + H->cfg->wbo[w->idx].aem_id;
    return 0;
}

static int wbo_heater_allowed(const ce_rcan *H, const ce_rcan_wbo *w)
{
    return wbo_type(H, w) == CE_WBO_AEM || H->heater_control;
}

void ce_rcan_wbo_refresh(ce_rcan *H, ce_rcan_wbo *w, p_u32 now_us)
{
    ce_wbo_state *st = &w->st;
    int type = wbo_type(H, w);
    p_u32 d, seen;

    /* Report ECU to WBO allow state */
    st->allowed = (p_u8)wbo_heater_allowed(H, w);
    /* cefi: never heard is silent (rusEFI: m_lastUpdate starts at 0 ticks). The 32-bit
       microsecond difference stands in for the tick compare, with the registry's rules: a
       frame stamped after 'now' (the receive context is ahead of the caller's clock sample)
       gives a difference above half the range and is fresh, and the silent state latches
       (heard cleared) so the 2^32 us wrap cannot make a stale frame look fresh again. */
    seen = w->last_us;
    d = ce_time_since(now_us, seen);
    if (w->heard && d > WBO_TIMEOUT_US && d < 0x80000000u) {
        /* the receive context may store a fresh frame meanwhile: clear the latch only if the
           stamp is still the one d was computed from (a one-instant window is left) */
        if (w->last_us == seen)
            w->heard = 0;
    }
    if (!w->heard) {
        st->can_silent = 1;
        st->is_valid = 0;
        /* reset all gauges and indicator not to confuse users */
        st->heater_duty = 0;
        st->pump_duty = 0;
        st->temp_c = 0;
        st->nernst_mv = 0;
        st->state_code = CE_WBS_CAN_SILENT;
        return;
    }
    st->can_silent = 0;

    if (type == CE_WBO_RUSEFI) {
        /* This is RE WBO */
        st->is_valid = w->afr_valid;
        /* Report state code from WBO */
        st->state_code = w->state_code;
        return;
    } else if (type == CE_WBO_AEM) {
        /* This is AEM with two flags only and no debug fields */
        st->heater_duty = 0;
        st->pump_duty = 0;
        st->temp_c = 0;
        st->nernst_mv = 0;
        if (w->is_fault) {
            st->state_code = CE_WBS_HACK_INVALID_AEM;
            st->is_valid = 0;
        } else {
            /* TODO in rusEFI: better status code? */
            st->state_code = w->afr_valid ? CE_WBS_RUNNING : CE_WBS_WARMUP;
            st->is_valid = w->afr_valid;
            st->fae_detected = w->fae;
        }
        return;
    }
    /* disabled or analog: clear all livedata */
    st->heater_duty = 0;
    st->pump_duty = 0;
    st->temp_c = 0;
    st->nernst_mv = 0;
    st->is_valid = 0;
}

/* refreshSmoothedLambda */
static void wbo_smoothed(ce_rcan *H, ce_rcan_wbo *w, float lambda, p_u32 now_us)
{
    ce_sensors *S = H->S;

    if (!S || !S->cfg)
        return;
    switch (w->s.type) {
    case CE_ST_Lambda1:
        ce_expavg_alpha(&S->avg1, S->cfg->afr_alpha);
        ce_sens_set_valid(&S->smoothed1, ce_expavg_init_or_avg(&S->avg1, lambda), now_us);
        break;
    case CE_ST_Lambda2:
        ce_expavg_alpha(&S->avg2, S->cfg->afr_alpha);
        ce_sens_set_valid(&S->smoothed2, ce_expavg_init_or_avg(&S->avg2, lambda), now_us);
        break;
    default:
        break;
    }
}

/* decodeAemXSeries: 1 if valid */
static int wbo_decode_aem(ce_rcan *H, ce_rcan_wbo *w, const ce_can_frame *f, p_u32 now_us)
{
    unsigned lambda_int;
    float lambda;

    /* we don't care */
    w->st.fw_unsupported = 0;
    w->st.fw_outdated = 0;

    /* reports in 0.0001 lambda per LSB, big endian */
    lambda_int = ((unsigned)f->d[0] << 8) | f->d[1];
    lambda = 0.0001f * (float)lambda_int;
    /* Bytes 2-3 - Oxygen in 0.001% units; Byte 4 - "System volts" in 0.1 units */

    w->is_fault = (p_u8)((f->d[7] & 0x40) != 0);      /* bit 6 indicates sensor fault */
    w->afr_valid = (p_u8)((f->d[6] & 0x80) != 0);     /* bit 7 indicates valid */
    w->fae = (p_u8)((f->d[6] & 0x02) != 0);           /* bit 1 indicates FAE sensor, not always true */

    if (w->is_fault || !w->afr_valid) {
        ce_sens_invalidate(&w->s, CE_SC_UNKNOWN);
        return 0;
    }
    ce_sens_set_valid(&w->s, lambda, now_us);
    wbo_smoothed(H, w, lambda, now_us);
    return 1;
}

static void wbo_error(ce_rcan *H, const char *msg)
{
    H->errors++;
    H->last_error = msg;
}

static void wbo_warning(ce_rcan *H, int code)
{
    H->warnings++;
    H->last_warning = code;
}

static unsigned le16(const ce_can_frame *f, int o)
{
    return (unsigned)f->d[o] | ((unsigned)f->d[o + 1] << 8);
}

/* decodeRusefiStandard: 1 if accepted */
static int wbo_decode_re(ce_rcan *H, ce_rcan_wbo *w, const ce_can_frame *f, p_u32 now_us)
{
    unsigned version = f->d[0];
    float lambda;

    if (version > CE_WBO_VERSION) {
        wbo_error(H, "Wideband controller has newer protocol version, please update ECU FW!");
        w->st.fw_unsupported = 1;
        return 0;
    }
    if (version < CE_WBO_VERSION_MIN) {
        wbo_error(H, "Wideband controller has outdated protocol version, please update WBO!");
        w->st.fw_unsupported = 1;
        return 0;
    }
    w->st.fw_unsupported = 0;
    /* compatible, but not latest */
    w->st.fw_outdated = (p_u8)(version != CE_WBO_VERSION);
    /* TODO in rusEFI: request and check builddate */

    w->st.temp_c = (p_u16)le16(f, 4);
    lambda = 0.0001f * (float)le16(f, 2);
    w->afr_valid = (p_u8)((f->d[1] & 0x01) != 0);

    if (!w->afr_valid) {
        if (w->state_code == CE_WBS_RUNNING) {
            /* nernstVoltage < 0.45: the scaled channel holds whole millivolts, and
               450 * 0.001f is above the double 0.45, so 450 mV is not "less" */
            if (w->st.nernst_mv < 450)
                ce_sens_invalidate(&w->s, CE_SC_HIGH);      /* too rich */
            else
                ce_sens_invalidate(&w->s, CE_SC_LOW);       /* too lean */
        } else {
            ce_sens_invalidate(&w->s, CE_SC_UNKNOWN);
        }
    } else {
        ce_sens_set_valid(&w->s, lambda, now_us);
        wbo_smoothed(H, w, lambda, now_us);
    }
    return 1;
}

static void wbo_decode_diag(ce_rcan *H, ce_rcan_wbo *w, const ce_can_frame *f)
{
    unsigned status;

    if (w->st.fw_unsupported)
        return;
    /* convert to percent */
    w->st.heater_duty = (p_u8)ce_f2u((float)f->d[6] / 2.55f);
    w->st.pump_duty = (p_u8)ce_f2u((float)f->d[4] / 2.55f);
    /* convert to volts: whole millivolts */
    w->st.nernst_mv = (p_u16)le16(f, 2);
    /* no conversion, just ohms */
    w->st.esr = (p_u16)le16(f, 0);

    /* The state is handled in refreshState() */
    status = f->d[5];
    w->state_code = (p_u8)status;
    if (status >= CE_WBS_DIDNT_HEAT && status <= CE_WBS_UNDERHEAT && wbo_heater_allowed(H, w))
        wbo_warning(H, w->idx == 0 ? OBD_WIDEBAND_1_FAULT : OBD_WIDEBAND_2_FAULT);
}

static void wbo_decode(ce_rcan_l *l, ce_rcan *H, const ce_can_frame *f, p_u32 now_us)
{
    ce_rcan_wbo *w = (ce_rcan_wbo *)l;
    int accepted = 0;

    /* acceptFrame has already guaranteed that this message belongs to us; we just have to
       check if it's AEM or rusEFI */
    if (wbo_type(H, w) == CE_WBO_RUSEFI) {
        w->seen_rx = 1;
        if ((f->id & 1u) != 0)
            wbo_decode_diag(H, w, f);                 /* low bit set: the "diag" frame */
        else
            accepted = wbo_decode_re(H, w, f, now_us);
    } else {
        accepted = wbo_decode_aem(H, w, f, now_us);
    }
    if (accepted) {
        w->last_us = now_us;
        w->heard = 1;
    }
    /* Do refresh on each CAN packet */
    ce_rcan_wbo_refresh(H, w, now_us);
}

static void wbo_init(ce_rcan_wbo *w, int idx, int type)
{
    w->l.id = 0;                  /* the ID passed here doesn't matter: acceptFrame is overridden */
    w->l.accept = wbo_accept;
    w->l.decode = wbo_decode;
    w->l.request = 0;
    w->l.delay_ms = 0;
    ce_sens_init_stored(&w->s, type, WBO_TIMEOUT_US);
    w->idx = (p_u8)idx;
    w->st.state_code = CE_WBS_CAN_SILENT;     /* silent: no one has spoken to us so far */
    w->state_code = CE_WBS_CAN_SILENT;
    w->st.heater_duty = 0;
    w->st.pump_duty = 0;
    w->st.is_valid = 0;
    w->st.can_silent = 0;
    w->st.allowed = 0;
    w->st.fae_detected = 0;
    w->st.temp_c = 0;
    w->st.nernst_mv = 0;
    w->st.esr = 0;
    w->afr_valid = 0;
    w->is_fault = 0;
    w->fae = 0;
    /* wait for the first rusEFI WBO standard frame with the protocol version field */
    w->st.fw_unsupported = 1;
    /* do not light "FW: need update" until we get some data from the WBO */
    w->st.fw_outdated = 0;
    w->seen_rx = 0;
    w->heard = 0;
    w->last_us = 0;
}

const ce_wbo_state *ce_rcan_wbo_state(ce_rcan *H, int idx, p_u32 now_us)
{
    if (idx < 0 || idx >= CE_WBO_COUNT)
        return 0;
    ce_rcan_wbo_refresh(H, &H->wbo[idx], now_us);
    return &H->wbo[idx].st;
}

void ce_rcan_time(ce_rcan *H, p_u32 now_us)
{
    int i;

    for (i = 0; i < CE_WBO_COUNT; i++)
        ce_rcan_wbo_refresh(H, &H->wbo[i], now_us);
}

/* ================================================================ setup */

void ce_rcan_defaults(ce_rcan_cfg *c)
{
    int i;

    /* setDefaultWboSettings */
    for (i = 0; i < CE_WBO_COUNT; i++) {
        c->wbo[i].type = CE_WBO_RUSEFI;
        c->wbo[i].re_id = (p_u8)i;
        c->wbo[i].aem_id = (p_u8)i;
    }
    c->wbo_second_bus = 0;
    c->enable_aem_x = 0;
    c->enable_aem_egt = 0;
    c->can_read = 0;
    c->can_write = 0;
    c->consume_obd = 0;
}

void ce_rcan_init(ce_rcan *H, ce_sreg *reg, ce_sensors *S)
{
    int i;
    static const int egt_type[6] = {CE_ST_EGT1, CE_ST_EGT2, CE_ST_EGT3, CE_ST_EGT4, CE_ST_EGT5, CE_ST_EGT6};

    H->reg = reg;
    H->S = S;
    H->cfg = 0;
    H->heater_control = 0;
    H->n = 0;
    H->pending = 0;
    H->has_pending = 0;
    H->last_req_ms = 0;
    H->req_delay_ms = 0;
    H->errors = 0;
    H->last_error = 0;
    H->warnings = 0;
    H->last_warning = 0;
    for (i = 0; i < CE_RCAN_MAX; i++)
        H->list[i] = 0;

    wbo_init(&H->wbo[0], 0, CE_ST_Lambda1);
    wbo_init(&H->wbo[1], 1, CE_ST_Lambda2);
    for (i = 0; i < 6; i++)
        egt_init(&H->egt[i], i, egt_type[i]);
    ce_rcan_obd_init(&H->obd[0], CE_OBD_PID_RPM, 2, 0, (float)CE_OBD_RPM_MULT, CE_ST_Rpm);
    ce_rcan_obd_init(&H->obd[1], CE_OBD_PID_COOLANT, 1, CE_OBD_TEMP_EXTRA, 1.0f, CE_ST_Clt);
    ce_rcan_obd_init(&H->obd[2], CE_OBD_PID_INTAKE_TEMP, 1, CE_OBD_TEMP_EXTRA, 1.0f, CE_ST_Iat);
    /* rusEFI asks the intake temperature PID for the throttle (a copy-paste slip in
       init_can_sensors.cpp; the commented-out line next to it has PID_ENGINE_LOAD); kept as is */
    ce_rcan_obd_init(&H->obd[3], CE_OBD_PID_INTAKE_TEMP, 1, 0, CE_OBD_TPS_BYTE_PERCENT, CE_ST_Tps1);
}

int ce_rcan_start(ce_rcan *H, const ce_rcan_cfg *cfg)
{
    int i, rc = 0;

    H->cfg = cfg;
    /* cefi: one tune field (consumeObdSensors) feeds both structs; they must agree */
    if (H->S && H->S->cfg && (cfg->consume_obd != 0) != (H->S->cfg->consume_obd != 0)) {
        wbo_error(H, "consume_obd and the sensor config differ.");
        return -1;
    }
    /* initLambda: registerCanSensor(aem1), (aem2) */
    if (H->S && (!H->S->cfg || (cfg->enable_aem_x != 0) != (H->S->cfg->can_wideband != 0))) {
        /* cefi: rusEFI has one setting (enableAemXSeries); the two flags must agree or the
           analog and the CAN Lambda would both be registered */
        wbo_error(H, "enable_aem_x and can_wideband differ.");
        rc = -1;
    } else if (cfg->enable_aem_x) {
        if (!cfg->can_write || !cfg->can_read) {
            wbo_error(H, "CAN read and write are required to use CAN wideband.");
            rc = -1;
        } else {
            for (i = 0; i < CE_WBO_COUNT; i++)
                (void)ce_rcan_register(H, &H->wbo[i].l, &H->wbo[i].s);
        }
    }
    /* initEgt */
    if (cfg->enable_aem_egt) {
        if (!cfg->can_read) {
            wbo_error(H, "CAN read is required to use CAN EGT.");
            rc = -1;
        } else {
            for (i = 0; i < 6; i++)
                (void)ce_rcan_register(H, &H->egt[i].l, &H->egt[i].s);
        }
    }
    /* initCanSensors */
    if (cfg->consume_obd) {
        for (i = 0; i < 4; i++)
            (void)ce_rcan_register(H, &H->obd[i].l, &H->obd[i].s);
    }
    return rc;
}

void ce_rcan_stop(ce_rcan *H)
{
    int i;

    for (i = 0; i < CE_WBO_COUNT; i++) {
        rcan_remove(H, &H->wbo[i].l);
        ce_sens_unregister(H->reg, &H->wbo[i].s);
    }
    for (i = 0; i < 6; i++) {
        rcan_remove(H, &H->egt[i].l);
        ce_sens_unregister(H->reg, &H->egt[i].s);
    }
    for (i = 0; i < 4; i++) {
        rcan_remove(H, &H->obd[i].l);
        ce_sens_unregister(H->reg, &H->obd[i].s);
    }
    H->has_pending = 0;
    H->req_delay_ms = 0;
}
