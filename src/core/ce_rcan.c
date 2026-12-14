/* ce_rcan.c - the CAN widebands and the AEM X-Series EGT kit, in the sensor registry (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3; the file list is in ce_rcan.h. Deviations from rusEFI are
 * marked "cefi:". */
#include "ce_rcan.h"
#include "ce_cfg.h"
#include "ce_fmath.h"
#include "ce_obd.h"
#include "p_util.h"

#define MS2US(ms) ((p_u32)(ms) * 1000u)

#define AEM_BASE        0x180u        /* aem_base */
#define RUSEFI_BASE     0x190u        /* WB_DATA_BASE_ADDR */
#define WBO_TIMEOUT_US MS2US(3u * CE_WBO_TX_PERIOD_MS)    /* sensor_timeout: allow a frame to be missed */

/* ================================================================ AemXSeriesWideband */

int ce_rcan_wbo_type(const ce_cfg *c, int idx)
{
    return idx == 0 ? (int)c->canWbo1_type : (int)c->canWbo2_type;
}

int ce_rcan_accept(const ce_cfg *c, int idx, int bus, const ce_can_frame *f)
{
    int type = ce_rcan_wbo_type(c, idx);

    if (bus != (CE_B(c, widebandOnSecondBus) ? 1 : 0))      /* getWidebandBus() */
        return 0;
    if (f->len != 8 || type == CE_WBO_DISABLED)
        return 0;
    /* rusEFI WBO uses standard CAN IDs: 0th sensor is 0x190 and 0x191, 1st is 0x192, 0x193 */
    if (!f->ext && type == CE_WBO_RUSEFI) {
        p_u32 base = RUSEFI_BASE + 2u * (p_u32)(idx == 0 ? c->canWbo1_reId : c->canWbo2_reId);

        return f->id == base || f->id == base + 1u;
    }
    /* AEM uses extended CAN ID: 0x00000180, 0x00000181, ... */
    if (f->ext && type == CE_WBO_AEM)
        return f->id == AEM_BASE + (p_u32)(idx == 0 ? c->canWbo1_aemId : c->canWbo2_aemId);
    return 0;
}

static int heater_allowed(const ce_rcan *H, int type)
{
    return type == CE_WBO_AEM || H->heater_control;
}

/* refreshState */
static void refresh(ce_rcan *H, const ce_cfg *c, int idx, p_u32 now_us)
{
    ce_rcan_wbo *w = &H->wbo[idx];
    ce_wbo_state *st = &w->st;
    int type = ce_rcan_wbo_type(c, idx);
    p_u32 d;

    /* Report ECU to WBO allow state */
    st->allowed = (p_u8)heater_allowed(H, type);
    /* cefi: never heard is silent (rusEFI: m_lastUpdate starts at 0 ticks). The 32-bit microsecond difference stands in for
       the tick compare, with the registry's rules: a frame stamped after 'now' gives a difference above half the range and is
       fresh, and the silent state latches (heard cleared) so the 2^32 us wrap cannot make a stale frame look fresh again. */
    d = ce_time_since(now_us, w->last_us);
    if (w->heard && d > WBO_TIMEOUT_US && d < 0x80000000u)
        w->heard = 0;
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
    }
    /* AEM: two flags only and no debug fields; disabled or analog: clear all livedata */
    st->heater_duty = 0;
    st->pump_duty = 0;
    st->temp_c = 0;
    st->nernst_mv = 0;
    if (type != CE_WBO_AEM) {
        st->is_valid = 0;
    } else if (w->is_fault) {
        st->state_code = CE_WBS_HACK_INVALID_AEM;
        st->is_valid = 0;
    } else {
        /* TODO in rusEFI: better status code? */
        st->state_code = w->afr_valid ? CE_WBS_RUNNING : CE_WBS_WARMUP;
        st->is_valid = w->afr_valid;
        st->fae_detected = w->fae;
    }
}

/* the clock the registry's sensors are stamped with: the registry's own (the main loop's microseconds) */
static p_u32 stamp(const ce_rcan *H, p_u32 now_us)
{
    return H->reg ? H->reg->now_us : now_us;
}

/* setValidValue and refreshSmoothedLambda */
static void sample(ce_rcan *H, const ce_cfg *c, ce_rcan_wbo *w, p_u32 now_us)
{
    float alpha = c->afrExpAverageAlpha;

    /* default_base_engine.cpp: afrExpAverageAlpha is 1 when it is <= 0 or > 1 */
    if (!(alpha > 0.0f && alpha <= 1.0f))
        alpha = 1.0f;
    w->lambda = 0.0001f * (float)w->raw;
    ce_sens_set_valid(&w->s, w->lambda, stamp(H, now_us));
    ce_expavg_alpha(&w->avg, alpha);
    w->smoothed = ce_expavg_init_or_avg(&w->avg, w->lambda);
    /* the sensor library registers SmoothedLambda1/2 always (init_lambda.cpp); with enableAemXSeries their values are these */
    if (H->reg) {
        ce_sens *sm = H->reg->e[w->s.type == CE_ST_Lambda1 ? CE_ST_SmoothedLambda1 : CE_ST_SmoothedLambda2].s;

        if (sm)
            ce_sens_set_valid(sm, w->smoothed, stamp(H, now_us));
    }
}

/* decodeAemXSeries: 1 if valid */
static int decode_aem(ce_rcan *H, const ce_cfg *c, ce_rcan_wbo *w, const ce_can_frame *f, p_u32 now_us)
{
    /* we don't care */
    w->st.fw_unsupported = 0;
    w->st.fw_outdated = 0;

    /* reports in 0.0001 lambda per LSB, big endian; bytes 2-3 - oxygen in 0.001% units; byte 4 - "System volts" in 0.1 units */
    w->raw = (p_u16)(((unsigned)f->d[0] << 8) | f->d[1]);
    w->is_fault = (p_u8)((f->d[7] & 0x40) != 0);      /* bit 6 indicates sensor fault */
    w->afr_valid = (p_u8)((f->d[6] & 0x80) != 0);     /* bit 7 indicates valid */
    w->fae = (p_u8)((f->d[6] & 0x02) != 0);           /* bit 1 indicates FAE sensor, not always true */

    if (w->is_fault || !w->afr_valid) {
        ce_sens_invalidate(&w->s, CE_SC_UNKNOWN);
        return 0;
    }
    sample(H, c, w, now_us);
    return 1;
}

static void fail(ce_rcan *H, const char *msg)
{
    H->errors++;
    H->last_error = msg;
}

/* decodeRusefiStandard: 1 if accepted */
static int decode_re(ce_rcan *H, const ce_cfg *c, ce_rcan_wbo *w, const ce_can_frame *f, p_u32 now_us)
{
    unsigned version = f->d[0];

    if (version > CE_WBO_VERSION) {
        fail(H, "Wideband controller has newer protocol version, please update ECU FW!");
        w->st.fw_unsupported = 1;
        return 0;
    }
    if (version < CE_WBO_VERSION_MIN) {
        fail(H, "Wideband controller has outdated protocol version, please update WBO!");
        w->st.fw_unsupported = 1;
        return 0;
    }
    w->st.fw_unsupported = 0;
    /* compatible, but not latest */
    w->st.fw_outdated = (p_u8)(version != CE_WBO_VERSION);
    /* TODO in rusEFI: request and check builddate */

    w->st.temp_c = (p_u16)ce_rd16le(f->d + 4);
    w->raw = (p_u16)ce_rd16le(f->d + 2);
    w->is_fault = 0;
    w->afr_valid = (p_u8)((f->d[1] & 0x01) != 0);

    if (w->afr_valid)
        sample(H, c, w, now_us);
    else if (w->state_code == CE_WBS_RUNNING)
        /* nernstVoltage < 0.45: the scaled channel holds whole millivolts, and 450 * 0.001f is above the double 0.45, so
           450 mV is not "less". Below: too rich, else too lean */
        ce_sens_invalidate(&w->s, w->st.nernst_mv < 450 ? CE_SC_HIGH : CE_SC_LOW);
    else
        ce_sens_invalidate(&w->s, CE_SC_UNKNOWN);
    return 1;
}

/* decodeRusefiDiag: 1 unless the firmware was refused */
static int decode_diag(ce_rcan *H, const ce_cfg *c, int idx, const ce_can_frame *f)
{
    ce_rcan_wbo *w = &H->wbo[idx];
    unsigned status;

    if (w->st.fw_unsupported)
        return 0;
    /* convert to percent */
    w->st.heater_duty = (p_u8)ce_f2u((float)f->d[6] / 2.55f);
    w->st.pump_duty = (p_u8)ce_f2u((float)f->d[4] / 2.55f);
    /* convert to volts: whole millivolts */
    w->st.nernst_mv = (p_u16)ce_rd16le(f->d + 2);
    /* no conversion, just ohms */
    w->st.esr = (p_u16)ce_rd16le(f->d);

    /* The state is handled in refreshState() */
    status = f->d[5];
    w->state_code = (p_u8)status;
    if (status >= CE_WBS_DIDNT_HEAT && status <= CE_WBS_UNDERHEAT && heater_allowed(H, ce_rcan_wbo_type(c, idx))) {
        H->warnings++;                                /* wbo::describeStatus: the fault of this controller */
        H->last_warning = idx == 0 ? CE_OBD_Wideband_1_Fault : CE_OBD_Wideband_2_Fault;
    }
    return 1;
}

unsigned ce_rcan_rx(ce_rcan *H, const ce_cfg *c, int bus, const ce_can_frame *f, p_u32 now_us)
{
    unsigned r = 0;
    int i;

    for (i = 0; i < CE_WBO_COUNT; i++) {
        ce_rcan_wbo *w = &H->wbo[i];
        unsigned b = CE_RCAN_TAKEN;
        int accepted = 0;

        if (!ce_rcan_accept(c, i, bus, f))
            continue;
        /* acceptFrame has already guaranteed that this message belongs to us; just AEM or rusEFI */
        if (ce_rcan_wbo_type(c, i) == CE_WBO_RUSEFI) {
            w->seen_rx = 1;
            if ((f->id & 1u) != 0) {                  /* low bit set: the "diag" frame */
                if (decode_diag(H, c, i, f))
                    b |= CE_RCAN_DIAG;
            } else {
                accepted = decode_re(H, c, w, f, now_us);
                if (accepted)
                    b |= CE_RCAN_SAMPLE;
            }
        } else {
            accepted = decode_aem(H, c, w, f, now_us);
            b |= CE_RCAN_SAMPLE;
        }
        if (accepted) {
            w->last_us = now_us;
            w->heard = 1;
        }
        refresh(H, c, i, now_us);                     /* Do refresh on each CAN packet */
        r |= b << (i * CE_RCAN_SHIFT);
    }
    return r;
}

const ce_wbo_state *ce_rcan_wbo_state(ce_rcan *H, const ce_cfg *c, int idx, p_u32 now_us)
{
    if (idx < 0 || idx >= CE_WBO_COUNT)
        return 0;
    refresh(H, c, idx, now_us);
    return &H->wbo[idx].st;
}

void ce_rcan_time(ce_rcan *H, const ce_cfg *c, p_u32 now_us)
{
    int i;

    for (i = 0; i < CE_WBO_COUNT; i++)
        refresh(H, c, i, now_us);
}

static void wbo_init(ce_rcan_wbo *w, int type)
{
    ce_sens_init_stored(&w->s, type, WBO_TIMEOUT_US);
    ce_expavg_init(&w->avg);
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
    /* wait for the first rusEFI WBO standard frame with the protocol version field */
    w->st.fw_unsupported = 1;
    /* do not light "FW: need update" until we get some data from the WBO */
    w->st.fw_outdated = 0;
    w->raw = 0;
    w->lambda = 0.0f;
    w->smoothed = 0.0f;
    w->afr_valid = 0;
    w->is_fault = 0;
    w->fae = 0;
    w->seen_rx = 0;
    w->heard = 0;
    w->last_us = 0;
}

void ce_rcan_init(ce_rcan *H)
{
    wbo_init(&H->wbo[0], CE_ST_Lambda1);
    wbo_init(&H->wbo[1], CE_ST_Lambda2);
    H->reg = 0;
    H->heater_control = 0;
    H->errors = 0;
    H->last_error = 0;
    H->warnings = 0;
    H->last_warning = 0;
}

void ce_rcan_release(ce_rcan *H)
{
    int i;

    if (H->reg == 0)
        return;
    for (i = 0; i < CE_WBO_COUNT; i++)
        ce_sens_unregister(H->reg, &H->wbo[i].s);
    H->reg = 0;
}

int ce_rcan_configure(ce_rcan *H, const ce_cfg *c, ce_sreg *reg)
{
    int i;

    ce_rcan_release(H);
    if (reg == 0 || !CE_B(c, enableAemXSeries))
        return 0;
    if (!CE_B(c, canWriteEnabled) || !CE_B(c, canReadEnabled)) {
        fail(H, "CAN read and write are required to use CAN wideband.");
        return -1;
    }
    H->reg = reg;
    for (i = 0; i < CE_WBO_COUNT; i++)
        (void)ce_sens_register(reg, &H->wbo[i].s);
    return 0;
}

/* ================================================================ AEM X-Series EGT */

void ce_aem_egt_init(ce_aem_egt *s)
{
    int i;

    for (i = 0; i < CE_AEM_EGT_N; i++) {
        s->valid[i] = 0;
        s->egt[i] = 0.0f;
        s->last_ms[i] = 0;
        ce_sens_init_stored(&s->s[i], CE_ST_EGT1 + i, MS2US(CE_AEM_EGT_TIMEOUT_MS));
    }
    s->reg = 0;
}

void ce_aem_egt_release(ce_aem_egt *s)
{
    int i;

    if (s->reg == 0)
        return;
    for (i = 0; i < CE_AEM_EGT_N; i++)
        ce_sens_unregister(s->reg, &s->s[i]);
    s->reg = 0;
}

int ce_aem_egt_configure(ce_aem_egt *s, const ce_cfg *c, ce_sreg *reg)
{
    int i;

    ce_aem_egt_release(s);
    if (reg == 0 || !CE_B(c, enableAemXSeriesEgt))
        return 0;
    if (!CE_B(c, canReadEnabled))
        return -1;                        /* "CAN read is required to use CAN EGT." */
    s->reg = reg;
    for (i = 0; i < CE_AEM_EGT_N; i++)
        (void)ce_sens_register(reg, &s->s[i]);
    return 0;
}

int ce_aem_egt_rx(ce_aem_egt *s, const ce_can_frame *f, p_u32 now_ms)
{
    int i;

    if (f->id < CE_AEM_EGT_BASE || f->id >= CE_AEM_EGT_BASE + CE_AEM_EGT_N)
        return 0;
    i = (int)(f->id - CE_AEM_EGT_BASE);
    s->egt[i] = (float)(((p_u32)f->d[0] << 8) | f->d[1]);   /* no status flags, just a value */
    s->valid[i] = 1;
    s->last_ms[i] = now_ms;
    if (s->reg)
        ce_sens_set_valid(&s->s[i], s->egt[i], s->reg->now_us);
    return 1;
}

int ce_aem_egt_get(const ce_aem_egt *s, int i, p_u32 now_ms, float *v)
{
    if (i < 0 || i >= CE_AEM_EGT_N || !s->valid[i] || now_ms - s->last_ms[i] > CE_AEM_EGT_TIMEOUT_MS)
        return 0;
    *v = s->egt[i];
    return 1;
}
