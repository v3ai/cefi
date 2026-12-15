/* ce_p2_candash.c - tune page 2, area "candash": defaults, checks, output channels.
 * Defaults (candash, tune revision 19): rusEFI's setDefaultEngineConfiguration (no dash, CAN1 for the AiM frames, both wideband entries
 * the rusEFI controller with reId = aemId = the index (default_fuel.cpp:331), no IMU, the I/O box off, widebandOnSecondBus off). The
 * channels are the AEM receivers', the EGT receivers', the IMU's and the I/O box's values, published from the ce_canio the platform points
 * the engine at; zero without one. (C) rusEFI contributors, GPL v3. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_extdev.h"
#include "ce_canio.h"
#include "ce_fmath.h"

void ce_p2_candash_defaults(ce_cfg *c)
{
    c->canNbcType = CE_NBC_NONE;
    c->canBroadcastUseChannel = 0;
    c->canWbo1_type = CE_WBO_RUSEFI;
    c->canWbo1_reId = 0;
    c->canWbo1_aemId = 0;
    c->canWbo2_type = CE_WBO_RUSEFI;
    c->canWbo2_reId = 1;
    c->canWbo2_aemId = 1;
    c->imuType = CE_IMU_NONE;
    c->msIoBox0_id = 0;
    c->msIoBox0_vss = 0;
}

const char *ce_p2_candash_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

static void p16(unsigned char *b, int off, p_s32 v)
{
    p_u32 u = (p_u32)v;

    b[off] = (unsigned char)(u & 0xFFu);
    b[off + 1] = (unsigned char)((u >> 8) & 0xFFu);
}

/* a lambda x10000 in a U16, 0 when the sensor has none */
static p_s32 lam(float v, int ok)
{
    return ok ? ce_clamp(ce_f2i_round(v * 10000.0f), 0L, 65535L) : 0L;
}

void ce_p2_candash_och(const ce_engine *e, unsigned char *b)
{
    const ce_canio *io = e->canio;
    p_u32 now;
    int i;

    if (e->xd != 0) {
        /* one set of channels for both sources, as rusEFI has one sensor each: the MAX3185x converters (initEgt starts them
           or the CAN gauges) and, with useSpiImu, the board's accelerometer */
        const ce_extdev *x = e->xd;

        for (i = 0; i < CE_AEM_EGT_N; i++)
            if (x->egt_state[i] == CE_EGT_OK)
                p16(b, 682 + 2 * i, ce_clamp(ce_f2i_round(x->egt_s[i].result.v * 4.0f), -32768L, 32767L));
        if (CE_B(e->cfg, useSpiImu)) {
            p16(b, 694, ce_clamp(ce_f2i_round(x->accm.lat * 1000.0f), -32768L, 32767L));
            p16(b, 696, ce_clamp(ce_f2i_round(x->accm.lon * 1000.0f), -32768L, 32767L));
            p16(b, 698, ce_clamp(ce_f2i_round(x->accm.vert * 1000.0f), -32768L, 32767L));
        }
    }
    if (io == 0)
        return;
    now = io->now_ms;
    for (i = 0; i < 2; i++) {
        const ce_rcan_wbo *w = &io->rcan.wbo[i];

        p16(b, 672 + 2 * i, lam(w->lambda, w->st.is_valid));
        p16(b, 676 + 2 * i, lam(w->smoothed, w->st.is_valid));
        b[680 + i] = w->st.state_code;
    }
    for (i = 0; i < CE_AEM_EGT_N; i++) {
        float v;

        if (ce_aem_egt_get(&io->egt, i, now, &v))
            p16(b, 682 + 2 * i, ce_clamp(ce_f2i_round(v * 4.0f), -32768L, 32767L));
    }
    if (e->xd == 0 || !CE_B(e->cfg, useSpiImu)) {
        p16(b, 694, ce_clamp(ce_f2i_round(io->imu.lat * 1000.0f), -32768L, 32767L));
        p16(b, 696, ce_clamp(ce_f2i_round(io->imu.lon * 1000.0f), -32768L, 32767L));
        p16(b, 698, ce_clamp(ce_f2i_round(io->imu.vert * 1000.0f), -32768L, 32767L));
    }
    p16(b, 700, ce_clamp(ce_f2i_round(io->imu.yaw_rate * 1000.0f), -32768L, 32767L));
    b[702] = (unsigned char)io->iobox.state;
    for (i = 0; i < CE_IOBOX_ADC_COUNT; i++)
        p16(b, 704 + 2 * i, (p_s32)io->iobox.adc[i]);
    for (i = 0; i < CE_IOBOX_TACH_COUNT; i++)
        p16(b, 718 + 2 * i, (p_s32)io->iobox.tach[i].teeth);
}
