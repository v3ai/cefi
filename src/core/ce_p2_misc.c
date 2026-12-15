/* ce_p2_misc.c - tune page 2, area "instant rpm and miscellaneous": defaults, checks, output channels. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_kline.h"
#include "ce_trigrf.h"
#include "ce_fmath.h"
#include "ce_dyno.h"
#include "ce_math.h"

void ce_p2_misc_defaults(ce_cfg *c)
{
    c->primingDelay = 50;               /* rusEFI default: 0.5 s (0.01 s counts) */
    CE_SETB(c, kLineDoHondaSend, 1);    /* the K-line of default_base_engine.cpp */
    c->kLineBaudRate = CE_KLINE_BAUD;
    c->kLinePeriodUs = 300;
    /* setDynoDefaults */
    c->dynoRpmStep = 100;
    c->dynoSaeTemperatureC = 20;
    c->dynoSaeBaro = 101.32500411216164f;       /* STD_ATMOSPHERE */
    c->dynoSaeRelativeHumidity = 80;
    c->dynoCarWheelDiaInch = 18;
    c->dynoCarWheelTireWidthMm = 235;
    c->dynoCarWheelAspectRatio = 40;
    c->dynoCarGearPrimaryReduction = 1.0f;
    c->dynoCarGearRatio = 1.0f;
    c->dynoCarGearFinalDrive = 4.2f;
    c->dynoCarCarMassKg = 1000;
    c->dynoCarCargoMassKg = 95;
    c->dynoCarCoeffOfDrag = 0.29f;
    c->dynoCarFrontalAreaM2 = 1.85f;
    /* default_base_engine.cpp: what a zero is replaced with */
    c->referenceTorqueForGenerator = 250.0f;
    c->referenceMapForGenerator = 100.0f;
    c->referenceVeForGenerator = 75.0f;
    CE_SETB(c, isFasterEngineSpinUpEnabled, 1);    /* rusEFI setDefaultCranking; alwaysInstantRpm is off */
}

const char *ce_p2_misc_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

/* rusEFI: instantRpm, instantRpmRange (U16), 0 until the decoder has a speed; hp and torque from the dyno;
   what main.c sets: rtcUnixEpochTime, internalVref, internalMcuTemperature. cefi: spinningUp */
void ce_p2_misc_och(const ce_engine *e, unsigned char *b)
{
    p_s32 v = e->trig.rf.ok ? ce_f2i_round(ce_trigrf_instant_rpm(&e->trig)) : 0;
    p_s32 r = e->trig.rf.ok ? ce_f2i_round(ce_trigrf_instant_range(&e->trig)) : 0;
    p_s32 hp = e->dyno ? ce_clamp(ce_dyno_hp(e->dyno), -32768L, 32767L) : 0L;
    p_s32 tq = e->dyno ? ce_clamp(ce_dyno_torque(e->dyno), -32768L, 32767L) : 0L;

    v = ce_clamp(v, 0L, 65535L);
    r = ce_clamp(r, 0L, 65535L);
    b[496] = (unsigned char)((p_u32)v & 0xFFu);
    b[497] = (unsigned char)(((p_u32)v >> 8) & 0xFFu);
    b[498] = (unsigned char)((p_u32)r & 0xFFu);
    b[499] = (unsigned char)(((p_u32)r >> 8) & 0xFFu);
    ce_wr16le(b + 500, (p_u32)hp & 0xFFFFu);
    ce_wr16le(b + 502, (p_u32)tq & 0xFFFFu);
    ce_wr16le(b + 504, (p_u32)e->rtc_epoch & 0xFFFFu);
    ce_wr16le(b + 506, ((p_u32)e->rtc_epoch >> 16) & 0xFFFFu);
    ce_wr16le(b + 508, (p_u32)e->mcu_vref_mv & 0xFFFFu);
    b[510] = (unsigned char)((p_u32)e->mcu_temp & 0xFFu);
    b[511] = (unsigned char)ce_trigrf_spinning_up(&e->trig);
}
