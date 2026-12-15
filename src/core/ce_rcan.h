/* ce_rcan.h - the CAN wideband controllers (rusEFI's own and AEM X-Series, canWbo[0] and canWbo[1]) and the AEM X-Series
 * EGT gauge kit, in the sensor registry (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/controllers/sensors/impl/{AemXSeriesLambda,AemXSeriesEgt}.{h,cpp},
 *   firmware/controllers/sensors/wideband_state.txt,
 *   firmware/init/sensor/{init_egt,init_lambda}.cpp (the CAN parts),
 *   firmware/controllers/can/wideband_firmware/for_rusefi/wideband_can.h.
 *
 * Every sensor is a stored sensor of the registry (ce_sens.h) with rusEFI's timeouts, so the rest of the engine reads it with
 * ce_sensor_get(). With enableAemXSeries the sensor library (ce_sensp.h) leaves Lambda1 and Lambda2 to the widebands here.
 * The other sensors that arrive in CAN frames (CanSensor, the OBD-II consumers) are ce_cansens.h.
 *
 * Settings are the tune's, read in place: canWbo1_*, canWbo2_*, widebandOnSecondBus and enableAemXSeriesEgt (ce_p2_candash.h),
 * enableAemXSeries and afrExpAverageAlpha (ce_p2_sens.h), canReadEnabled and canWriteEnabled (ce_p2_can.h). The decoding runs
 * whenever the tune's entry selects the controller (the engine's own lambda_src takes the first one); the sensors are in the
 * registry only when enableAemXSeries / enableAemXSeriesEgt ask for them.
 *
 * The caller (ce_canio) hands every received frame to ce_rcan_rx and ce_aem_egt_rx, calls ce_rcan_time every loop (the silent
 * state) and keeps heater_control current. Loop only, like the bus layer. */
#ifndef CE_RCAN_H
#define CE_RCAN_H

#include "ce_can.h"
#include "ce_sens.h"

P_BEGIN_DECLS

struct ce_cfg;

/* can_wbo_type_e */
#define CE_WBO_RUSEFI    0
#define CE_WBO_AEM       1
#define CE_WBO_DISABLED  2

/* wbo::Status (wideband_can.h) */
#define CE_WBS_PREHEAT       0
#define CE_WBS_WARMUP        1
#define CE_WBS_RUNNING       2
#define CE_WBS_DIDNT_HEAT    3
#define CE_WBS_OVERHEAT      4
#define CE_WBS_UNDERHEAT     5
#define CE_WBS_NOT_ALLOWED   6
#define CE_WBS_CAN_SILENT    7
#define CE_WBS_HACK_INVALID_AEM 8   /* HACK_INVALID_AEM: extends the codes */

#define CE_WBO_VERSION      0xA0u   /* RUSEFI_WIDEBAND_VERSION */
#define CE_WBO_VERSION_MIN  0xA0u   /* RUSEFI_WIDEBAND_VERSION_MIN */
#define CE_WBO_COUNT 2              /* CAN_WBO_COUNT */
#define CE_WBO_TX_PERIOD_MS 10u     /* WBO_TX_PERIOD_MS: both kinds send at 100 Hz */

/* wideband_state_s: the live data of a CAN wideband */
typedef struct ce_wbo_state {
    p_u8 state_code, heater_duty, pump_duty;
    p_u8 is_valid, can_silent, allowed, fw_unsupported, fw_outdated, fae_detected;
    p_u16 temp_c;
    p_u16 nernst_mv;           /* nernstVoltage in 0.001 V, as the scaled channel stores it */
    p_u16 esr;
} ce_wbo_state;

/* AemXSeriesWideband (a rusEFI wideband controller or an AEM X-Series one) */
typedef struct ce_rcan_wbo {
    ce_sens s;                 /* Lambda1 or Lambda2 */
    ce_expavg avg;             /* expAverageLambda1 / 2 (refreshSmoothedLambda) */
    ce_wbo_state st;           /* wideband_state_s */
    p_u16 raw;                 /* the lambda of the last sample, valid or not, 0.0001 per LSB */
    float lambda, smoothed;    /* the last valid sample and its exponential average */
    p_u8 state_code;           /* m_stateCode: raw code of the sensor */
    p_u8 afr_valid, is_fault, fae;     /* m_afrIsValid, m_isFault, m_faeDetected */
    p_u8 seen_rx;              /* hasSeenRx */
    p_u8 heard;                /* a frame was accepted (m_lastUpdate is meaningful) */
    p_u32 last_us;             /* m_lastUpdate */
} ce_rcan_wbo;

typedef struct ce_rcan {
    ce_rcan_wbo wbo[CE_WBO_COUNT];       /* aem1, aem2 */
    ce_sreg *reg;              /* the registry the lambdas are in (enableAemXSeries), NULL: none */
    p_u8 heater_control;       /* engine->engineState.heaterControlEnabled */
    int errors;                /* firmwareError / criticalError count */
    const char *last_error;
    p_u32 warnings;            /* warning() count */
    int last_warning;          /* its ObdCode */
} ce_rcan;

/* what ce_rcan_rx did with a frame, a set of bits; entry 1's are shifted by CE_RCAN_SHIFT */
#define CE_RCAN_TAKEN   0x01u  /* the frame belongs to the entry (acceptFrame) */
#define CE_RCAN_SAMPLE  0x02u  /* a lambda sample: raw, st.is_valid and st.temp_c are new */
#define CE_RCAN_DIAG    0x04u  /* the rusEFI controller's diagnostic frame: state_code is new */
#define CE_RCAN_SHIFT   4

/* constructs the two widebands; once */
void ce_rcan_init(ce_rcan *H);
/* initLambda, the CAN branch: registers Lambda1 and Lambda2 when enableAemXSeries is on. 0 on success, -1 on a refused
   configuration (canReadEnabled and canWriteEnabled are required, rusEFI's criticalError; counted in H->errors). The caller
   released them before (the library behind `reg` may have restarted in between). */
int  ce_rcan_configure(ce_rcan *H, const struct ce_cfg *c, ce_sreg *reg);
/* takes them off the registry (cefi: rusEFI never unregisters a CAN sensor) */
void ce_rcan_release(ce_rcan *H);

/* wbo_s canWbo[idx].type */
int  ce_rcan_wbo_type(const struct ce_cfg *c, int idx);
/* AemXSeriesWideband::acceptFrame: the frame on `bus` belongs to entry idx */
int  ce_rcan_accept(const struct ce_cfg *c, int idx, int bus, const ce_can_frame *f);
/* decodeFrame for the entries that accept the frame; the bits above */
unsigned ce_rcan_rx(ce_rcan *H, const struct ce_cfg *c, int bus, const ce_can_frame *f, p_u32 now_us);
/* refreshState for both (what rusEFI does when the live data is read) and the silent latch; the main loop calls it */
void ce_rcan_time(ce_rcan *H, const struct ce_cfg *c, p_u32 now_us);
/* getLiveData<wideband_state_s>(idx): refreshes and returns the state; NULL if idx >= 2 */
const ce_wbo_state *ce_rcan_wbo_state(ce_rcan *H, const struct ce_cfg *c, int idx, p_u32 now_us);

/* ---- AEM X-Series EGT (rusEFI registers 6 channels): extended id 0x000A0305 + index, 16-bit big-endian degrees C at 10 Hz */
#define CE_AEM_EGT_BASE    0x000A0305UL
#define CE_AEM_EGT_TIMEOUT_MS 300u        /* 3 * AEM_EGT_DEFAULT_PERIOD_MS */
#define CE_AEM_EGT_N 6
typedef struct ce_aem_egt {
    int valid[CE_AEM_EGT_N];
    float egt[CE_AEM_EGT_N];
    p_u32 last_ms[CE_AEM_EGT_N];
    ce_sens s[CE_AEM_EGT_N];   /* EGT1 .. EGT6 */
    ce_sreg *reg;              /* the registry they are in, NULL: none */
} ce_aem_egt;
void ce_aem_egt_init(ce_aem_egt *s);
/* initEgt: registers EGT1 .. EGT6 when enableAemXSeriesEgt is on; -1 without canReadEnabled (rusEFI's criticalError) */
int  ce_aem_egt_configure(ce_aem_egt *s, const struct ce_cfg *c, ce_sreg *reg);
void ce_aem_egt_release(ce_aem_egt *s);
/* returns 1 if the frame was an EGT frame (and stored it) */
int  ce_aem_egt_rx(ce_aem_egt *s, const ce_can_frame *f, p_u32 now_ms);
/* the value of channel i at now_ms: returns 1 and *v when not timed out */
int  ce_aem_egt_get(const ce_aem_egt *s, int i, p_u32 now_ms, float *v);

P_END_DECLS

#endif /* CE_RCAN_H */
