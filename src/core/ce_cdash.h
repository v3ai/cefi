/* ce_cdash.h - CAN dashboard protocols (universal C).
 * Translated from rusEFI firmware/controllers/can/can_dash.cpp, can_dash_ms.cpp,
 * can_dash_nissan.cpp, can_dash_honda.cpp, can_dash_haltech.cpp, can_bmw.h, can_vag.h
 * at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * A dash protocol here is a function from the engine values (ce_cdash_in) to CAN frames:
 * it knows nothing about the CAN driver. The platform calls ce_cdash_update() every 5 ms
 * with a free-running 200 Hz counter (rusEFI's CanCycle) and sends the frames returned.
 * Settings come from ce_cdash_cfg (rusEFI defaults in ce_cdash_cfg_defaults()); the tune
 * fields it stands for are listed in the porting report, none are in ce_cfg.h.
 */
#ifndef CE_CDASH_H
#define CE_CDASH_H

#include "ce_can.h"

P_BEGIN_DECLS

/* can_nbc_e (rusefi_enums.h): the dash selection, same numbers */
#define CE_NBC_NONE        0
#define CE_NBC_FIAT        1
#define CE_NBC_VAG         2
#define CE_NBC_MAZDA_RX8   3
#define CE_NBC_BMW_E46     4
#define CE_NBC_W202_C180   5
#define CE_NBC_BMW_E90     6
#define CE_NBC_HALTECH     7
#define CE_NBC_MQB         8
#define CE_NBC_NISSAN_VQ   9
#define CE_NBC_GENESIS_COUPE 10
#define CE_NBC_HONDA_K     11
#define CE_NBC_AIM         12
#define CE_NBC_MS_SIMPLE   13
#define CE_NBC_COUNT       14

/* CanCategory (can_category.h), same numbers; rusEFI uses it to switch groups of frames */
#define CE_CANCAT_NBC       0
#define CE_CANCAT_OBD       6
#define CE_CANCAT_HONDA_NBC 11

/* CanInterval bits (can.h) */
#define CE_CI_5MS    0x001u
#define CE_CI_10MS   0x002u
#define CE_CI_20MS   0x004u
#define CE_CI_50MS   0x008u
#define CE_CI_100MS  0x010u
#define CE_CI_200MS  0x020u
#define CE_CI_250MS  0x040u
#define CE_CI_500MS  0x080u
#define CE_CI_1000MS 0x100u

/* can_baudrate_e value of 1 Mbit/s: Haltech needs it (criticalAssert in rusEFI) */
#define CE_CAN_B1MBPS 8
#define CE_CAN_B500KBPS 6

/* settings */
typedef struct ce_cdash_cfg {
    unsigned char nbc_type;       /* canNbcType, CE_NBC_* */
    unsigned char baud;           /* canBaudRate (can_baudrate_e) */
    unsigned char aim_bus;        /* canBroadcastUseChannel: bus index of the AiM frames */
    p_u16 ms_base_id;             /* MS simple broadcast base id (rusEFI: constant 1512 = 0x5E8) */
} ce_cdash_cfg;

/* The engine values the dashes show, in rusEFI's units (Sensor::getOrZero(): 0 when the
 * sensor has no value). */
typedef struct ce_cdash_in {
    float rpm, clt, iat, map, baro, tps1, pedal;
    float vss;                    /* km/h */
    float vbat;
    float fuel_temp, oil_temp, aux_temp1;
    float oil_press, fuel_press_low, fuel_press_inj;   /* kPa */
    float lambda1, lambda2, target_lambda;
    float fuel_level;
    float egt[4];
    float ethanol;                /* % */
    float gear;                   /* DetectedGear */
    float timing;                 /* engineState.timingAdvance[0], deg, 0..720 */
    float inj_ms;                 /* engineState.injectionDuration, ms */
    float inj_duty;               /* getInjectorDutyCycle(rpm), % */
    float stft;                   /* engineState.stftCorrection[0] (rusEFI: a ratio near 1) */
    float knock;                  /* KnockController m_knockLevel, dB */
    float fuel_gps;               /* TripOdometer consumption, g/s (0 without odometer) */
    p_u16 trig_errors, trig_events;   /* Haltech 0x369 */
    int clt_valid, vbat_valid, baro_valid;   /* Sensor::get(): has a value */
    int brake, clutch, launch, launch_sw, ac_button, ac_on, fan, fan2;
    p_u32 now_ms;                 /* system time, for the E90 speed frame */
    int rtc_year, rtc_month, rtc_day, rtc_hour, rtc_min, rtc_sec;   /* E90 clock; 0 without RTC */
} ce_cdash_in;

/* counters the protocols keep between calls (statics in rusEFI) */
typedef struct ce_cdash {
    unsigned char rpmcounter, seatbeltcnt, abscounter, brakecnt_1, brakecnt_2, tmp_cnt, gear_cnt;
    unsigned char mph_a, mph_2a, mph_last;
    p_u16 mph_counter;
    p_u32 mph_timer;
    int cluster_time_set;
    int nissan_roll, honda_roll;
} ce_cdash;

/* one frame to send */
typedef struct ce_cdash_out {
    ce_can_frame f;
    unsigned char cat;            /* CE_CANCAT_* */
    unsigned char bus;            /* CAN bus index */
} ce_cdash_out;

#define CE_CDASH_MAXOUT 40        /* the most frames one call returns (Haltech: 38 at a 200 ms tick) */

void ce_cdash_cfg_defaults(ce_cdash_cfg *c);   /* rusEFI: none, 500 kbit/s, bus 0, base 1512 */
void ce_cdash_init(ce_cdash *s);
/* CanCycle::computeFlags(): the CE_CI_* bits due at 200 Hz tick `counter` */
p_u32 ce_cdash_flags(p_u32 counter);
/* updateDash(): the frames the selected protocol sends at this tick, at most `max`
 * (CE_CDASH_MAXOUT covers everything). Returns the count; -1 when the selection is
 * unsupported (rusEFI: criticalError) or Haltech is selected at a baud rate other than
 * 1 Mbit/s (rusEFI: criticalAssertVoid). */
int ce_cdash_update(ce_cdash *s, const ce_cdash_cfg *c, const ce_cdash_in *in, p_u32 counter,
                    ce_cdash_out *out, int max);
/* the protocols that need no state, by tick flags; return the new count */
int ce_cdash_haltech(const ce_cdash_in *in, p_u32 fl, ce_cdash_out *out, int n);
int ce_cdash_aim(const ce_cdash_cfg *c, const ce_cdash_in *in, p_u32 fl, ce_cdash_out *out, int n);
int ce_cdash_ms(const ce_cdash_cfg *c, const ce_cdash_in *in, p_u32 fl, ce_cdash_out *out, int n);

struct ce_engine;
/* fill the inputs from a cefi engine (ce_cdash_eng.c); values cefi has no sensor for stay 0 */
void ce_cdash_load(ce_cdash_in *in, const struct ce_engine *e);

/* Honda's frame checksum (calculateHondaChecksum) */
unsigned char ce_cdash_honda_csum(unsigned id, int len, const unsigned char *d);

P_END_DECLS

#endif /* CE_CDASH_H */
