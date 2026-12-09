/* ce_sent.h - SENT (SAE J2716) protocol decoder and the rusEFI sensor types on top of
 * it (universal C).
 *
 * One ce_sent is one input channel. The hardware layer measures the time between
 * falling edges in timer clocks and calls ce_sent_decode() for every one; the return
 * value is 1 when a complete frame with a good CRC was received, -1 on an error, 0
 * otherwise. rusEFI's decoder (libfirmware/sent) and the sensor conversions of
 * tps.cpp and init_fluid_pressure.cpp are in here; the settings come from a
 * ce_sent_cfg (see ce_sent_defaults).
 */
#ifndef CE_SENT_H
#define CE_SENT_H

#include "port.h"

P_BEGIN_DECLS

#define CE_SENT_SLOW_MAX   32     /* slow channel mailboxes (SENT_SLOW_CHANNELS_MAX) */
#define CE_SENT_FLAG_HW_OVERFLOW 1u

typedef struct ce_sent_stat {
    p_u32 hw_overflow, short_err, long_err, sync_err, crc_err, frames, pause, restarts;
    p_u32 sc12, sc16, sc_crc_err;       /* slow channel: 12 and 16 bit messages, CRC6 errors */
} ce_sent_stat;

typedef struct ce_sent_slow {
    p_u16 data;
    p_u8 id;
    p_u8 valid;
} ce_sent_slow;

typedef struct ce_sent {
    int state;                  /* SENT_STATE_enum of rusEFI */
    p_u32 tick_per_unit;        /* unit interval in timer clocks, adjusted on every SYNC */
    p_u32 pulses;
    p_u32 state_pulses;         /* pulses skipped while waiting for SYNC */
    p_u8 pause_seen;
    p_u8 has_valid;
    p_u32 rx;                   /* fast channel shift register */
    p_u32 rx_last;              /* last frame with a valid CRC */
    p_u32 sc2, sc3, sc_crc;     /* slow channel shift registers */
    ce_sent_slow slow[CE_SENT_SLOW_MAX];
    ce_sent_stat stat;
} ce_sent;

void ce_sent_init(ce_sent *c);
/* One pulse of `clocks` timer clocks. Returns 1 for a valid frame, -1 for an error. */
int ce_sent_decode(ce_sent *c, p_u32 clocks, p_u8 flags);
/* 0 and the last valid raw message, or -1 when none was received yet. */
int ce_sent_get_msg(const ce_sent *c, p_u32 *rx);
/* Status nibble and the two 12-bit signals of the last valid frame (sig1 has its nibbles
 * swapped as rusEFI does). Each pointer may be 0. Returns 0, or -1 when no frame yet. */
int ce_sent_get_signals(const ce_sent *c, p_u8 *stat, p_u16 *sig0, p_u16 *sig1);
/* Slow channel value for an id, or -1. */
long ce_sent_slow_value(const ce_sent *c, p_u8 id);
p_u32 ce_sent_tick_time(const ce_sent *c);
/* Error rate of the frames so far, 0..1 (rusEFI sent_channel_stat::getErrorRate). */
float ce_sent_error_rate(const ce_sent *c);

/* The CRCs, over the 8 nibbles of a message in the low 32 bits of `msg` (nibble 0, the
 * status, on top); crc6 over the slow channel bit pairs. */
p_u8 ce_sent_crc4(p_u32 msg);
p_u8 ce_sent_crc4_gm(p_u32 msg);
p_u8 ce_sent_crc4_gm_v2(p_u32 msg);
p_u8 ce_sent_crc6(p_u32 data);

/* ---- sensor conversions (tps.cpp, init_fluid_pressure.cpp) ---- */
typedef enum { CE_SENT_ETB_NONE = 0, CE_SENT_ETB_GM1 = 1, CE_SENT_ETB_FORD1 = 2,
               CE_SENT_ETB_CUSTOM = 3 } ce_sent_etb_type;      /* SentEtbType */
/* SentFuelHighPressureType. rusEFI's tune enum lists "Custom" as the third entry, but its
 * C++ enum class has only NONE and GM_TYPE and no code handles Custom; so ce_sent_on_frame
 * does nothing for CE_SENT_FP_CUSTOM (kept only so a tune value of 2 is representable). */
typedef enum { CE_SENT_FP_NONE = 0, CE_SENT_FP_GM = 1, CE_SENT_FP_CUSTOM = 2 }
    ce_sent_fp_type;

typedef struct ce_sent_cfg {
    p_u8 etb_type;              /* sentEtbType */
    p_u8 etb_input;             /* EtbSentInput: 0 none, 1.. channel */
    p_u16 custom_tps_min;       /* customSentTpsMin */
    p_u16 custom_tps_max;       /* customSentTpsMax */
    p_u8 fp_type;               /* FuelHighPressureSentType */
    p_u8 fp_input;              /* FuelHighPressureSentInput */
} ce_sent_cfg;

void ce_sent_defaults(ce_sent_cfg *cfg);
/* Throttle position 0..100 % from sig0 (decodeTpsSentValue). Like rusEFI's
 * interpolateMsg it extrapolates outside the two points (callers clamp) and is NaN when
 * the two x values are equal (the Custom default 0/0). */
float ce_sent_tps(const ce_sent_cfg *cfg, float sig0);
/* High pressure fuel sensor, GM type: kPa from the average of the two signals, linear
 * through (200, 100 kPa) and (283, 1000 kPa). Returns 0 and the value when within
 * 0..100000 kPa, else -1 (LinearFunc range check). */
int ce_sent_fuel_pressure(float sig0, float sig1, float *kpa);
/* GM fuel pressure as the CAN output of sent_gm_fuel_sensor.h: 0.001 atm. */
long ce_sent_gm_pressure(long sig0, long sig1);

/* ---- channel routing (sent.cpp SentDecoderThread, with sentTpsDecode/sentPressureDecode) ----
 * Call after ce_sent_decode() of channel `n` (0-based, SentInput INPUT1 + n) returned 1. */
typedef struct ce_sent_out {
    p_u16 value0, value1;       /* sent_state.value0/1: signals of channel 0 only */
    float error_rate;           /* sent_state.errorRate = 100 * getErrorRate(), channel 0 only */
    int tps_valid;              /* 1 when tps below was updated by this frame */
    float tps;                  /* sentTps: decodeTpsSentValue(sig0), percent, not clamped */
    int fp_valid;               /* 1 when fp_raw below was updated by this frame */
    float fp_raw;               /* fuelPressureSensorHigh raw value: (sig0 + sig1) / 2 */
} ce_sent_out;
/* Clears *out, then fills what rusEFI's thread would publish for this frame: the channel
 * 0 state, the throttle when sentEtbType != NONE and EtbSentInput == n + 1, the raw fuel
 * pressure when FuelHighPressureSentInput == n + 1 and the type is GM. */
void ce_sent_on_frame(const ce_sent_cfg *cfg, const ce_sent *ch, unsigned n, ce_sent_out *out);
/* getSentValue(): sig0 of the last frame as a float, or -1 and *v untouched without one
 * (rusEFI returns NaN). */
int ce_sent_get_value(const ce_sent *ch, float *v);

/* Calling context: a ce_sent has no locking. ce_sent_decode() and everything that writes
 * the ce_sent must run in ONE context (an ISR, or the consumer of the pulse queue as
 * rusEFI's SentDecoderThread does: the ISR only queues 16-bit clocks). The getters are
 * for that same context, or for another one only with the platform masking interrupts /
 * stopping the decoder around the call. */

P_END_DECLS

#endif
