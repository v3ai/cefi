/* ce_sent.c - SENT (SAE J2716) decoder (universal C).
 * Translated from rusEFI firmware/libfirmware/sent/src/sent_decoder.cpp and
 * sent_decoder.h, firmware/hw_layer/drivers/sent/sent.cpp (channel routing, ce_sent_on_frame),
 * firmware/controllers/sensors/tps.cpp (decodeTpsSentValue),
 * firmware/init/sensor/init_fluid_pressure.cpp (GM fuel pressure) and
 * libfirmware/sent/include/sent_gm_fuel_sensor.h at 4185dc5, (C) rusEFI contributors,
 * GPL v3. The class became a struct and functions; the state machine and every
 * constant are unchanged. Deviations: intervals are computed without
 * out-of-range signed/unsigned conversions, the error rate has no 0/0, the GM pressure
 * uses *50 for *100/2 (same value, no division of a negative number). */
#include "ce_sent.h"
#include <string.h>

#define ST_CALIB 0
#define ST_INIT 1
#define ST_SYNC 2
#define ST_STATUS 3
#define ST_CRC 10      /* SIG1_DATA1 .. SIG2_DATA3 are 4..9 */

#define OFFSET_INTERVAL 12L
#define SYNC_INTERVAL (56L - 12L)
#define MAX_INTERVAL 15L
#define PAYLOAD 8L                 /* SENT_MSG_PAYLOAD_SIZE */
#define MSG_TOTAL (1L + PAYLOAD)
#define CALIB_PULSES ((p_u32)(1L + 3L * PAYLOAD))
#define CRC_SEED 5u

#define NIB(msg, n) ((p_u8)(((msg) >> (4 * (7 - (n)))) & 0xFu))

static const p_u8 crc_tab[16] = {0, 13, 7, 10, 14, 3, 9, 4, 1, 12, 6, 11, 15, 2, 8, 5};

static const p_u8 crc6_tab[64] = {
     0, 25, 50, 43, 61, 36, 15, 22, 35, 58, 17,  8, 30,  7, 44, 53,
    31,  6, 45, 52, 34, 59, 16,  9, 60, 37, 14, 23,  1, 24, 51, 42,
    62, 39, 12, 21,  3, 26, 49, 40, 29,  4, 47, 54, 32, 57, 18, 11,
    33, 56, 19, 10, 28,  5, 46, 55,  2, 27, 48, 41, 63, 38, 13, 20 };

void ce_sent_defaults(ce_sent_cfg *cfg)
{
    cfg->etb_type = CE_SENT_ETB_NONE;
    cfg->etb_input = 0;
    cfg->custom_tps_min = 0;
    cfg->custom_tps_max = 0;
    cfg->fp_type = CE_SENT_FP_NONE;
    cfg->fp_input = 0;
}

/* For a message whose CRC is the last nibble (Si7215). */
p_u8 ce_sent_crc4(p_u32 data)
{
    int i;
    p_u8 crc = (p_u8)CRC_SEED;
    for (i = 0; i < 7; i++)
        crc = crc_tab[crc ^ NIB(data, i)];
    return crc;
}

/* GM throttle body: without the status nibble */
p_u8 ce_sent_crc4_gm(p_u32 data)
{
    int i;
    p_u8 crc = (p_u8)CRC_SEED;
    for (i = 1; i < 7; i++) {
        crc = crc_tab[crc];
        crc = (p_u8)((crc ^ NIB(data, i)) & 0xFu);
    }
    return crc;
}

/* GDI fuel pressure sensor */
p_u8 ce_sent_crc4_gm_v2(p_u32 data)
{
    p_u8 crc = ce_sent_crc4_gm(data);
    return crc_tab[crc];      /* one more round with 0 as input */
}

p_u8 ce_sent_crc6(p_u32 data)
{
    int i;
    p_u8 crc = 0x15;
    for (i = 0; i < 4; i++) {
        p_u8 tmp = (p_u8)((data >> (24 - 6 * (i + 1))) & 0x3Fu);
        crc = (p_u8)(tmp ^ crc6_tab[crc]);
    }
    return crc6_tab[crc];     /* extra round with 0 input */
}

static void slow_reset(ce_sent *c)
{
    int i;
    c->sc2 = 0;
    c->sc3 = 0;
    for (i = 0; i < CE_SENT_SLOW_MAX; i++)
        c->slow[i].valid = 0;
}

static void restart(ce_sent *c)
{
    c->state = ST_CALIB;
    c->pulses = 0;
    c->state_pulses = 0;
    c->pause_seen = 0;
    c->tick_per_unit = 0;
    slow_reset(c);
    c->stat.short_err = 0;
    c->stat.long_err = 0;
    c->stat.sync_err = 0;
    c->stat.crc_err = 0;
    c->stat.frames = 0;
    c->stat.pause = 0;
    c->stat.sc12 = 0;
    c->stat.sc16 = 0;
    c->stat.sc_crc_err = 0;
    c->stat.restarts++;
}

void ce_sent_init(ce_sent *c)
{
    unsigned char *p = (unsigned char *)c;
    size_t i;
    for (i = 0; i < sizeof(*c); i++)
        p[i] = 0;
}

static void calc_tpu(ce_sent *c, p_u32 clocks)
{
    /* int division with rounding; may be 0 for a pulse under 34 clocks, as in rusEFI
     * (only reachable in CALIB, where it is guarded; interval_of() guards the rest) */
    c->tick_per_unit = (clocks + (p_u32)((SYNC_INTERVAL + OFFSET_INTERVAL) / 2)) /
                       (p_u32)(SYNC_INTERVAL + OFFSET_INTERVAL);
}

static int is_sync(const ce_sent *c, p_u32 clocks)
{
    /* allowed +/-20 % deviation; unsigned arithmetic wraps as in rusEFI */
    p_u32 sync = (p_u32)(SYNC_INTERVAL + OFFSET_INTERVAL) * c->tick_per_unit;
    return (100u * clocks >= sync * 80u) && (100u * clocks <= sync * 120u);
}

/* pulse length in units minus 12, or -1 when under 12 (rusEFI: a negative int) */
static long interval_of(const ce_sent *c, p_u32 clocks)
{
    p_u32 q;
    if (c->tick_per_unit == 0)   /* unreachable after a sync pulse; guard only */
        return -1;
    q = (clocks + c->tick_per_unit / 2) / c->tick_per_unit;
    if (q < (p_u32)OFFSET_INTERVAL)
        return -1;
    q -= (p_u32)OFFSET_INTERVAL;
    /* rusEFI's (int) of an out-of-range uint32 is implementation-defined; GCC (every
     * rusEFI target) converts modulo 2^32, a negative interval, which the callers treat
     * as short (-1). Unreachable with the 16-bit clocks of sent.cpp's ISR. */
    return q > 0x7FFFFFFFu ? -1L : (long)q;
}

static int fast_decode(ce_sent *c, p_u32 clocks)
{
    long interval;

    c->pulses++;

    if (c->state == ST_CALIB) {
        if (c->tick_per_unit == 0 || c->state_pulses == 0) {
            calc_tpu(c, clocks);
            c->state_pulses = 1;   /* assume this is the sync pulse */
        } else {
            /* check the next 1 + 6 + 1 pulses against the current unit time */
            long ci = interval_of(c, clocks);
            if (ci >= 0 && ci <= MAX_INTERVAL) {
                c->state_pulses++;
                if (c->state_pulses == (p_u32)(1L + PAYLOAD)) {
                    c->pulses = 0;
                    c->state_pulses = 0;
                    c->state = ST_INIT;
                }
            } else {
                c->state_pulses = 1;
                calc_tpu(c, clocks);
            }
        }
        if (c->pulses >= CALIB_PULSES)
            restart(c);          /* no valid unit time found */
        return 0;
    }

    if (c->state == ST_INIT) {
        if (is_sync(c, clocks)) {
            calc_tpu(c, clocks);
            /* one pulse skipped after calibration: the device sends a pause pulse */
            c->pause_seen = (p_u8)(c->state_pulses == 1 ? 1 : 0);
            c->state_pulses = 0;
            c->state = ST_STATUS;
        } else {
            c->state_pulses++;
            if (c->state_pulses >= (p_u32)(MSG_TOTAL * 3))
                restart(c);      /* 3 frames without SYNC */
        }
        return 0;
    }

    interval = interval_of(c, clocks);
    if (interval < 0) {
        c->stat.short_err++;
        c->state = ST_INIT;
        return -1;
    }

    if (c->state == ST_SYNC) {
        if (is_sync(c, clocks)) {
            calc_tpu(c, clocks);   /* used until the next sync pulse */
            c->rx = 0;
            c->state = ST_STATUS;
        } else if (c->pause_seen) {
            c->stat.sync_err++;
            if (interval > SYNC_INTERVAL)
                c->stat.long_err++;
            else
                c->stat.short_err++;
            c->state = ST_INIT;    /* wait for the next sync and recalibrate */
            return -1;
        } else {
            c->stat.pause++;       /* possibly a pause pulse */
            c->pause_seen = 1;
        }
        return 0;
    }

    if (c->state == ST_STATUS) {
        /* a pause pulse may have been taken for the sync, so this is the sync */
        if (!c->pause_seen && is_sync(c, clocks)) {
            c->stat.pause++;
            calc_tpu(c, clocks);
            return 0;
        }
    }

    /* STATUS .. CRC: a nibble */
    if (interval > MAX_INTERVAL) {
        c->stat.long_err++;
        c->state = ST_INIT;
        return -1;
    }
    c->rx = (c->rx << 4) | (p_u32)interval;
    if (c->state != ST_CRC) {
        c->state++;
        return 0;
    }

    c->stat.frames++;
    c->pause_seen = 0;
    c->state = ST_SYNC;
    {
        p_u8 crc = NIB(c->rx, 7);
        if (crc == ce_sent_crc4(c->rx) || crc == ce_sent_crc4_gm(c->rx) ||
            crc == ce_sent_crc4_gm_v2(c->rx)) {
            c->rx_last = c->rx;
            c->has_valid = 1;
            return 1;
        }
    }
    c->stat.crc_err++;
    return -1;
}

static int slow_store(ce_sent *c, p_u8 id, p_u16 data)
{
    int i;
    for (i = 0; i < CE_SENT_SLOW_MAX; i++) {
        if (c->slow[i].valid && c->slow[i].id == id) {
            c->slow[i].data = data;
            return 0;
        }
    }
    for (i = 0; i < CE_SENT_SLOW_MAX; i++) {
        if (!c->slow[i].valid) {
            c->slow[i].data = data;
            c->slow[i].id = id;
            c->slow[i].valid = 1;
            return 0;
        }
    }
    return -1;      /* no free mailbox */
}

static int slow_decode(ce_sent *c)
{
    p_u32 st = NIB(c->rx_last, 0);
    p_u32 b2 = (st >> 2) & 1u;
    p_u32 b3 = (st >> 3) & 1u;

    c->sc2 = (c->sc2 << 1) | b2;
    c->sc3 = (c->sc3 << 1) | b3;
    c->sc_crc = (c->sc_crc << 2) | (b2 << 1) | b3;

    /* Short serial message: 0b1000.0000.0000.0000 */
    if ((c->sc3 & 0xFFFFu) == 0x8000u) {
        p_u8 id = (p_u8)((c->sc2 >> 12) & 0x0Fu);
        p_u16 data = (p_u16)((c->sc2 >> 4) & 0xFFu);
        return slow_store(c, id, data);          /* rusEFI: no CRC check yet */
    }
    /* Enhanced serial message: 0b11.1111.0xxx.xx0x.xxx0 */
    if ((c->sc3 & 0x3F821u) == 0x3F000u) {
        int sc16 = (c->sc3 & (1u << 10)) != 0;
        p_u8 crc = (p_u8)((c->sc2 >> 12) & 0x3Fu);
        if (sc16)
            c->stat.sc16++;
        else
            c->stat.sc12++;
        if (crc == ce_sent_crc6(c->sc_crc)) {
            if (!sc16) {
                p_u8 id = (p_u8)(((c->sc3 >> 1) & 0x0Fu) | ((c->sc3 >> 2) & 0xF0u));
                return slow_store(c, id, (p_u16)(c->sc2 & 0x0FFFu));
            } else {
                p_u8 id = (p_u8)((c->sc3 >> 6) & 0x0Fu);
                p_u16 data = (p_u16)((c->sc2 & 0x0FFFu) | (((c->sc3 >> 1) & 0x0Fu) << 12));
                return slow_store(c, id, data);
            }
        }
        c->stat.sc_crc_err++;
    }
    return 0;
}

int ce_sent_decode(ce_sent *c, p_u32 clocks, p_u8 flags)
{
    int ret;
    if (flags & CE_SENT_FLAG_HW_OVERFLOW)
        c->stat.hw_overflow++;
    ret = fast_decode(c, clocks);
    if (ret > 0)
        slow_decode(c);
    else if (ret < 0)
        slow_reset(c);
    return ret;
}

int ce_sent_get_msg(const ce_sent *c, p_u32 *rx)
{
    if (rx)
        *rx = c->rx_last;
    return c->has_valid ? 0 : -1;
}

int ce_sent_get_signals(const ce_sent *c, p_u8 *stat, p_u16 *sig0, p_u16 *sig1)
{
    p_u32 rx;
    if (ce_sent_get_msg(c, &rx) < 0)
        return -1;
    if (stat)
        *stat = NIB(rx, 0);
    if (sig0)
        *sig0 = (p_u16)((rx >> 16) & 0xFFFu);
    if (sig1) {
        p_u32 t = (rx >> 4) & 0xFFFu;
        /* sig1 is sent LSN first: swap the nibbles */
        *sig1 = (p_u16)(((t >> 8) & 0x00Fu) | ((t << 8) & 0xF00u) | (t & 0x0F0u));
    }
    return 0;
}

long ce_sent_slow_value(const ce_sent *c, p_u8 id)
{
    int i;
    for (i = 0; i < CE_SENT_SLOW_MAX; i++)
        if (c->slow[i].valid && c->slow[i].id == id)
            return (long)c->slow[i].data;
    return -1;
}

p_u32 ce_sent_tick_time(const ce_sent *c)
{
    return c->tick_per_unit;
}

float ce_sent_error_rate(const ce_sent *c)
{
    p_u32 e = c->stat.short_err + c->stat.long_err + c->stat.sync_err + c->stat.crc_err;
    if (e == 0)
        return 0.0f;
    return (float)e / (float)(c->stat.frames + e);
}

static float nan_f(void)
{
    p_u32 u = 0x7FC00000u;
    float f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

/* interpolateMsg (util/math/interpolation.cpp) literally: a = (y1 - y2) / (x1 - x2),
 * b = y1 - a * x1, a * x + b; no clamping. Equal x1 and x2 (exact comparison) gives NaN
 * as in rusEFI (it also warns, which is not translated). */
static float line(float x1, float y1, float x2, float y2, float x)
{
    float a, b;
    if (!(x1 < x2) && !(x1 > x2))
        return nan_f();
    a = (y1 - y2) / (x1 - x2);
    b = y1 - a * x1;
    return a * x + b;
}

float ce_sent_tps(const ce_sent_cfg *cfg, float sig0)
{
    switch (cfg->etb_type) {
    case CE_SENT_ETB_GM1:
        return line(3656.0f, 0.0f, 416.0f, 100.0f, sig0);     /* 0xE48 .. 0x1A0 */
    case CE_SENT_ETB_FORD1:
        return line(250.0f, 0.0f, 3560.0f, 100.0f, sig0);
    default:
        return line((float)cfg->custom_tps_min, 0.0f, (float)cfg->custom_tps_max, 100.0f, sig0);
    }
}

int ce_sent_fuel_pressure(float sig0, float sig1, float *kpa)
{
    float avg = (sig0 + sig1) / 2.0f;
    /* LinearFunc: through (200, 100 kPa) and (283, 1000 kPa), limits 0 and 100000 kPa */
    float a = (1000.0f - 100.0f) / (283.0f - 200.0f);
    float b = 100.0f - a * 200.0f;
    float r = a * avg + b;
    if (r > 100000.0f || r < 0.0f)
        return -1;
    *kpa = r;
    return 0;
}

long ce_sent_gm_pressure(long sig0, long sig1)
{
    /* sent_gm_fuel_sensor.h gm_GetPressure(): 0.001 atm, about 10 units per atm */
    return (sig0 - 198 + 10 + sig1 - 202 + 10) * 50;
}

int ce_sent_get_value(const ce_sent *ch, float *v)
{
    p_u16 sig0;
    if (ce_sent_get_signals(ch, 0, &sig0, 0) != 0)
        return -1;
    *v = (float)sig0;
    return 0;
}

void ce_sent_on_frame(const ce_sent_cfg *cfg, const ce_sent *ch, unsigned n, ce_sent_out *out)
{
    p_u16 sig0 = 0, sig1 = 0;
    out->value0 = 0;
    out->value1 = 0;
    out->error_rate = 0.0f;
    out->tps_valid = 0;
    out->tps = 0.0f;
    out->fp_valid = 0;
    out->fp_raw = 0.0f;
    if (ce_sent_get_signals(ch, 0, &sig0, &sig1) != 0)
        return;
    if (n == 0) {               /* "report only for first channel" */
        out->value0 = sig0;
        out->value1 = sig1;
        out->error_rate = 100.0f * ce_sent_error_rate(ch);
    }
    /* sentTpsDecode: only with a digital TPS and this channel selected */
    if (cfg->etb_type != CE_SENT_ETB_NONE && cfg->etb_input == n + 1u) {
        out->tps = ce_sent_tps(cfg, (float)sig0);
        /* Deviation: rusEFI posts the NaN of an unusable interpolation (Custom type with
         * customSentTpsMin == customSentTpsMax, the default 0/0) as the sensor value;
         * here tps_valid stays 0 for it so a caller cannot take it for a reading. */
        out->tps_valid = (out->tps >= 0.0f || out->tps < 0.0f) ? 1 : 0;
    }
    /* sentPressureDecode: GM type only */
    if (cfg->fp_input == n + 1u && cfg->fp_type == CE_SENT_FP_GM) {
        out->fp_raw = ((float)sig0 + (float)sig1) / 2.0f;
        out->fp_valid = 1;
    }
}
