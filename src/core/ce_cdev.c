/* ce_cdev.c - AEM X-series lambda/EGT receivers, CAN IMUs, MS I/O box (universal C).
 * Translated from rusEFI firmware/controllers/sensors/impl/AemXSeriesLambda.cpp,
 * AemXSeriesEgt.cpp, controllers/can/can_rx.cpp (processCanRxImu) and
 * hw_layer/drivers/gpio/can_gpio_msiobox.cpp at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * Deviations from rusEFI:
 *  - timeouts use Timer::hasElapsedMs() semantics (strictly greater than the period);
 *  - no CanListener list, Sensor registry or StoredValueSensor: each device keeps its own
 *    state and the caller passes the time in milliseconds (rusEFI: efitick_t);
 *  - the rusEFI wideband (type RUSEFI) is decoded by ce_can_rx(); here only the AEM path of
 *    AemXSeriesWideband and the id filter for both are translated;
 *  - ExpAverage "current == 0" re-initialisation is a flag (no float equality);
 *  - the packed structs of the I/O box are read and written byte by byte (big-endian);
 *  - IOBox: a PWM period of 0 in the whoami packet and a PWM frequency of 0 do not divide
 *    by zero.
 */
#include "ce_cdev.h"
#include "ce_cfg.h"
#include "ce_fmath.h"
#include "p_util.h"

/* ---------------------------------------------------------- AEM X-series lambda */

/* wbo_s canWbo[idx]: type, reId, aemId (can area: the tune's canWbo1_* and canWbo2_*) */
int ce_aem_type(const ce_cfg *c, int idx)
{
    return idx == 0 ? (int)c->canWbo1_type : (int)c->canWbo2_type;
}

int ce_aem_re_id(const ce_cfg *c, int idx)
{
    return idx == 0 ? (int)c->canWbo1_reId : (int)c->canWbo2_reId;
}

int ce_aem_aem_id(const ce_cfg *c, int idx)
{
    return idx == 0 ? (int)c->canWbo1_aemId : (int)c->canWbo2_aemId;
}

void ce_aem_init(ce_aem *s)
{
    s->started = 0;
    s->last_ms = 0;
    s->is_valid = 0;
    s->afr_valid = 0;
    s->is_fault = 0;
    s->fae = 0;
    s->lambda = 0.0f;
    s->smoothed = 0.0f;
    s->smoothed_init = 0;
    s->can_silent = 0;
    s->state = CE_AEM_STATE_CANSILENT;   /* silent: nobody has spoken to us so far */
}

int ce_aem_accept(const ce_cfg *c, int idx, const ce_can_frame *f)
{
    p_u32 rb;
    int type = ce_aem_type(c, idx);

    if (f->len != 8 || type == CE_WBO_DISABLED)
        return 0;
    if (!f->ext && type == CE_WBO_RUSEFI) {          /* rusEFI wideband: standard ids */
        rb = CE_RE_WBO_BASE + 2u * (p_u32)ce_aem_re_id(c, idx);
        return f->id == rb || f->id == rb + 1u;
    }
    if (f->ext && type == CE_WBO_AEM)                /* AEM: extended id 0x180 + id */
        return f->id == CE_AEM_BASE + (p_u32)ce_aem_aem_id(c, idx);
    return 0;
}

void ce_aem_refresh(ce_aem *s, p_u32 now_ms)
{
    if (now_ms - s->last_ms > CE_AEM_TIMEOUT_MS) {
        s->can_silent = 1;
        s->is_valid = 0;
        s->state = CE_AEM_STATE_CANSILENT;
        return;
    }
    s->can_silent = 0;
    if (s->is_fault) {
        s->state = CE_AEM_STATE_INVALID;
        s->is_valid = 0;
    } else {
        s->state = (unsigned char)(s->afr_valid ? CE_AEM_STATE_RUNNING : CE_AEM_STATE_WARMUP);
        s->is_valid = s->afr_valid;
    }
}

int ce_aem_rx(ce_aem *s, const ce_cfg *c, int idx, const ce_can_frame *f, p_u32 now_ms)
{
    p_u32 raw;
    int ok;
    float alpha = c->afrExpAverageAlpha;

    if (ce_aem_type(c, idx) != CE_WBO_AEM || !ce_aem_accept(c, idx, f))
        return 0;
    s->started = 1;
    /* reports in 0.0001 lambda per LSB; bytes 2-3: oxygen in 0.001 %, byte 4: system volts */
    raw = ((p_u32)f->d[0] << 8) | f->d[1];
    s->is_fault = (f->d[7] & 0x40) != 0;             /* bit 6 of byte 7: sensor fault */
    s->afr_valid = (f->d[6] & 0x80) != 0;            /* bit 7 of byte 6: valid */
    s->fae = (f->d[6] & 0x02) != 0;                  /* bit 1: FAE sensor (not always true) */
    ok = !s->is_fault && s->afr_valid;
    if (ok) {
        s->lambda = 0.0001f * (float)raw;
        if (!s->smoothed_init) {
            s->smoothed = s->lambda;
            s->smoothed_init = 1;
        } else {
            /* default_base_engine.cpp:240 forces afrExpAverageAlpha to 1 when it is <= 0 or > 1 */
            if (!(alpha > 0.0f && alpha <= 1.0f))
                alpha = 1.0f;
            s->smoothed = alpha * s->lambda + (1.0f - alpha) * s->smoothed;
        }
        s->last_ms = now_ms;
    }
    ce_aem_refresh(s, now_ms);
    return ok;
}

/* AEM EGT */

void ce_aem_egt_init(ce_aem_egt *s)
{
    int i;

    for (i = 0; i < CE_AEM_EGT_N; i++) {
        s->valid[i] = 0;
        s->egt[i] = 0.0f;
        s->last_ms[i] = 0;
    }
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
    return 1;
}

int ce_aem_egt_get(const ce_aem_egt *s, int i, p_u32 now_ms, float *v)
{
    if (i < 0 || i >= CE_AEM_EGT_N || !s->valid[i] || now_ms - s->last_ms[i] > CE_AEM_EGT_TIMEOUT_MS)
        return 0;
    *v = s->egt[i];
    return 1;
}

/* ------------------------------------------------------------------- CAN IMU */

#define MM5_10_RATE_QUANT 0.005f
#define MM5_10_ACC_QUANT  0.0001274f
#define MM5_10_YAW_Y   0x174u
#define MM5_10_ROLL_X  0x178u
#define MM5_10_Z       0x17Cu
#define MM5_10_MB_YAW_Y_CANID  0x150u
#define MM5_10_MB_ROLL_X_CANID 0x151u

void ce_imu_init(ce_imu *s)
{
    s->yaw_rate = 0.0f;
    s->lat = 0.0f;
    s->lon = 0.0f;
    s->vert = 0.0f;
}

/* getShiftedLSB_intel(): a little-endian word with 0x8000 as zero */
static float shifted(const ce_can_frame *f, int off)
{
    p_s32 v = (p_s32)(((p_u32)f->d[off + 1] << 8) | f->d[off]) - 0x8000L;

    return (float)v;
}

static void yaw_y(ce_imu *s, const ce_can_frame *f)
{
    s->yaw_rate = shifted(f, 0) * MM5_10_RATE_QUANT;
    s->lat = shifted(f, 4) * MM5_10_ACC_QUANT;
}

static void roll_x(ce_imu *s, const ce_can_frame *f)
{
    s->lon = shifted(f, 4) * MM5_10_ACC_QUANT;
}

int ce_imu_rx(ce_imu *s, int imu_type, const ce_can_frame *f)
{
    if (f->ext)                                      /* rusEFI: CAN_SID() only */
        return 0;
    if (imu_type == CE_IMU_MM5_10) {
        if (f->id == MM5_10_YAW_Y)
            yaw_y(s, f);
        else if (f->id == MM5_10_ROLL_X)
            roll_x(s, f);
        else if (f->id == MM5_10_Z)
            s->vert = shifted(f, 4) * MM5_10_ACC_QUANT;
        else
            return 0;
        return 1;
    }
    if (imu_type == CE_IMU_TYPE_MB_A0065422618) {
        if (f->id == MM5_10_MB_YAW_Y_CANID)
            yaw_y(s, f);
        else if (f->id == MM5_10_MB_ROLL_X_CANID)
            roll_x(s, f);
        else
            return 0;
        return 1;
    }
    return 0;
}

/* ----------------------------------------------------------- MS I/O box (GPIO) */

void ce_iobox_init(ce_iobox *s)
{
    int i;

    s->base = 0;
    s->period_ms = 20;
    s->bus = 0;
    s->state = CE_IOBOX_DISABLED;
    s->state_ms = 0;
    s->out_mode = 0;
    s->out_val = 0;
    s->in_mode = 0;
    s->in_val = 0;
    for (i = 0; i < CE_IOBOX_OUT_COUNT; i++) {
        s->pwm_freq[i] = 0.0f;
        s->pwm_duty[i] = 0.0f;
    }
    for (i = 0; i < CE_IOBOX_ADC_COUNT; i++)
        s->adc[i] = 0;
    for (i = 0; i < CE_IOBOX_TACH_COUNT; i++) {
        s->tach[i].period = 0;
        s->tach[i].teeth = 0;
        s->tach[i].total_tooth = 0;
    }
    s->pwm_hz = 1000UL * 1000UL * 100UL / 5000UL;    /* PWM clock period default 5000 * 0.01 us */
    s->tach_hz = 1000UL * 1000UL * 100UL / 66UL;     /* tach-in default 66 * 0.01 us */
    s->version = 0;
    s->need_update = 0;
    s->need_cfg = 0;
}

int ce_iobox_config(ce_iobox *s, const ce_cfg *c, p_u32 now_ms)
{
    unsigned id = c->msIoBox0_id;

    if (id == 0 || id > 3)
        return -1;
    /* initCanGpioMsiobox(): base = 0x200 + 0x20 * (id - ID200) */
    s->base = CE_IOBOX_BASE1 + 0x20u * (p_u32)(id - 1u);
    s->period_ms = CE_IOBOX_PERIOD_MS;
    s->bus = CE_IOBOX_BUS;
    s->state = CE_IOBOX_WAIT_INIT;                   /* force init */
    s->state_ms = now_ms;
    return 0;
}

int ce_iobox_accept(const ce_iobox *s, const ce_can_frame *f)
{
    if (f->ext)                                      /* 11 bit only */
        return 0;
    /* base + 0 .. 5 are received by the box, base + 8 .. 14 are emitted by it */
    return f->id >= s->base + 8u && f->id <= s->base + 14u;
}

static void put_be16(unsigned char *p, p_u32 v)
{
    p[0] = (unsigned char)((v >> 8) & 0xFFu);
    p[1] = (unsigned char)(v & 0xFFu);
}

static p_u32 get_be16(const unsigned char *p)
{
    return ((p_u32)p[0] << 8) | p[1];
}

static ce_can_frame *newf(ce_can_frame *out, int n, p_u32 id, int len)
{
    ce_can_frame *f = &out[n];
    int i;

    f->id = id;
    f->ext = 0;
    f->len = len;
    for (i = 0; i < 8; i++)
        f->d[i] = 0;
    return f;
}

/* CalcOnOffPeriod(): device clock counts for output `ch`; writes on/off (4 bytes) */
static void on_off(const ce_iobox *s, int ch, unsigned char *p)
{
    p_s32 period;
    p_u32 on, off;
    float fr;

    if ((s->out_mode & (1u << ch)) == 0) {           /* on/off mode: nothing to drive */
        put_be16(p, 0);
        put_be16(p + 2, 0);
        return;
    }
    fr = s->pwm_freq[ch];
    if (!(fr > 0.0f)) {                              /* rusEFI would divide by zero */
        put_be16(p, 0);
        put_be16(p + 2, 0);
        return;
    }
    /* total period in device clock ticks, rounded to nearest */
    period = ce_f2i(((float)s->pwm_hz + fr / 2.0f) / fr);
    on = ce_f2u((float)period * s->pwm_duty[ch]);
    if (on > 65535u)
        on = 65535u;
    off = ((p_u32)period - on) & 0xFFFFu;
    put_be16(p, on);
    put_be16(p + 2, off);
}

/* setup(): CAN_IOBOX_CONFIG */
static int setup(ce_iobox *s, ce_can_frame *out, int n)
{
    ce_can_frame *f = newf(out, n, s->base + CE_IOBOX_CONFIG, 8);

    f->d[0] = s->out_mode;                           /* pwm_mask */
    f->d[2] = s->in_mode;                            /* tachin_mask */
    f->d[4] = s->period_ms;                          /* adc_broadcast_interval */
    f->d[5] = s->period_ms;                          /* tach_broadcast_interval */
    return n + 1;
}

/* update(): PWM settings and the on/off outputs */
static int update(ce_iobox *s, ce_can_frame *out, int n)
{
    ce_can_frame *f;
    int i;

    /* PWM1 .. PWM6, two channels per packet (0x02: 1-2, 0x03: 3-4, 0x04: 5-6).
     * DEVIATION: rusEFI puts channels (i, i + 1) in packet i, so the packets overlap and
     * channels 4 and 5 (PWM5, PWM6) are never sent; the packet layout (iobox_pwm: two
     * pwm_settings, four packets for seven channels) says 2 * i and 2 * i + 1. */
    for (i = 0; i < 3; i++) {
        if ((s->out_mode & ((1u << (2 * i)) | (1u << (2 * i + 1)))) == 0)
            continue;
        f = newf(out, n++, s->base + (p_u32)CE_IOBOX_SET_PWM(i), 8);
        on_off(s, 2 * i, f->d);
        on_off(s, 2 * i + 1, f->d + 4);
    }
    /* PWM7 periods and the on/off outputs bit field: always sent */
    f = newf(out, n++, s->base + (p_u32)CE_IOBOX_SET_PWM(3), 5);
    on_off(s, CE_IOBOX_OUT_COUNT - 1, f->d);
    f->d[4] = s->out_val;
    /* rusEFI never clears needUpdate: once an output was written the packets are resent on
     * every poll, which also keeps the box refreshed; kept */
    return n;
}

int ce_iobox_rx(ce_iobox *s, const ce_can_frame *f, p_u32 now_ms, ce_can_frame *out, int max)
{
    p_u32 offset = f->id - s->base;
    int handled = 1, n = 0, i;

    if (max < CE_IOBOX_MAXOUT)                       /* up to 5 frames: refuse before any state change */
        return -1;
    if (s->state == CE_IOBOX_READY) {
        if (offset == CE_IOBOX_ADC14) {
            for (i = 0; i < 4; i++)
                s->adc[i] = (p_u16)get_be16(f->d + 2 * i);
        } else if (offset == CE_IOBOX_ADC57) {
            s->in_val = f->d[0];
            for (i = 0; i < 3; i++)
                s->adc[i + 4] = (p_u16)get_be16(f->d + 2 + 2 * i);
        } else if (offset >= CE_IOBOX_TACH1 && offset <= CE_IOBOX_TACH4) {
            i = (int)(offset - CE_IOBOX_TACH1);
            s->tach[i].period = p_load_u32be(f->d);
            s->tach[i].teeth = (p_u16)get_be16(f->d + 4);
            s->tach[i].total_tooth = (p_u16)get_be16(f->d + 6);
        } else {
            handled = 0;
        }
    } else if (s->state == CE_IOBOX_WAIT_WHOAMI) {
        if (offset == CE_IOBOX_WHOAMI) {
            p_u32 pp = get_be16(f->d + 4), tp = get_be16(f->d + 6);

            s->version = f->d[0];
            /* convert from 0.01 us units to Hz (a zero period would divide by zero) */
            if (pp != 0)
                s->pwm_hz = 1000UL * 1000UL * 100UL / pp;
            if (tp != 0)
                s->tach_hz = 1000UL * 1000UL * 100UL / tp;
            /* apply settings and sync the output states */
            n = setup(s, out, n);
            n = update(s, out, n);
            s->state = CE_IOBOX_READY;
            s->state_ms = now_ms;
        } else {
            handled = 0;
        }
    } else {
        handled = 0;
    }
    if (handled)
        s->state_ms = now_ms;
    return n;
}

int ce_iobox_tick(ce_iobox *s, p_u32 now_ms, ce_can_frame *out, int max)
{
    int n = 0;

    if (max < CE_IOBOX_MAXOUT)                       /* up to 5 frames: refuse before any state change */
        return -1;
    switch (s->state) {
    case CE_IOBOX_DISABLED:
        break;
    case CE_IOBOX_WAIT_INIT:
        /* rusEFI sends the ping as CanTxTyped<iobox_ping>: its DLC is sizeof(TData), 1 for an empty packed struct */
        (void)newf(out, n++, s->base + CE_IOBOX_PING, 1);        /* ping */
        s->state = CE_IOBOX_WAIT_WHOAMI;
        s->state_ms = now_ms;
        break;
    case CE_IOBOX_WAIT_WHOAMI:
        if (now_ms - s->state_ms > CE_IOBOX_PING_TIMEOUT) {
            s->state = CE_IOBOX_FAILED;
            s->state_ms = now_ms;
        }
        break;
    case CE_IOBOX_READY:
        if (now_ms - s->state_ms > (p_u32)s->period_ms * 3u) {
            s->state = CE_IOBOX_FAILED;
            s->state_ms = now_ms;
        } else {
            if (s->need_cfg) {
                n = setup(s, out, n);
                s->need_cfg = 0;
                s->need_update = 1;                  /* force update */
            }
            if (s->need_update)
                n = update(s, out, n);
        }
        break;
    case CE_IOBOX_FAILED:
        if (now_ms - s->state_ms > CE_IOBOX_RESTART_TIMEOUT) {
            s->state = CE_IOBOX_WAIT_INIT;
            s->state_ms = now_ms;
        }
        break;
    default:
        break;
    }
    return n;
}

int ce_iobox_write(ce_iobox *s, int pin, int value)
{
    unsigned char mode, val;

    if (pin < 0 || pin >= CE_IOBOX_OUTPUTS)
        return -1;
    mode = (unsigned char)(s->out_mode & ~(1u << pin));
    val = s->out_val;
    if (value)
        val = (unsigned char)(val | (1u << pin));
    else
        val = (unsigned char)(val & ~(1u << pin));
    if (val != s->out_val) {
        s->out_val = val;
        s->need_update = 1;
    }
    if (mode != s->out_mode) {
        s->out_mode = mode;
        s->need_cfg = 1;
    }
    return 0;
}

int ce_iobox_read(const ce_iobox *s, int pin)
{
    if (pin < CE_IOBOX_OUTPUTS || pin >= CE_IOBOX_SIGNALS)
        return -1;
    pin -= CE_IOBOX_OUTPUTS;
    if (s->in_mode & (1u << pin))                    /* configured for VSS */
        return -1;
    return (s->in_val & (1u << pin)) ? 1 : 0;
}

int ce_iobox_set_pwm(ce_iobox *s, int pin, float freq_hz, float duty)
{
    if (pin < 0 || pin >= CE_IOBOX_OUT_COUNT)
        return -1;
    /* only saved: the calculation is in update(), the whoami timebase may not be known yet */
    s->pwm_freq[pin] = freq_hz;
    s->pwm_duty[pin] = duty;
    if ((s->out_mode & (1u << pin)) == 0) {
        s->out_mode = (unsigned char)(s->out_mode | (1u << pin));
        s->need_cfg = 1;
    }
    s->need_update = 1;
    return 0;
}

int ce_iobox_diag(const ce_iobox *s, int pin, p_u32 now_ms)
{
    if (pin < 0 || pin >= CE_IOBOX_SIGNALS)
        return CE_PIN_UNKNOWN;
    if (s->state == CE_IOBOX_READY && now_ms - s->state_ms <= (p_u32)s->period_ms * 3u)
        return CE_PIN_OK;
    return CE_PIN_DRIVER_OFF;
}
