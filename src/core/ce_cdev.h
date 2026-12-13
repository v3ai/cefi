/* ce_cdev.h - CAN devices: AEM X-series lambda and EGT receivers, CAN IMUs, MegaSquirt
 * I/O box (universal C).
 * Translated from rusEFI firmware/controllers/sensors/impl/AemXSeriesLambda.cpp,
 * AemXSeriesEgt.cpp, controllers/can/can_rx.cpp (IMU part) and
 * hw_layer/drivers/gpio/can_gpio_msiobox.cpp at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * Like ce_cdash these are plain functions over ce_can_frame; the platform feeds them the
 * received frames and the time, and sends the frames they return. Settings live in C
 * config structs with rusEFI's defaults; none are in ce_cfg.h.
 */
#ifndef CE_CDEV_H
#define CE_CDEV_H

#include "ce_can.h"

P_BEGIN_DECLS

/* ---------------------------------------------------------- AEM X-series lambda */

/* can_wbo_type_e */
#define CE_WBO_RUSEFI   0
#define CE_WBO_AEM      1
#define CE_WBO_DISABLED 2

#define CE_AEM_BASE      0x180UL      /* AEM X-series: extended id 0x180 + id */
#define CE_RE_WBO_BASE   0x190u       /* rusEFI wideband: standard ids 0x190 + 2 * idx (+1: diag) */
#define CE_AEM_TIMEOUT_MS 30u         /* 3 * WBO_TX_PERIOD_MS (10 ms): the sensor sends at 100 Hz */
#define CE_AEM_STATE_WARMUP 1         /* wbo::Status */
#define CE_AEM_STATE_RUNNING 2
#define CE_AEM_STATE_CANSILENT 7
#define CE_AEM_STATE_INVALID 8        /* HACK_INVALID_AEM */

typedef struct ce_aem_cfg {           /* one wbo_s entry of canWbo[] */
    unsigned char type;               /* wbo.type: CE_WBO_* */
    unsigned char re_id;              /* wbo.reId: 0 = ID1 ... */
    unsigned char aem_id;             /* wbo.aemId: 0 = 0x180 ... */
    float alpha;                      /* afrExpAverageAlpha: smoothing of the smoothed lambda */
} ce_aem_cfg;

typedef struct ce_aem {
    int started;                      /* a frame was accepted at some time */
    p_u32 last_ms;                    /* time of the last valid sample */
    int is_valid;                     /* lambda is usable */
    int afr_valid, is_fault, fae;     /* flags of the last AEM frame */
    float lambda;                     /* last valid lambda */
    float smoothed;                   /* ExpAverage of the valid samples */
    int smoothed_init;
    int can_silent;
    unsigned char state;              /* stateCode */
} ce_aem;

void ce_aem_cfg_defaults(ce_aem_cfg *c, int idx);   /* rusEFI: RUSEFI (0), ids = sensor index, alpha 1 */
void ce_aem_init(ce_aem *s);
/* acceptFrame(): the frame belongs to this sensor (bus check is the caller's). */
int  ce_aem_accept(const ce_aem_cfg *c, const ce_can_frame *f);
/* decodeAemXSeries() + refreshState() for an accepted AEM frame; returns 1 for a valid
 * lambda sample. (rusEFI-wideband frames are decoded by ce_can_rx().) */
int  ce_aem_rx(ce_aem *s, const ce_aem_cfg *c, const ce_can_frame *f, p_u32 now_ms);
/* refreshState() without a frame: call periodically (the sensor timed out) */
void ce_aem_refresh(ce_aem *s, p_u32 now_ms);

/* AEM X-series EGT (4 channels... rusEFI registers 6): extended id 0x000A0305 + index,
 * 16-bit big-endian degrees C; 300 ms timeout */
#define CE_AEM_EGT_BASE    0x000A0305UL
#define CE_AEM_EGT_TIMEOUT_MS 300u
#define CE_AEM_EGT_N 6
typedef struct ce_aem_egt {
    int valid[CE_AEM_EGT_N];
    float egt[CE_AEM_EGT_N];
    p_u32 last_ms[CE_AEM_EGT_N];
} ce_aem_egt;
void ce_aem_egt_init(ce_aem_egt *s);
/* returns 1 if the frame was an EGT frame (and stored it) */
int  ce_aem_egt_rx(ce_aem_egt *s, const ce_can_frame *f, p_u32 now_ms);
/* the value of channel i at now_ms: returns 1 and *v when not timed out */
int  ce_aem_egt_get(const ce_aem_egt *s, int i, p_u32 now_ms, float *v);

/* ------------------------------------------------------------------- CAN IMU */

/* imu_type_e */
#define CE_IMU_NONE 0
#define CE_IMU_VAG  1                 /* rusEFI decodes nothing for it */
#define CE_IMU_MM5_10 2
#define CE_IMU_TYPE_MB_A0065422618 5

typedef struct ce_imu {
    float yaw_rate, lat, lon, vert;   /* accelerometer: yawRate, lat, lon, vert */
} ce_imu;
void ce_imu_init(ce_imu *s);
/* processCanRxImu(): returns 1 if the frame was an IMU frame for `imu_type` */
int  ce_imu_rx(ce_imu *s, int imu_type, const ce_can_frame *f);

/* ----------------------------------------------------------- MS I/O box (GPIO) */

#define CE_IOBOX_BASE1 0x200u
#define CE_IOBOX_BASE2 0x220u
#define CE_IOBOX_BASE3 0x240u
#define CE_IOBOX_OUTPUTS 8            /* MSIOBOX_OUTPUTS: 7 real + 1 for alignment */
#define CE_IOBOX_INPUTS  8
#define CE_IOBOX_SIGNALS (CE_IOBOX_OUTPUTS + CE_IOBOX_INPUTS)
#define CE_IOBOX_OUT_COUNT 7
#define CE_IOBOX_ADC_COUNT 7
#define CE_IOBOX_TACH_COUNT 4
#define CE_IOBOX_PING_TIMEOUT 100u
#define CE_IOBOX_RESTART_TIMEOUT 1000u
#define CE_IOBOX_MAXOUT 5             /* most frames one call returns */

/* packets ECU -> device, at base + */
#define CE_IOBOX_PING   0x00
#define CE_IOBOX_CONFIG 0x01
#define CE_IOBOX_SET_PWM(n) (0x02 + ((n) & 0x03))
/* packets device -> ECU */
#define CE_IOBOX_WHOAMI 0x08
#define CE_IOBOX_ADC14  0x09
#define CE_IOBOX_ADC57  0x0A
#define CE_IOBOX_TACH1  0x0B
#define CE_IOBOX_TACH4  0x0E

/* msiobox_state */
#define CE_IOBOX_DISABLED    0
#define CE_IOBOX_WAIT_INIT   1
#define CE_IOBOX_WAIT_WHOAMI 2
#define CE_IOBOX_READY       3
#define CE_IOBOX_FAILED      4

/* brain_pin_diag_e values the driver reports */
#define CE_PIN_OK         0
#define CE_PIN_UNKNOWN    (-1)
#define CE_PIN_DRIVER_OFF 1

typedef struct ce_iobox_cfg {         /* msIoBox0 */
    unsigned char id;                 /* msIoBox0.id: 0 off, 1 = 0x200, 2 = 0x220, 3 = 0x240 */
    unsigned char vss;                /* msIoBox0.vss (not used by the rusEFI driver yet) */
    unsigned char period_ms;          /* broadcast period: rusEFI hard-codes 20 */
    unsigned char bus;                /* CAN bus: rusEFI hard-codes 0 */
} ce_iobox_cfg;

typedef struct ce_iobox_tach {
    p_u32 period;
    p_u16 teeth, total_tooth;
} ce_iobox_tach;

typedef struct ce_iobox {
    p_u32 base;
    unsigned char period_ms, bus;
    int state;
    p_u32 state_ms;                   /* stateTimer: time of the last reset */
    unsigned char out_mode, out_val, in_mode, in_val;
    float pwm_freq[CE_IOBOX_OUT_COUNT], pwm_duty[CE_IOBOX_OUT_COUNT];
    p_u16 adc[CE_IOBOX_ADC_COUNT];
    ce_iobox_tach tach[CE_IOBOX_TACH_COUNT];
    p_u32 pwm_hz, tach_hz;            /* device timebases, from the whoami packet */
    unsigned char version;
    int need_update, need_cfg;
} ce_iobox;

void ce_iobox_cfg_defaults(ce_iobox_cfg *c);   /* rusEFI: off, 20 ms, bus 0 */
void ce_iobox_init(ce_iobox *s);
/* config(): bind to a CAN base id and force a reconnect (the base follows cfg->id);
 * returns 0, or -1 when the box is off in the tune */
int  ce_iobox_config(ce_iobox *s, const ce_iobox_cfg *c, p_u32 now_ms);
int  ce_iobox_accept(const ce_iobox *s, const ce_can_frame *f);
/* decodeFrame() for an accepted frame; returns the frames to send (whoami answers with
 * the config and PWM packets); -1 when max < CE_IOBOX_MAXOUT (nothing is done) */
int  ce_iobox_rx(ce_iobox *s, const ce_can_frame *f, p_u32 now_ms, ce_can_frame *out, int max);
/* checkState(): the periodic step (rusEFI: from the CAN worker's request() poll); -1 when
 * max < CE_IOBOX_MAXOUT */
int  ce_iobox_tick(ce_iobox *s, p_u32 now_ms, ce_can_frame *out, int max);
/* GpioChip: pin numbers 0..7 outputs, 8..15 inputs. 0, or -1 on a bad pin / mode. */
int  ce_iobox_write(ce_iobox *s, int pin, int value);
int  ce_iobox_read(const ce_iobox *s, int pin);
int  ce_iobox_set_pwm(ce_iobox *s, int pin, float freq_hz, float duty);
int  ce_iobox_diag(const ce_iobox *s, int pin, p_u32 now_ms);

P_END_DECLS

#endif /* CE_CDEV_H */
