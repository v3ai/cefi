/* ce_cdev.h - CAN devices: CAN IMUs, MegaSquirt I/O box (universal C). The CAN widebands and the AEM X-series
 * EGT kit are ce_rcan.h.
 * Translated from rusEFI firmware/controllers/can/can_rx.cpp (IMU part) and
 * hw_layer/drivers/gpio/can_gpio_msiobox.cpp at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * Like ce_cdash these are plain functions over ce_can_frame; the platform feeds them the
 * received frames and the time, and sends the frames they return. Settings are the tune's
 * (ce_p2_candash.h: imuType, msIoBox0_id, msIoBox0_vss), read in place.
 */
#ifndef CE_CDEV_H
#define CE_CDEV_H

#include "ce_can.h"
#include "ce_cbus.h"
#include "ce_chipdiag.h"

P_BEGIN_DECLS

struct ce_cfg;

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

/* brain_pin_diag_e values the driver reports: CE_PIN_OK, CE_PIN_UNKNOWN, CE_PIN_DRIVER_OFF (ce_chipdiag.h) */

/* the bus the box is on and its broadcast period: rusEFI hard-codes bus 0 and 20 ms */
#define CE_IOBOX_BUS 0
#define CE_IOBOX_PERIOD_MS 20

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

void ce_iobox_init(ce_iobox *s);
/* config(): bind to a CAN base id and force a reconnect (the base follows the tune's msIoBox0_id);
 * returns 0, or -1 when the box is off in the tune */
int  ce_iobox_config(ce_iobox *s, const struct ce_cfg *c, p_u32 now_ms);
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
