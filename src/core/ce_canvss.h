/* ce_canvss.h - vehicle speed from the CAN bus of the car (universal C): the decoders for
 * BMW E46, BMW E90 (MK60e5), Mercedes W202, Nissan 350Z, Hyundai PB (with the wheel slip
 * ratio from the front and rear axles) and the frame ids (including Honda Civic 9) that
 * rusEFI's can_vss.cpp selects with "CAN VSS type".
 *
 * Translated from rusEFI firmware/controllers/can/can_vss.cpp and can_vss.h (and
 * can_rx.cpp's getTwoBytesLsb / getTwoBytesMsb, util/efilib.cpp getBitRangeLsb) at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Deviations: see ce_canvss.c.
 */
#ifndef CE_CANVSS_H
#define CE_CANVSS_H

#include "ce_cansens.h"

P_BEGIN_DECLS

/* can_vss_nbc_e */
#define CE_VSS_BMW_E46      0
#define CE_VSS_W202         1
#define CE_VSS_BMW_E90      2
#define CE_VSS_NISSAN_350   3
#define CE_VSS_HYUNDAI_PB   4
#define CE_VSS_HONDA_CIVIC9 5

#define CE_VSS_SPEED_TIMEOUT_MS 500u    /* canSpeed: MS2NT(500) */
#define CE_VSS_SLIP_TIMEOUT_MS  1000u   /* wheelSlipRatio: MS2NT(1000) */

/* CAN VSS. The settings are the tune's (enableCanVss, canVssNbcType, canInputBCM, canVssScaling: ce_p2_can.h), read in
   place; the speed and the wheel slip ratio are published to the sensor registry as VehicleSpeed and WheelSlipRatio once
   ce_canvss_register has been called. */
struct ce_cfg;
typedef struct ce_canvss {
    const struct ce_cfg *tune;
    int init;                   /* isInit */
    int err;                    /* the type is not valid for speed / for RPM input (rusEFI: firmwareError) */
    p_u32 vss_id, vss_id2, rpm_id;
    int nissan_front;           /* nissanFrontAxle */
    ce_stored speed;            /* VehicleSpeed, km/h (the value the host tests read back) */
    ce_stored slip;             /* WheelSlipRatio */
    ce_sens speed_s, slip_s;    /* the registry's sensors */
    ce_sreg *reg;
} ce_canvss;

/* initCanVssSupport; returns 1 if CAN VSS is ready, 0 if it is off or the type is invalid */
int  ce_canvss_init(ce_canvss *v, const struct ce_cfg *c);
/* publish VehicleSpeed and WheelSlipRatio to the registry (1 if both registered; a speed another source owns is rusEFI's
   "Duplicate registration" and returns 0) */
int  ce_canvss_register(ce_canvss *v, ce_sreg *reg);
void ce_canvss_unregister(ce_canvss *v);
/* processCanRxVss: a frame from any bus */
void ce_canvss_rx(ce_canvss *v, const ce_can_frame *f, p_u32 now_ms);
/* register the listeners with the bus layer (the vss id, the second vss id) */
int  ce_canvss_listen(ce_cb *cb, ce_canvss *v);

/* the speed in km/h and the wheel slip ratio; 0 with *ok = 0 when there is none or it is stale */
float ce_canvss_speed(const ce_canvss *v, p_u32 now_ms, int *ok);
float ce_canvss_slip(const ce_canvss *v, p_u32 now_ms, int *ok);

/* ids (look_up_vss_can_id / look_up_rpm_can_id / look_up_second_vss_can_id); 0 = none */
p_u32 ce_canvss_vss_id(int type);
p_u32 ce_canvss_rpm_id(int type);
p_u32 ce_canvss_vss2_id(int type);

/* byte helpers of can_rx.cpp and efilib.cpp */
p_u32 ce_can_u16_lsb(const ce_can_frame *f, int offset);   /* getTwoBytesLsb */
p_u32 ce_can_u16_msb(const ce_can_frame *f, int offset);   /* getTwoBytesMsb */
p_u32 ce_can_u32_lsb(const ce_can_frame *f, int offset);   /* getFourBytesLsb */
/* getBitRangeLsb: Intel order bit field (bit index 0 = LSB of byte 0), width 1..32; bytes
   beyond the 8 of a frame read as 0 */
p_u32 ce_can_bits_lsb(const unsigned char *data, int bit_index, int bit_width);

P_END_DECLS

#endif /* CE_CANVSS_H */
