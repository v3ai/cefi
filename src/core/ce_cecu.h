/* ce_cecu.h - the ECU control packets on the bench-test CAN id range (universal C): user
 * control (run a bench test / TS command by subsystem and index), calibration request and
 * reply by field hash, calibration set (not implemented in rusEFI either), dash alive and
 * the image info answer. The QC fixture frames (0x770000 .. 0x770009) are ce_cbench.
 * Translated from rusEFI firmware/libfirmware/can/can_common.h (the ids) and
 * firmware/controllers/bench_test.cpp (processCanEcuControl, processCanUserControl,
 * processCanRequestCalibration, sendECU_IMAGE_INFO) at 4185dc5, (C) rusEFI contributors,
 * GPL v3. Deviations: see ce_cecu.c.
 *
 * All are 29 bit ids with data[0] = 0x66. Answers go out on bus 0 in category BENCH.
 */
#ifndef CE_CECU_H
#define CE_CECU_H

#include "ce_cbus.h"
#include "ce_cbench.h"

P_BEGIN_DECLS

/* bench_test_packet_ids_e beyond the QC fixture's */
#define CE_ECU_FW_WIPE_OUT        (CE_BENCH_BASE + 0x0AUL)   /* OpenBLT input */
#define CE_ECU_HW_QC_TESTER_PRESENT (CE_BENCH_BASE + 0x0BUL) /* reserved for the tester */
#define CE_ECU_USER_CONTROL       (CE_BENCH_BASE + 0x0CUL)   /* ECU_CAN_BUS_USER_CONTROL, input */
#define CE_ECU_CONFIG_BROADCAST   (CE_BENCH_BASE + 0x0DUL)   /* output, no sender in rusEFI */
#define CE_ECU_SETTINGS_CONTROL   (CE_BENCH_BASE + 0x0EUL)   /* ECU_CAN_BUS_SETTINGS_CONTROL, no handler in rusEFI */
#define CE_ECU_DASH_ALIVE         (CE_BENCH_BASE + 0x0FUL)   /* input */
#define CE_ECU_GET_CALIBRATION    (CE_BENCH_BASE + 0x10UL)   /* output */
#define CE_ECU_SET_CALIBRATION    (CE_BENCH_BASE + 0x11UL)   /* input */
#define CE_ECU_REQ_CALIBRATION    (CE_BENCH_BASE + 0x12UL)   /* input */
#define CE_ECU_GPS_INPUT          (CE_BENCH_BASE + 0x15UL)   /* vehicle speed from GPS, no handler in rusEFI */
#define CE_ECU_IMAGE_INFO         (CE_BENCH_BASE + 0x16UL)   /* output */
#define CE_ECU_ISO_TP_SETTINGS    (CE_BENCH_BASE + 0x17UL)   /* output (TS over CAN) */
#define CE_ECU_ISO_TP_CLIENT      (CE_BENCH_BASE + 0x18UL)   /* input (TS over CAN) */

/* what the caller provides: both callbacks may be 0 */
typedef struct ce_cecu_ops {
    /* a user control: run bench / TS command `index` of `subsystem` (rusEFI executeTSCommand) */
    void (*user_control)(void *user, unsigned subsystem, unsigned index);
    /* value of a scalar setting by its hash (rusEFI getConfigValueByHash, hashes of
       fields_api.txt); 0 = not available (rusEFI without EFI_LUA_LOOKUP sends no answer) */
    float (*get_value)(void *user, p_u32 hash);
    void *user;
    /* the stored tune image, for ECU_IMAGE_INFO: kind 0 none, 1 compressed ini, 2 plain ini */
    int image_kind;
    p_u32 image_size;
} ce_cecu_ops;

/* the frame of ECU_GET_CALIBRATION: the hash in bytes 0..3 (little endian), the value as an
   IEEE single in bytes 4..7 (little endian) */
void ce_cecu_cal_reply(p_u32 hash, float value, ce_can_frame *f);
/* the frame of ECU_IMAGE_INFO: byte 0 the kind, bytes 4..7 the size (little endian) */
void ce_cecu_image_info(int kind, p_u32 size, ce_can_frame *f);

/* processCanEcuControl: handles a frame if it is one of the ECU control inputs. Returns 1
   and fills *reply if an answer must go out (bus 0, CE_CB_CAT_BENCH), else 0. ECU_SET_CALIBRATION
   is accepted and ignored ("todo allow changes of scalar settings via CANbus" in rusEFI). */
int ce_cecu_rx(const ce_can_frame *f, const ce_cecu_ops *ops, ce_can_frame *reply);

/* ce_cecu_rx for a frame seen by the bus layer, the answer queued on bus 0 (the work of
   processCanEcuControl as called from processCanRxMessage); returns frames queued */
int ce_cecu_dispatch(ce_cb *cb, const ce_cecu_ops *ops, const ce_can_frame *f);

P_END_DECLS

#endif /* CE_CECU_H */
