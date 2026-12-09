/* ce_cbench.h - the CAN bench test / hardware QC protocol (universal C): the packet ids,
 * the frames the ECU broadcasts for a test fixture (event counters, raw analog values,
 * board status and IO meta, button and digital counters, pin states) and the decoder of the
 * command frame the fixture sends (set / clear an output, ETB direction, execute a bench
 * test, pin test, engine type). The commands are decoded here and carried out by the
 * caller (they drive pins).
 *
 * Translated from rusEFI firmware/controllers/can/can_bench_test.{cpp,h} and
 * libfirmware/can/can_common.h at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Deviations: see ce_cbench.c. The QC dynamic outputs (qc_dynamic_outputs.cpp, Hellen
 * fixtures) are in ce_qc.h; the ECU user-control, calibration request / set and dash alive /
 * image info packets are in ce_cecu.h.
 */
#ifndef CE_CBENCH_H
#define CE_CBENCH_H

#include "ce_cbus.h"

P_BEGIN_DECLS

#define CE_BENCH_BASE 0x770000UL      /* BENCH_TEST_BASE_ADDRESS */
/* bench_test_packet_ids_e */
#define CE_BENCH_EVENT_COUNTERS      (CE_BENCH_BASE + 0x00UL)
#define CE_BENCH_RAW_ANALOG_1        (CE_BENCH_BASE + 0x01UL)
#define CE_BENCH_HW_QC_IO_CONTROL    (CE_BENCH_BASE + 0x02UL)   /* ECU input */
#define CE_BENCH_BOARD_STATUS        (CE_BENCH_BASE + 0x03UL)
#define CE_BENCH_BUTTON_COUNTERS     (CE_BENCH_BASE + 0x04UL)
#define CE_BENCH_IO_META_INFO        (CE_BENCH_BASE + 0x05UL)
#define CE_BENCH_RAW_ANALOG_2        (CE_BENCH_BASE + 0x06UL)
#define CE_BENCH_PIN_STATE           (CE_BENCH_BASE + 0x07UL)
#define CE_BENCH_AUX_DIGITAL_COUNTERS (CE_BENCH_BASE + 0x08UL)
#define CE_BENCH_MANUAL_PIN_TEST     (CE_BENCH_BASE + 0x09UL)
#define CE_BENCH_RAW_LUA_ANALOG_1    (CE_BENCH_BASE + 0x13UL)
#define CE_BENCH_RAW_LUA_ANALOG_2    (CE_BENCH_BASE + 0x14UL)

#define CE_BENCH_HEADER 0x66          /* bench_test_magic_numbers_e::BENCH_HEADER */

/* bench_test_io_control_e */
#define CE_BENCH_CMD_GET_COUNT       0
#define CE_BENCH_CMD_OUTPUT_SET      1
#define CE_BENCH_CMD_OUTPUT_CLEAR    2
#define CE_BENCH_CMD_SET_ENGINE_TYPE 3
#define CE_BENCH_CMD_EXECUTE         4
#define CE_BENCH_CMD_QUERY_PIN_STATE 5
#define CE_BENCH_CMD_START_PIN_TEST  6
#define CE_BENCH_CMD_END_PIN_TEST    7
#define CE_BENCH_CMD_ETB             8

#define CE_BENCH_QC_BARO_KPA_PER_VOLT 50.0f
#define CE_BENCH_NDIG 8               /* LUA_DIGITAL_INPUT_COUNT */

typedef struct ce_bench_cmd {
    int cmd;                          /* CE_BENCH_CMD_* */
    int arg;                          /* output index, ETB index, engine type, bench command, pin mode */
    int arg2;                         /* ETB direction */
} ce_bench_cmd;

/* what the broadcast frames carry (the values of the sendQcBench* functions) */
typedef struct ce_bench_in {
    p_u32 prim_events, sec_events;    /* rising + falling edges of the two trigger inputs */
    p_u32 cam_events[4];              /* per cam input, rising + falling */
    p_u32 vss_events;
    float analog1[8];                 /* raw volts: TPS1 p/s, pedal p/s, MAP slow, CLT, IAT, VBAT */
    float analog2[8];                 /* TPS2 p/s, aux linear 1/2, oil p, fuel p low/high, aux temp 1 */
    float lua_analog1[8];             /* AuxAnalog1..8 */
    float baro_kpa;                   /* RAW_LUA_ANALOG_2[0] = baro / 50 */
    p_u32 button[3];                  /* brake, clutch up, a/c button counters */
    p_u32 digital[CE_BENCH_NDIG];     /* aux digital input counters */
    int board_id;
    p_u32 seconds;                    /* since reset */
    int engine_type;
    int n_outputs, n_lowside, n_dc;   /* board meta */
} ce_bench_in;

/* decode a frame as the fixture's command (processCanQcBenchTest); 1 if it is one */
int ce_bench_decode(const ce_can_frame *f, ce_bench_cmd *c);

/* the broadcast frames, one each (builders; bus is for the caller to pass to ce_cb_tx) */
void ce_bench_event_counters(const ce_bench_in *in, ce_can_frame *f);
void ce_bench_button_counters(const ce_bench_in *in, ce_can_frame *f);
void ce_bench_aux_digital(const ce_bench_in *in, ce_can_frame *f);
/* k: 0 RAW_ANALOG_1, 1 RAW_ANALOG_2, 2 RAW_LUA_ANALOG_1, 3 RAW_LUA_ANALOG_2 */
void ce_bench_raw_analog(const ce_bench_in *in, int k, ce_can_frame *f);
void ce_bench_board_status(const ce_bench_in *in, ce_can_frame *f);
void ce_bench_io_meta(const ce_bench_in *in, ce_can_frame *f);
void ce_bench_pin_state(int toggles, const p_u32 durations_ms[2], ce_can_frame *f);
void ce_bench_manual_pin_test(int id, ce_can_frame *f);

/* the periodic part of CanWrite::PeriodicTask for QC: every 100 ms the event counters and the
   four raw analog frames, every 250 ms the board status (and meta), button and digital
   counters, on the bus given; `flags` are the CE_CB_* interval bits of this cycle. Returns
   the frames queued. */
int ce_bench_tick(ce_cb *cb, int bus, unsigned flags, const ce_bench_in *in);

P_END_DECLS

#endif /* CE_CBENCH_H */
