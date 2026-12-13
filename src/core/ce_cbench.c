/* ce_cbench.c - the CAN bench test / hardware QC protocol (universal C). See ce_cbench.h.
 * Translated from rusEFI firmware/controllers/can/can_bench_test.cpp and
 * libfirmware/can/can_common.h at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Deviations:
 *  - RAW_TO_BYTE is (int)(v * 255.0 / 5.0) & 0xff in rusEFI (double); here it is float
 *    (v * 255.0f / 5.0f through ce_f2i, which clamps), so a value that lands exactly on a
 *    byte boundary in double can differ by one count;
 *  - the commands are decoded, not executed: the caller drives the pins, changes the engine
 *    type and reboots;
 *  - the frame id must be a 29 bit id (CAN_EID); a standard frame is not a command. */
#include "ce_cbench.h"
#include "ce_fmath.h"

static void clear(ce_can_frame *f, p_u32 id)
{
    int i;
    f->id = id;
    f->ext = 1;
    f->len = 8;
    for (i = 0; i < 8; i++)
        f->d[i] = 0;
}

static unsigned char trunc8(p_u32 v)       /* TRUNCATE_TO_BYTE */
{
    return (unsigned char)(v & 0xffu);
}

static unsigned char raw_to_byte(float v)  /* RAW_TO_BYTE */
{
    return trunc8((p_u32)ce_f2i(v * 255.0f / 5.0f));
}

int ce_bench_decode(const ce_can_frame *f, ce_bench_cmd *c)
{
    if (!f->ext || f->id != CE_BENCH_HW_QC_IO_CONTROL || f->len < 2)
        return 0;
    if (f->d[0] != CE_BENCH_HEADER)
        return 0;
    c->cmd = f->d[1];
    c->arg = f->d[2];
    c->arg2 = f->d[3];
    return c->cmd >= CE_BENCH_CMD_GET_COUNT && c->cmd <= CE_BENCH_CMD_ETB;
}

void ce_bench_event_counters(const ce_bench_in *in, ce_can_frame *f)
{
    int i;
    clear(f, CE_BENCH_EVENT_COUNTERS);
    f->d[0] = trunc8(in->prim_events);
    f->d[1] = trunc8(in->sec_events);
    for (i = 0; i < 4; i++)
        f->d[2 + i] = trunc8(in->cam_events[i]);
    f->d[6] = trunc8(in->vss_events);
}

void ce_bench_button_counters(const ce_bench_in *in, ce_can_frame *f)
{
    clear(f, CE_BENCH_BUTTON_COUNTERS);
    f->d[0] = trunc8(in->button[0]);
    f->d[1] = trunc8(in->button[1]);
    f->d[2] = trunc8(in->button[2]);
}

void ce_bench_aux_digital(const ce_bench_in *in, ce_can_frame *f)
{
    int i;
    clear(f, CE_BENCH_AUX_DIGITAL_COUNTERS);
    for (i = 0; i < CE_BENCH_NDIG; i++)
        f->d[i] = trunc8(in->digital[i]);
}

void ce_bench_raw_analog(const ce_bench_in *in, int k, ce_can_frame *f)
{
    int i;
    switch (k) {
    case 0:
        clear(f, CE_BENCH_RAW_ANALOG_1);
        for (i = 0; i < 8; i++)
            f->d[i] = raw_to_byte(in->analog1[i]);
        break;
    case 1:
        clear(f, CE_BENCH_RAW_ANALOG_2);
        for (i = 0; i < 8; i++)
            f->d[i] = raw_to_byte(in->analog2[i]);
        break;
    case 2:
        clear(f, CE_BENCH_RAW_LUA_ANALOG_1);
        for (i = 0; i < 8; i++)
            f->d[i] = raw_to_byte(in->lua_analog1[i]);
        break;
    default:
        /* digital sensors have no raw voltage: the value is scaled into the same 0..5 "volts"
           byte encoding; a missing sensor reads as zero (the tester multiplies it back) */
        clear(f, CE_BENCH_RAW_LUA_ANALOG_2);
        f->d[0] = raw_to_byte(in->baro_kpa / CE_BENCH_QC_BARO_KPA_PER_VOLT);
        break;
    }
}

void ce_bench_io_meta(const ce_bench_in *in, ce_can_frame *f)
{
    clear(f, CE_BENCH_IO_META_INFO);
    f->d[0] = CE_BENCH_HEADER;
    f->d[1] = 0;
    f->d[2] = trunc8((p_u32)in->n_outputs);
    f->d[3] = trunc8((p_u32)in->n_lowside);
    f->d[4] = trunc8((p_u32)in->n_dc);
}

void ce_bench_board_status(const ce_bench_in *in, ce_can_frame *f)
{
    clear(f, CE_BENCH_BOARD_STATUS);
    f->d[0] = trunc8((p_u32)in->board_id >> 8);
    f->d[1] = trunc8((p_u32)in->board_id);
    f->d[2] = trunc8(in->seconds >> 16);
    f->d[3] = trunc8(in->seconds >> 8);
    f->d[4] = trunc8(in->seconds);
    f->d[5] = trunc8((p_u32)in->engine_type >> 8);   /* engineType >> 8 */
    f->d[6] = trunc8((p_u32)in->engine_type);
}

void ce_bench_pin_state(int toggles, const p_u32 durations_ms[2], ce_can_frame *f)
{
    int i, k = 2;
    clear(f, CE_BENCH_PIN_STATE);
    f->d[0] = trunc8((p_u32)toggles >> 8);
    f->d[1] = trunc8((p_u32)toggles);
    for (i = 0; i < 2; i++) {
        f->d[k++] = trunc8(durations_ms[i] >> 16);
        f->d[k++] = trunc8(durations_ms[i] >> 8);
        f->d[k++] = trunc8(durations_ms[i]);
    }
}

void ce_bench_manual_pin_test(int id, ce_can_frame *f)
{
    clear(f, CE_BENCH_MANUAL_PIN_TEST);
    f->d[0] = trunc8((p_u32)id);
}

int ce_bench_tick(ce_cb *cb, int bus, unsigned flags, const ce_bench_in *in)
{
    ce_can_frame f;
    int n = 0, k;

    if (flags & CE_CB_100MS) {
        ce_bench_event_counters(in, &f);
        n += ce_cb_tx(cb, bus, CE_CB_CAT_BENCH, &f);
        for (k = 0; k < 4; k++) {
            ce_bench_raw_analog(in, k, &f);
            n += ce_cb_tx(cb, bus, CE_CB_CAT_BENCH, &f);
        }
    }
    if (flags & CE_CB_250MS) {
        ce_bench_board_status(in, &f);
        n += ce_cb_tx(cb, bus, CE_CB_CAT_BENCH, &f);
        ce_bench_io_meta(in, &f);            /* sendQcBenchBoardStatus also sends the board meta */
        n += ce_cb_tx(cb, bus, CE_CB_CAT_BENCH, &f);
        ce_bench_button_counters(in, &f);
        n += ce_cb_tx(cb, 0, CE_CB_CAT_BENCH, &f);        /* bus 0 only, as rusEFI */
        ce_bench_aux_digital(in, &f);
        n += ce_cb_tx(cb, 0, CE_CB_CAT_BENCH, &f);
    }
    return n;
}
