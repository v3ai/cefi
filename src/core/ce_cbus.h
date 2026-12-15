/* ce_cbus.h - multi-bus CAN layer (universal C): bus index and baud selection, a TX queue
 * per bus, the 200 Hz cycle intervals, and the RX listener list with its request
 * scheduler. It sits between the platform's CAN controllers (hw_can_*) and the CAN
 * features (ce_obd2, ce_cansens, ce_canvss, ce_isotp, ce_uds, ce_cbench, ce_can).
 *
 * Translated from rusEFI firmware/controllers/can/can.h, can_tx.cpp (CanCycle,
 * roundTxPeriodToCycle, the request scheduling of CanWrite::PeriodicTask),
 * can_rx.cpp (listener list, processCanRxMessage dispatch), can_listener.h,
 * hw_layer/drivers/can/can_msg_tx.{h,cpp} (per-bus queue, drop counter, categories) and
 * hw_layer/ports/stm32/stm32_can.cpp (bit timings), at 4185dc5, (C) rusEFI contributors,
 * GPL v3. The RTOS threads become calls from the 1 kHz loop; the unit of time is the
 * millisecond; listeners are a fixed table of C structs (no linked list, no heap).
 *
 * Use: the platform calls ce_cb_rx(bus, frame) for every received frame and, every loop,
 * ce_cb_pop(bus) for each bus until it returns 0, handing the frames to the controller.
 * Features queue frames with ce_cb_tx().
 */
#ifndef CE_CBUS_H
#define CE_CBUS_H

#include "ce_can.h"

P_BEGIN_DECLS

struct ce_cfg;

/* Threading: ce_cb_tx, ce_cb_pop, ce_cb_rx and the rest are loop-only; they must not be
   called from an interrupt. An ISR hands frames over through its own queue. canWriteEnabled
   gates ce_cb_cycle and canReadEnabled gates ce_cb_rx. */

#ifndef CE_CB_BUSES
#define CE_CB_BUSES      3          /* rusEFI EFI_CAN_BUS_COUNT is 2 (3 on boards that have CAN3); a firmware build may set it lower: each bus is a 32 frame queue (896 bytes) */
#endif
#define CE_CB_TXQ        32         /* CAN_TX_QUEUE_CAPACITY */
#define CE_CB_LISTENERS  24         /* rusEFI stops walking its list after 240; a table needs fewer */

/* can_baudrate_e (controllers/algo/rusefi_enums.h) */
#define CE_CB_B33K   0
#define CE_CB_B50K   1
#define CE_CB_B83K   2
#define CE_CB_B100K  3
#define CE_CB_B125K  4
#define CE_CB_B250K  5
#define CE_CB_B500K  6
#define CE_CB_B666K  7
#define CE_CB_B1M    8
#define CE_CB_NBAUD  9

/* CanCategory (hw_layer/drivers/can/can_category.h) */
#define CE_CB_CAT_NBC        0
#define CE_CB_CAT_VERBOSE    1
#define CE_CB_CAT_LUA        2
#define CE_CB_CAT_FLASH      3
#define CE_CB_CAT_SERIAL     4
#define CE_CB_CAT_WBO        5
#define CE_CB_CAT_OBD        6
#define CE_CB_CAT_BENCH      7
#define CE_CB_CAT_IOBOX      8
#define CE_CB_CAT_GDI        9
#define CE_CB_CAT_TCU        10
#define CE_CB_CAT_HONDA      11
#define CE_CB_CAT_NBC_PURPLE 12
#define CE_CB_CAT_SNIFFER    13

/* CanInterval bits */
#define CE_CB_5MS     0x0001u
#define CE_CB_10MS    0x0002u
#define CE_CB_20MS    0x0004u
#define CE_CB_50MS    0x0008u
#define CE_CB_100MS   0x0010u
#define CE_CB_200MS   0x0020u
#define CE_CB_250MS   0x0040u
#define CE_CB_500MS   0x0080u
#define CE_CB_1000MS  0x0100u
#define CE_CB_CYCLE_PERIOD_MS 5u    /* CAN_CYCLE_FREQ 200 Hz */

typedef struct ce_cb_frame {
    ce_can_frame f;
    int bus;
    int cat;                             /* CE_CB_CAT_* */
} ce_cb_frame;

struct ce_cb;
/* A listener (rusEFI CanListener). id is matched against the 11 or 29 bit id as the frame
   has it (CAN_ID). bus_mask: bit n set accepts bus n; 0 accepts every bus (rusEFI default:
   "accept from all buses"). decode runs from ce_cb_rx. request, if set, runs from the
   request scheduler. req_delay_ms (requestDelayMs()) is the response window left open
   after request(). */
typedef struct ce_cb_listener {
    p_u32 id;
    unsigned bus_mask;
    void (*decode)(void *user, int bus, const ce_can_frame *f, p_u32 now_ms);
    void (*request)(void *user, struct ce_cb *cb, p_u32 now_ms);
    p_u32 req_delay_ms;
    void *user;
    int used;
} ce_cb_listener;

/* The state. The settings are the tune's (ce_p2_can.h: canBaudRate, can2BaudRate, can3BaudRate, can1ListenMode ...,
   canWriteEnabled, canReadEnabled), read in place by the calls that need them; baud[] is the rate each bus runs at, set from
   the tune by ce_cb_configure and changed at run time by ce_cb_set_baud (rusEFI's setCanBaud). */
typedef struct ce_cb {
    unsigned char baud[CE_CB_BUSES];     /* can_baudrate_e the bus runs at */
    unsigned char nbuses;                /* buses in use, 1 .. CE_CB_BUSES (rusEFI: EFI_CAN_BUS_COUNT, a build constant) */
    ce_cb_frame q[CE_CB_BUSES][CE_CB_TXQ];
    int qh[CE_CB_BUSES], qn[CE_CB_BUSES];
    p_u32 drops[CE_CB_BUSES];            /* getQueueDropCount */
    p_u32 tx_ok[CE_CB_BUSES], tx_err[CE_CB_BUSES];   /* canWriteOk / canWriteNotOk, txErrorCount */
    p_u32 rx[CE_CB_BUSES];
    ce_cb_listener ls[CE_CB_LISTENERS];
    int req_next;                        /* listener the request walk resumes at (m_pendingRequest) */
    p_u32 req_last_ms, req_delay_ms;     /* m_lastRequestTime, m_requestDelay */
    p_u32 cycle;                         /* m_cycleCount */
    p_u32 next_cycle_ms;
    int cycle_started;
} ce_cb;

/* `nbuses` controllers (clamped to 1 .. CE_CB_BUSES: the board's CAN controllers) */
void ce_cb_init(ce_cb *s, int nbuses);
/* the bit rates from the tune (the platform calls it with the tune it runs on, after ce_cb_init and when the engine restarts) */
void ce_cb_configure(ce_cb *s, const struct ce_cfg *c);
/* the bus's listen-only mode (can1ListenMode, can2ListenMode, can3ListenMode) */
int  ce_cb_listen_mode(const struct ce_cfg *c, int bus);

/* ---- baud ---- */
/* bits per second of a can_baudrate_e value, 0 for an unknown one */
p_u32 ce_cb_bps(int baud);
/* bxCAN BTR for the baud, for a 42 MHz APB1 (STM32F4, the clock rusEFI's table is
   calculated for): SJW | BRP | TS1 | TS2 as CAN_BTR_* build them. An unknown baud gives the
   500 kbps value, as findCanConfig() does. */
p_u32 ce_cb_btr_f4(int baud);
p_u32 ce_cb_btr_f7(int baud);
/* the baud for a number of bits per second, as setCanBaud(index, int) maps it (33000,
   50000, 83000/83333, 100000, 125000, 250000, 500000, 666000/666666, 1000000); -1 if none */
int ce_cb_baud_from_bps(p_u32 bps);
/* Runtime baud change (rusEFI Lua/console setCanBaud): remembers the rate, returns 1 when
   the platform must restart that bus (the rate changed and the bus index is valid), 0 if
   the rate is unchanged or the arguments are invalid. */
int ce_cb_set_baud(ce_cb *s, int bus, int baud);

/* ---- TX queue ---- */
/* queue a frame on a bus; 0 (and the drop counter) if the bus index is bad or its queue is
   full: CanTxMessage::submit() "without waiting for space". */
int ce_cb_tx(ce_cb *s, int bus, int cat, const ce_can_frame *f);
/* the next frame to send on the bus, 0 if none; copied into *out */
int ce_cb_pop(ce_cb *s, int bus, ce_cb_frame *out);
/* what the controller said about the frame it was handed (recordCanTransmitResult) */
void ce_cb_tx_result(ce_cb *s, int bus, int ok);
/* discard a bus's queue (CanTxMessage::stopBus) */
void ce_cb_flush(ce_cb *s, int bus);

/* ---- cycle ---- */
/* the CanInterval bits of cycle number n (CanCycle::computeFlags) */
unsigned ce_cb_cycle_flags(p_u32 n);
/* CanInterval for a requested period in ms (roundTxPeriodToCycle) */
unsigned ce_cb_round_interval(unsigned period_ms);
/* Advance the 200 Hz cycle clock to now_ms. Returns the interval flags of the cycle that
   is due (nonzero), or 0 if none is. At most one cycle per call: a long pause is skipped,
   not made up with a burst (as CanWrite::ThreadTask). The counter restarts after the 1 s
   interval (resetCanWriteCycle() sets it to 0). */
unsigned ce_cb_cycle(ce_cb *s, const struct ce_cfg *c, p_u32 now_ms);
void ce_cb_cycle_reset(ce_cb *s);

/* ---- listeners ---- */
/* register; 0 if the table is full. The same (decode, user) pair twice is one listener. */
int  ce_cb_listen(ce_cb *s, const ce_cb_listener *l);
void ce_cb_unlisten(ce_cb *s, void *user);
/* dispatch a received frame to every listener that accepts it (processCanRxMessage ->
   serviceCanSubscribers). */
void ce_cb_rx(ce_cb *s, const struct ce_cfg *c, int bus, const ce_can_frame *f, p_u32 now_ms);
/* The request walk of CanWrite::PeriodicTask: when the last window has passed, call each
   listener's request() in table order; a listener with a delay stops the walk and the
   next call resumes after it once the delay has passed. Call it every cycle. */
void ce_cb_requests(ce_cb *s, p_u32 now_ms);

P_END_DECLS

#endif /* CE_CBUS_H */
