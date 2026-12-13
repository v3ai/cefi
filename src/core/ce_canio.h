/* ce_canio.h - the CAN stack as the platform runs it (universal C): the bus layer (ce_cbus), the wideband and
 * broadcast (ce_can), OBD-II (ce_obd2), the CAN vehicle speed (ce_canvss) and the OBD-II sensors the ECU
 * consumes (ce_cansens), on the tune. The platform owns the controllers: it calls ce_canio_rx for every frame it
 * receives and ce_canio_service every loop, which hands the frames due to its `send` function.
 *
 * Settings are the tune's (ce_p2_can.h) and are read in place: canWriteEnabled and canReadEnabled live, the bit
 * rates, listen modes, the OEM vehicle speed and the OBD sensors when ce_canio_configure runs (every restart and
 * whenever the checked tune changes). Threading: loop only (ce_cbus.h).
 */
#ifndef CE_CANIO_H
#define CE_CANIO_H

#include "ce_can.h"
#include "ce_cbus.h"
#include "ce_obd2.h"
#include "ce_canvss.h"
#include "ce_cansens.h"

P_BEGIN_DECLS

/* hands one frame to controller `bus`; returns 1 if it was accepted for sending (recordCanTransmitResult) */
typedef int (*ce_canio_send_fn)(void *ctx, int bus, const ce_can_frame *f);

typedef struct ce_canio {
    ce_cb cb;                   /* the bus layer */
    ce_can can;                 /* the wideband and the broadcast */
    ce_obd_in obd_in;           /* the values the OBD-II answers are made of, refreshed every loop */
    ce_obd2 obd;
    ce_canvss vss;
    ce_cansens obds[4];         /* the OBD-II sensors of consumeObdSensors: Rpm, Clt, Iat, Tps1 */
    int obds_on, vss_on;        /* registered with the bus layer and the registry */
    ce_sreg *reg;               /* the sensor registry the consumers publish to (NULL: none) */
    p_u32 baud_applied[CE_CB_BUSES];   /* bit rates the controllers were last asked for (bps) */
    p_u32 now_ms;
} ce_canio;

/* `nbuses` controllers; cal_id: the calibration id of OBD mode 09 (NUL terminated, up to 16 characters, kept) */
void ce_canio_init(ce_canio *io, ce_engine *e, int nbuses, const char *cal_id);
/* apply the tune: bit rates, the OBD listener, CAN VSS and the OBD sensors (registering them with `reg`, the registry
   of the sensor layer; NULL: not published). Returns 1 if a controller's bit rate changed (the platform restarts it:
   ce_canio_baud gives the new rate). */
int  ce_canio_configure(ce_canio *io, ce_engine *e, ce_sreg *reg);
/* the bit rate of a bus in bits per second, and its listen-only mode */
p_u32 ce_canio_baud(const ce_canio *io, int bus);
int   ce_canio_listen_only(const ce_engine *e, int bus);
/* a received frame: the bus layer's listeners (OBD-II, CAN VSS, OBD sensors) and the wideband. Returns 1 if the
   wideband took it. */
int  ce_canio_rx(ce_canio *io, ce_engine *e, int bus, const ce_can_frame *f, p_u32 now_ms);
/* every loop: the periodic traffic into the bus layer's queues, the OBD-II multi-frame answers and requests, then the
   queued frames to `send`. */
void ce_canio_service(ce_canio *io, ce_engine *e, p_u32 now_ms, ce_canio_send_fn send, void *ctx);
/* queue a frame for the bus (a Lua script's, a bench command's): 0 if the bus is bad or its queue is full */
int  ce_canio_tx(ce_canio *io, int bus, int cat, const ce_can_frame *f);

P_END_DECLS

#endif /* CE_CANIO_H */
