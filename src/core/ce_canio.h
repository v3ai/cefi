/* ce_canio.h - the CAN stack as the platform runs it (universal C): the bus layer (ce_cbus), the wideband and
 * broadcast (ce_can), OBD-II (ce_obd2), the CAN vehicle speed (ce_canvss) and the OBD-II sensors the ECU
 * consumes (ce_cansens), on the tune. The platform owns the controllers: it calls ce_canio_rx for every frame it
 * receives and ce_canio_service every loop, which hands the frames due to its `send` function.
 *
 * Two more users of the bus: the ECU control packets on the bench id range (ce_cecu_dispatch, from the receive path) and the
 * SLCAN sniffer (ce_slcan) over a byte stream the platform owns (USB): ce_canio_slcan_start gives it its output buffer, the platform
 * feeds the characters to ce_canio_slcan_put and drains ce_canio_slcan_read. The sniffer lists the frames received on the buses the
 * tune's canSniffer<n>_read selects, and the frames the ECU sent where canSniffer<n>_listenOurs says (after the controller took them).
 *
 * The dashes (ce_cdash), the CAN widebands and the AEM X-series EGT kit (ce_rcan.h), the CAN IMU and the MS I/O box (ce_cdev.h) run on
 * the same bus layer: the dash frames go out at the 200 Hz cycle, the receivers see every frame. The wideband bus is
 * widebandOnSecondBus (rusEFI's getWidebandBus()): the wideband controller's status frame and the widebands use it.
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
#include "ce_slcan.h"
#include "ce_cecu.h"
#include "ce_cdash.h"
#include "ce_cdev.h"
#include "ce_rcan.h"

P_BEGIN_DECLS

/* hands one frame to controller `bus`; returns 1 if it was accepted for sending (recordCanTransmitResult) */
typedef int (*ce_canio_send_fn)(void *ctx, int bus, const ce_can_frame *f);

typedef struct ce_canio {
    ce_cb cb;                   /* the bus layer */
    ce_can can;                 /* the wideband's ECU status and the broadcast */
    ce_obd_in obd_in;           /* the values the OBD-II answers are made of, refreshed every loop */
    ce_obd2 obd;
    ce_canvss vss;
    ce_cansens obds[4];         /* the OBD-II sensors of consumeObdSensors: Rpm, Clt, Iat, Tps1 */
    int obds_on, vss_on;        /* on the bus layer's listener table (and in the registry) */
    ce_sreg *reg;               /* the sensor registry the consumers publish to (NULL: none) */
    p_u32 baud_applied[CE_CB_BUSES];   /* bit rates the controllers were last asked for (bps) */
    int listen_applied[CE_CB_BUSES];   /* listen-only modes they were last started with (-1: not yet) */
    p_u32 now_ms;
    ce_cdash dash;              /* the dash protocols' counters (canNbcType) */
    int dash_err;               /* the last ce_cdash_update refused: an unsupported dash, or Haltech off 1 Mbit/s (rusEFI: a fatal error) */
    ce_rcan rcan;               /* the widebands canWbo[0] and canWbo[1] (enableAemXSeries: they are Lambda1 and Lambda2) */
    ce_aem_egt egt;             /* the AEM EGT gauge kit (enableAemXSeriesEgt: EGT1 .. EGT6) */
    ce_imu imu;                 /* the CAN IMU (imuType, not useSpiImu) */
    ce_iobox iobox;             /* the MS I/O box (msIoBox0_id) */
    int iobox_id;               /* the id the box was configured with */
    ce_cecu_ops cecu;           /* the ECU control packets' callbacks (ce_canio_ecu_ops) */
    ce_slcan slcan;             /* the sniffer's session */
    unsigned char *sl_buf;      /* the sniffer's output ring (the platform's buffer, NULL: no session) */
    size_t sl_size, sl_head, sl_n;
    p_u32 sl_drop;              /* trace lines that did not fit the ring */
    p_u32 sl_last_ms;           /* the last character of the host (ce_slcan_idle after 100 ms) */
} ce_canio;

/* `nbuses` controllers; cal_id: the calibration id of OBD mode 09 (NUL terminated, up to 16 characters, kept) */
void ce_canio_init(ce_canio *io, ce_engine *e, int nbuses, const char *cal_id);
/* apply the tune: bit rates, the OBD listener, CAN VSS and the OBD sensors (registering them with `reg`, the registry
   of the sensor layer; NULL: not published). Returns 1 if a controller's bit rate changed (the platform restarts it:
   ce_canio_baud gives the new rate). */
int  ce_canio_configure(ce_canio *io, ce_engine *e, ce_sreg *reg);
/* take every sensor fed from the bus off the registry and off the listener table: before the sensor library restarts (it may take a
   type back: an input that was a CAN sensor), ce_canio_configure puts them back. ce_p2_sens_configure calls it. */
void ce_canio_release(ce_canio *io);
/* the bit rate of a bus in bits per second, and its listen-only mode */
p_u32 ce_canio_baud(const ce_canio *io, int bus);
int   ce_canio_listen_only(const ce_engine *e, int bus);
/* a received frame: the bus layer's listeners (OBD-II, CAN VSS, OBD sensors) and the widebands. Returns 1 if the
   first wideband took it (a lambda sample or a diagnostic frame). */
int  ce_canio_rx(ce_canio *io, ce_engine *e, int bus, const ce_can_frame *f, p_u32 now_ms);
/* every loop: the periodic traffic into the bus layer's queues, the OBD-II multi-frame answers and requests, then the
   queued frames to `send`. */
void ce_canio_service(ce_canio *io, ce_engine *e, p_u32 now_ms, ce_canio_send_fn send, void *ctx);
/* the queued frames to `send`, without the periodic traffic (the bus is up but the tune's can_on is off: the
   bootloader's CONNECT, TunerStudio over CAN, the wideband update) */
void ce_canio_flush(ce_canio *io, ce_engine *e, p_u32 now_ms, ce_canio_send_fn send, void *ctx);
/* queue a frame for the bus (a Lua script's, a bench command's): 0 if the bus is bad or its queue is full */
int  ce_canio_tx(ce_canio *io, int bus, int cat, const ce_can_frame *f);

/* the callbacks of the ECU control packets (ce_cecu.h): user control runs a bench / TS command, get_value answers a calibration
   request by hash (0: none, the rusEFI build without a field lookup sends no answer); image_kind / image_size describe the stored
   ini for ECU_IMAGE_INFO (0: none) */
void ce_canio_ecu_ops(ce_canio *io, void (*user_control)(void *, unsigned, unsigned), float (*get_value)(void *, p_u32), void *user);

/* the SLCAN session: start with the output ring (size bytes, kept until stop), feed the host's characters, read the answers and
   the trace. ce_canio_slcan_put returns 0 once the host closed the terminal ('C'): the platform ends the session. */
void   ce_canio_slcan_start(ce_canio *io, unsigned char *ring, size_t size, p_u32 now_ms);
void   ce_canio_slcan_stop(ce_canio *io);
int    ce_canio_slcan_active(const ce_canio *io);
int    ce_canio_slcan_put(ce_canio *io, const ce_engine *e, int ch, p_u32 now_ms);
size_t ce_canio_slcan_read(ce_canio *io, unsigned char *buf, size_t max);

P_END_DECLS

#endif /* CE_CANIO_H */
