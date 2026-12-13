/* ce_canio.c - the CAN stack as the platform runs it. See ce_canio.h.
 * Glue between the bus layer (ce_cbus), the wideband and broadcast (ce_can), OBD-II (ce_obd2), CAN VSS (ce_canvss) and
 * the OBD-II consumers (ce_cansens); rusEFI's equivalents are initCan(), canRead() / CanWrite::PeriodicTask() and
 * initCanVssSupport() / initCanSensors() (controllers/can/can_hw.cpp, can.cpp, can_vss.cpp, init_can_sensors.cpp, at
 * 4185dc5, (C) rusEFI contributors, GPL v3). */
#include "ce_canio.h"
#include "ce_cfg.h"

void ce_canio_init(ce_canio *io, ce_engine *e, int nbuses, const char *cal_id)
{
    int i;

    ce_cb_init(&io->cb, nbuses);
    ce_can_init(&io->can);
    ce_obd2_init(&io->obd, e->cfg, cal_id);
    ce_canvss_init(&io->vss, e->cfg);
    ce_cansens_init_obd_set(io->obds);
    io->obds_on = 0;
    io->vss_on = 0;
    io->reg = NULL;
    io->now_ms = 0;
    for (i = 0; i < CE_CB_BUSES; i++)
        io->baud_applied[i] = 0;
    for (i = 0; i < CE_OBD_NDTC; i++)
        io->obd_in.dtc[i] = 0;
    ce_obd2_in_from_engine(&io->obd_in, e);
    (void)ce_obd2_attach(&io->obd, &io->cb, &io->obd_in);
}

p_u32 ce_canio_baud(const ce_canio *io, int bus)
{
    return bus >= 0 && bus < CE_CB_BUSES ? ce_cb_bps(io->cb.baud[bus]) : 0u;
}

int ce_canio_listen_only(const ce_engine *e, int bus)
{
    return ce_cb_listen_mode(e->cfg, bus);
}

/* What the OEM speed and the OBD sensors do with the registry and the bus layer follows the tune's restart fields:
   rebuilt here, on every call (it is cheap: a handful of table entries). */
int ce_canio_configure(ce_canio *io, ce_engine *e, ce_sreg *reg)
{
    const ce_cfg *c = e->cfg;
    int bus, changed = 0;

    ce_cb_configure(&io->cb, c);
    for (bus = 0; bus < (int)io->cb.nbuses; bus++) {
        p_u32 bps = ce_cb_bps(io->cb.baud[bus]);

        if (bps != io->baud_applied[bus])
            changed = 1;
        io->baud_applied[bus] = bps;
    }

    /* take everything off the registry and the listener table, then put back what the tune asks for */
    if (io->obds_on) {
        int i;

        for (i = 0; i < 4; i++) {
            ce_cb_unlisten(&io->cb, &io->obds[i]);
            ce_cansens_unregister(&io->obds[i]);
        }
        io->obds_on = 0;
    }
    if (io->vss_on) {
        ce_cb_unlisten(&io->cb, &io->vss);
        ce_canvss_unregister(&io->vss);
        io->vss_on = 0;
    }
    io->reg = reg;

    /* initCanVssSupport() */
    if (ce_canvss_init(&io->vss, c)) {
        if (ce_canvss_listen(&io->cb, &io->vss)) {
            if (reg != NULL)
                (void)ce_canvss_register(&io->vss, reg);
            io->vss_on = 1;
        }
    }
    /* initCanSensors(): the OBD-II sensors, when the ECU is a BCM or TCM */
    if (CE_B(c, consumeObdSensors))
        io->obds_on = ce_cansens_register_obd_set(&io->cb, reg, io->obds);
    return changed;
}

int ce_canio_rx(ce_canio *io, ce_engine *e, int bus, const ce_can_frame *f, p_u32 now_ms)
{
    io->now_ms = now_ms;
    ce_cb_rx(&io->cb, e->cfg, bus, f, now_ms);
    return ce_can_rx(&io->can, e, f);
}

int ce_canio_tx(ce_canio *io, int bus, int cat, const ce_can_frame *f)
{
    return ce_cb_tx(&io->cb, bus, cat, f);
}

void ce_canio_service(ce_canio *io, ce_engine *e, p_u32 now_ms, ce_canio_send_fn send, void *ctx)
{
    ce_can_frame out[16];
    ce_cb_frame q;
    int n, i, bus;

    io->now_ms = now_ms;
    ce_obd2_in_from_engine(&io->obd_in, e);
    ce_obd2_service(&io->obd, now_ms);
    /* the periodic frames: the wideband's ECU status and the broadcast, on the first bus (rusEFI: the verbose broadcast
       and the wideband go out on the bus canBroadcastUseChannel / the wideband bus select) */
    n = ce_can_tx(&io->can, e, now_ms, out, 16);
    for (i = 0; i < n; i++)
        (void)ce_cb_tx(&io->cb, 0, out[i].ext && out[i].id == CE_CAN_WBO_ECU ? CE_CB_CAT_WBO : CE_CB_CAT_VERBOSE, &out[i]);
    if (ce_cb_cycle(&io->cb, e->cfg, now_ms))
        ce_cb_requests(&io->cb, now_ms);
    for (bus = 0; bus < (int)io->cb.nbuses; bus++) {
        while (ce_cb_pop(&io->cb, bus, &q)) {
            ce_cb_tx_result(&io->cb, bus, send(ctx, bus, &q.f));
        }
    }
}
