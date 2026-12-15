/* ce_canio.c - the CAN stack as the platform runs it. See ce_canio.h.
 * Glue between the bus layer (ce_cbus), the wideband and broadcast (ce_can), OBD-II (ce_obd2), CAN VSS (ce_canvss) and
 * the OBD-II consumers (ce_cansens); rusEFI's equivalents are initCan(), canRead() / CanWrite::PeriodicTask() and
 * initCanVssSupport() / initCanSensors() (controllers/can/can_hw.cpp, can.cpp, can_vss.cpp, init_can_sensors.cpp, at
 * 4185dc5, (C) rusEFI contributors, GPL v3). */
#include "ce_canio.h"
#include "ce_cfg.h"
#include "ce_fmath.h"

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
    for (i = 0; i < CE_CB_BUSES; i++) {
        io->baud_applied[i] = 0;
        io->listen_applied[i] = -1;
    }
    for (i = 0; i < CE_OBD_NDTC; i++)
        io->obd_in.dtc[i] = 0;
    ce_obd2_in_from_engine(&io->obd_in, e);
    (void)ce_obd2_attach(&io->obd, &io->cb, &io->obd_in);
    ce_cdash_init(&io->dash);
    io->dash_err = 0;
    ce_rcan_init(&io->rcan);
    ce_aem_egt_init(&io->egt);
    ce_imu_init(&io->imu);
    ce_iobox_init(&io->iobox);
    io->iobox_id = 0;
    io->cecu.user_control = 0;
    io->cecu.get_value = 0;
    io->cecu.user = 0;
    io->cecu.image_kind = 0;
    io->cecu.image_size = 0;
    ce_slcan_init(&io->slcan, nbuses);
    io->sl_buf = 0;
    io->sl_size = io->sl_head = io->sl_n = 0;
    io->sl_drop = 0;
    io->sl_last_ms = 0;
}

void ce_canio_ecu_ops(ce_canio *io, void (*user_control)(void *, unsigned, unsigned), float (*get_value)(void *, p_u32), void *user)
{
    io->cecu.user_control = user_control;
    io->cecu.get_value = get_value;
    io->cecu.user = user;
}

/* ---- the SLCAN session ---- */

static void sl_put(ce_canio *io, const char *s, size_t n)
{
    size_t i, at;

    if (io->sl_buf == 0 || n == 0)
        return;
    if (io->sl_n + n > io->sl_size) {          /* a whole line or none */
        io->sl_drop++;
        return;
    }
    at = io->sl_head + io->sl_n;
    for (i = 0; i < n; i++, at++)
        io->sl_buf[at % io->sl_size] = (unsigned char)s[i];
    io->sl_n += n;
}

void ce_canio_slcan_start(ce_canio *io, unsigned char *ring, size_t size, p_u32 now_ms)
{
    ce_slcan_init(&io->slcan, io->cb.nbuses);
    io->sl_buf = ring;
    io->sl_size = size;
    io->sl_head = io->sl_n = 0;
    io->sl_last_ms = now_ms;
}

void ce_canio_slcan_stop(ce_canio *io)
{
    io->sl_buf = 0;
    io->sl_size = io->sl_head = io->sl_n = 0;
    ce_slcan_init(&io->slcan, io->cb.nbuses);
}

int ce_canio_slcan_active(const ce_canio *io)
{
    return io->sl_buf != 0;
}

int ce_canio_slcan_put(ce_canio *io, const ce_engine *e, int ch, p_u32 now_ms)
{
    char resp[CE_SLCAN_RESP];
    ce_slcan_tx tx;
    int n, was_open;

    if (io->sl_buf == 0)
        return 0;
    io->sl_last_ms = now_ms;
    was_open = io->slcan.terminal_open;
    n = ce_slcan_putc(&io->slcan, e->cfg, ch, resp, &tx);
    if (n > 0)
        sl_put(io, resp, (size_t)n);
    if (tx.pending)
        (void)ce_cb_tx(&io->cb, tx.bus, CE_CB_CAT_SNIFFER, &tx.f);
    return !(was_open && !io->slcan.terminal_open);
}

size_t ce_canio_slcan_read(ce_canio *io, unsigned char *buf, size_t max)
{
    size_t n = io->sl_n < max ? io->sl_n : max, i;

    for (i = 0; i < n; i++)
        buf[i] = io->sl_buf[(io->sl_head + i) % io->sl_size];
    if (n) {
        io->sl_head = (io->sl_head + n) % io->sl_size;
        io->sl_n -= n;
    }
    return n;
}

/* a frame on a bus into the trace (CanSniffer::handle_can_message) */
static void sl_frame(ce_canio *io, int bus, const ce_can_frame *f, p_u32 now_ms)
{
    char line[CE_SLCAN_FRAME_BUF];
    int n = ce_slcan_frame(&io->slcan, bus, f, 0, now_ms * 1000u, line);

    if (n > 0)
        sl_put(io, line, (size_t)n);
}

p_u32 ce_canio_baud(const ce_canio *io, int bus)
{
    return bus >= 0 && bus < CE_CB_BUSES ? ce_cb_bps(io->cb.baud[bus]) : 0u;
}

int ce_canio_listen_only(const ce_engine *e, int bus)
{
    return ce_cb_listen_mode(e->cfg, bus);
}

void ce_canio_release(ce_canio *io)
{
    int i;

    if (io->obds_on) {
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
    ce_rcan_release(&io->rcan);
    ce_aem_egt_release(&io->egt);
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

        int lo = ce_cb_listen_mode(c, bus) ? 1 : 0;

        if (bps != io->baud_applied[bus] || lo != io->listen_applied[bus])
            changed = 1;                                /* the controller restarts on a new rate or listen mode */
        io->baud_applied[bus] = bps;
        io->listen_applied[bus] = lo;
    }

    /* take everything off the registry and the listener table, then put back what the tune asks for */
    ce_canio_release(io);
    io->reg = reg;

    /* initCanVssSupport() */
    if (ce_canvss_init(&io->vss, c)) {
        if (ce_canvss_listen(&io->cb, &io->vss)) {
            if (reg != NULL)
                (void)ce_canvss_register(&io->vss, reg);
            io->vss_on = 1;
        }
    }
    /* the I/O box follows msIoBox0_id (config() forces a reconnect, so only a change of the id) */
    if ((int)c->msIoBox0_id != io->iobox_id) {
        io->iobox_id = (int)c->msIoBox0_id;
        if (ce_iobox_config(&io->iobox, c, io->now_ms) != 0)
            ce_iobox_init(&io->iobox);                  /* off */
    }
    /* initCanSensors(): the OBD-II sensors, when the ECU is a BCM or TCM */
    if (CE_B(c, consumeObdSensors)) {
        (void)ce_cansens_register_obd_set(&io->cb, reg, io->obds);
        io->obds_on = 1;                                /* even if one was refused: the others listen and must come off again */
    }
    /* initLambda(), initEgt(): the CAN widebands and the EGT kit */
    (void)ce_rcan_configure(&io->rcan, c, reg);
    (void)ce_aem_egt_configure(&io->egt, c, reg);
    return changed;
}

/* the wideband frames; 1 if the first entry took one. It is the engine's CAN lambda (lambda_src), in lambda x1000. */
static int wbo_rx(ce_canio *io, ce_engine *e, int bus, const ce_can_frame *f, p_u32 now_ms)
{
    ce_rcan *H = &io->rcan;
    const ce_rcan_wbo *w = &H->wbo[0];
    p_u32 warnings = H->warnings;
    int errors = H->errors;
    unsigned r;

    H->heater_control = (p_u8)ce_can_heater(e);
    r = ce_rcan_rx(H, e->cfg, bus, f, now_ms * 1000u);
    if (r == 0u)
        return 0;
    if (r & CE_RCAN_SAMPLE) {
        e->wbo_valid = w->afr_valid && !w->is_fault;
        e->wbo_lam = (p_s32)ce_udiv_round((p_u64)w->raw, (p_u64)10u);       /* x10000 -> x1000 */
        e->wbo_temp = (p_s32)w->st.temp_c;
        e->wbo_ms = e->ms;
        e->wbo_seen = 1;
    }
    if (r & CE_RCAN_DIAG)
        e->wbo_status = w->state_code;
    if (H->warnings != warnings)                        /* wbo::describeStatus's warning() */
        (void)ce_dtc_warning(&e->dtc, (p_u16)H->last_warning, "Wideband fault", P_FALSE, (p_u64)now_ms * 1000u, 0);
    if (H->errors != errors)                            /* cefi: a warning, where rusEFI's firmwareError stops the engine */
        (void)ce_dtc_warning(&e->dtc, CE_OBD_OBD_WB_FW_Mismatch, H->last_error, P_FALSE, (p_u64)now_ms * 1000u, 0);
    return (r & (CE_RCAN_SAMPLE | CE_RCAN_DIAG)) != 0u;
}

int ce_canio_rx(ce_canio *io, ce_engine *e, int bus, const ce_can_frame *f, p_u32 now_ms)
{
    const ce_cfg *cfg = e->cfg;

    io->now_ms = now_ms;
    ce_cb_rx(&io->cb, e->cfg, bus, f, now_ms);
    if (CE_B(e->cfg, canReadEnabled))
        (void)ce_cecu_dispatch(&io->cb, &io->cecu, f);      /* processCanEcuControl: the answer goes out on bus 0 */
    if (io->sl_buf != 0 && ce_slcan_wants(&io->slcan, e->cfg, bus, 0))
        sl_frame(io, bus, f, now_ms);
    if (!CE_B(cfg, canReadEnabled))
        return 0;
    /* the devices: the AEM X-series EGT kit, the IMU, the MS I/O box, and the widebands */
    if (CE_B(cfg, enableAemXSeriesEgt))
        (void)ce_aem_egt_rx(&io->egt, f, now_ms);
    if (!CE_B(cfg, useSpiImu))
        (void)ce_imu_rx(&io->imu, (int)cfg->imuType, f);
    if (io->iobox_id != 0 && ce_iobox_accept(&io->iobox, f)) {
        ce_can_frame out[CE_IOBOX_MAXOUT];
        int k, n = ce_iobox_rx(&io->iobox, f, now_ms, out, CE_IOBOX_MAXOUT);

        for (k = 0; k < n; k++)
            (void)ce_cb_tx(&io->cb, CE_IOBOX_BUS, CE_CB_CAT_IOBOX, &out[k]);
    }
    return wbo_rx(io, e, bus, f, now_ms);
}

int ce_canio_tx(ce_canio *io, int bus, int cat, const ce_can_frame *f)
{
    return ce_cb_tx(&io->cb, bus, cat, f);
}

void ce_canio_flush(ce_canio *io, ce_engine *e, p_u32 now_ms, ce_canio_send_fn send, void *ctx)
{
    ce_cb_frame q;
    int bus;

    for (bus = 0; bus < (int)io->cb.nbuses; bus++) {
        while (ce_cb_pop(&io->cb, bus, &q)) {
            int ok = send(ctx, bus, &q.f);

            ce_cb_tx_result(&io->cb, bus, ok);
            if (ok && io->sl_buf != 0 && ce_slcan_wants(&io->slcan, e->cfg, bus, 1))
                sl_frame(io, bus, &q.f, now_ms);       /* msg == MSG_OK && listenOurs */
        }
    }
}

void ce_canio_service(ce_canio *io, ce_engine *e, p_u32 now_ms, ce_canio_send_fn send, void *ctx)
{
    ce_can_frame out[16];
    int n, i;
    unsigned fl;

    io->now_ms = now_ms;
    if (io->sl_buf != 0 && ce_time_since(now_ms, io->sl_last_ms) >= 100u)
        ce_slcan_idle(&io->slcan);                      /* readLine's 100 ms timeout: a partial line is dropped */
    ce_obd2_in_from_engine(&io->obd_in, e);
    ce_obd2_service(&io->obd, now_ms);
    /* the periodic frames: the wideband's ECU status and the broadcast, on the first bus (rusEFI: the verbose broadcast
       and the wideband go out on the bus canBroadcastUseChannel / the wideband bus select) */
    n = ce_can_tx(&io->can, e, now_ms, out, 16);
    {
        int wbus = CE_B(e->cfg, widebandOnSecondBus) ? 1 : 0;       /* getWidebandBus() */

        for (i = 0; i < n; i++)
            (void)ce_cb_tx(&io->cb, out[i].ext && out[i].id == CE_CAN_WBO_ECU ? wbus : 0,
                           out[i].ext && out[i].id == CE_CAN_WBO_ECU ? CE_CB_CAT_WBO : CE_CB_CAT_VERBOSE, &out[i]);
    }
    io->rcan.heater_control = (p_u8)ce_can_heater(e);
    ce_rcan_time(&io->rcan, e->cfg, now_ms * 1000u);
    if (io->iobox_id != 0) {
        ce_can_frame iob[CE_IOBOX_MAXOUT];

        n = ce_iobox_tick(&io->iobox, now_ms, iob, CE_IOBOX_MAXOUT);
        for (i = 0; i < n; i++)
            (void)ce_cb_tx(&io->cb, CE_IOBOX_BUS, CE_CB_CAT_IOBOX, &iob[i]);
    }
    fl = ce_cb_cycle(&io->cb, e->cfg, now_ms);
    if (fl) {
        ce_cb_requests(&io->cb, now_ms);
        if (e->cfg->canNbcType != CE_NBC_NONE) {
            ce_cdash_in din;
            ce_cdash_out dout[CE_CDASH_MAXOUT];

            ce_cdash_load(&din, e);
            n = ce_cdash_update(&io->dash, e->cfg, &din, fl, dout, CE_CDASH_MAXOUT);
            io->dash_err = n < 0;
            for (i = 0; i < n; i++)
                (void)ce_cb_tx(&io->cb, dout[i].bus, dout[i].cat, &dout[i].f);
        }
    }
    ce_canio_flush(io, e, now_ms, send, ctx);
}
