/* test_canio.c - the CAN stack the platform runs (ce_canio): the bus layer, OBD-II, CAN VSS and the OBD sensors, the dashes, the
 * AEM wideband and EGT receivers, the IMU, the MS I/O box, the ECU control packets and the SLCAN session, on the tune. The libraries'
 * own numbers are in test_can.c, test_slcan.c, test_cdash.c and test_cdev.c; this checks the wiring: what is gated by which tune
 * field, which bus a frame goes out on, what the channels show. */
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_canio.h"
#include "ce_p2_can.h"
#include "ce_p2_candash.h"
#include "ce_fmath.h"
#include "p_util.h"

static ce_cfg cfg;
static ce_engine eng;
static ce_canio io;
static ce_sreg reg;

/* what was sent: id, bus */
#define NSENT 128
static struct { p_u32 id; int bus, ext; } sent[NSENT];
static int nsent;
static int send_ok = 1;

static int send_fn(void *ctx, int bus, const ce_can_frame *f)
{
    (void)ctx;
    if (nsent < NSENT) {
        sent[nsent].id = f->id;
        sent[nsent].bus = bus;
        sent[nsent].ext = f->ext;
        nsent++;
    }
    return send_ok;
}

static int count_id(p_u32 id)
{
    int i, n = 0;

    for (i = 0; i < nsent; i++)
        if (sent[i].id == id)
            n++;
    return n;
}

static int bus_of(p_u32 id)
{
    int i;

    for (i = 0; i < nsent; i++)
        if (sent[i].id == id)
            return sent[i].bus;
    return -1;
}

static void setup(void)
{
    ce_cfg_defaults(&cfg);
    cfg.can_on = 0;                                /* the factory tune broadcasts on can_base (0x200: the I/O box's id too) */
    cfg.can_bcast = 0;
    ce_engine_init(&eng, &cfg);
    eng.canio = &io;
    memset(&reg, 0, sizeof(reg));
    ce_sreg_init(&reg);
    ce_canio_init(&io, &eng, 2, "CEFI-TEST");
    nsent = 0;
    send_ok = 1;
}

/* run the service every ms from t0 to t1 */
static void run(p_u32 t0, p_u32 t1)
{
    p_u32 t;

    for (t = t0; t < t1; t++)
        ce_canio_service(&io, &eng, t, send_fn, 0);
}

static void frame(ce_can_frame *f, p_u32 id, int ext, int len, const unsigned char *d)
{
    int i;

    f->id = id;
    f->ext = ext;
    f->len = len;
    for (i = 0; i < 8; i++)
        f->d[i] = d ? d[i] : 0;
}

static void test_gates(void)
{
    ce_can_frame f;

    setup();
    cfg.can_on = 1;
    cfg.can_bcast = 1;
    ce_canio_configure(&io, &eng, &reg);
    run(0, 200);
    CHECK(count_id((p_u32)cfg.can_base) > 0);              /* the broadcast goes out */
    EQ(bus_of((p_u32)cfg.can_base), 0);
    CHECK(io.cb.tx_ok[0] > 0);
    /* canWriteEnabled off: nothing periodic */
    setup();
    cfg.can_on = 1;
    cfg.can_bcast = 1;
    CE_SETB(&cfg, canWriteEnabled, 0);
    ce_canio_configure(&io, &eng, &reg);
    run(0, 200);
    EQ(nsent, 0);
    /* canReadEnabled off: a request is not answered */
    setup();
    CE_SETB(&cfg, canReadEnabled, 0);
    ce_canio_configure(&io, &eng, &reg);
    frame(&f, 0x7DF, 0, 8, 0);
    f.d[0] = 2;
    f.d[1] = 1;
    f.d[2] = 0x0C;
    (void)ce_canio_rx(&io, &eng, 0, &f, 10);
    run(11, 20);
    EQ(count_id(0x7E8), 0);
    CE_SETB(&cfg, canReadEnabled, 1);
    (void)ce_canio_rx(&io, &eng, 0, &f, 30);
    run(31, 40);
    EQ(count_id(0x7E8), 1);
    /* a frame the controller refused is a write error, not a write */
    setup();
    cfg.can_on = 1;
    cfg.can_bcast = 1;
    ce_canio_configure(&io, &eng, &reg);
    send_ok = 0;
    run(0, 60);
    EQ(io.cb.tx_ok[0], 0);
    CHECK(io.cb.tx_err[0] > 0);
}

static void test_obd_sensors(void)
{
    ce_can_frame f;
    static const unsigned char rpm[8] = { 4, 0x41, 0x0C, 0x27, 0x10, 0, 0, 0 };
    ce_sres r;
    ce_sens other;

    setup();
    CE_SETB(&cfg, consumeObdSensors, 1);
    ce_canio_configure(&io, &eng, &reg);
    CHECK(io.obds_on);
    /* the requests: newest first, the throttle, then intake air, coolant and rpm, 300 ms apart */
    run(0, 1400);
    EQ(count_id(0x7DF), 4 + 1);
    /* an answer is the registry's Rpm */
    frame(&f, 0x7E8, 0, 8, rpm);
    ce_sreg_time(&reg, 2000u * 1000u);
    (void)ce_canio_rx(&io, &eng, 0, &f, 2000);
    ce_sreg_time(&reg, 2001u * 1000u);
    r = ce_sensor_get(&reg, CE_ST_Rpm);
    EQ(r.ok, 1);
    EQ(ce_f2i_round(r.v), 2500);
    /* off again: gone from the registry, and a second source of the type is fine */
    CE_SETB(&cfg, consumeObdSensors, 0);
    ce_canio_configure(&io, &eng, &reg);
    CHECK(!io.obds_on);
    ce_sens_init_stored(&other, CE_ST_Rpm, 0);
    EQ(ce_sens_register(&reg, &other), 1);
    /* on with another source of Rpm already there: rusEFI's duplicate registration */
    CE_SETB(&cfg, consumeObdSensors, 1);
    ce_canio_configure(&io, &eng, &reg);
    CHECK(reg.errors > 0);
}

static void test_vss(void)
{
    ce_can_frame f;
    ce_sres r;

    setup();
    CE_SETB(&cfg, enableCanVss, 1);
    cfg.canVssNbcType = CE_VSS_BMW_E90;
    cfg.canVssScaling = 11000;                    /* 1.1 */
    ce_canio_configure(&io, &eng, &reg);
    CHECK(io.vss_on);
    frame(&f, 0x1A0, 0, 8, 0);
    f.d[0] = 0xF4;
    f.d[1] = 0x01;                                /* 50.0 km/h */
    ce_sreg_time(&reg, 100u * 1000u);
    (void)ce_canio_rx(&io, &eng, 1, &f, 100);     /* from either bus */
    r = ce_sensor_get(&reg, CE_ST_VehicleSpeed);
    EQ(r.ok, 1);
    EQ(ce_f2i_round(r.v * 10.0f), 550);
    ce_sreg_time(&reg, 700u * 1000u);             /* 500 ms timeout */
    r = ce_sensor_get(&reg, CE_ST_VehicleSpeed);
    EQ(r.ok, 0);
}

static void test_dash_and_wideband(void)
{
    ce_can_frame f;
    static const unsigned char aem[8] = { 0x2F, 0x00, 0, 0, 0, 0, 0x82, 0 };   /* lambda 1.2032 */

    setup();
    cfg.canNbcType = CE_NBC_BMW_E46;
    ce_canio_configure(&io, &eng, &reg);
    eng.rpm = 3000;
    run(0, 50);
    CHECK(count_id(0x316) > 0);                   /* BMW E46: 0x316 every 10 ms */
    EQ(bus_of(0x316), 0);
    /* the AiM frames go out on canBroadcastUseChannel */
    setup();
    cfg.canNbcType = CE_NBC_AIM;
    cfg.canBroadcastUseChannel = 1;
    ce_canio_configure(&io, &eng, &reg);
    run(0, 50);
    CHECK(count_id(0x5F0) > 0);
    EQ(bus_of(0x5F0), 1);
    /* Haltech off 1 Mbit/s: refused (rusEFI: a fatal error) */
    setup();
    cfg.canNbcType = CE_NBC_HALTECH;
    ce_canio_configure(&io, &eng, &reg);
    run(0, 20);
    EQ(io.dash_err, 1);
    EQ(count_id(0x360), 0);
    cfg.canBaudRate = CE_CB_B1M;
    run(20, 60);
    EQ(io.dash_err, 0);
    CHECK(count_id(0x360) > 0);

    /* the AEM X-series wideband as the first entry: the engine's CAN lambda; only from the wideband bus */
    setup();
    cfg.canWbo1_type = CE_WBO_AEM;
    cfg.canWbo1_aemId = 0;
    ce_canio_configure(&io, &eng, &reg);
    frame(&f, 0x180, 1, 8, aem);
    (void)ce_canio_rx(&io, &eng, 1, &f, 10);      /* CAN2: not the wideband bus */
    EQ(eng.wbo_seen, 0);
    (void)ce_canio_rx(&io, &eng, 0, &f, 11);
    EQ(eng.wbo_seen, 1);
    EQ(eng.wbo_lam, 1203);
    CHECK(io.rcan.wbo[0].st.is_valid);
    CE_SETB(&cfg, widebandOnSecondBus, 1);
    eng.wbo_seen = 0;
    (void)ce_canio_rx(&io, &eng, 0, &f, 12);
    EQ(eng.wbo_seen, 0);
    (void)ce_canio_rx(&io, &eng, 1, &f, 13);
    EQ(eng.wbo_seen, 1);
    {   /* the wideband controller's ECU status goes out on the same bus */
        cfg.lambda_src = CE_LAM_CAN;
        cfg.can_on = 1;
        nsent = 0;
        run(100, 400);
        CHECK(count_id(0x0EF50000UL) > 0);
        EQ(bus_of(0x0EF50000UL), 1);
    }
    /* canWbo1 on the analog sensor: the CAN wideband frames are ignored */
    setup();
    cfg.canWbo1_type = CE_WBO_DISABLED;
    ce_canio_configure(&io, &eng, &reg);
    frame(&f, 0x190, 0, 8, 0);
    f.d[0] = 0xA0;
    f.d[1] = 1;
    EQ(ce_canio_rx(&io, &eng, 0, &f, 10), 0);
}

/* the rusEFI wideband: canWbo1_reId picks the ids (0x190 + 2 * id), from the wideband bus, with canReadEnabled */
static void test_re_wideband(void)
{
    ce_can_frame f;
    static const unsigned char w[8] = { 0xA0, 0x01, 0x04, 0x29, 0x0C, 0x03, 0, 0 };

    setup();
    CE_SETB(&cfg, canReadEnabled, 1);
    cfg.canWbo1_type = CE_WBO_RUSEFI;
    cfg.canWbo1_reId = 1;
    ce_canio_configure(&io, &eng, &reg);
    frame(&f, 0x190, 0, 8, w);
    EQ(ce_canio_rx(&io, &eng, 0, &f, 10), 0);          /* ID1's id: not this sensor */
    EQ(eng.wbo_seen, 0);
    frame(&f, 0x192, 0, 8, w);
    EQ(ce_canio_rx(&io, &eng, 1, &f, 11), 0);          /* not the wideband bus */
    EQ(eng.wbo_seen, 0);
    EQ(ce_canio_rx(&io, &eng, 0, &f, 12), 1);
    EQ(eng.wbo_seen, 1);
    EQ(eng.wbo_lam, 1050);
    f.len = 6;                                         /* rusEFI takes only a DLC 8 frame */
    eng.wbo_seen = 0;
    EQ(ce_canio_rx(&io, &eng, 0, &f, 12), 0);
    EQ(eng.wbo_seen, 0);
    f.len = 8;
    cfg.canWbo1_reId = 8;                              /* ID9: 0x190 + 2 * 8 */
    eng.wbo_seen = 0;
    EQ(ce_canio_rx(&io, &eng, 0, &f, 13), 0);
    frame(&f, 0x1A0, 0, 8, w);
    EQ(ce_canio_rx(&io, &eng, 0, &f, 14), 1);
    CE_SETB(&cfg, canReadEnabled, 0);
    eng.wbo_seen = 0;
    EQ(ce_canio_rx(&io, &eng, 0, &f, 15), 0);          /* reading off */
    EQ(eng.wbo_seen, 0);
    /* a new listen mode restarts the controller (configure reports a change), the same mode does not */
    EQ(ce_canio_configure(&io, &eng, &reg), 0);
    CE_SETB(&cfg, can1ListenMode, 1);
    EQ(ce_canio_configure(&io, &eng, &reg), 1);
    EQ(ce_canio_configure(&io, &eng, &reg), 0);
}

static void test_devices_and_channels(void)
{
    ce_can_frame f;
    unsigned char b[1536];
    static const unsigned char egt[8] = { 0x03, 0xE8, 0, 0, 0, 0, 0, 0 };           /* 1000 deg C */
    static const unsigned char imu[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };

    setup();
    CE_SETB(&cfg, enableAemXSeriesEgt, 1);
    cfg.msIoBox0_id = 1;
    ce_canio_configure(&io, &eng, &reg);
    frame(&f, 0x000A0305UL, 1, 8, egt);
    (void)ce_canio_rx(&io, &eng, 0, &f, 10);
    memset(b, 0, sizeof(b));
    ce_p2_candash_och(&eng, b);
    EQ(ce_rd16le(b + 682), 4000);                 /* 1000 deg C in 0.25 (PACK_MULT_EGTEMPERATURE 4) */
    /* the I/O box pings (DLC 1: rusEFI sends sizeof(the empty packet)) */
    nsent = 0;
    run(11, 40);
    CHECK(count_id(0x200) > 0);
    EQ(io.iobox.state, CE_IOBOX_WAIT_WHOAMI);
    (void)imu;
    /* off: the engine's state */
    cfg.msIoBox0_id = 0;
    ce_canio_configure(&io, &eng, &reg);
    nsent = 0;
    run(41, 120);
    EQ(count_id(0x200), 0);
    /* the bus counters */
    memset(b, 0, sizeof(b));
    ce_p2_can_och(&eng, b);
    CHECK(ce_rd16le(b + 610) > 0);                /* canWriteOk */
    EQ(ce_rd16le(b + 612), 0);                    /* canWriteNotOk */
    eng.canio = 0;
    memset(b, 0xAA, sizeof(b));
    ce_p2_can_och(&eng, b);
    EQ(b[610], 0xAA);                             /* no CAN stack: the channels are left alone */
}

static void ecu_user(void *user, unsigned sub, unsigned idx)
{
    (void)user;
    t_mix_u32(sub * 256u + idx);
    *(unsigned *)user = sub * 256u + idx;
}

static void test_ecu_and_slcan(void)
{
    ce_can_frame f;
    unsigned seen = 0;
    int i;
    unsigned char buf[256];
    size_t n;

    setup();
    ce_canio_configure(&io, &eng, &reg);
    ce_canio_ecu_ops(&io, ecu_user, 0, &seen);
    frame(&f, 0x77000CUL, 1, 8, 0);
    f.d[0] = 0x66;
    f.d[2] = 1;                                   /* subsystem 1, index 7 */
    f.d[4] = 7;
    (void)ce_canio_rx(&io, &eng, 0, &f, 10);
    EQ(seen, 0x0107u);                            /* the user control went to the callback */
    seen = 0;
    CE_SETB(&cfg, canReadEnabled, 0);
    (void)ce_canio_rx(&io, &eng, 0, &f, 11);
    EQ(seen, 0);                                  /* read off: no control either */
    CE_SETB(&cfg, canReadEnabled, 1);

    /* the SLCAN session */
    setup();
    ce_canio_configure(&io, &eng, &reg);
    EQ(ce_canio_slcan_active(&io), 0);
    ce_canio_slcan_start(&io, buf, sizeof(buf), 0);
    EQ(ce_canio_slcan_active(&io), 1);
    CE_SETB(&cfg, canSniffer1_read, 1);
    frame(&f, 0x123, 0, 2, 0);
    f.d[0] = 0xAB;
    f.d[1] = 0xCD;
    (void)ce_canio_rx(&io, &eng, 0, &f, 5);
    n = ce_canio_slcan_read(&io, buf, 3);         /* the terminal is closed: no trace */
    EQ(n, 0);
    for (i = 0; "S6\rO\r"[i]; i++)
        EQ(ce_canio_slcan_put(&io, &eng, "S6\rO\r"[i], 6), 1);
    n = ce_canio_slcan_read(&io, buf, sizeof(buf));
    EQ(n, 2);                                     /* two CRs: the answers of S and O */
    (void)ce_canio_rx(&io, &eng, 0, &f, 7);
    n = ce_canio_slcan_read(&io, buf, sizeof(buf));
    CHECK(n >= 8);
    EQ(buf[0], 't');
    CE_SETB(&cfg, canSniffer1_read, 0);
    (void)ce_canio_rx(&io, &eng, 0, &f, 8);
    EQ(ce_canio_slcan_read(&io, buf, sizeof(buf)), 0);   /* read is per bus */
    /* a transmit command is queued on the bus (category sniffer) and listenOurs shows it once the controller took it */
    cfg.canSnifferTxBus = 1;
    {
        static const char *cmd = "t1232AABB\r";

        for (i = 0; cmd[i]; i++)
            (void)ce_canio_slcan_put(&io, &eng, cmd[i], 9);
    }
    (void)ce_canio_slcan_read(&io, buf, sizeof(buf));
    nsent = 0;
    run(10, 20);
    EQ(count_id(0x123), 1);
    n = ce_canio_slcan_read(&io, buf, sizeof(buf));
    CHECK(n >= 8);                                /* listenOurs is on by default: the frame is in the trace */
    /* the host closes the terminal: the session ends for the platform */
    EQ(ce_canio_slcan_put(&io, &eng, 'C', 30), 1);
    EQ(ce_canio_slcan_put(&io, &eng, '\r', 30), 0);
    ce_canio_slcan_stop(&io);
    EQ(ce_canio_slcan_active(&io), 0);
}

void test_canio(void)
{
    test_gates();
    test_obd_sensors();
    test_vss();
    test_dash_and_wideband();
    test_re_wideband();
    test_devices_and_channels();
    test_ecu_and_slcan();
}
