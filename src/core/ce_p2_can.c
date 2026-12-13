/* ce_p2_can.c - tune page 2, area "can": defaults, checks, output channels.
 * Defaults (can, tune revision 17): setDefaultEngineConfiguration (both buses 500 kbps, listen modes off, canWriteEnabled and
 * canReadEnabled on, canVssNbcType BMW E46, canVssScaling 1.0, canInputBCM, enableCanVss and consumeObdSensors off). The channels
 * are the bus layer's counters (canReadCounter, canWriteOk, canWriteNotOk in rusEFI), published from the ce_canio the platform
 * points the engine at; zero without one. (C) rusEFI contributors, GPL v3. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_canio.h"

void ce_p2_can_defaults(ce_cfg *c)
{
    c->canBaudRate = CE_CB_B500K;
    c->can2BaudRate = CE_CB_B500K;
    c->can3BaudRate = CE_CB_B500K;
    c->canVssNbcType = CE_VSS_BMW_E46;
    c->canVssScaling = 10000;                      /* 1.0 */
    CE_SETB(c, canReadEnabled, 1);
    CE_SETB(c, canWriteEnabled, 1);
    /* the sniffer: setDefaultCanSettings (engine_configuration.cpp:345) lists our own frames on every bus, canSnifferIncludeBus is true */
    CE_SETB(c, canSniffer1_listenOurs, 1);
    CE_SETB(c, canSniffer2_listenOurs, 1);
    CE_SETB(c, canSniffer3_listenOurs, 1);
    CE_SETB(c, canSnifferIncludeBus, 1);
}

const char *ce_p2_can_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

static void p16(unsigned char *b, int off, p_u32 v)
{
    b[off] = (unsigned char)(v & 0xFFu);
    b[off + 1] = (unsigned char)((v >> 8) & 0xFFu);
}

void ce_p2_can_och(const ce_engine *e, unsigned char *b)
{
    const ce_canio *io = e->canio;
    p_u32 rd = 0, ok = 0, bad = 0, drop = 0;
    int i;

    if (io == 0)
        return;
    for (i = 0; i < CE_CB_BUSES; i++) {
        rd += io->cb.rx[i];
        ok += io->cb.tx_ok[i];
        bad += io->cb.tx_err[i];
        drop += io->cb.drops[i];
    }
    p16(b, 608, rd > 64000u ? 64000u : rd);        /* rusEFI's channels stop at 64000 */
    p16(b, 610, ok > 64000u ? 64000u : ok);
    p16(b, 612, bad > 64000u ? 64000u : bad);
    p16(b, 614, drop > 65535u ? 65535u : drop);
}
