/* ce_p2_sys.c - tune page 2, area "system": defaults, checks, output channels. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_err.h"
#include "ce_tsch.h"

void ce_p2_sys_defaults(ce_cfg *c)
{
    c->benchTestOnTime = 400;              /* 4 ms in steps of 0.01 */
    c->benchTestOffTime = 5000;            /* 500 ms in steps of 0.1 */
    c->benchTestCount = 3;
    {
        ce_tsch_cfg ts;                    /* rusEFI: 115200, 38400, C10 / C11 */

        ce_tsch_cfg_defaults(&ts);
        c->uartConsoleSerialSpeed = ts.console_speed;
        c->tunerStudioSerialSpeed = ts.ts_speed;
        c->binarySerialTxPin = ts.tx_pin;
        c->binarySerialRxPin = ts.rx_pin;
    }
    c->tune2_layout = CE_CFG2_LAYOUT;
    c->tune2_rev = CE_TUNE_REV;
    c->warningPeriod = 10;                 /* rusEFI: default_base_engine.cpp */
}

const char *ce_p2_sys_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

static void put16(unsigned char *b, int off, p_u32 v)
{
    b[off] = (unsigned char)(v & 0xFFu);
    b[off + 1] = (unsigned char)((v >> 8) & 0xFFu);
}

/* the warning store: the engine's slow tick fills e->dtc_* (ce_dtc_channels) */
void ce_p2_sys_och(const ce_engine *e, unsigned char *b)
{
    int i;

    put16(b, 1136, (p_u32)(e->dtc_count > 65535 ? 65535 : e->dtc_count));
    put16(b, 1138, e->dtc_last);
    for (i = 0; i < 8; i++)
        put16(b, 1140 + 2 * i, e->dtc_recent[i]);
    if (e->err != 0) {
        b[1156] = (unsigned char)((e->err->has_critical ? CE_ERRF_CRITICAL : 0u) |
                                  (ce_err_last_was_crash(e->err) ? CE_ERRF_CRASHED : 0u));
        b[1157] = (unsigned char)e->err->reset_cause;
        put16(b, 1158, e->err->boot_count > 65535u ? 65535u : e->err->boot_count);
    }
}
