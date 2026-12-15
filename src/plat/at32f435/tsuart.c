/* tsuart.c - see tsuart.h: the AT32F435 has no TunerStudio UART yet, these are the calls the shared
 * main.c makes, doing nothing. Platform code (C99). */
#include "board_cfg.h"
#include "tsuart.h"

int tsuart_init(const ce_ts_hooks *h, const ce_tsch_cfg *cfg) { (void)h; (void)cfg; return 0; }
void tsuart_log(void (*log)(void *ctx, const char *line)) { (void)log; }
int tsuart_service(uint32_t ms) { (void)ms; return 0; }
int tsuart_bt_request(ce_bt_module type, uint32_t baud, const char *name, const char *pincode)
{
    (void)type; (void)baud; (void)name; (void)pincode;
    return CE_TSCH_BT_NONE;
}
int tsuart_bt_active(void) { return 0; }
