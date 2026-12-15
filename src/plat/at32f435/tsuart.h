/* tsuart.h - TunerStudio over a hardware UART on the AT32F435: none yet, as on the F7 and H7
 * (src/plat/stm32f7/tsuart.h): rusEFI builds its serial TunerStudio ports only on the F4
 * (config/boards/proteus/board.mk: "serial ports only on F4"), so the AT32 platform has the calls the
 * shared main.c makes (src/plat/stm32f4/tsuart.h describes them) and no channel. A board that asks
 * for one is refused here: the AT32 USART and its DMAMUX request mapping are not written (rusEFI's at_start_f435 and m74_9 name no TunerStudio UART either). Platform code. */
#ifndef TSUART_H
#define TSUART_H

#include <stdint.h>
#include <stddef.h>
#include "ce_tsch.h"

#if defined(BOARD_TS_UART1) || defined(BOARD_TS_UART2)
#error "the AT32F435 platform has no TunerStudio UART yet (rusEFI builds its serial ports only on the F4): remove BOARD_TS_UART1/2"
#endif
#define TS_UARTS 0

int  tsuart_init(const ce_ts_hooks *h, const ce_tsch_cfg *cfg);   /* 0: no channel */
void tsuart_log(void (*log)(void *ctx, const char *line));
int  tsuart_service(uint32_t ms);
int  tsuart_bt_request(ce_bt_module type, uint32_t baud, const char *name, const char *pincode);
int  tsuart_bt_active(void);

#endif /* TSUART_H */
