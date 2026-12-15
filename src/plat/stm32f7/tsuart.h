/* tsuart.h - TunerStudio over a hardware UART on the STM32F7: none. rusEFI builds its serial
 * TunerStudio ports only on the F4 (config/boards/proteus/board.mk: "serial ports only on F4";
 * no F7 board of rusEFI's sets TS_PRIMARY_UxART_PORT), so the F7 platform has the calls the
 * shared main.c makes (src/plat/stm32f4/tsuart.h describes them) and no channel. A board that
 * asks for one is refused here: the F7's USART (ISR/ICR/RDR/TDR registers) and DMA request
 * mapping are not written. Platform code. */
#ifndef TSUART_H
#define TSUART_H

#include <stdint.h>
#include <stddef.h>
#include "ce_tsch.h"

#if defined(BOARD_TS_UART1) || defined(BOARD_TS_UART2)
#error "the STM32F7 platform has no TunerStudio UART (as rusEFI's F7 builds): remove BOARD_TS_UART1/2"
#endif
#define TS_UARTS 0

int  tsuart_init(const ce_ts_hooks *h, const ce_tsch_cfg *cfg);   /* 0: no channel */
void tsuart_log(void (*log)(void *ctx, const char *line));
int  tsuart_service(uint32_t ms);
int  tsuart_bt_request(ce_bt_module type, uint32_t baud, const char *name, const char *pincode);
int  tsuart_bt_active(void);

#endif /* TSUART_H */
