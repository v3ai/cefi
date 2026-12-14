/* tsuart.h - (C) rusEFI contributors, GPL v3: adapted from rusEFI console/connector_uart_dma.cpp
 * and console/binary/tunerstudio_io_serial_ports.cpp at 4185dc5. TunerStudio over a hardware UART (STM32F4): USART/UART with circular DMA
 * receive and DMA transmit, one or two channels (rusEFI's primary and secondary TS UART,
 * console/binary/tunerstudio_io_serial_ports.cpp, console/connector_uart_dma.cpp).
 * Platform code. A board enables them in board.h:
 *
 *   BOARD_TS_UART1  { usart, TX pin, RX pin }    primary: fixed pins, uartConsoleSerialSpeed
 *                    (rusEFI TS_PRIMARY_UxART_PORT, EFI_CONSOLE_TX/RX_BRAIN_PIN)
 *   BOARD_TS_UART2  { usart, TX pin, RX pin }    secondary / Bluetooth: tunerStudioSerialSpeed,
 *                    the pins named here are the default of binarySerialTx/RxPin
 *                    (rusEFI TS_SECONDARY_UxART_PORT); the tune's pins win when set;
 *                    they must carry that USART's alternate function (AF7 on USART1-3,
 *                    AF8 on UART4/5 and USART6), which is not checked
 *
 * `usart` is 1..6 (4 and 5 are the UARTs). Peripherals and DMA streams used (RM0090 table 42
 * and 43): USART1 DMA2 S2/S7, USART2 DMA1 S5/S6, USART3 DMA1 S1/S3, UART4 DMA1 S2/S4,
 * UART5 DMA1 S0/S7, USART6 DMA2 S2/S6 (all channel 4, USART6 channel 5). DMA2 S0 is
 * ADC1 and S1 the knock ADC3, so those are never used here.
 */
#ifndef TSUART_H
#define TSUART_H

#include <stdint.h>
#include <stddef.h>
#include "ce_tsch.h"

/* the TunerStudio UARTs the board has */
#if defined(BOARD_TS_UART1) && defined(BOARD_TS_UART2)
#define TS_UARTS 2
#elif defined(BOARD_TS_UART1) || defined(BOARD_TS_UART2)
#define TS_UARTS 1
#else
#define TS_UARTS 0
#endif

/* ce_tsch_cfg_defaults with the board's BOARD_TS_UART2 pins as the secondary pins (a board
   without BOARD_TS_UART2 has no secondary channel; tx_pin 0 also means none) */
void tsuart_cfg_defaults(ce_tsch_cfg *c);
/* start the channels the board has: hooks as the USB channel's, settings from the tune
   (or ce_tsch_cfg_defaults). Returns the number of channels started. */
int  tsuart_init(const ce_ts_hooks *h, const ce_tsch_cfg *cfg);
/* where the Bluetooth setup's progress lines go (none: dropped); before tsuart_init */
void tsuart_log(void (*log)(void *ctx, const char *line));
/* step every channel; returns 1 if any moved bytes (comm LED). Call from the main loop. */
int  tsuart_service(uint32_t ms);
/* Bluetooth module setup on the secondary channel, or on the primary when the board has
   no secondary (rusEFI getBluetoothChannel); CE_TSCH_BT_NONE when neither runs */
int  tsuart_bt_request(ce_bt_module type, uint32_t baud, const char *name, const char *pincode);
int  tsuart_bt_active(void);

#endif /* TSUART_H */
