/* winc.h - the STM32F4 side of the ATWINC1500 WiFi module: SPI1/2/3 in mode 0, the chip
 * select, reset and interrupt pins, as the ce_winc_spi / ce_winc_hw callbacks of the core's
 * driver (ce_winc). Platform code, polled; the interrupt line is read as a pin (the module
 * pulls it low) instead of rusEFI's EXTI interrupt (hw_layer/atwinc1500/wifi_bsp.cpp).
 *
 * A board that has the module defines in board.h (rusEFI: getWifiSpiDevice, getWifiCsPin,
 * getWifiResetPin, getWifiIsrPin in the board's board_configuration.cpp):
 *   BOARD_WIFI_SPI 1, 2 or 3, PIN_WIFI_SCK, PIN_WIFI_MISO, PIN_WIFI_MOSI (all with the SPI's
 *   alternate function of the F4: AF5, AF6 on SPI3), PIN_WIFI_CS, PIN_WIFI_RESET,
 *   PIN_WIFI_IRQ.
 * The SPI must not be the one of the SD card.
 */
#ifndef WINC_H
#define WINC_H

#include <stddef.h>
#include <stdint.h>

void winc_pins(void);                                   /* clocks, pins, SPI, reset held low */
void winc_select(void *ctx, int on);
void winc_xfer(void *ctx, const unsigned char *tx, unsigned char *rx, size_t n);
void winc_reset(void *ctx, int level);
int  winc_irq(void *ctx);                               /* 1: the module signals a message */

#endif
