/* board.h - the stim firmware on an STM32F407 Discovery (STM32F4DISCOVERY, ST UM1472):
 * 8 MHz crystal, USB micro-B connector on OTG_FS (PA11/PA12), user LEDs on PD12-PD15.
 * Other F4 boards: change the crystal and the pins here. clock.c reads BOARD_HSE_HZ. */
#ifndef BOARD_H
#define BOARD_H

#define BOARD_NAME   "stm32f4-discovery-stim"
#define BOARD_HSE_HZ 8000000u

/* the trigger outputs, 3.3 V push-pull (P1/P2 headers; free on the Discovery) */
#define STIM_CRANK_PORT GPIOE
#define STIM_CRANK_BIT  7u      /* PE7 */
#define STIM_CAM_PORT   GPIOE
#define STIM_CAM_BIT    8u      /* PE8 */
/* LEDs: green PD12 = playing, red PD14 = no crystal (USB and timing need it) */
#define STIM_LED_RUN_PORT GPIOD
#define STIM_LED_RUN_BIT  12u
#define STIM_LED_ERR_PORT GPIOD
#define STIM_LED_ERR_BIT  14u

#endif
