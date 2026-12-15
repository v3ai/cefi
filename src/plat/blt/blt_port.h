/* blt_port.h - what the generic bootloader loop (blt_loop.c) needs from an MCU. One
 * implementation per MCU in src/plat/blt/<mcu>/blt_mcu.c; the flash functions in
 * src/plat/blt/<mcu>/flash.c. Platform code (C99). The STM32F4 bootloader (main.c in this
 * directory) predates it and keeps its own copy of the loop. */
#ifndef BLT_PORT_H
#define BLT_PORT_H

#include <stdint.h>
#include "ce_bltflash.h"
#include "ce_can.h"

/* the MCU's name for the station id ("cefi.<board>" is built from BOARD_NAME) */
extern const char blt_mcu_name[];

/* reset cause as ce_blt.h's CE_BLT_RST_*; the flags stay set for the application, which reads and clears them */
int      blt_mcu_reset_cause(void);
/* clear the flags: called once the bootloader stays, so that the next reset reads only its own cause */
void     blt_mcu_reset_flags_clear(void);
/* a free running microsecond counter (32 bit, wraps) */
void     blt_mcu_timer_start(void);
uint32_t blt_mcu_us(void);
/* a watchdog that is already running when the bootloader starts is set to its longest
   period and serviced from the loop and from the flash code (CopServiceHook()) */
void     blt_mcu_wdg_longest(void);
void     blt_mcu_wdg_feed(void);
/* LED idx 0..3 (run, comm, warning, error) */
void     blt_mcu_led(unsigned idx, int on);
/* 1 if USB can be used (the 48 MHz clock is accurate); hse: what hw_clock_init returned */
int      blt_mcu_usb_ok(int hse);
/* the flash of this device: size read from the device, geometry from ce_bltg_init */
int      blt_mcu_geometry(ce_bltgeom *g);
void     blt_mcu_flash_ops(ce_bltf_ops *o);
/* ce_bltf_ops.jump: set the chip back to its reset state, VTOR = vtor, MSP = sp, branch to pc */
void     blt_mcu_jump(void *ctx, p_u32 vtor, p_u32 sp, p_u32 pc);
/* polled CAN at 500 kbit/s accepting every frame (BOARD_CAN); init returns 0 on failure */
int      blt_mcu_can_init(void);
int      blt_mcu_can_rx(ce_can_frame *f);
void     blt_mcu_can_tx(const ce_can_frame *f);

#endif
