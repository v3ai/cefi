/* ce_h7.h - the arithmetic of the STM32H7 platform that is not register access, so it
 * can be tested on the host (universal C): PLL dividers for a crystal, the FDCAN bit
 * timing, and the FDCAN message-RAM element format. Used by src/plat/stm32h7. New code;
 * the formulas are from ST RM0433 (RCC PLLs, FDCAN NBTP and message RAM elements), the
 * element layout checked against the stm32_fdcan.h / hal_can_lld.c of the ChibiOS that
 * rusEFI builds the H7 with (firmware/ChibiOS/os/hal/ports/STM32/LLD/FDCANv2). */
#ifndef CE_H7_H
#define CE_H7_H

#include "ce_can.h"

P_BEGIN_DECLS

/* A PLL setting for an input of in_mhz (whole MHz) and a VCO of vco_mhz: the input divider
   M (1..63) giving a reference of 2..16 MHz, the one nearest 5 MHz (a reference of 1..2
   MHz only if none in 2..16 exists), and the multiplier N (4..512) with N * in / M == vco
   exactly. 1 and *m, *n set, or 0 if no pair does (an odd crystal such as 7 MHz that does
   not divide the VCO). */
int ce_h7_pll_fit(p_u32 in_mhz, p_u32 vco_mhz, p_u32 *m, p_u32 *n);

/* the PLLxRGE code for a reference of in_mhz / m MHz: 0 for 1..2 MHz, 1 for 2..4, 2 for
   4..8, 3 for 8..16 */
p_u32 ce_h7_pll_rge(p_u32 in_mhz, p_u32 m);

/* the PLLxVCOSEL bit for a VCO of vco_mhz: 1 (medium range, 150..420 MHz) up to 420, else
   0 (wide, 192..836 MHz), as ChibiOS's hal_lld_type1.h picks it */
p_u32 ce_h7_pll_vcosel(p_u32 vco_mhz);

/* The FDCAN NBTP register value for a bit rate. At the 80 MHz clock cefi uses, rusEFI's own
   words for 33.3k, 50k, 83.3k, 100k, 125k, 250k, 500k, 666k and 1M (within 0.5 %), with
   the jump width limited to the phase buffer 2. Otherwise a search: a whole number of 8..25 time quanta per
   bit from the kernel clock, the one whose sample point is closest to 87.5 %, the
   synchronisation jump width as large as the phase buffer 2 allows up to 4. 1 and *nbtp
   set, 0 if the rate cannot be made from the clock. */
int ce_h7_fdcan_nbtp(p_u32 kernel_hz, p_u32 bitrate, p_u32 *nbtp);

/* The four-word message RAM element of a classic (8-byte, no FD) frame: the transmit
   buffer element (T0 id and XTD, T1 DLC, T2/T3 data) and the receive FIFO element
   (R0 id and XTD, R1 DLC, R2/R3 data). A standard identifier sits in bits 28:18. */
void ce_h7_fdcan_pack(const ce_can_frame *f, p_u32 w[4]);
void ce_h7_fdcan_unpack(const p_u32 w[4], ce_can_frame *f);

P_END_DECLS

#endif
