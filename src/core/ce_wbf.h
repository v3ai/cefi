/* ce_wbf.h - flash the on-board wideband controller (an STM32F103) through its ROM
 * bootloader, over the UART between the two chips (universal C).
 *
 * The board wires the main MCU to the F103's BOOT0 and NRST, and to its USART1.
 * Sequence: BOOT0 high + reset (the F103 starts its system-memory bootloader),
 * 0x7F to set the baud rate, global erase (0x43, or extended 0x44), the image in
 * 256-byte Write Memory (0x31) blocks from 0x08000000, all of it read back (0x11)
 * and compared, then BOOT0 low and reset
 * into the new firmware. The UART must be 8 data bits, EVEN parity, 1 stop bit
 * (115200 baud is fine); that is the bootloader's framing.
 *
 * The platform calls ce_wbf_poll() every millisecond with the received byte (or -1),
 * sends w->out[0 .. w->outn) and clears outn, and drives the pins to w->boot0 /
 * w->nrst. The image is the wideband firmware binary (rusEFI's wideband project,
 * built for this board); it is not part of cefi.
 */
#ifndef CE_WBF_H
#define CE_WBF_H

#include "ce_math.h"

P_BEGIN_DECLS

#define CE_WBF_IDLE     0
#define CE_WBF_BUSY     1
#define CE_WBF_DONE     2
#define CE_WBF_ENOSYNC -1     /* the bootloader never answered */
#define CE_WBF_ENACK   -2     /* it refused a command (read protection?) */
#define CE_WBF_ETIME   -3     /* no answer in the middle of the job */
#define CE_WBF_EIMAGE  -4     /* no image, or too large */
#define CE_WBF_EVERIFY -5     /* read back different from the image */

#define CE_WBF_BASE 0x08000000UL

typedef struct ce_wbf {
    const unsigned char *img;
    p_u32 len, pos;
    int step, result, tries, waiting, extended;
    p_u32 deadline, wait_until;
    int boot0, nrst;               /* pin levels to drive */
    unsigned char out[260];
    int outn;
    int percent;               /* written, then verified: 0-100 each */
    int verifying;
    p_u32 rd_n, rd_got;
} ce_wbf;

void ce_wbf_init(ce_wbf *w);
/* begin; the result goes to w->result (CE_WBF_BUSY while running) */
void ce_wbf_start(ce_wbf *w, const unsigned char *img, p_u32 len, p_u32 ms);
/* rx: a received byte, or -1. Call once per received byte, and at least once a
   millisecond with -1 (the timeouts). */
void ce_wbf_poll(ce_wbf *w, int rx, p_u32 ms);

P_END_DECLS

#endif /* CE_WBF_H */
