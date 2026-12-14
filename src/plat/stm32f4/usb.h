/* usb.h - USB CDC-ACM (virtual serial port) on the STM32F4 OTG_FS core, polled.
 * Platform code. */
#ifndef USB_H
#define USB_H

#include <stdint.h>
#include <stddef.h>

void   usb_init(void);
void   usb_poll(void);                 /* call often from the main loop */
int    usb_configured(void);
size_t usb_rx_peek(const uint8_t **p); /* received bytes not yet dropped */
void   usb_rx_drop(size_t n);
/* 1 = queued, 0 = busy (try later). The bytes are not copied: p must stay unchanged until
   usb_tx_idle() (the last packet is in the FIFO) or the link drops (usb_configured() 0). */
int    usb_tx(const uint8_t *p, size_t n);
int    usb_tx_idle(void);              /* nothing of the last usb_tx is left to read */

#ifndef USB_NO_MSC
/* The mass storage interface (ce_msc): two logical units, 0 and 1. usb_msc_attach gives a
   unit its medium (nblocks 0: no medium; wr 0: read only); the callbacks are ce_fat's block
   callbacks and are called from usb_poll. */
#include "ce_fat.h"
void   usb_msc_attach(int lun, ce_blk_rd rd, ce_blk_wr wr, void *ctx, uint32_t nblocks);
/* 1 when no card request of this unit is still running: after usb_msc_attach(lun, 0, 0, 0, 0)
   (or a Bulk-Only Reset) the card may only be used by anyone else once this answers 1 */
int    usb_msc_lun_quiet(int lun);
void   usb_msc_describe(int lun, const char *product, const char *serial);
#endif

#endif
