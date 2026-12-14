/* usb.h - USB CDC-ACM (virtual serial port) on the STM32 OTG_FS core (F4 and H7), polled.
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

#endif
