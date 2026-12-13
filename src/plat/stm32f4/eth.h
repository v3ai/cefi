/* eth.h - the STM32F4x7/F4x9 Ethernet MAC (RMII, LAN8742-class PHY) as the frame source
 * of the core's TCP/IP stack (ce_net), polled. Platform code. */
#ifndef ETH_H
#define ETH_H

#include <stddef.h>
#include <stdint.h>

/* clocks, RMII pins, MAC and DMA rings; mac = the station address */
int    eth_init(const unsigned char mac[6]);   /* 0, or -1 if the MAC does not reset (link stays down) */
/* the PHY link state machine (link up/down, speed and duplex); call every millisecond */
void   eth_poll(void);
int    eth_link(void);
/* the ce_net_io callbacks */
size_t eth_rx(void *ctx, unsigned char *buf, size_t max);
int    eth_tx(void *ctx, const unsigned char *frame, size_t n);

#endif
