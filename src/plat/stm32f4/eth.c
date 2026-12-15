/* eth.c - STM32F4 Ethernet MAC with RMII and an LAN8742 PHY (RM0090 chapter 33), polled:
 * descriptor rings in chain mode, no interrupts, nothing waits. Replaces ChibiOS's
 * hal_mac_lld (STM32 MAC driver) and lwipthread's PHY handling that rusEFI uses on the
 * boards with Ethernet (nucleo_f429, nucleo_f767; the F7's MAC is the same IP, with the
 * descriptors in non-cached RAM there). Platform code (C99).
 *
 * NOT TRIED ON HARDWARE: written from the reference manual and the Nucleo-144 schematic
 * (RMII: PA1 REF_CLK, PA2 MDIO, PA7 CRS_DV, PC1 MDC, PC4 RXD0, PC5 RXD1, PG11 TX_EN,
 * PG13 TXD0, PB13 TXD1; PHY address 0). Built only when a board defines BOARD_ETH.
 */
#include <string.h>
#include "stm32f4.h"
#include "eth.h"

#define ETH_BASE   0x40028000u
#define ETH_R(o)   REG(ETH_BASE + (o))
#define MACCR      ETH_R(0x0000u)
#define MACFFR     ETH_R(0x0004u)
#define MACMIIAR   ETH_R(0x0010u)
#define MACMIIDR   ETH_R(0x0014u)
#define MACA0HR    ETH_R(0x0040u)
#define MACA0LR    ETH_R(0x0044u)
#define DMABMR     ETH_R(0x1000u)
#define DMATPDR    ETH_R(0x1004u)
#define DMARPDR    ETH_R(0x1008u)
#define DMARDLAR   ETH_R(0x100Cu)
#define DMATDLAR   ETH_R(0x1010u)
#define DMASR      ETH_R(0x1014u)
#define DMAOMR     ETH_R(0x1018u)

#define SYSCFG_PMC REG(0x40013804u)

#ifndef ETH_PHY_ADDR
#define ETH_PHY_ADDR 0u
#endif

#define NRX 4u
#define NTX 2u
#define BUFSZ 1536u

typedef struct {
    volatile uint32_t d0, d1, d2, d3;
} desc;

static desc rxd[NRX], txd[NTX];
static uint8_t rxb[NRX][BUFSZ] __attribute__((aligned(4)));
static uint8_t txb[NTX][BUFSZ] __attribute__((aligned(4)));
static unsigned rx_i, tx_i;
static int link_up, phy_state;
static uint32_t phy_t;

static void pin_rmii(uint32_t port, unsigned bit)
{
    GPIO_MODER(port) = (GPIO_MODER(port) & ~(3u << (2u * bit))) | (2u << (2u * bit));
    GPIO_OSPEEDR(port) |= 3u << (2u * bit);
    if (bit < 8u)
        GPIO_AFRL(port) = (GPIO_AFRL(port) & ~(0xFu << (4u * bit))) | (11u << (4u * bit));
    else
        GPIO_AFRH(port) = (GPIO_AFRH(port) & ~(0xFu << (4u * (bit - 8u)))) | (11u << (4u * (bit - 8u)));
}

/* one MDIO access: start it, the caller polls MIIB; returns 1 when the bus is free */
static int mdio_idle(void)
{
    return (MACMIIAR & 1u) == 0u;
}

static void mdio_start(unsigned reg, int write, uint32_t value)
{
    if (write)
        MACMIIDR = value;
    /* CR 0b100: HCLK / 102 (150 to 168 MHz); PA, MR, MIIW, MIIB */
    MACMIIAR = (4u << 2) | (ETH_PHY_ADDR << 11) | (reg << 6) | (write ? 2u : 0u) | 1u;
}

static int eth_dead;               /* the MAC did not come out of reset: no link, ever */

int eth_init(const unsigned char mac[6])
{
    unsigned i;
    uint32_t t;

    RCC_AHB1ENR |= (1u << 0) | (1u << 1) | (1u << 2) | (1u << 6);      /* GPIOA B C G */
    RCC_APB2ENR |= 1u << 14;                                           /* SYSCFG */
    (void)RCC_APB2ENR;
    /* RM0090: MII_RMII_SEL is written while the MAC is in reset and before its clocks run,
       so: hold the MAC in reset, select RMII, release it, only then clock it */
    RCC_AHB1RSTR |= 1u << 25;
    SYSCFG_PMC |= 1u << 23;
    (void)SYSCFG_PMC;
    RCC_AHB1RSTR &= ~(1u << 25);
    RCC_AHB1ENR |= (1u << 25) | (1u << 26) | (1u << 27);               /* ETH MAC, TX, RX */
    (void)RCC_AHB1ENR;
    pin_rmii(GPIOA, 1u);
    pin_rmii(GPIOA, 2u);
    pin_rmii(GPIOA, 7u);
    pin_rmii(GPIOC, 1u);
    pin_rmii(GPIOC, 4u);
    pin_rmii(GPIOC, 5u);
    pin_rmii(GPIOG, 11u);
    pin_rmii(GPIOG, 13u);
    pin_rmii(GPIOB, 13u);
    DMABMR |= 1u;                                                      /* software reset */
    for (t = 0; (DMABMR & 1u) && t < 1000000u; t++)
        ;
    if (DMABMR & 1u) {                                                 /* the reset never ended */
        eth_dead = 1;
        return -1;
    }
    for (i = 0; i < NRX; i++) {
        rxd[i].d0 = 1u << 31;                                          /* DMA owns it */
        rxd[i].d1 = (1u << 14) | BUFSZ;                                /* chained, buffer size */
        rxd[i].d2 = (uint32_t)(uintptr_t)rxb[i];
        rxd[i].d3 = (uint32_t)(uintptr_t)&rxd[(i + 1u) % NRX];
    }
    for (i = 0; i < NTX; i++) {
        txd[i].d0 = 1u << 20;                                          /* chained, CPU owns it */
        txd[i].d1 = 0;
        txd[i].d2 = (uint32_t)(uintptr_t)txb[i];
        txd[i].d3 = (uint32_t)(uintptr_t)&txd[(i + 1u) % NTX];
    }
    rx_i = tx_i = 0;
    MACA0HR = ((uint32_t)mac[5] << 8) | mac[4];
    MACA0LR = ((uint32_t)mac[3] << 24) | ((uint32_t)mac[2] << 16) | ((uint32_t)mac[1] << 8) | mac[0];
    MACFFR = 0;                                                        /* own address and broadcast */
    DMARDLAR = (uint32_t)(uintptr_t)rxd;
    DMATDLAR = (uint32_t)(uintptr_t)txd;
    DMABMR = 8u << 8;                                                  /* burst length 8 */
    DMAOMR = (1u << 25) | (1u << 21);                                  /* store and forward, rx and tx */
    link_up = 0;
    phy_state = 0;
    eth_dead = 0;
    return 0;
}

int eth_link(void)
{
    return link_up;
}

/* Link state: read the PHY's basic status; on a new link read the speed and duplex the PHY
   negotiated (LAN8742 register 31, bits 4:2) and set the MAC to match, then start the DMA.
   One MDIO transfer at a time, a step per call. */
void eth_poll(void)
{
    static uint32_t ms;
    uint32_t v;

    ms++;
    if (eth_dead || !mdio_idle())
        return;
    switch (phy_state) {
    case 0:
        if (ms - phy_t < 250u)
            return;
        phy_t = ms;
        mdio_start(1u, 0, 0);                  /* BSR */
        phy_state = 1;
        break;
    case 1:
        v = MACMIIDR;
        if (v & 4u) {                          /* link up */
            if (!link_up) {
                mdio_start(31u, 0, 0);         /* speed indication */
                phy_state = 2;
                return;
            }
        } else if (link_up) {
            link_up = 0;
            DMAOMR &= ~((1u << 1) | (1u << 13));
            MACCR &= ~((1u << 2) | (1u << 3));
        }
        phy_state = 0;
        break;
    case 2:
        v = (MACMIIDR >> 2) & 7u;
        /* 001 10 half, 101 10 full, 010 100 half, 110 100 full */
        MACCR = (1u << 2) | (1u << 3) | (1u << 7) |               /* RE TE, strip pad and CRC */
                ((v & 2u) ? (1u << 14) : 0u) |                    /* 100 Mbit/s */
                ((v & 4u) ? (1u << 11) : 0u);                     /* full duplex */
        DMAOMR |= (1u << 1) | (1u << 13);                         /* start receive and transmit */
        link_up = 1;
        phy_state = 0;
        break;
    default:
        phy_state = 0;
        break;
    }
}

size_t eth_rx(void *ctx, unsigned char *buf, size_t max)
{
    desc *d = &rxd[rx_i];
    uint32_t s = d->d0;
    size_t n = 0;

    (void)ctx;
    if (s & (1u << 31))
        return 0;                              /* nothing received */
    /* a good frame in one buffer: first and last descriptor, no error */
    if ((s & ((1u << 9) | (1u << 8))) == ((1u << 9) | (1u << 8)) && !(s & (1u << 15))) {
        n = (size_t)((s >> 16) & 0x3FFFu);
        if (n > 4u)
            n -= 4u;                           /* the CRC is part of the length */
        if (n > max)
            n = max;
        memcpy(buf, rxb[rx_i], n);
    }
    d->d0 = 1u << 31;                          /* back to the DMA */
    rx_i = (rx_i + 1u) % NRX;
    DMARPDR = 1u;                              /* resume if it ran out of descriptors */
    return n;
}

int eth_tx(void *ctx, const unsigned char *frame, size_t n)
{
    desc *d = &txd[tx_i];

    (void)ctx;
    if (!link_up || n > BUFSZ || (d->d0 & (1u << 31)))
        return 0;                              /* no link, or the DMA still sends the last one */
    memcpy(txb[tx_i], frame, n);
    d->d1 = (uint32_t)n;
    d->d0 = (1u << 31) | (1u << 29) | (1u << 28) | (1u << 20);   /* own, last, first, chained */
    tx_i = (tx_i + 1u) % NTX;
    DMATPDR = 1u;
    return 1;
}
