/* usb.c - USB CDC-ACM device on the STM32F405/407 OTG_FS core (RM0090 chapter 34),
 * polled from the main loop (no interrupt), so it can never delay the engine
 * interrupts. Endpoints: 0 control, 0x01 bulk OUT, 0x81 bulk IN, 0x82 interrupt IN.
 * Platform code (C99).
 *
 * VID/PID 0483:5740 is ST's virtual COM port ID, which ST lets its MCUs' VCP
 * firmware use (rusEFI does the same). Use your own (e.g. from pid.codes) if you
 * distribute boards. */
#include <string.h>
#include "stm32f4.h"
#include "board.h"
#include "usb.h"

/* A board may use the OTG_HS core in full speed mode on its internal PHY (STM32F429
   Discovery: PB14/PB15, alternate function 12) instead of OTG_FS on PA11/PA12: it is the
   same core at another address, with more FIFO RAM we do not use. board.h then defines
   BOARD_USB_HS 1. */
#if defined(BOARD_USB_HS) && BOARD_USB_HS
#undef OTG
#define OTG 0x40040000u
#define USB_PORT GPIOB
#define USB_DM_BIT 14u
#define USB_DP_BIT 15u
#define USB_AF 12u
#else
#define USB_PORT GPIOA
#define USB_DM_BIT 11u
#define USB_DP_BIT 12u
#define USB_AF 10u
#endif

#ifndef USB_PRODUCT
#define USB_PRODUCT "cefi engine controller"
#endif

#define EPENA  (1u << 31)
#define EPDIS  (1u << 30)
#define SD0PID (1u << 28)
#define SNAK   (1u << 27)
#define CNAK   (1u << 26)
#define STALL  (1u << 21)
#define USBAEP (1u << 15)

static const uint8_t dev_desc[18] = {
    18, 1, 0x00, 0x02, 0x02, 0x00, 0x00, 64,
    0x83, 0x04, 0x40, 0x57, 0x00, 0x01, 1, 2, 3, 1
};

static const uint8_t cfg_desc[67] = {
    9, 2, 67, 0, 2, 1, 0, 0x80, 50,
    /* interface 0: CDC communication, ACM */
    9, 4, 0, 0, 1, 0x02, 0x02, 0x01, 0,
    5, 0x24, 0x00, 0x10, 0x01,              /* header, CDC 1.10 */
    5, 0x24, 0x01, 0x00, 1,                 /* call management */
    4, 0x24, 0x02, 0x02,                    /* ACM: line coding + control line state */
    5, 0x24, 0x06, 0, 1,                    /* union: 0 controls 1 */
    7, 5, 0x82, 0x03, 16, 0, 16,            /* notification, interrupt IN */
    /* interface 1: CDC data */
    9, 4, 1, 0, 2, 0x0A, 0, 0, 0,
    7, 5, 0x01, 0x02, 64, 0, 0,             /* bulk OUT */
    7, 5, 0x81, 0x02, 64, 0, 0              /* bulk IN */
};

static uint8_t setup[8];
static uint8_t ep0_buf[64];
static uint8_t line_coding[7] = { 0x00, 0xC2, 0x01, 0x00, 0, 0, 8 };  /* 115200 8N1 */
static int line_coding_pending;
static int configured;

static uint8_t rxbuf[512];
static size_t rx_n;
static int rx_armed;

static const uint8_t *txp;        /* the response being sent: the caller's own buffer (no copy: a composite
                                     logger buffer is one 2 KB response), kept until usb_tx_idle() */
static size_t tx_len, tx_off;
static int tx_busy, tx_zlp;

static void delay(uint32_t n)
{
    while (n--)
        __asm__ volatile ("nop");
}

static void fifo_write(unsigned ep, const uint8_t *p, size_t n)
{
    size_t i;
    for (i = 0; i < n; i += 4u) {
        uint32_t w = 0;
        size_t k;
        for (k = 0; k < 4u && i + k < n; k++)
            w |= (uint32_t)p[i + k] << (8u * k);
        OTG_FIFO(ep) = w;
    }
}

static void fifo_read(uint8_t *p, size_t n)
{
    size_t i;
    for (i = 0; i < n; i += 4u) {
        uint32_t w = OTG_FIFO(0);
        size_t k;
        for (k = 0; k < 4u && i + k < n; k++)
            if (p)
                p[i + k] = (uint8_t)(w >> (8u * k));
    }
}

static void ep0_out_arm(void)
{
    OTG_DOEPTSIZ(0) = (3u << 29) | (1u << 19) | 64u;   /* 3 setups, 1 packet, 64 bytes */
    OTG_DOEPCTL(0) |= EPENA | CNAK;
}

static void ep0_send(const uint8_t *p, size_t n)
{
    uint32_t pk = n ? (uint32_t)((n + 63u) / 64u) : 1u;
    OTG_DIEPTSIZ(0) = (pk << 19) | (uint32_t)n;
    OTG_DIEPCTL(0) |= EPENA | CNAK;
    if (n)
        fifo_write(0, p, n);
}

static void ep0_stall(void)
{
    OTG_DIEPCTL(0) |= STALL;
    OTG_DOEPCTL(0) |= STALL;
}

static void ep1_out_arm(void)
{
    OTG_DOEPTSIZ(1) = (1u << 19) | 64u;
    OTG_DOEPCTL(1) |= EPENA | CNAK;
    rx_armed = 1;
}

static void flush_fifos(void)
{
    OTG_GRSTCTL = (1u << 5) | (0x10u << 6);            /* all TX FIFOs */
    while (OTG_GRSTCTL & (1u << 5))
        ;
    OTG_GRSTCTL = 1u << 4;                              /* RX FIFO */
    while (OTG_GRSTCTL & (1u << 4))
        ;
}

static size_t string_desc(unsigned idx, uint8_t *out)
{
    static const char *const s[3] = { "cefi", USB_PRODUCT, 0 };
    char serial[25];
    const char *str;
    size_t i, n;

    if (idx == 0) {
        out[0] = 4;
        out[1] = 3;
        out[2] = 0x09;
        out[3] = 0x04;                                  /* English (US) */
        return 4;
    }
    if (idx == 3) {
        /* the MCU's 96-bit unique ID, in hex */
        static const char hex[] = "0123456789ABCDEF";
        for (i = 0; i < 12u; i++) {
            uint8_t b = *(volatile const uint8_t *)(uintptr_t)(0x1FFF7A10u + i);
            serial[2 * i] = hex[b >> 4];
            serial[2 * i + 1] = hex[b & 15u];
        }
        serial[24] = 0;
        str = serial;
    } else if (idx <= 2) {
        str = s[idx - 1];
    } else {
        return 0;
    }
    n = strlen(str);
    if (n > 30)
        n = 30;
    out[0] = (uint8_t)(2u + 2u * n);
    out[1] = 3;
    for (i = 0; i < n; i++) {
        out[2 + 2 * i] = (uint8_t)str[i];
        out[3 + 2 * i] = 0;
    }
    return 2u + 2u * n;
}

static void activate_endpoints(void)
{
    OTG_DIEPCTL(1) = USBAEP | (2u << 18) | (1u << 22) | 64u | SD0PID | SNAK;   /* bulk IN, FIFO 1 */
    OTG_DIEPCTL(2) = USBAEP | (3u << 18) | (2u << 22) | 16u | SD0PID | SNAK;   /* interrupt IN, FIFO 2 */
    OTG_DOEPCTL(1) = USBAEP | (2u << 18) | 64u | SD0PID;                       /* bulk OUT */
    rx_n = 0;
    tx_len = tx_off = 0;
    tx_busy = tx_zlp = 0;
    ep1_out_arm();
    configured = 1;
}

static void handle_setup(void)
{
    uint8_t buf[68];
    unsigned type = setup[0], req = setup[1];
    unsigned wvalue = setup[2] | ((unsigned)setup[3] << 8);
    unsigned wlength = setup[6] | ((unsigned)setup[7] << 8);
    size_t n;

    if ((type & 0x60u) == 0x00u) {                     /* standard */
        switch (req) {
        case 6:                                         /* GET_DESCRIPTOR */
            switch (wvalue >> 8) {
            case 1:
                n = sizeof(dev_desc);
                memcpy(buf, dev_desc, n);
                break;
            case 2:
                n = sizeof(cfg_desc);
                memcpy(buf, cfg_desc, n);
                break;
            case 3:
                n = string_desc(wvalue & 0xFFu, buf);
                if (!n) {
                    ep0_stall();
                    return;
                }
                break;
            default:
                ep0_stall();
                return;
            }
            ep0_send(buf, n < wlength ? n : wlength);
            return;
        case 5:                                         /* SET_ADDRESS: before the status stage */
            OTG_DCFG = (OTG_DCFG & ~(0x7Fu << 4)) | ((wvalue & 0x7Fu) << 4);
            ep0_send(0, 0);
            return;
        case 9:                                         /* SET_CONFIGURATION */
            if (wvalue == 1u)
                activate_endpoints();
            else
                configured = 0;
            ep0_send(0, 0);
            return;
        case 8:                                         /* GET_CONFIGURATION */
            buf[0] = (uint8_t)(configured ? 1 : 0);
            ep0_send(buf, 1);
            return;
        case 0:                                         /* GET_STATUS */
            buf[0] = 0;
            buf[1] = 0;
            ep0_send(buf, 2);
            return;
        case 1:                                         /* CLEAR_FEATURE */
        case 3:                                         /* SET_FEATURE */
        case 11:                                        /* SET_INTERFACE */
            ep0_send(0, 0);
            return;
        default:
            ep0_stall();
            return;
        }
    }
    if ((type & 0x60u) == 0x20u) {                     /* class: CDC */
        switch (req) {
        case 0x20:                                      /* SET_LINE_CODING: 7 bytes follow */
            line_coding_pending = 1;
            return;
        case 0x21:                                      /* GET_LINE_CODING */
            ep0_send(line_coding, wlength < 7u ? wlength : 7u);
            return;
        case 0x22:                                      /* SET_CONTROL_LINE_STATE */
            ep0_send(0, 0);
            return;
        default:
            break;
        }
    }
    ep0_stall();
}

static void bus_reset(void)
{
    unsigned i;

    for (i = 0; i < 4u; i++) {
        OTG_DIEPCTL(i) |= SNAK;
        OTG_DOEPCTL(i) |= SNAK;
        OTG_DIEPINT(i) = 0xFFu;
        OTG_DOEPINT(i) = 0xFFu;
    }
    flush_fifos();
    OTG_DAINTMSK = (1u << 0) | (1u << 1) | (1u << 16) | (1u << 17);
    OTG_DOEPMSK = (1u << 0) | (1u << 3);               /* XFRC, STUP */
    OTG_DIEPMSK = 1u << 0;                             /* XFRC */
    OTG_DCFG &= ~(0x7Fu << 4);
    configured = 0;
    line_coding_pending = 0;
    rx_armed = 0;
    ep0_out_arm();
}

void usb_init(void)
{
    uint32_t n;

    RCC_AHB1ENR |= 1u << GPIO_INDEX(USB_PORT);         /* the pins' port */
    /* DM and DP (PA11/PA12, alternate function 10; the HS core's PB14/PB15, 12), very high speed */
    GPIO_MODER(USB_PORT) = (GPIO_MODER(USB_PORT) & ~((3u << (2u * USB_DM_BIT)) | (3u << (2u * USB_DP_BIT)))) |
                           (2u << (2u * USB_DM_BIT)) | (2u << (2u * USB_DP_BIT));
    GPIO_OSPEEDR(USB_PORT) |= (3u << (2u * USB_DM_BIT)) | (3u << (2u * USB_DP_BIT));
    GPIO_AFRH(USB_PORT) = (GPIO_AFRH(USB_PORT) &
                           ~((0xFu << (4u * (USB_DM_BIT - 8u))) | (0xFu << (4u * (USB_DP_BIT - 8u))))) |
                          (USB_AF << (4u * (USB_DM_BIT - 8u))) | (USB_AF << (4u * (USB_DP_BIT - 8u)));
#if defined(BOARD_USB_HS) && BOARD_USB_HS
    RCC_AHB1ENR |= 1u << 29;                           /* OTG_HS */
    (void)RCC_AHB1ENR;
#else
    RCC_AHB2ENR |= 1u << 7;                            /* OTG_FS */
    (void)RCC_AHB2ENR;
#endif

    for (n = 0; !(OTG_GRSTCTL & (1u << 31)) && n < 1000000u; n++)   /* AHB idle */
        ;
    OTG_GRSTCTL |= 1u;                                 /* core soft reset */
    for (n = 0; (OTG_GRSTCTL & 1u) && n < 1000000u; n++)
        ;
    delay(1000);
    /* PHY on; this board has no VBUS sense pin, so the B-session is assumed valid */
    OTG_GCCFG = (1u << 16) | (1u << 21);
    OTG_GUSBCFG = (1u << 30) | (6u << 10) | (1u << 6);  /* force device, turnaround 6, FS PHY */
    delay(168000u * 25u / 4u);                         /* ~25 ms for the mode change */
    OTG_PCGCCTL = 0;
    OTG_DCFG = (OTG_DCFG & ~3u) | 3u;                  /* full speed */
    OTG_DCTL |= 1u << 1;                               /* stay disconnected while setting up */
    /* FIFO RAM (320 words): RX 128, EP0 IN 64, EP1 IN 64, EP2 IN 16 */
    OTG_GRXFSIZ = 128u;
    OTG_DIEPTXF0 = (64u << 16) | 128u;
    OTG_DIEPTXF(1) = (64u << 16) | 192u;
    OTG_DIEPTXF(2) = (16u << 16) | 256u;
    flush_fifos();
    OTG_GINTMSK = 0;                                   /* polled */
    OTG_GAHBCFG = 0;
    OTG_GINTSTS = 0xFFFFFFFFu;
    OTG_DCTL &= ~(1u << 1);                            /* connect: DP pull-up on */
}

void usb_poll(void)
{
    uint32_t gs = OTG_GINTSTS, st, bcnt, ep, pkt, d;

    if (gs & (1u << 12)) {                             /* USBRST */
        OTG_GINTSTS = 1u << 12;
        bus_reset();
    }
    if (gs & (1u << 13)) {                             /* ENUMDNE */
        OTG_GINTSTS = 1u << 13;
        OTG_DIEPCTL(0) &= ~3u;                         /* EP0 max packet 64 */
        OTG_DCTL |= 1u << 8;                           /* CGINAK */
    }
    while (OTG_GINTSTS & (1u << 4)) {                  /* RXFLVL */
        st = OTG_GRXSTSP;
        ep = st & 0xFu;
        bcnt = (st >> 4) & 0x7FFu;
        pkt = (st >> 17) & 0xFu;
        if (pkt == 6u) {                               /* SETUP data */
            fifo_read(setup, 8);
        } else if (pkt == 2u) {                        /* OUT data */
            if (ep == 0u) {
                fifo_read(ep0_buf, bcnt > 64u ? 64u : bcnt);
                if (line_coding_pending && bcnt >= 7u)
                    memcpy(line_coding, ep0_buf, 7);
            } else if (ep == 1u && bcnt <= sizeof(rxbuf) - rx_n) {
                fifo_read(rxbuf + rx_n, bcnt);
                rx_n += bcnt;
            } else {
                fifo_read(0, bcnt);
            }
        }
    }
    /* EP0 OUT: data/status stage done, or a SETUP */
    d = OTG_DOEPINT(0);
    if (d & 1u) {                                      /* XFRC */
        OTG_DOEPINT(0) = 1u;
        if (line_coding_pending) {
            line_coding_pending = 0;
            ep0_send(0, 0);                            /* status stage */
        }
        ep0_out_arm();
    }
    if (d & (1u << 3)) {                               /* STUP */
        OTG_DOEPINT(0) = 1u << 3;
        handle_setup();
        ep0_out_arm();
    }
    d = OTG_DIEPINT(0);
    if (d & 1u)
        OTG_DIEPINT(0) = 1u;
    if (!configured)
        return;
    /* EP1 OUT: packet in, re-arm when there is room for another */
    d = OTG_DOEPINT(1);
    if (d & 1u) {
        OTG_DOEPINT(1) = 1u;
        rx_armed = 0;
    }
    if (!rx_armed && sizeof(rxbuf) - rx_n >= 64u)
        ep1_out_arm();
    /* EP1 IN: next packet of the pending response */
    d = OTG_DIEPINT(1);
    if (d & 1u) {
        OTG_DIEPINT(1) = 1u;
        tx_busy = 0;
    }
    if (!tx_busy && (tx_off < tx_len || tx_zlp)) {
        size_t n = tx_len - tx_off;
        if (n > 64u)
            n = 64u;
        OTG_DIEPTSIZ(1) = (1u << 19) | (uint32_t)n;
        OTG_DIEPCTL(1) |= EPENA | CNAK;
        if (n)
            fifo_write(1, txp + tx_off, n);
        tx_off += n;
        tx_zlp = (n == 64u && tx_off == tx_len);       /* a full last packet needs a ZLP */
        if (tx_off == tx_len && !tx_zlp)
            tx_len = tx_off = 0;
        tx_busy = 1;
    }
}

int usb_configured(void)
{
    return configured;
}

size_t usb_rx_peek(const uint8_t **p)
{
    *p = rxbuf;
    return rx_n;
}

void usb_rx_drop(size_t n)
{
    if (n >= rx_n) {
        rx_n = 0;
        return;
    }
    memmove(rxbuf, rxbuf + n, rx_n - n);
    rx_n -= n;
}

int usb_tx_idle(void)
{
    return tx_len == 0 && !tx_zlp;
}

int usb_tx(const uint8_t *p, size_t n)
{
    if (!configured || tx_len != 0 || tx_zlp || n == 0)
        return 0;
    txp = p;
    tx_len = n;
    tx_off = 0;
    return 1;
}
