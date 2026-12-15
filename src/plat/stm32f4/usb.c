/* usb.c - USB CDC-ACM device on the STM32F405/407 OTG_FS core (RM0090 chapter 34),
 * polled from the main loop (no interrupt), so it can never delay the engine
 * interrupts. Endpoints: 0 control, 0x01 bulk OUT, 0x81 bulk IN, 0x82 interrupt IN.
 * Platform code (C99).
 *
 * A composite device, as rusEFI's (serial_over_usb plus hw_layer/mass_storage): interface
 * 0/1 the CDC serial port (TunerStudio), interface 2 mass storage (bulk-only, SCSI) on
 * endpoints 0x03 OUT and 0x83 IN, driven by the core's ce_msc state machine. The CDC pair
 * is grouped with an interface association descriptor so Windows binds its serial driver
 * to it inside a composite device. -DUSB_NO_MSC builds the plain serial device (the
 * trigger stimulator uses that).
 *
 * VID/PID 0483:5740 is ST's virtual COM port ID, which ST lets its MCUs' VCP
 * firmware use (rusEFI does the same). Use your own (e.g. from pid.codes) if you
 * distribute boards. */
#include <string.h>
#include "stm32f4.h"
#include "board.h"
#include "usb.h"
#ifndef USB_NO_MSC
#include "ce_msc.h"
#endif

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

#ifndef USB_NO_MSC
/* device class 0xEF/2/1: interface association descriptors in use */
static const uint8_t dev_desc[18] = {
    18, 1, 0x00, 0x02, 0xEF, 0x02, 0x01, 64,
    0x83, 0x04, 0x40, 0x57, 0x00, 0x02, 1, 2, 3, 1   /* bcdDevice 2.00: the composite device differs from
                                                        the CDC-only 1.00 under the same VID/PID, so a
                                                        host that cached the old descriptors asks again */
};
#else
static const uint8_t dev_desc[18] = {
    18, 1, 0x00, 0x02, 0x02, 0x00, 0x00, 64,
    0x83, 0x04, 0x40, 0x57, 0x00, 0x01, 1, 2, 3, 1
};
#endif

#ifndef USB_NO_MSC
static const uint8_t cfg_desc[98] = {
    9, 2, 98, 0, 3, 1, 0, 0x80, 100,
    8, 0x0B, 0, 2, 0x02, 0x02, 0x01, 0,     /* IAD: interfaces 0 and 1 are one CDC ACM function */
    /* interface 0: CDC communication, ACM */
#else
static const uint8_t cfg_desc[67] = {
    9, 2, 67, 0, 2, 1, 0, 0x80, 50,
    /* interface 0: CDC communication, ACM */
#endif
    9, 4, 0, 0, 1, 0x02, 0x02, 0x01, 0,
    5, 0x24, 0x00, 0x10, 0x01,              /* header, CDC 1.10 */
    5, 0x24, 0x01, 0x00, 1,                 /* call management */
    4, 0x24, 0x02, 0x02,                    /* ACM: line coding + control line state */
    5, 0x24, 0x06, 0, 1,                    /* union: 0 controls 1 */
    7, 5, 0x82, 0x03, 16, 0, 16,            /* notification, interrupt IN */
    /* interface 1: CDC data */
    9, 4, 1, 0, 2, 0x0A, 0, 0, 0,
    7, 5, 0x01, 0x02, 64, 0, 0,             /* bulk OUT */
#ifndef USB_NO_MSC
    7, 5, 0x81, 0x02, 64, 0, 0,             /* bulk IN */
    /* interface 2: mass storage, SCSI transparent command set, bulk-only transport */
    9, 4, 2, 0, 2, 0x08, 0x06, 0x50, 0,
    7, 5, 0x03, 0x02, 64, 0, 0,             /* bulk OUT */
    7, 5, 0x83, 0x02, 64, 0, 0              /* bulk IN */
#else
    7, 5, 0x81, 0x02, 64, 0, 0              /* bulk IN */
#endif
};

#ifndef USB_NO_MSC
/* mass storage: the state machine of the core and the endpoint 3 transfers around it */
static ce_msc msc;
static uint8_t msc_rx[64];
static size_t msc_rx_n;
static int msc_rx_pending, msc_rx_armed, msc_tx_busy, msc_halt_in, msc_halt_out;
#endif

static uint8_t setup[8];
static uint8_t ep0_buf[64];
static uint8_t line_coding[7] = { 0x00, 0xC2, 0x01, 0x00, 0, 0, 8 };  /* 115200 8N1 */
static int line_coding_pending;
static int configured;
static int suspended;             /* no bus traffic: the cable is out, or the host sleeps (usb_poll) */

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

#ifndef USB_NO_MSC
static void msc_out_arm(void)
{
    OTG_DOEPTSIZ(3) = (1u << 19) | 64u;
    OTG_DOEPCTL(3) |= EPENA | CNAK;
    msc_rx_armed = 1;
}

/* Bulk-Only Reset, or a new configuration: the transport starts over, the halts clear and
   both data toggles go back to DATA0 */
static void msc_hw_reset(void)
{
    if (OTG_DIEPCTL(3) & EPENA) {
        /* RM0090 "IN endpoint disable": clearing EPENA does nothing on an armed endpoint.
           NAK it, wait for the NAK to take effect (INEPNE), disable it (EPDIS), wait for
           EPDISD; bounded loops, the core is dead if they run out and a bus reset follows */
        uint32_t t;

        OTG_DIEPCTL(3) |= SNAK;
        for (t = 0; !(OTG_DIEPINT(3) & (1u << 6)) && t < 100000u; t++)
            ;
        OTG_DIEPCTL(3) |= EPDIS | SNAK;
        for (t = 0; !(OTG_DIEPINT(3) & (1u << 1)) && t < 100000u; t++)
            ;
        OTG_DIEPINT(3) = (1u << 1) | (1u << 6) | 1u;
    }
    OTG_DIEPCTL(3) = (OTG_DIEPCTL(3) & ~STALL) | SD0PID | SNAK;
    OTG_DOEPCTL(3) = (OTG_DOEPCTL(3) & ~STALL) | SD0PID;
    OTG_GRSTCTL = (1u << 5) | (3u << 6);               /* flush TX FIFO 3 */
    while (OTG_GRSTCTL & (1u << 5))
        ;
    msc_tx_busy = 0;
    msc_rx_pending = 0;
    msc_halt_in = msc_halt_out = 0;
    ce_msc_reset(&msc);
    if (!msc_rx_armed)
        msc_out_arm();
}

/* the transport's turn: a packet that came in, the next packet out, halts it asks for */
static void msc_service(void)
{
    uint8_t pkt[64];
    unsigned st;
    int n;
    uint32_t d;

    d = OTG_DOEPINT(3);
    if (d & 1u) {
        OTG_DOEPINT(3) = 1u;
        msc_rx_armed = 0;
    }
    d = OTG_DIEPINT(3);
    if (d & 1u) {
        OTG_DIEPINT(3) = 1u;
        msc_tx_busy = 0;
    }
    ce_msc_poll(&msc);
    if (msc_rx_pending && ce_msc_out_ready(&msc)) {
        ce_msc_out(&msc, msc_rx, msc_rx_n);
        msc_rx_pending = 0;
    }
    st = ce_msc_stall(&msc);
    if ((st & CE_MSC_STALL_IN) && !msc_halt_in) {
        OTG_DIEPCTL(3) |= STALL;
        msc_halt_in = 1;
    }
    if ((st & CE_MSC_STALL_OUT) && !msc_halt_out) {
        OTG_DOEPCTL(3) |= STALL;
        msc_halt_out = 1;
    }
    if (!msc_tx_busy && !msc_halt_in) {
        n = ce_msc_in(&msc, pkt, sizeof(pkt));
        if (n >= 0) {
            OTG_DIEPTSIZ(3) = (1u << 19) | (uint32_t)n;
            OTG_DIEPCTL(3) |= EPENA | CNAK;
            if (n)
                fifo_write(3, pkt, (size_t)n);
            msc_tx_busy = 1;
        }
    }
    if (!msc_rx_armed && !msc_rx_pending && !msc_halt_out && ce_msc_out_ready(&msc))
        msc_out_arm();
}

void usb_msc_attach(int lun, ce_blk_rd rd, ce_blk_wr wr, void *ctx, uint32_t nblocks)
{
    ce_msc_attach(&msc, lun, rd, wr, ctx, nblocks);
}

int usb_msc_lun_quiet(int lun)
{
    return ce_msc_lun_quiet(&msc, lun);
}

void usb_msc_describe(int lun, const char *product, const char *serial)
{
    ce_msc_set_lun(&msc, lun, "cefi", product, serial);
}

/* class-specific requests of the mass storage interface; 1 if handled */
static int msc_request(unsigned type, unsigned req, unsigned windex, unsigned wlength)
{
    uint8_t b;

    if (windex != 2u)
        return 0;
    if (type == 0xA1u && req == 0xFEu) {               /* Get Max LUN */
        b = (uint8_t)ce_msc_max_lun(&msc);
        ep0_send(&b, wlength < 1u ? wlength : 1u);
        return 1;
    }
    if (type == 0x21u && req == 0xFFu) {               /* Bulk-Only Mass Storage Reset */
        msc_hw_reset();
        ep0_send(0, 0);
        return 1;
    }
    return 0;
}

/* CLEAR_FEATURE(ENDPOINT_HALT) on endpoint 0x03 / 0x83 */
static void msc_clear_halt(unsigned ep)
{
    if (ep == 0x83u) {
        OTG_DIEPCTL(3) = (OTG_DIEPCTL(3) & ~STALL) | SD0PID;
        msc_halt_in = 0;
        ce_msc_unstall(&msc, CE_MSC_STALL_IN);
    } else if (ep == 0x03u) {
        OTG_DOEPCTL(3) = (OTG_DOEPCTL(3) & ~STALL) | SD0PID;
        msc_halt_out = 0;
        ce_msc_unstall(&msc, CE_MSC_STALL_OUT);
    }
}
#endif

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
#ifndef USB_NO_MSC
    OTG_DIEPCTL(3) = USBAEP | (2u << 18) | (3u << 22) | 64u | SD0PID | SNAK;   /* bulk IN, FIFO 3 */
    OTG_DOEPCTL(3) = USBAEP | (2u << 18) | 64u | SD0PID;                       /* bulk OUT */
    msc_rx_armed = 0;
    msc_hw_reset();
#endif
    configured = 1;
    suspended = 0;
}

static void handle_setup(void)
{
    uint8_t buf[100];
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
#ifndef USB_NO_MSC
            if (type == 0x02u && wvalue == 0u)          /* ENDPOINT_HALT of an endpoint */
                msc_clear_halt(setup[4]);
#endif
            ep0_send(0, 0);
            return;
        case 3:                                         /* SET_FEATURE */
        case 11:                                        /* SET_INTERFACE */
            ep0_send(0, 0);
            return;
        default:
            ep0_stall();
            return;
        }
    }
    if ((type & 0x60u) == 0x20u) {                     /* class: mass storage or CDC */
#ifndef USB_NO_MSC
        if (msc_request(type, req, setup[4] | ((unsigned)setup[5] << 8), wlength))
            return;
#endif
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
    OTG_DAINTMSK = (1u << 0) | (1u << 1) | (1u << 16) | (1u << 17) | (1u << 3) | (1u << 19);
    OTG_DOEPMSK = (1u << 0) | (1u << 3);               /* XFRC, STUP */
    OTG_DIEPMSK = 1u << 0;                             /* XFRC */
    OTG_DCFG &= ~(0x7Fu << 4);
    configured = 0;
    suspended = 0;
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
    /* FIFO RAM (320 words): RX 128, EP0 IN 64, EP1 IN 64, EP2 IN 16, EP3 IN 32 (mass storage) */
    OTG_GRXFSIZ = 128u;
    OTG_DIEPTXF0 = (64u << 16) | 128u;
    OTG_DIEPTXF(1) = (64u << 16) | 192u;
    OTG_DIEPTXF(2) = (16u << 16) | 256u;
    OTG_DIEPTXF(3) = (32u << 16) | 272u;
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
    /* 3 ms without bus traffic is a suspend, and all there is to see of a pulled cable: PA9 is not
       sensed, so the session never ends. DSTS.SUSPSTS lasts as long as the silence (USBSUSP latches
       its start, also one that is over by now). Back only with a start of frame after it, which a
       host sends every millisecond: noise on the open lines ends the silence too. */
    if (OTG_DSTS & 1u) {
        suspended = 1;
        OTG_GINTSTS = (1u << 11) | (1u << 3);          /* USBSUSP, SOF */
    } else if (suspended && (OTG_GINTSTS & (1u << 3))) {
        suspended = 0;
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
#ifndef USB_NO_MSC
            } else if (ep == 3u && bcnt <= sizeof(msc_rx)) {
                fifo_read(msc_rx, bcnt);
                msc_rx_n = bcnt;
                msc_rx_pending = 1;
#endif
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
    if (!configured) {
#ifndef USB_NO_MSC
        ce_msc_poll(&msc);          /* a card request left over from before the cable went */
#endif
        return;
    }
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
#ifndef USB_NO_MSC
    msc_service();
#endif
}

int usb_configured(void)
{
    return configured;
}

int usb_connected(void)
{
    return configured && !suspended;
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
