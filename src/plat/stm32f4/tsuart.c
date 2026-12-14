/* tsuart.c - TunerStudio over USART/UART with DMA, per RM0090 (platform code, C99).
 * Adapted from rusEFI firmware/console/connector_uart_dma.cpp (start(), the DMA buffer and
 * its drain) and console/binary/tunerstudio_io_serial_ports.cpp (primary/secondary
 * channels, speeds, Bluetooth channel choice) at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Deviations: registers programmed directly instead of ChibiOS UARTDriver; CR2 is left at
 * reset, where rusEFI's config sets USART_CR2_LINEN (LIN break detection): that only serves
 * ChibiOS's idle/timeout path, which this polled driver does not have, and the TS protocol
 * does not use LIN breaks.
 *
 * Receive: the UART's DMA stream fills a small circular buffer; the main loop drains it
 * into the channel's ring with ce_tsch_dma_sync (rusEFI's copyDataFromDMA). rusEFI also
 * drains from the DMA half and full transfer interrupts and the UART idle interrupt;
 * here the main loop does it on every pass, so the vector table stays untouched and the
 * ring has one context writing it. The DMA buffer is 512 bytes (44 ms at 115200 baud), more than any
 * TS frame, and the drain stops when the ring is full without consuming, so a stall of the
 * loop (flash write, SD access) of any length leaves the unread request intact in the DMA
 * buffer as long as the host waits for the response, which TS does.
 * Transmit: a DMA stream sends the response straight from the protocol's buffer (2 KB: a copy
 * would cost it again for every channel); the channel leaves the buffer alone while io_busy
 * says so, and a second write is refused (returns 0) until the first is out.
 * Reception errors (overrun, framing, noise) are left to the hardware (on the F4 an overrun
 * does not stop reception); the protocol's CRC catches the damage. */
#include "board_cfg.h"
#include "board_ram.h"
#include "tsuart.h"

#if defined(BOARD_TS_UART1) || defined(BOARD_TS_UART2)

#define TS_DMA_BUFFER_SIZE 512u        /* a power of two (rusEFI: 32). More than a longest TS frame
                                          (CE_TS_RXMAX, 300), so however long the main loop stalls
                                          (flash erase on a burn, SD hand-off) the DMA cannot lap
                                          an unread request: the loop drains it in ring-sized
                                          pieces afterwards */

#define DMA1_BASE 0x40026000u
#define DMA2_BASE 0x40026400u

typedef struct usart_desc {
    uint32_t base;
    uint8_t apb;                 /* 1: APB1 (42 MHz), 2: APB2 (84 MHz) */
    uint8_t en_bit;              /* RCC_APBxENR bit */
    uint8_t af;
    uint8_t dma;                 /* 1 or 2 */
    uint8_t rx_stream, tx_stream, channel;
} usart_desc;

static const usart_desc usarts[7] = {
    { 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u },
    { 0x40011000u, 2u, 4u, 7u, 2u, 2u, 7u, 4u },     /* USART1 */
    { 0x40004400u, 1u, 17u, 7u, 1u, 5u, 6u, 4u },    /* USART2 */
    { 0x40004800u, 1u, 18u, 7u, 1u, 1u, 3u, 4u },    /* USART3 */
    { 0x40004C00u, 1u, 19u, 8u, 1u, 2u, 4u, 4u },    /* UART4 */
    { 0x40005000u, 1u, 20u, 8u, 1u, 0u, 7u, 4u },    /* UART5 */
    { 0x40011400u, 2u, 5u, 8u, 2u, 2u, 6u, 5u }      /* USART6 */
};

#define US_SR(b)   REG((b) + 0x00u)
#define US_DR(b)   REG((b) + 0x04u)
#define US_BRR(b)  REG((b) + 0x08u)
#define US_CR1(b)  REG((b) + 0x0Cu)
#define US_CR3(b)  REG((b) + 0x14u)

#define DMA_CR(b, s)    REG((b) + 0x10u + 0x18u * (s))
#define DMA_NDTR(b, s)  REG((b) + 0x14u + 0x18u * (s))
#define DMA_PAR(b, s)   REG((b) + 0x18u + 0x18u * (s))
#define DMA_M0AR(b, s)  REG((b) + 0x1Cu + 0x18u * (s))
#define DMA_FCR(b, s)   REG((b) + 0x24u + 0x18u * (s))

typedef struct chan {
    const usart_desc *u;
    uint8_t on;
    uint32_t dflt_baud;        /* used for a speed of 0 */
    uint8_t *dma;              /* the circular receive buffer: dma1, dma2 */
    ce_tsch ch;
} chan;

/* the DMA reads the responses out of the channel itself (ch.ts.tx), so the channels are in
   DMA-capable RAM like the receive buffers */
#ifdef BOARD_TS_UART1
static chan c1 CE_RAM_DMA;
static uint8_t dma1[TS_DMA_BUFFER_SIZE] CE_RAM_DMA;
#endif
#ifdef BOARD_TS_UART2
static chan c2 CE_RAM_DMA;
static uint8_t dma2[TS_DMA_BUFFER_SIZE] CE_RAM_DMA;
static ce_bt bt2 CE_RAM_CPU;
#else
#ifdef BOARD_TS_UART1
static ce_bt bt1 CE_RAM_CPU;   /* no secondary channel: Bluetooth runs on the primary (rusEFI getBluetoothChannel) */
#endif
#endif

static void (*log_line)(void *ctx, const char *line);

void tsuart_log(void (*log)(void *ctx, const char *line))
{
    log_line = log;
}

static uint32_t dma_base(const usart_desc *u)
{
    return u->dma == 1u ? DMA1_BASE : DMA2_BASE;
}

/* clear the stream's interrupt flags (they must be clear before it is enabled) */
static void dma_clear(uint32_t b, uint32_t s)
{
    uint32_t sh = (s & 1u) * 6u + ((s & 2u) ? 16u : 0u);

    REG(b + (s < 4u ? 0x08u : 0x0Cu)) = 0x3Du << sh;
}

static void dma_stop(uint32_t b, uint32_t s)
{
    uint32_t t;

    DMA_CR(b, s) &= ~1u;
    for (t = 0; (DMA_CR(b, s) & 1u) && t < 100000u; t++)
        ;
    dma_clear(b, s);
}

static void pin_af_uart(pin p, uint32_t af, int pullup)
{
    uint32_t s2 = 2u * p.bit, s4 = 4u * (p.bit & 7u);

    if (!p.port)
        return;
    if (p.bit < 8u)
        GPIO_AFRL(p.port) = (GPIO_AFRL(p.port) & ~(0xFu << s4)) | (af << s4);
    else
        GPIO_AFRH(p.port) = (GPIO_AFRH(p.port) & ~(0xFu << s4)) | (af << s4);
    GPIO_OSPEEDR(p.port) = (GPIO_OSPEEDR(p.port) & ~(3u << s2)) | (1u << s2);
    GPIO_OTYPER(p.port) &= ~(1u << p.bit);
    GPIO_PUPDR(p.port) = (GPIO_PUPDR(p.port) & ~(3u << s2)) | ((pullup ? 1u : 0u) << s2);
    GPIO_MODER(p.port) = (GPIO_MODER(p.port) & ~(3u << s2)) | (2u << s2);
}

static void set_baud(chan *c, uint32_t baud)
{
    const usart_desc *u = c->u;
    uint32_t clk = u->apb == 1u ? 42000000u : 84000000u;

    /* the tune allows 0..1000000: 0 means the default, the rest is kept to what BRR holds */
    if (baud == 0u)
        baud = c->dflt_baud;
    US_CR1(u->base) &= ~(1u << 13);                       /* UE off: stop at the old speed */
    US_BRR(u->base) = ce_tsch_brr(clk, baud);
    US_CR1(u->base) |= 1u << 13;
}

static void io_set_baud(void *ctx, p_u32 baud)
{
    set_baud((chan *)ctx, (uint32_t)baud);
}

static size_t io_write(void *ctx, const unsigned char *p, size_t n)
{
    chan *c = (chan *)ctx;
    uint32_t b = dma_base(c->u), s = c->u->tx_stream;

    if (DMA_CR(b, s) & 1u)
        return 0u;                         /* the last response is still going out */
    if (n > 65535u)
        n = 65535u;                        /* NDTR */
    dma_clear(b, s);
    DMA_PAR(b, s) = c->u->base + 0x04u;
    DMA_M0AR(b, s) = (uint32_t)(uintptr_t)p;
    DMA_NDTR(b, s) = (uint32_t)n;
    (void)US_SR(c->u->base);               /* TC is cleared by SR read + DR write: the DMA writes DR */
    DMA_CR(b, s) |= 1u;
    return n;
}

static int io_busy(void *ctx)
{
    chan *c = (chan *)ctx;

    return (int)(DMA_CR(dma_base(c->u), c->u->tx_stream) & 1u);
}

/* the settings a board or the tune gives are not trusted to be a UART: 1 - 6, and not the one
   the on-board wideband controller's bootloader uses (USART3, polled, periph.c) */
static int usart_usable(unsigned u)
{
#if BOARD_HAS_WBO
    if (u == 3u)
        return 0;
#endif
    return u >= 1u && u <= 6u;
}

static uint32_t sane_baud(uint32_t baud, uint32_t dflt)
{
    return baud == 0u ? dflt : baud;
}

static void chan_open(chan *c, unsigned usart, pin tx, pin rx, uint32_t baud, uint32_t dflt)
{
    const usart_desc *u = &usarts[usart];
    uint32_t b = dma_base(u);

    c->u = u;
    c->dflt_baud = dflt;
    if (u->apb == 1u) {
        RCC_APB1ENR |= 1u << u->en_bit;
        (void)RCC_APB1ENR;
    } else {
        RCC_APB2ENR |= 1u << u->en_bit;
        (void)RCC_APB2ENR;
    }
    RCC_AHB1ENR |= (u->dma == 1u ? 1u : 2u) << 21;        /* DMA1 / DMA2 */
    (void)RCC_AHB1ENR;
    pin_af_uart(tx, u->af, 0);
    pin_af_uart(rx, u->af, 1);                             /* rusEFI: RX with pull-up */
    US_CR1(u->base) = 0;
    US_CR3(u->base) = 0;
    set_baud(c, baud);
    /* receive: circular, byte wide, peripheral to memory, high-ish priority */
    dma_stop(b, u->rx_stream);
    DMA_PAR(b, u->rx_stream) = u->base + 0x04u;
    DMA_M0AR(b, u->rx_stream) = (uint32_t)(uintptr_t)c->dma;
    DMA_NDTR(b, u->rx_stream) = TS_DMA_BUFFER_SIZE;
    DMA_FCR(b, u->rx_stream) = 0;                          /* direct mode */
    DMA_CR(b, u->rx_stream) = ((uint32_t)u->channel << 25) | (1u << 16) | (1u << 10) | (1u << 8);
    /* transmit: memory to peripheral, started by io_write */
    dma_stop(b, u->tx_stream);
    DMA_FCR(b, u->tx_stream) = 0;
    DMA_CR(b, u->tx_stream) = ((uint32_t)u->channel << 25) | (1u << 10) | (1u << 6);
    US_CR3(u->base) = (1u << 7) | (1u << 6);               /* DMAT, DMAR */
    DMA_CR(b, u->rx_stream) |= 1u;
    US_CR1(u->base) |= (1u << 13) | (1u << 3) | (1u << 2); /* UE, TE, RE (8N1) */
    c->on = 1;
}

static void chan_drain(chan *c)
{
    const usart_desc *u = c->u;
    uint32_t b = dma_base(u);

    (void)ce_tsch_dma_sync(&c->ch, c->dma, TS_DMA_BUFFER_SIZE, DMA_NDTR(b, u->rx_stream));
}

#ifdef BOARD_TS_UART2
/* A conflict that a preprocessor test cannot see (the board gives the USART inside a brace
   initializer), so it is refused when the channel starts: the secondary shares the USART or
   its receive DMA stream with the primary (USART1 and USART6 both receive on DMA2 stream
   2), or is no usable USART at all. */
static int uart2_conflict(unsigned u2)
{
    if (!usart_usable(u2))
        return 1;
#ifdef BOARD_TS_UART1
    if (c1.on) {
        const usart_desc *a = c1.u, *b = &usarts[u2];

        if (a == b || (a->dma == b->dma && (a->rx_stream == b->rx_stream || a->tx_stream == b->tx_stream)))
            return 1;
    }
#endif
    return 0;
}

/* code: 0 none, else 1 + 16 x port (A = 0) + bit. Ports above I (GPIOI, index 8) are not
   GPIO: the address would land on CRC, RCC or the flash interface, so a code from a
   corrupt tune is treated as none. */
static pin pin_from_code(uint8_t code)
{
    pin p;
    uint32_t port = ((uint32_t)code - 1u) >> 4;

    if (code == 0u || port > 8u) {
        p.port = 0u;
        p.bit = 0u;
    } else {
        p.port = GPIOA + 0x400u * port;
        p.bit = (uint8_t)((code - 1u) & 15u);
    }
    return p;
}

static uint8_t code_from_pin(pin p)
{
    return (uint8_t)(1u + 16u * ((p.port - GPIOA) / 0x400u) + p.bit);
}
#endif

void tsuart_cfg_defaults(ce_tsch_cfg *c)
{
    ce_tsch_cfg_defaults(c);
#ifdef BOARD_TS_UART2
    {
        static const struct { unsigned u; pin tx, rx; } d2 = BOARD_TS_UART2;

        /* rusEFI: setBoardDefaultConfiguration sets binarySerialTx/RxPin */
        c->tx_pin = code_from_pin(d2.tx);
        c->rx_pin = code_from_pin(d2.rx);
    }
#endif
}

int tsuart_init(const ce_ts_hooks *h, const ce_tsch_cfg *cfg)
{
    ce_tsch_io io;
    int n = 0;

#ifdef BOARD_TS_UART1
    {
        static const struct { unsigned u; pin tx, rx; } d1 = BOARD_TS_UART1;

        c1.dma = dma1;
        io.ctx = &c1;
        io.write = io_write;
        io.busy = io_busy;
        io.set_baud = io_set_baud;
        io.log = log_line;
        ce_tsch_init(&c1.ch, h, &io);
#ifndef BOARD_TS_UART2
        /* rusEFI getBluetoothChannel(): the secondary channel if there is one, else the
           primary. Deviation: the speed restored when no module answers is the primary's
           own (console speed); rusEFI restores tunerStudioSerialSpeed even here, which
           would leave the primary channel at the wrong speed. */
        ce_tsch_bt_attach(&c1.ch, &bt1, sane_baud((uint32_t)cfg->console_speed, 115200u));
#endif
        if (usart_usable(d1.u)) {
            chan_open(&c1, d1.u, d1.tx, d1.rx, (uint32_t)cfg->console_speed, 115200u);
            n++;
        }
    }
#endif
#ifdef BOARD_TS_UART2
    {
        static const struct { unsigned u; pin tx, rx; } d2 = BOARD_TS_UART2;
        pin tx = pin_from_code(cfg->tx_pin), rx = pin_from_code(cfg->rx_pin);

        /* rusEFI: no secondary channel unless binarySerialTxPin is valid (so the user can
           use the peripheral for something else, e.g. K-line). The board's pins are only
           the default of the tune field (tsuart_cfg_defaults). */
        if (tx.port && !uart2_conflict(d2.u)) {
            c2.dma = dma2;
            io.ctx = &c2;
            io.write = io_write;
            io.busy = io_busy;
            io.set_baud = io_set_baud;
            io.log = log_line;
            ce_tsch_init(&c2.ch, h, &io);
            ce_tsch_bt_attach(&c2.ch, &bt2, sane_baud((uint32_t)cfg->ts_speed, CE_TSCH_DEFAULT_TS_SPEED));
            chan_open(&c2, d2.u, tx, rx, (uint32_t)cfg->ts_speed, CE_TSCH_DEFAULT_TS_SPEED);
            n++;
        }
    }
#endif
    return n;
}

int tsuart_service(uint32_t ms)
{
    int act = 0;

#ifdef BOARD_TS_UART1
    if (c1.on) {
        chan_drain(&c1);
        act |= ce_tsch_service(&c1.ch, ms);
    }
#endif
#ifdef BOARD_TS_UART2
    if (c2.on) {
        chan_drain(&c2);
        act |= ce_tsch_service(&c2.ch, ms);
    }
#endif
    return act;
}

int tsuart_bt_request(ce_bt_module type, uint32_t baud, const char *name, const char *pincode)
{
#ifdef BOARD_TS_UART2
    if (c2.on)
        return ce_tsch_bt_request(&c2.ch, type, baud, name, pincode);
#elif defined(BOARD_TS_UART1)
    if (c1.on)
        return ce_tsch_bt_request(&c1.ch, type, baud, name, pincode);
#endif
    (void)type; (void)baud; (void)name; (void)pincode;
    return CE_TSCH_BT_NONE;
}

int tsuart_bt_active(void)
{
#ifdef BOARD_TS_UART2
    return c2.on && ce_tsch_bt_active(&c2.ch);
#elif defined(BOARD_TS_UART1)
    return c1.on && ce_tsch_bt_active(&c1.ch);
#else
    return 0;
#endif
}

#else  /* the board has no TunerStudio UART */

int tsuart_init(const ce_ts_hooks *h, const ce_tsch_cfg *cfg) { (void)h; (void)cfg; return 0; }
void tsuart_log(void (*log)(void *ctx, const char *line)) { (void)log; }
void tsuart_cfg_defaults(ce_tsch_cfg *c) { ce_tsch_cfg_defaults(c); }
int tsuart_service(uint32_t ms) { (void)ms; return 0; }
int tsuart_bt_request(ce_bt_module type, uint32_t baud, const char *name, const char *pincode)
{
    (void)type; (void)baud; (void)name; (void)pincode;
    return CE_TSCH_BT_NONE;
}
int tsuart_bt_active(void) { return 0; }

#endif
