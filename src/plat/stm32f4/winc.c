/* winc.c - SPI, chip select, reset and interrupt pin of the ATWINC1500 on the STM32F4
 * (RM0090 chapter 28). Replaces ChibiOS's SPI driver as rusEFI's wifi_bsp.cpp uses it:
 * mode 0 (the module's firmware uses SPI mode 0), MSB first, 8 bits, the chip select by
 * software, 21 MHz (rusEFI: SPI_BaudRatePrescaler_2, 21 or 42 MHz depending on the SPI;
 * both are within what the module takes). Platform code (C99). NOT TRIED ON HARDWARE.
 */
#include "board_cfg.h"
#include "winc.h"

#ifdef BOARD_WIFI_SPI

#if BOARD_WIFI_SPI == 1
#define WSPI     SPI1_BASE
#define WSPI_AF  5u
#define WSPI_BR  1u            /* 84 / 4 = 21 MHz */
#elif BOARD_WIFI_SPI == 3
#define WSPI     SPI3_BASE
#define WSPI_AF  6u
#define WSPI_BR  0u            /* 42 / 2 = 21 MHz */
#else
#define WSPI     SPI2_BASE
#define WSPI_AF  5u
#define WSPI_BR  0u
#endif

static const pin w_sck = PIN_WIFI_SCK, w_miso = PIN_WIFI_MISO, w_mosi = PIN_WIFI_MOSI;
static const pin w_cs = PIN_WIFI_CS, w_rst = PIN_WIFI_RESET, w_irq = PIN_WIFI_IRQ;

static void w_mode(pin p, uint32_t mode, uint32_t pull)
{
    uint32_t s2 = 2u * p.bit;

    if (!p.port)
        return;
    GPIO_OTYPER(p.port) &= ~(1u << p.bit);
    GPIO_PUPDR(p.port) = (GPIO_PUPDR(p.port) & ~(3u << s2)) | (pull << s2);
    GPIO_MODER(p.port) = (GPIO_MODER(p.port) & ~(3u << s2)) | (mode << s2);
}

static void w_af(pin p, uint32_t af)
{
    uint32_t s4 = 4u * (p.bit & 7u);

    if (!p.port)
        return;
    if (p.bit < 8u)
        GPIO_AFRL(p.port) = (GPIO_AFRL(p.port) & ~(0xFu << s4)) | (af << s4);
    else
        GPIO_AFRH(p.port) = (GPIO_AFRH(p.port) & ~(0xFu << s4)) | (af << s4);
    GPIO_OSPEEDR(p.port) = (GPIO_OSPEEDR(p.port) & ~(3u << (2u * p.bit))) | (2u << (2u * p.bit));
    w_mode(p, 2u, 0u);
}

static void w_write(pin p, int on)
{
    if (p.port)
        GPIO_BSRR(p.port) = on ? (1u << p.bit) : (1u << (p.bit + 16u));
}

void winc_pins(void)
{
    w_mode(w_cs, 1u, 0u);
    w_write(w_cs, 1);
    w_mode(w_rst, 1u, 0u);
    w_write(w_rst, 0);                          /* the module stays in reset until the driver starts */
    w_mode(w_irq, 0u, 1u);                      /* input, pull-up: the line is active low */
    w_af(w_sck, WSPI_AF);
    w_af(w_miso, WSPI_AF);
    w_af(w_mosi, WSPI_AF);
#if BOARD_WIFI_SPI == 1
    RCC_APB2ENR |= 1u << 12;
    (void)RCC_APB2ENR;
#else
    RCC_APB1ENR |= BOARD_WIFI_SPI == 3 ? 1u << 15 : 1u << 14;
    (void)RCC_APB1ENR;
#endif
    SPI_CR1(WSPI) = 0;
    /* SSM SSI, BR, MSTR, SPE; CPOL = CPHA = 0 */
    SPI_CR1(WSPI) = (1u << 9) | (1u << 8) | (WSPI_BR << 3) | (1u << 2) | (1u << 6);
}

void winc_select(void *ctx, int on)
{
    (void)ctx;
    w_write(w_cs, on ? 0 : 1);
}

static uint8_t w_byte(uint8_t b)
{
    uint32_t t;

    for (t = 0; !(SPI_SR(WSPI) & 2u) && t < 100000u; t++)     /* TXE */
        ;
    SPI_DR(WSPI) = b;
    for (t = 0; !(SPI_SR(WSPI) & 1u) && t < 100000u; t++)     /* RXNE */
        ;
    return (uint8_t)SPI_DR(WSPI);
}

void winc_xfer(void *ctx, const unsigned char *tx, unsigned char *rx, size_t n)
{
    size_t i;
    uint8_t r;

    (void)ctx;
    for (i = 0; i < n; i++) {
        r = w_byte(tx ? tx[i] : 0u);
        if (rx)
            rx[i] = r;
    }
}

void winc_reset(void *ctx, int level)
{
    (void)ctx;
    w_write(w_rst, level);
}

int winc_irq(void *ctx)
{
    (void)ctx;
    return w_irq.port ? !((GPIO_IDR(w_irq.port) >> w_irq.bit) & 1u) : 0;
}

#endif /* BOARD_WIFI_SPI */
