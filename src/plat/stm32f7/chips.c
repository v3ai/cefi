/* chips.c - the smart driver chips of a board (BOARD_CHIPS in its board.h, shared/smart.h): the hardware calls
 * ce_chips.h needs (SPI frames, chip selects, enable and direct input pins, the interrupt lock) and the one ce_chips
 * object. Platform code (C99), registers per ST RM0410: src/plat/stm32f4/chips.c with the F7's SPI (the frame size is in
 * CR2, the data register takes halfwords). A board without BOARD_CHIPS compiles to nothing.
 *
 * The frames are polled: rusEFI's drivers exchange them in their own threads, here the 1 kHz loop does (ce_chips_step).
 * One takes 16 clocks: 2.4 us at SPI1's 6.75 MHz, 4.7 us at SPI2/3's 3.4 MHz (the bus clock / 16, as rusEFI's
 * smart_gpio.cpp and the boards' board_configuration.cpp; a board that does it otherwise defines BOARD_CHIPS_BR and
 * BOARD_CHIPS_CPHA). The buses are the chips' own: no board shares one with the SD card (checked below). */
#include "board_cfg.h"
#include "hw.h"

#ifdef HW_HAVE_CHIPS

#include "ce_chips.h"

#if defined(BOARD_SD_SPI) && BOARD_SD_SPI && defined(BOARD_CHIPS_SPI) && BOARD_SD_SPI == BOARD_CHIPS_SPI
#error "the smart chips and the SD card must not share an SPI bus"
#endif

/* the clock divider (2 << n) and phase of the chips' bus */
#ifndef BOARD_CHIPS_BR
#define BOARD_CHIPS_BR 3u
#endif
#ifndef BOARD_CHIPS_CPHA
#define BOARD_CHIPS_CPHA 1u
#endif

static const board_chip wires[] = BOARD_CHIPS;
#define N_WIRES (sizeof(wires) / sizeof(wires[0]))
static const board_smart_out slots[] = BOARD_SMART_OUTS;
#define N_SLOTS (sizeof(slots) / sizeof(slots[0]))
static const pin p_sck = PIN_CHIPS_SCK, p_miso = PIN_CHIPS_MISO, p_mosi = PIN_CHIPS_MOSI;

static ce_chips chips;                         /* sized by the board's CE_CHIPS_* (ce_chips.h) */
static uint16_t rx_word[N_WIRES];              /* the word of each chip's last frame */

#define SPI_T(b) ((b) == 1 ? SPI1_BASE : (b) == 2 ? SPI2_BASE : SPI3_BASE)
#define SPIC SPI_T(BOARD_CHIPS_SPI)
#define CR1_BASE ((1u << 9) | (1u << 8) | (BOARD_CHIPS_BR << 3) | (1u << 2) | BOARD_CHIPS_CPHA)   /* SSM, SSI, BR, MSTR, CPHA */
#define CR1_SPE (1u << 6)
#define CR1_LSB (1u << 7)

static void put(pin p, int on)
{
    if (p.port)
        GPIO_BSRR(p.port) = on ? (1u << p.bit) : (1u << (p.bit + 16u));
}

static void alt(pin p, uint32_t pull)
{
    uint32_t s2 = 2u * p.bit, s4 = 4u * (p.bit & 7u), af = BOARD_CHIPS_SPI == 3 ? 6u : 5u;

    if (p.bit < 8u)
        GPIO_AFRL(p.port) = (GPIO_AFRL(p.port) & ~(0xFu << s4)) | (af << s4);
    else
        GPIO_AFRH(p.port) = (GPIO_AFRH(p.port) & ~(0xFu << s4)) | (af << s4);
    GPIO_OTYPER(p.port) &= ~(1u << p.bit);
    GPIO_OSPEEDR(p.port) = (GPIO_OSPEEDR(p.port) & ~(3u << s2)) | (2u << s2);
    GPIO_PUPDR(p.port) = (GPIO_PUPDR(p.port) & ~(3u << s2)) | (pull << s2);
    GPIO_MODER(p.port) = (GPIO_MODER(p.port) & ~(3u << s2)) | (2u << s2);
}

static int wire_of(unsigned kind, unsigned inst)
{
    unsigned i;

    for (i = 0; i < N_WIRES; i++)
        if (wires[i].kind == kind && wires[i].inst == inst)
            return (int)i;
    return -1;
}

static pin which_pin(unsigned kind, unsigned inst, unsigned which)
{
    static const pin none = PIN_NONE;
    int w = wire_of(kind, inst);

    if (w < 0)
        return none;
    if (which == CE_CHIPS_PIN_EN)
        return wires[w].en;
    if (which == CE_CHIPS_PIN_RST)
        return wires[w].rst;
    if (which == CE_CHIPS_PIN_AUX)
        return wires[w].aux1;
    return which >= CE_CHIPS_PIN_IO(0) && which < CE_CHIPS_PIN_IO(8) ? wires[w].io[which - CE_CHIPS_PIN_IO(0)] : none;
}

/* one polled frame; the chip's bit order is set with its chip select still high */
static int io_xfer(void *ctx, unsigned kind, unsigned inst, p_u16 tx)
{
    int w = wire_of(kind, inst);
    uint32_t cr1 = CR1_BASE | (CHIP_LSB_FIRST(kind) ? CR1_LSB : 0u), t;

    (void)ctx;
    if (w < 0)
        return 1;
    if ((SPI_CR1(SPIC) & ~CR1_SPE) != cr1) {
        SPI_CR1(SPIC) = cr1;                   /* SPE off to change the order */
        SPI_CR1(SPIC) = cr1 | CR1_SPE;
    }
    (void)SPI_DR16(SPIC);
    put(wires[w].cs, 0);
    SPI_DR16(SPIC) = tx;
    for (t = 0; !(SPI_SR(SPIC) & 1u) && t < 10000u; t++)      /* RXNE */
        ;
    rx_word[w] = (SPI_SR(SPIC) & 1u) ? SPI_DR16(SPIC) : 0xFFFFu;
    for (t = 0; (SPI_SR(SPIC) & (1u << 7)) && t < 10000u; t++)  /* BSY */
        ;
    put(wires[w].cs, 1);
    for (t = 0; t < 80u; t++)                  /* the chip select's high time before the next frame, about 1 us */
        __asm__ volatile ("nop");
    return 0;
}

static int io_done(void *ctx, unsigned kind, unsigned inst, p_u16 *rx)
{
    int w = wire_of(kind, inst);

    (void)ctx;
    *rx = w < 0 ? 0xFFFFu : rx_word[w];
    return 1;
}

static void io_pin(void *ctx, unsigned kind, unsigned inst, unsigned which, int level)
{
    (void)ctx;
    put(which_pin(kind, inst, which), level);
}

static void io_pin_out(void *ctx, unsigned kind, unsigned inst, unsigned which)
{
    pin p = which_pin(kind, inst, which);
    uint32_t s2 = 2u * p.bit;

    (void)ctx;
    if (!p.port)
        return;
    GPIO_OTYPER(p.port) &= ~(1u << p.bit);
    GPIO_PUPDR(p.port) &= ~(3u << s2);
    GPIO_MODER(p.port) = (GPIO_MODER(p.port) & ~(3u << s2)) | (1u << s2);
}

/* ce_chips_write is called from the output timer interrupt and from the main loop */
static void io_lock(void *ctx, int begin)
{
    static uint32_t pm;
    uint32_t now;

    (void)ctx;
    if (begin) {
        __asm__ volatile ("mrs %0, primask\n\tcpsid i" : "=r" (now) :: "memory");
        pm = now;
    } else {
        now = pm;
        __asm__ volatile ("msr primask, %0" :: "r" (now) : "memory");
    }
}

static const ce_chips_io io = {
    0, io_xfer, io_done, io_pin, io_pin_out, io_lock, 0, 0, 0, 0, 0, 0
};

/* after the tune is loaded (the drivers read their settings from it) and before the outputs are mapped. The first frames,
   resets and enables go out from hw_chips_step. */
const struct ce_chips *hw_chips_init(const struct ce_cfg *c)
{
    unsigned i, k;

    if (BOARD_CHIPS_SPI == 1) {
        RCC_APB2ENR |= 1u << 12;
        (void)RCC_APB2ENR;
    } else {
        RCC_APB1ENR |= BOARD_CHIPS_SPI == 3 ? 1u << 15 : 1u << 14;
        (void)RCC_APB1ENR;
    }
    alt(p_sck, 0u);
    alt(p_miso, 1u);                           /* pull-up: no chip answers as 0xFFFF */
    alt(p_mosi, 0u);
    SPI_CR1(SPIC) = 0;
    SPI_CR2(SPIC) = 15u << 8;                  /* DS: 16 bits; FRXTH 0: RXNE at a whole frame */
    ce_chips_init(&chips, c, &io);
    for (i = 0; i < N_WIRES; i++) {
        ce_chip_wire w = { 0 };

        w.kind = wires[i].kind;
        w.inst = wires[i].inst;
        w.en = wires[i].en.port != 0u;
        w.rst = wires[i].rst.port != 0u;
        w.aux = wires[i].aux1.port != 0u;
        for (k = 0; k < 8u; k++)
            if (wires[i].io[k].port)
                w.io = (p_u16)(w.io | (1u << k));
        (void)ce_chips_add(&chips, &w, hw_us());
    }
    return &chips;
}

void hw_chips_step(uint32_t now_us, int ign_voltage, int cranking)
{
    ce_chips_step(&chips, now_us, ign_voltage, cranking);
}

/* a channel reached over SPI only: the level is kept by the driver and sent by its next step (within 1 ms) */
void hw_chips_out(unsigned slot, int on)
{
    unsigned i;

    for (i = 0; i < N_SLOTS; i++)
        if (slots[i].slot == slot) {
            (void)ce_chips_write(&chips, slots[i].kind, slots[i].inst, CHIP_PIN(slots[i].kind, slots[i].ch), on);
            return;
        }
}

#endif /* HW_HAVE_CHIPS */
