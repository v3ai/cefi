/* smart.h - how a board header describes its smart output chips (TLE9104, MC33810, MC33816,
 * TLE8888, TLE6240, MC33972) and its ETB H-bridges, as data. Included by a board.h after
 * board_cfg.h (platform) or board_check.h (host test) has defined `pin`, PIN_NONE and GPIOx.
 *
 * The drivers are src/core/ce_chips.h (TLE8888, TLE9104, MC33810, L9779, TLE6240); the
 * platform's chips.c gives them the SPI bus and the pins named here. A slot that belongs to
 * a chip is driven by its direct MCU pin when it has one (rusEFI's `direct_io` /
 * `direct_gpio`), at the level the chip wants (CHIP_LOW_ON), else over SPI.
 *
 * Besides BOARD_CHIPS and BOARD_SMART_OUTS such a board defines BOARD_CHIPS_SPI (the bus, 1..3)
 * and PIN_CHIPS_SCK / MISO / MOSI, and, as plain digits for build.sh, the CE_CHIPS_* counts of
 * ce_chips.h.
 *
 * rusEFI source of the model: hw_layer/drivers/gpio/{tle9104,mc33810,mc33816,tle8888,
 * tle6240,mc33972}.h and hw_layer/smart_gpio.cpp, at 4185dc5. */
#ifndef BOARD_SMART_H
#define BOARD_SMART_H

/* chip kinds; channel numbering is rusEFI's Gpio::<CHIP>_<n> numbering */
#define CHIP_TLE9104 1      /* OUT_0..3 (inst = rusEFI's TLE9104_<inst>_OUT_<ch>) */
#define CHIP_MC33810 2      /* OUT_0..3 = ch 0..3 (injectors), GD_0..3 = ch 4..7 (ignition) */
#define CHIP_TLE8888 3      /* TLE8888_PIN_1..28 = ch 1..28 */
#define CHIP_TLE6240 4      /* TLE6240_PIN_1..16 = ch 1..16 */
#define CHIP_MC33972 5      /* 22 switch inputs, MC33972_PIN_1..22 (no outputs) */
#define CHIP_MC33816 6      /* GDI controller: SPI + RSTB, DRIVEN, FLAG0 pins (no outputs) */
#define CHIP_L9779   7      /* OUT_0..32 (ce_l9779.h) */
#define CHIP_NKINDS  8

/* the chip's channel as its driver numbers it (ce_chips_write): from 0 */
#define CHIP_PIN(kind, ch) ((unsigned)(ch) - ((kind) == CHIP_TLE8888 || (kind) == CHIP_TLE6240 ? 1u : 0u))
/* the direct input turns the output on when it is low (rusEFI tle9104.cpp writePad: "Inverted since TLE9104 is
   active low"); the other chips' inputs are active high */
#define CHIP_LOW_ON(kind) ((kind) == CHIP_TLE9104)
/* the chip shifts its frames least significant bit first (smart_gpio.cpp tle8888_cfg: SPI_CR1_LSBFIRST) */
#define CHIP_LSB_FIRST(kind) ((kind) == CHIP_TLE8888)

/* one chip: where it sits. spi = SPI bus number 1..6 (STM32 SPIx). For the MC33816
   rst is RSTB, en is DRIVEN, aux1 is FLAG0; for the MC33810 aux1 is the SCK pin the
   driver also wants, for the TLE9104 rst is RESN. io[] are the MCU pins wired to the
   chip's direct inputs, in the chip's channel order (rusEFI's direct_io / direct_gpio). */
typedef struct board_chip {
    unsigned char kind;
    unsigned char inst;
    unsigned char spi;
    pin cs, en, rst, aux1;
    pin io[8];
} board_chip;

/* a board output slot that is a chip channel. direct = 1: the slot's MCU pin (in
   BOARD_OUTS) is wired to the chip's input; direct = 0: SPI-only channel, the slot's
   BOARD_OUTS entry is PIN_NONE (the hardware layer ignores a port-0 pin). */
typedef struct board_smart_out {
    unsigned char slot;     /* 1..n, as the tune numbers outputs */
    unsigned char kind;
    unsigned char inst;
    unsigned char ch;
    unsigned char direct;
} board_smart_out;

/* an ETB H-bridge (TLE9201 / DC motor driver) on MCU pins, rusEFI's setupTLE9201(pwm,
   dir, disable); stepper = 1 when the same pins can run a stepper idle valve */
typedef struct board_etb {
    pin pwm, dir, dis;
} board_etb;

/* the driver's direct input (ce_chips' CE_CHIPS_PIN_IO(i)) behind board_chip.io[k], and back. The TLE8888 driver numbers
   rusEFI's direct_gpio[] (smart_gpio.cpp tle8888_cfg): 0..3 IN1..IN4 (OUT1..OUT4), 4..7 IN5..IN8 (IGN1..IGN4), 8..11 the
   remappable IN9..IN12; a board's io[4..7] are IN9..IN12 (no board wires IN5..IN8). The other chips' inputs are io[] in
   order. CHIP_INPUT_IO is -1 for an input no io[] entry can name. */
#define CHIP_IO_INPUT(kind, k) ((unsigned)(k) + ((kind) == CHIP_TLE8888 && (unsigned)(k) >= 4u ? 4u : 0u))
#define CHIP_INPUT_IO(kind, i) ((kind) == CHIP_TLE8888 ? \
    ((unsigned)(i) < 4u ? (int)(i) : (unsigned)(i) >= 8u && (unsigned)(i) < 12u ? (int)(i) - 4 : -1) : \
    ((unsigned)(i) < 8u ? (int)(i) : -1))
/* ce_chip_wire.io of a board_chip: bit CHIP_IO_INPUT(kind, k) for each fitted io[k] */
#define CHIP_IO_BIT_(bc, k) ((bc).io[k].port != 0u ? 1u << CHIP_IO_INPUT((bc).kind, k) : 0u)
#define CHIP_WIRE_IO(bc) (CHIP_IO_BIT_(bc, 0) | CHIP_IO_BIT_(bc, 1) | CHIP_IO_BIT_(bc, 2) | CHIP_IO_BIT_(bc, 3) | \
    CHIP_IO_BIT_(bc, 4) | CHIP_IO_BIT_(bc, 5) | CHIP_IO_BIT_(bc, 6) | CHIP_IO_BIT_(bc, 7))
/* the ce_chip_wire (ce_chips.h) of a board_chip, as the platform's chips.c and the host board checks build it */
#define CHIP_WIRE_FILL(w, bc) do { \
        (w).kind = (bc).kind; \
        (w).inst = (bc).inst; \
        (w).en = (p_u8)((bc).en.port != 0u); \
        (w).rst = (p_u8)((bc).rst.port != 0u); \
        (w).aux = (p_u8)((bc).aux1.port != 0u); \
        (w).io = (p_u16)CHIP_WIRE_IO(bc); \
    } while (0)

/* io[] filler: IO4(a,b,c,d), IO8(a..h); NO8 for a chip without direct inputs */
#define IO2(a, b) { a, b, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE }
#define IO4(a, b, c, d) { a, b, c, d, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE }
#define IO8(a, b, c, d, e, f, g, h) { a, b, c, d, e, f, g, h }
#define IO0 { PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE }

#endif
