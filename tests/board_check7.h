/* board_check7.h - host checks of one STM32F7 board header (src/boards/<name>/board.h):
 * the factory tune, the pin map and the chip wiring tables (src/boards/shared/smart.h).
 * A test file includes this, then the board.h, then calls BOARD7_CHECK(). Ports are
 * stand-in numbers; only distinctness and the alternate-function tables below matter.
 *
 * What it checks (the "pin-conflict check" of the F7 boards):
 *  - the factory tune is accepted and every output it assigns exists;
 *  - every output slot is an MCU pin or (PIN_NONE) a chip-only channel with an entry in
 *    BOARD_SMART_OUTS; smart entries name an existing chip, a channel the chip has, and
 *    each chip channel is used once; a direct slot's pin is the chip's input for it;
 *  - no MCU pin is used twice, over outputs, inputs, LEDs, CAN, SD, chip chip-selects,
 *    chip enables, the ETB bridges, BOARD_EXTRA_PINS, and the ADC1 pins of the analog inputs;
 *  - the pins driven high from reset are no pin driven low from reset, no chip select (the control pins) and no ETB pin;
 *  - the chips chips.c runs: all on the board's chip bus, which is not the SD card's and has the alternate function the
 *    platform selects, chip selects high from reset, as many of each kind as the firmware is built for;
 *  - the tune's board switches (BOARD_CONTROLS) leave the pins at their reset levels with the factory tune;
 *  - every year preset on the board passes the tune check, keeps those levels, the board's sensor curves and the outputs
 *    the tune had, and is the preset's car and not the engine the board's factory tune names;
 *  - the trigger and frequency inputs are on different EXTI lines;
 *  - the CAN, SD (SPI) and knock pins have the alternate function / ADC3 channel the platform
 *    code selects for them. */
#ifndef BOARD_CHECK7_H
#define BOARD_CHECK7_H

#include <stdio.h>
#include <string.h>
#include "t.h"
#include "ce_cfg.h"

typedef struct pin { unsigned long port; unsigned bit; } pin;
#define PIN_NONE { 0UL, 0u }
#define GPIOA 1UL
#define GPIOB 2UL
#define GPIOC 3UL
#define GPIOD 4UL
#define GPIOE 5UL
#define GPIOF 6UL
#define GPIOG 7UL
#define GPIOH 8UL
#define GPIOI 9UL

#include "../src/boards/shared/smart.h"

static int b7_same(pin a, pin b)
{
    return a.port != 0UL && a.port == b.port && a.bit == b.bit;
}

static int b7_valid(pin a)
{
    return a.port >= 1UL && a.port <= 9UL && a.bit < 16u;
}

/* highest channel number of each chip kind (rusEFI's numbering); the lowest is 0 for the
   TLE9104 and MC33810, 1 for the TLE8888 and TLE6240 */
static int b7_ch_ok(int kind, int ch)
{
    switch (kind) {
    case CHIP_TLE9104: return ch >= 0 && ch <= 3;
    case CHIP_MC33810: return ch >= 0 && ch <= 7;
    case CHIP_TLE8888: return ch >= 1 && ch <= 28;
    case CHIP_TLE6240: return ch >= 1 && ch <= 16;
    default: return 0;
    }
}

/* ADC1 channel 0..15 -> pin */
static pin b7_adc1_pin(unsigned ch)
{
    pin p;

    p.port = ch <= 7u ? GPIOA : (ch <= 9u ? GPIOB : GPIOC);
    p.bit = ch <= 7u ? ch : (ch <= 9u ? ch - 8u : ch - 10u);
    return p;
}

/* ADC3 channel -> pin (RM0410 table: IN0-3 PA0-3, IN4-8 PF6-10, IN9 PF3, IN10-13 PC0-3,
   IN14 PF4, IN15 PF5) */
static pin b7_adc3_pin(unsigned ch)
{
    pin p;

    p.port = GPIOA;
    p.bit = 0u;
    if (ch <= 3u) {
        p.bit = ch;
    } else if (ch <= 8u) {
        p.port = GPIOF;
        p.bit = ch + 2u;
    } else if (ch == 9u) {
        p.port = GPIOF;
        p.bit = 3u;
    } else if (ch <= 13u) {
        p.port = GPIOC;
        p.bit = ch - 10u;
    } else {
        p.port = GPIOF;
        p.bit = ch == 14u ? 4u : 5u;
    }
    return p;
}

/* is p one of the (port, bit) pairs; list ends with port 0 */
static int b7_in(pin p, const unsigned long *pb)
{
    int i;

    for (i = 0; pb[i] != 0UL; i += 2)
        if (p.port == pb[i] && p.bit == (unsigned)pb[i + 1])
            return 1;
    return 0;
}

typedef struct b7_in_t {
    const pin *outs; int nout;
    const board_smart_out *sm; int nsm;
    const board_chip *ch; int nch;
    const board_etb *etb; int netb;
    const pin *others; int nother;
    const pin *exti; int nexti;
    const pin *safe_hi; int nsafe;
    const pin *init_hi; int ninit;   /* BOARD_INIT_HIGH */
    const pin *safe_lo; int nlow;    /* BOARD_SAFE_LOW */
    int chspi; pin ch_sck, ch_miso, ch_mosi;   /* BOARD_CHIPS_SPI (0: the chips are data only) and its pins */
    const unsigned char *chcount;    /* the CE_CHIPS_* counts, by kind */
    const pin *hid; int nhid;        /* Hellen board-ID resistor pins */
    const pin *inputs; int ninputs;  /* input pins (switches, knock, crank ...) */
    const unsigned char *adc; int nadc;
    pin knock; unsigned knock_ch;
    int can; pin can_rx, can_tx;
    int sd; pin sd_sck, sd_miso, sd_mosi, sd_cs;
} b7_in_t;

/* SPI bus n (1..3) on the pins periph.c and chips.c give their alternate function: AF5, AF5, AF6 */
static int b7_spi_ok(int n, pin sck, pin miso, pin mosi)
{
    static const unsigned long sck1[] = { GPIOA, 5, GPIOB, 3, 0, 0 };
    static const unsigned long miso1[] = { GPIOA, 6, GPIOB, 4, 0, 0 };
    static const unsigned long mosi1[] = { GPIOA, 7, GPIOB, 5, 0, 0 };
    static const unsigned long sck2[] = { GPIOB, 10, GPIOB, 13, GPIOD, 3, GPIOI, 1, 0, 0 };
    static const unsigned long miso2[] = { GPIOB, 14, GPIOC, 2, GPIOI, 2, 0, 0 };
    static const unsigned long mosi2[] = { GPIOB, 15, GPIOC, 3, GPIOI, 3, 0, 0 };
    static const unsigned long sck3[] = { GPIOB, 3, GPIOC, 10, 0, 0 };
    static const unsigned long miso3[] = { GPIOB, 4, GPIOC, 11, 0, 0 };
    static const unsigned long mosi3[] = { GPIOB, 5, GPIOC, 12, 0, 0 };

    if (n == 1)
        return b7_in(sck, sck1) && b7_in(miso, miso1) && b7_in(mosi, mosi1);
    if (n == 2)
        return b7_in(sck, sck2) && b7_in(miso, miso2) && b7_in(mosi, mosi2);
    return n == 3 && b7_in(sck, sck3) && b7_in(miso, miso3) && b7_in(mosi, mosi3);
}

static void b7_check(const char *name, const b7_in_t *b, ce_cfg *c)
{
    int i, j, k, n;
    p_u8 aux[CE_NAUX_PINS];
    const char *err = ce_cfg_check(c);
    unsigned long cnt[CHIP_NKINDS];

    if (err) {
        printf("  %s: factory tune refused: %s\n", name, err);
        CHECK(0);
    }
    CHECK(b->nout >= 1 && b->nout <= 32);
    for (k = 0; k < CE_MAXCYL; k++) {
        CHECK(c->inj_pin[k] <= b->nout);
        CHECK(c->ign_pin[k] <= b->nout);
    }
    ce_cfg_aux_pins(c, aux);
    for (k = 0; k < CE_NAUX_PINS; k++)
        CHECK(aux[k] <= b->nout);
    CHECK(c->pin_tach <= b->nout);

    /* chips: kinds, SPI buses, instance counts */
    for (k = 0; k < CHIP_NKINDS; k++)
        cnt[k] = 0UL;
    for (i = 0; i < b->nch; i++) {
        const board_chip *h = &b->ch[i];

        if (h->kind == 0)
            continue;
        CHECK(h->kind < CHIP_NKINDS);
        CHECK(h->spi >= 1 && h->spi <= 6);
        CHECK(b7_valid(h->cs));
        CHECK(h->inst == cnt[h->kind]);               /* instances 0, 1, 2... in order */
        cnt[h->kind]++;
        for (j = 0; j < i; j++)
            if (b->ch[j].kind != 0 && b7_same(b->ch[j].cs, h->cs)) {
                printf("  %s: chips %d and %d share a chip select\n", name, j, i);
                CHECK(0);
            }
    }

    /* outputs: MCU pin, or a chip-only slot */
    for (i = 0; i < b->nout; i++) {
        int smart = 0;

        for (k = 0; k < b->nsm; k++)
            if (b->sm[k].kind != 0 && b->sm[k].slot == i + 1)
                smart++;
        if (b7_valid(b->outs[i])) {
            for (j = i + 1; j < b->nout; j++)
                if (b7_same(b->outs[i], b->outs[j])) {
                    printf("  %s: outputs %d and %d are the same pin\n", name, i + 1, j + 1);
                    CHECK(0);
                }
            for (j = 0; j < b->nother; j++)
                if (b7_same(b->outs[i], b->others[j])) {
                    printf("  %s: output %d is also input/peripheral pin %d\n", name, i + 1, j);
                    CHECK(0);
                }
        } else {
            CHECK(b->outs[i].port == 0UL);
            if (smart != 1) {
                printf("  %s: output %d has no pin and no single chip channel\n", name, i + 1);
                CHECK(0);
            }
        }
        CHECK(smart <= 1);
    }
    for (i = 0; i < b->nother; i++)
        for (j = i + 1; j < b->nother; j++)
            if (b7_same(b->others[i], b->others[j])) {
                printf("  %s: pins %d and %d are the same\n", name, i, j);
                CHECK(0);
            }

    /* chip channels */
    for (i = 0; i < b->nsm; i++) {
        const board_smart_out *s = &b->sm[i];
        int found = 0;

        if (s->kind == 0)
            continue;
        CHECK(s->slot >= 1 && s->slot <= b->nout);
        CHECK(b7_ch_ok(s->kind, s->ch));
        for (j = i + 1; j < b->nsm; j++)
            if (b->sm[j].kind == s->kind && b->sm[j].inst == s->inst && b->sm[j].ch == s->ch) {
                printf("  %s: chip channel kind %d inst %d ch %d is used twice\n", name,
                       s->kind, s->inst, s->ch);
                CHECK(0);
            }
        for (j = 0; j < b->nch; j++) {
            const board_chip *h = &b->ch[j];

            if (h->kind != s->kind || h->inst != s->inst)
                continue;
            found = 1;
            if (s->direct) {
                pin o = b->outs[s->slot - 1];
                int mapped = 0;

                CHECK(b7_valid(o));
                for (k = 0; k < 8; k++)
                    if (b7_same(o, h->io[k]))
                        mapped = 1;
                CHECK(mapped);
                if (s->kind == CHIP_TLE9104)
                    CHECK(b7_same(o, h->io[s->ch]));
                if (s->kind == CHIP_MC33810)
                    CHECK(b7_same(o, h->io[s->ch]));
            }
        }
        CHECK(found);
        if (!s->direct)
            CHECK(b->outs[s->slot - 1].port == 0UL);
    }

    /* chip pins: io pins are either a slot's pin of the same chip or free, never an
       input or another peripheral's pin; cs / en / rst / aux1 are not output slots or
       other pins (en / rst / aux1 may be shared by the chips of one board) */
    for (i = 0; i < b->nch; i++) {
        const board_chip *h = &b->ch[i];
        pin sp[4];

        if (h->kind == 0)
            continue;
        sp[0] = h->cs; sp[1] = h->en; sp[2] = h->rst; sp[3] = h->aux1;
        for (k = 0; k < 4; k++) {
            if (!b7_valid(sp[k]))
                continue;
            for (j = 0; j < b->nout; j++)
                if (b7_same(sp[k], b->outs[j])) {
                    printf("  %s: chip %d control pin %d is output %d\n", name, i, k, j + 1);
                    CHECK(0);
                }
            for (j = 0; j < b->nother; j++)
                if (b7_same(sp[k], b->others[j])) {
                    printf("  %s: chip %d control pin %d is other pin %d\n", name, i, k, j);
                    CHECK(0);
                }
            for (j = 0; j < b->netb; j++)
                if (b7_same(sp[k], b->etb[j].pwm) || b7_same(sp[k], b->etb[j].dir) ||
                    b7_same(sp[k], b->etb[j].dis)) {
                    printf("  %s: chip %d control pin %d is an ETB pin\n", name, i, k);
                    CHECK(0);
                }
        }
        for (k = 0; k < 8; k++) {
            int is_out = 0;

            if (!b7_valid(h->io[k]))
                continue;
            for (j = 0; j < b->nout; j++)
                if (b7_same(h->io[k], b->outs[j])) {
                    int mine = 0;

                    for (n = 0; n < b->nsm; n++)
                        if (b->sm[n].slot == j + 1 && b->sm[n].kind == h->kind &&
                            b->sm[n].inst == h->inst && b->sm[n].direct)
                            mine = 1;
                    if (!mine) {
                        printf("  %s: chip %d input %d is output %d of something else\n", name,
                               i, k, j + 1);
                        CHECK(0);
                    }
                    is_out = 1;
                }
            for (j = 0; j < b->nother; j++)
                if (b7_same(h->io[k], b->others[j])) {
                    printf("  %s: chip %d input %d is other pin %d\n", name, i, k, j);
                    CHECK(0);
                }
            (void)is_out;
        }
        /* a chip select, and every pin of one chip, is not another chip's cs / io */
        for (j = 0; j < b->nch; j++) {
            if (j == i || b->ch[j].kind == 0)
                continue;
            if (b7_same(h->cs, b->ch[j].en) || b7_same(h->cs, b->ch[j].rst) ||
                b7_same(h->cs, b->ch[j].aux1)) {
                printf("  %s: chip %d select is chip %d's enable\n", name, i, j);
                CHECK(0);
            }
            for (k = 0; k < 8; k++)
                if (b7_same(h->cs, b->ch[j].io[k]) ||
                    (b7_valid(h->io[k]) && j < i && b7_same(h->io[k], b->ch[j].io[k]))) {
                    printf("  %s: chips %d and %d share a pin\n", name, i, j);
                    CHECK(0);
                }
        }
    }

    /* ETB bridges */
    for (i = 0; i < b->netb; i++) {
        pin e[3];

        e[0] = b->etb[i].pwm; e[1] = b->etb[i].dir; e[2] = b->etb[i].dis;
        if (!b7_valid(e[0]) && !b7_valid(e[1]) && !b7_valid(e[2]))
            continue;
        for (k = 0; k < 3; k++) {
            CHECK(b7_valid(e[k]));
            for (j = 0; j < b->nout; j++)
                CHECK(!b7_same(e[k], b->outs[j]));
            for (j = 0; j < b->nother; j++)
                CHECK(!b7_same(e[k], b->others[j]));
            for (j = 0; j < b->nch; j++) {
                CHECK(!b7_same(e[k], b->ch[j].cs));
                for (n = 0; n < 8; n++)
                    CHECK(!b7_same(e[k], b->ch[j].io[n]));
            }
            for (j = 0; j < 3; j++)
                if (j != k)
                    CHECK(!b7_same(e[k], e[j]));
            for (j = 0; j < i; j++)
                CHECK(!b7_same(e[k], b->etb[j].pwm) && !b7_same(e[k], b->etb[j].dir) &&
                      !b7_same(e[k], b->etb[j].dis));
        }
    }

    /* ADC1: ten channels 0..15, and their pins are used for nothing else */
    EQ(b->nadc, 10);
    for (i = 0; i < b->nadc; i++) {
        pin a;

        CHECK(b->adc[i] <= 15u);
        a = b7_adc1_pin(b->adc[i]);
        for (j = 0; j < b->nout; j++)
            if (b7_same(a, b->outs[j])) {
                printf("  %s: ADC channel %u is output %d\n", name, (unsigned)b->adc[i], j + 1);
                CHECK(0);
            }
        for (j = 0; j < b->nother; j++)
            if (b7_same(a, b->others[j])) {
                printf("  %s: ADC channel %u is other pin %d\n", name, (unsigned)b->adc[i], j);
                CHECK(0);
            }
        for (j = 0; j < b->nch; j++) {
            CHECK(!b7_same(a, b->ch[j].cs));
            CHECK(!b7_same(a, b->ch[j].en));
            CHECK(!b7_same(a, b->ch[j].rst));
            CHECK(!b7_same(a, b->ch[j].aux1));
            for (n = 0; n < 8; n++)
                CHECK(!b7_same(a, b->ch[j].io[n]));
        }
        for (j = 0; j < b->netb; j++)
            CHECK(!b7_same(a, b->etb[j].pwm) && !b7_same(a, b->etb[j].dir) &&
                  !b7_same(a, b->etb[j].dis));
    }

    /* pins held high from reset (deselected chips) are not output slots */
    for (i = 0; i < b->nsafe; i++) {
        if (!b7_valid(b->safe_hi[i]))
            continue;
        for (j = 0; j < b->nout; j++)
            CHECK(!b7_same(b->safe_hi[i], b->outs[j]));
        for (j = 0; j < b->nadc; j++)
            CHECK(!b7_same(b->safe_hi[i], b7_adc1_pin(b->adc[j])));
        for (j = 0; j < b->ninputs; j++)
            CHECK(!b7_same(b->safe_hi[i], b->inputs[j]));
        for (j = 0; j < b->nhid; j++)
            CHECK(!b7_same(b->safe_hi[i], b->hid[j]));
    }

    /* control pins driven high from reset (board-switched pull-ups) are not output slots,
       inputs or ADC pins either */
    for (i = 0; i < b->ninit; i++) {
        if (!b7_valid(b->init_hi[i]))
            continue;
        for (j = 0; j < b->nout; j++)
            CHECK(!b7_same(b->init_hi[i], b->outs[j]));
        for (j = 0; j < b->nadc; j++)
            CHECK(!b7_same(b->init_hi[i], b7_adc1_pin(b->adc[j])));
        for (j = 0; j < b->ninputs; j++)
            CHECK(!b7_same(b->init_hi[i], b->inputs[j]));
        for (j = 0; j < b->nhid; j++)
            CHECK(!b7_same(b->init_hi[i], b->hid[j]));
        for (j = 0; j < b->nlow; j++)
            CHECK(!b7_same(b->init_hi[i], b->safe_lo[j]));
        for (j = 0; j < b->nsafe; j++)
            CHECK(!b7_same(b->init_hi[i], b->safe_hi[j]));
        for (j = 0; j < b->nch; j++)
            CHECK(!b7_same(b->init_hi[i], b->ch[j].cs));
        for (j = 0; j < b->netb; j++)
            CHECK(!b7_same(b->init_hi[i], b->etb[j].pwm) && !b7_same(b->init_hi[i], b->etb[j].dir) &&
                  !b7_same(b->init_hi[i], b->etb[j].dis));
    }
    for (i = 0; i < b->nlow; i++)
        for (j = 0; j < b->nsafe; j++)
            CHECK(!b7_same(b->safe_lo[i], b->safe_hi[j]));

    /* the chips the platform runs */
    if (b->chspi != 0) {
        CHECK(b->chspi != b->sd);
        CHECK(b7_spi_ok(b->chspi, b->ch_sck, b->ch_miso, b->ch_mosi));
        for (i = 0; i < b->nch; i++) {
            int high = 0;

            EQ(b->ch[i].spi, b->chspi);
            for (j = 0; j < b->nsafe; j++)
                high |= b7_same(b->ch[i].cs, b->safe_hi[j]);
            CHECK(high);                               /* deselected from reset, and an output pin */
        }
        for (k = 1; k < CHIP_NKINDS; k++)
            if (k != CHIP_MC33972 && k != CHIP_MC33816)
                EQ(b->chcount[k], cnt[k]);
        for (i = 0; i < b->nsm; i++)
            CHECK(b->chcount[b->sm[i].kind] != 0);
    }

    /* the Hellen board-ID resistor pins are used for nothing else */
    for (i = 0; i < b->nhid; i++) {
        if (!b7_valid(b->hid[i]))
            continue;
        for (j = 0; j < b->nout; j++)
            CHECK(!b7_same(b->hid[i], b->outs[j]));
        for (j = 0; j < b->nother; j++)
            CHECK(!b7_same(b->hid[i], b->others[j]));
        for (j = 0; j < b->nadc; j++)
            CHECK(!b7_same(b->hid[i], b7_adc1_pin(b->adc[j])));
        for (j = 0; j < b->nch; j++) {
            CHECK(!b7_same(b->hid[i], b->ch[j].cs));
            CHECK(!b7_same(b->hid[i], b->ch[j].en));
            CHECK(!b7_same(b->hid[i], b->ch[j].rst));
            CHECK(!b7_same(b->hid[i], b->ch[j].aux1));
            for (n = 0; n < 8; n++)
                CHECK(!b7_same(b->hid[i], b->ch[j].io[n]));
        }
    }

    /* the pins that raise an EXTI interrupt are on different lines */
    for (i = 0; i < b->nexti; i++) {
        if (!b7_valid(b->exti[i]))
            continue;
        for (j = i + 1; j < b->nexti; j++)
            if (b7_valid(b->exti[j]) && b->exti[i].bit == b->exti[j].bit) {
                printf("  %s: inputs %d and %d are on the same EXTI line %u\n", name, i, j,
                       b->exti[i].bit);
                CHECK(0);
            }
    }
    CHECK(b7_valid(b->exti[0]));                       /* a crank input */

    /* knock: PIN_KNOCK is the ADC3 channel the platform samples */
    if (b7_valid(b->knock)) {
        CHECK(b->knock_ch <= 15u);
        CHECK(b7_same(b->knock, b7_adc3_pin(b->knock_ch)));
    }

    /* CAN: RM0410 alternate function 9 pins */
    if (b->can == 1) {
        static const unsigned long rx1[] = { GPIOD, 0, GPIOB, 8, GPIOA, 11, GPIOH, 14, GPIOI, 9, 0, 0 };
        static const unsigned long tx1[] = { GPIOD, 1, GPIOB, 9, GPIOA, 12, GPIOH, 13, 0, 0 };

        CHECK(b7_in(b->can_rx, rx1));
        CHECK(b7_in(b->can_tx, tx1));
    } else if (b->can == 2) {
        static const unsigned long rx2[] = { GPIOB, 12, GPIOB, 5, 0, 0 };
        static const unsigned long tx2[] = { GPIOB, 13, GPIOB, 6, 0, 0 };

        CHECK(b7_in(b->can_rx, rx2));
        CHECK(b7_in(b->can_tx, tx2));
    }

    /* SD card on SPI1 / SPI2 / SPI3 (periph.c: AF5, AF5, AF6) */
    if (b->sd == 1) {
        static const unsigned long sck[] = { GPIOA, 5, GPIOB, 3, 0, 0 };
        static const unsigned long miso[] = { GPIOA, 6, GPIOB, 4, 0, 0 };
        static const unsigned long mosi[] = { GPIOA, 7, GPIOB, 5, 0, 0 };

        CHECK(b7_in(b->sd_sck, sck) && b7_in(b->sd_miso, miso) && b7_in(b->sd_mosi, mosi));
    } else if (b->sd == 2) {
        static const unsigned long sck[] = { GPIOB, 10, GPIOB, 13, GPIOD, 3, GPIOI, 1, 0, 0 };
        static const unsigned long miso[] = { GPIOB, 14, GPIOC, 2, GPIOI, 2, 0, 0 };
        static const unsigned long mosi[] = { GPIOB, 15, GPIOC, 3, GPIOI, 3, 0, 0 };

        CHECK(b7_in(b->sd_sck, sck) && b7_in(b->sd_miso, miso) && b7_in(b->sd_mosi, mosi));
    } else if (b->sd == 3) {
        static const unsigned long sck[] = { GPIOB, 3, GPIOC, 10, 0, 0 };
        static const unsigned long miso[] = { GPIOB, 4, GPIOC, 11, 0, 0 };
        static const unsigned long mosi[] = { GPIOB, 5, GPIOC, 12, GPIOD, 6, 0, 0 };

        CHECK(b7_in(b->sd_sck, sck) && b7_in(b->sd_miso, miso) && b7_in(b->sd_mosi, mosi));
    }
}

#define N7(a) ((int)(sizeof(a) / sizeof((a)[0])))

/* expands in a function body after board.h. The safe-high chip selects must not be outputs
   or inputs either, which the "others" duplicate check covers when they are in
   BOARD_EXTRA_PINS or a chip's cs. */
/* year preset `p` on the board whose factory tune is `f`, as the TunerStudio command applies it; left in c */
static void b7_preset(ce_cfg *c, const ce_cfg *f, int p, void (*board)(ce_cfg *))
{
    static const unsigned char order[12] = { 1, 3, 4, 2, 0, 0, 0, 0, 0, 0, 0, 0 };
    const char *m;

    *c = *f;
    c->inj_pin[0] = f->inj_pin[1];             /* outputs the owner moved */
    c->inj_pin[1] = f->inj_pin[0];
    c->an_div = (p_u16)(f->an_div + 1);
    CHECK(!ce_cfg_preset_board(c, 0, board));
    EQ(c->an_div, f->an_div + 1);
    CHECK(ce_cfg_preset_board(c, p, board));
    m = ce_cfg_check(c);
    if (m)
        printf("preset %d: %s\n", p, m);
    CHECK(m == 0);
    EQ(c->year_preset, p);
    EQ(c->inj_pin[0], f->inj_pin[1]);
    EQ(c->inj_pin[1], f->inj_pin[0]);
    CHECK(memcmp(c->ign_pin, f->ign_pin, sizeof(c->ign_pin)) == 0);
    EQ(c->pin_mainrly, f->pin_mainrly);
    EQ(c->an_div, f->an_div + 1);
    EQ(c->vref, f->vref);
    CHECK(memcmp(c->clt_mv, f->clt_mv, sizeof(c->clt_mv)) == 0);
    CHECK(memcmp(c->clt_t, f->clt_t, sizeof(c->clt_t)) == 0);
    CHECK(memcmp(c->iat_mv, f->iat_mv, sizeof(c->iat_mv)) == 0);
    CHECK(memcmp(c->iat_t, f->iat_t, sizeof(c->iat_t)) == 0);
    EQ(c->map_v1, f->map_v1);
    EQ(c->tps_v1, f->tps_v1);
    EQ(c->cylinders, 4);
    CHECK(memcmp(c->firing_order, order, sizeof(order)) == 0);
    EQ(c->displacement_cc, p == CE_PRESET_NA6 ? 1597 : 1839);
    EQ(c->ign_mode, CE_IGN_WASTED);
    EQ(c->inj_mode, p == CE_PRESET_NA6 ? CE_INJ_BATCH : CE_INJ_SEQ);
}

#define BOARD7_CHECK() do { \
        static const pin outs_[] = BOARD_OUTS; \
        static const board_smart_out sm_[] = B7_SMART; \
        static const board_chip ch_[] = B7_CHIPS; \
        static const board_etb etb_[] = B7_ETBS; \
        static const pin exti_[] = { PIN_CRANK, PIN_CAM, B7_VSS B7_FLEX PIN_NONE }; \
        static const pin others_[] = { PIN_CRANK, PIN_CAM, B7_VSS B7_FLEX B7_SWAC B7_SWCLU \
                                       B7_N2O B7_KNOCKPIN B7_DRV B7_PWR B7_LEDS B7_CANPINS \
                                       B7_SDPINS B7_EXTRA PIN_NONE }; \
        static const pin safe_[] = B7_SAFEHI; \
        static const pin inithi_[] = B7_INITHI; \
        static const pin safelo_[] = B7_SAFELO; \
        static const unsigned char chcount_[] = B7_CHCOUNT; \
        static const pin hid_[] = B7_HID; \
        static const pin inputs_[] = { PIN_CRANK, PIN_CAM, B7_VSS B7_FLEX B7_SWAC B7_SWCLU \
                                       B7_N2O B7_KNOCKPIN PIN_NONE }; \
        static const unsigned char adc_[] = BOARD_ADC_CH; \
        static b7_in_t in_; \
        static ce_cfg c_, cp_; \
        int p_; \
        ce_cfg_defaults(&c_); \
        BOARD_TUNE_DEFAULTS(&c_); \
        in_.outs = outs_; in_.nout = N7(outs_); \
        in_.sm = sm_; in_.nsm = N7(sm_); \
        in_.ch = ch_; in_.nch = N7(ch_); \
        in_.etb = etb_; in_.netb = N7(etb_); \
        in_.others = others_; in_.nother = N7(others_) - 1; \
        in_.exti = exti_; in_.nexti = N7(exti_) - 1; \
        in_.safe_hi = safe_; in_.nsafe = N7(safe_); \
        in_.init_hi = inithi_; in_.ninit = N7(inithi_); \
        in_.safe_lo = safelo_; in_.nlow = N7(safelo_); \
        in_.chspi = B7_CHSPI; in_.chcount = chcount_; \
        { static const pin a_ = B7_CHSCK, b_ = B7_CHMISO, c2_ = B7_CHMOSI; \
          in_.ch_sck = a_; in_.ch_miso = b_; in_.ch_mosi = c2_; } \
        in_.hid = hid_; in_.nhid = N7(hid_); \
        in_.inputs = inputs_; in_.ninputs = N7(inputs_) - 1; \
        in_.adc = adc_; in_.nadc = N7(adc_); \
        { static const pin kn_ = B7_KNOCK; in_.knock = kn_; } \
        in_.knock_ch = B7_KNOCKCH; \
        in_.can = B7_CAN; \
        { static const pin rx_ = B7_CANRX, tx_ = B7_CANTX; in_.can_rx = rx_; in_.can_tx = tx_; } \
        in_.sd = B7_SD; \
        { static const pin a_ = B7_SDSCK, b_ = B7_SDMISO, c2_ = B7_SDMOSI, d_ = B7_SDCS; \
          in_.sd_sck = a_; in_.sd_miso = b_; in_.sd_mosi = c2_; in_.sd_cs = d_; } \
        b7_check(BOARD_NAME, &in_, &c_); \
        B7_CONTROLS(&c_, inithi_, N7(inithi_), safelo_, N7(safelo_), outs_, N7(outs_)); \
        for (p_ = 1; p_ <= CE_NPRESETS; p_++) { \
            b7_preset(&cp_, &c_, p_, b7_board); \
            B7_CONTROLS(&cp_, inithi_, N7(inithi_), safelo_, N7(safelo_), outs_, N7(outs_)); \
        } \
    } while (0)

#endif
