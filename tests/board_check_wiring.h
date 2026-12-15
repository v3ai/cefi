/* board_check_wiring.h - host checks of the wiring data of an STM32H7 board header: the
 * pins a smart chip or a peripheral driver will need (BOARD_WIRING_PINS) must be real pins,
 * clash with no output, input, LED, SD or CAN pin and with each other, and the SD card,
 * CAN and SPI pins must be pins that carry that peripheral's signal on the STM32H743 /
 * STM32H723 (ST datasheet DS12110 / DS13311 alternate function tables), so a typo in a
 * board header (a pin of the right name on the wrong port) is found without the chip.
 * Include after board_check.h, the board's board.h and board_check_post.h. */
#ifndef BOARD_CHECK_WIRING_H
#define BOARD_CHECK_WIRING_H

typedef struct { unsigned long port; unsigned bit; } wpin;   /* a table entry (the pin type is the board's) */
#define WP(p, b) { p, b }
#define IN_T(t, p) in_table(t, (int)(sizeof(t) / sizeof((t)[0])), p)

/* is the pin one of the n entries of a table */
static int in_table(const wpin *t, int n, pin p)
{
    int i;
    for (i = 0; i < n; i++)
        if (t[i].port == p.port && t[i].bit == p.bit)
            return 1;
    return 0;
}

/* Signal pin tables of the H743 / H723 (the same on both, except FDCAN3 which only the H723 has):
   SPIn SCK / MISO / MOSI, FDCANn RX / TX, I2C SCL / SDA */
static const wpin SPI1_SCK[]  = { WP(GPIOA, 5), WP(GPIOB, 3), WP(GPIOG, 11) };
static const wpin SPI1_MISO[] = { WP(GPIOA, 6), WP(GPIOB, 4), WP(GPIOG, 9) };
static const wpin SPI1_MOSI[] = { WP(GPIOA, 7), WP(GPIOB, 5), WP(GPIOD, 7) };
static const wpin SPI2_SCK[]  = { WP(GPIOA, 9), WP(GPIOA, 12), WP(GPIOB, 10), WP(GPIOB, 13),
                                  WP(GPIOD, 3), WP(GPIOI, 1) };
static const wpin SPI2_MISO[] = { WP(GPIOB, 14), WP(GPIOC, 2), WP(GPIOI, 2) };
static const wpin SPI2_MOSI[] = { WP(GPIOB, 15), WP(GPIOC, 1), WP(GPIOC, 3), WP(GPIOI, 3) };
static const wpin SPI3_SCK[]  = { WP(GPIOB, 3), WP(GPIOC, 10) };
static const wpin SPI3_MISO[] = { WP(GPIOB, 4), WP(GPIOC, 11) };
static const wpin SPI3_MOSI[] = { WP(GPIOB, 2), WP(GPIOB, 5), WP(GPIOC, 12), WP(GPIOD, 6) };
static const wpin SPI4_SCK[]  = { WP(GPIOE, 2), WP(GPIOE, 12) };
static const wpin SPI4_MISO[] = { WP(GPIOE, 5), WP(GPIOE, 13) };
static const wpin SPI4_MOSI[] = { WP(GPIOE, 6), WP(GPIOE, 14) };
static const wpin SPI5_SCK[]  = { WP(GPIOF, 7), WP(GPIOH, 6) };
static const wpin SPI5_MISO[] = { WP(GPIOF, 8), WP(GPIOH, 7) };
static const wpin SPI5_MOSI[] = { WP(GPIOF, 9), WP(GPIOF, 11) };
static const wpin CAN1_RX[] = { WP(GPIOA, 11), WP(GPIOB, 8), WP(GPIOD, 0), WP(GPIOH, 14) };
static const wpin CAN1_TX[] = { WP(GPIOA, 12), WP(GPIOB, 9), WP(GPIOD, 1), WP(GPIOH, 13) };
static const wpin CAN2_RX[] = { WP(GPIOB, 5), WP(GPIOB, 12) };
static const wpin CAN2_TX[] = { WP(GPIOB, 6), WP(GPIOB, 13) };
/* FDCAN3: H723 only (the H743 has two FDCAN) */
static const wpin CAN3_RX[] = { WP(GPIOD, 12), WP(GPIOF, 6), WP(GPIOG, 10) };
static const wpin CAN3_TX[] = { WP(GPIOD, 13), WP(GPIOF, 7), WP(GPIOG, 9) };
/* USART2 (AF7): TX PA2 / PD5, RX PA3 / PD6 */
static const wpin USART2_TX[] = { WP(GPIOA, 2), WP(GPIOD, 5) };
static const wpin USART2_RX[] = { WP(GPIOA, 3), WP(GPIOD, 6) };
/* I2C (AF4; I2C4 also AF6 on PB6..PB9), per instance: an SCL of one instance with the SDA of another is a typo */
static const wpin I2C1_SCL[] = { WP(GPIOB, 6), WP(GPIOB, 8) };
static const wpin I2C1_SDA[] = { WP(GPIOB, 7), WP(GPIOB, 9) };
static const wpin I2C2_SCL[] = { WP(GPIOB, 10), WP(GPIOF, 1), WP(GPIOH, 4) };
static const wpin I2C2_SDA[] = { WP(GPIOB, 11), WP(GPIOF, 0), WP(GPIOH, 5) };
static const wpin I2C3_SCL[] = { WP(GPIOA, 8), WP(GPIOH, 7) };
static const wpin I2C3_SDA[] = { WP(GPIOC, 9), WP(GPIOH, 8) };
static const wpin I2C4_SCL[] = { WP(GPIOB, 6), WP(GPIOB, 8), WP(GPIOD, 12), WP(GPIOF, 14),
                                 WP(GPIOH, 11) };
static const wpin I2C4_SDA[] = { WP(GPIOB, 7), WP(GPIOB, 9), WP(GPIOD, 13), WP(GPIOF, 15),
                                 WP(GPIOH, 12) };

/* does the pin carry the named signal ("SPI3_SCK", "CAN1_RX", "I2C2_SCL", ...) */
static int sig_ok(const char *sig, pin p)
{
    struct { const char *n; const wpin *t; int k; } const tab[] = {
#define SIG(n) { #n, n, (int)(sizeof(n) / sizeof((n)[0])) }
        SIG(SPI1_SCK), SIG(SPI1_MISO), SIG(SPI1_MOSI), SIG(SPI2_SCK), SIG(SPI2_MISO),
        SIG(SPI2_MOSI), SIG(SPI3_SCK), SIG(SPI3_MISO), SIG(SPI3_MOSI), SIG(SPI4_SCK),
        SIG(SPI4_MISO), SIG(SPI4_MOSI), SIG(SPI5_SCK), SIG(SPI5_MISO), SIG(SPI5_MOSI),
        SIG(CAN1_RX), SIG(CAN1_TX), SIG(CAN2_RX), SIG(CAN2_TX), SIG(CAN3_RX), SIG(CAN3_TX),
        SIG(USART2_TX), SIG(USART2_RX), SIG(I2C1_SCL), SIG(I2C1_SDA), SIG(I2C2_SCL), SIG(I2C2_SDA),
        SIG(I2C3_SCL), SIG(I2C3_SDA), SIG(I2C4_SCL), SIG(I2C4_SDA)
#undef SIG
    };
    int i;
    for (i = 0; i < (int)(sizeof(tab) / sizeof(tab[0])); i++) {
        const char *a = tab[i].n, *b = sig;
        while (*a != '\0' && *a == *b) {
            a++;
            b++;
        }
        if (*a == '\0' && *b == '\0')
            return in_table(tab[i].t, tab[i].k, p);
    }
    return 0;                                   /* no such signal */
}

/* SIGN(SPI, 3, SCK) is "SPI3_SCK" with the number a macro's value: the board's SD card
   and CAN instance */
#define SIGS_(a, n, s) #a #n "_" #s
#define SIGN(a, n, s) SIGS_(a, n, s)

/* every wiring pin: a real pin, none of the board's outputs / inputs / LEDs / SD / CAN pins,
   and no pin twice */
static void board_wiring_check(const char *name, const pin *outs, int nout, const pin *others, int nother,
                               const pin *w, int nw)
{
    int i, j;

    CHECK(nw >= 1);
    for (i = 0; i < nw; i++) {
        CHECK(w[i].port != 0UL && w[i].bit < 16u);
        for (j = 0; j < nout; j++)
            if (same_pin(w[i], outs[j])) {
                printf("  %s: wiring pin %d is output %d\n", name, i, j + 1);
                CHECK(0);
            }
        for (j = 0; j < nother; j++)
            if (same_pin(w[i], others[j])) {
                printf("  %s: wiring pin %d is also input/peripheral pin %d\n", name, i, j);
                CHECK(0);
            }
        for (j = i + 1; j < nw; j++)
            if (same_pin(w[i], w[j])) {
                printf("  %s: wiring pins %d and %d are the same\n", name, i, j);
                CHECK(0);
            }
    }
}

/* the trigger, cam, speed, flex, switch inputs each need an EXTI line of their own: the line
   is the pin's number (the platform leaves an input off whose line is taken) */
#define BOARD_EXTI_CHECK() do { \
        static const pin in_[] = { PIN_CRANK, PIN_CAM, PIN_VSS_ PIN_FLEX_ PIN_SW_AC_ \
                                   PIN_SW_CLU_ PIN_N2O_ PIN_NONE }; \
        int a_, b_; \
        for (a_ = 0; a_ < N_OF(in_); a_++) \
            for (b_ = a_ + 1; b_ < N_OF(in_); b_++) \
                if (in_[a_].port != 0UL && in_[b_].port != 0UL && in_[a_].bit == in_[b_].bit) { \
                    printf("  %s: inputs %d and %d share EXTI line %u\n", BOARD_NAME, a_, b_, in_[a_].bit); \
                    CHECK(0); \
                } \
    } while (0)

/* the board's analog inputs (BOARD_ADC_CH -> the ADC1 pin table of adc_pin.h) clash with no
   output, input, LED, SD, CAN or wiring pin, and its held-at-a-level pins (BOARD_SAFE_HIGH,
   PIN_PWR_EN) clash with no output, input, LED, SD, CAN or ADC pin and with each other (a
   held pin that is also listed in BOARD_WIRING_PINS is the same wire: allowed) */
static void board_adc_safe_check(const char *name, const pin *outs, int nout, const pin *others,
                                 int nother, const pin *w, int nw, const pin *adcp, int nadc,
                                 const pin *hold, int nhold)
{
    int i, j;

    for (i = 0; i < nadc; i++) {
        for (j = 0; j < nout; j++)
            if (same_pin(adcp[i], outs[j])) {
                printf("  %s: ADC input %d is output %d\n", name, i, j + 1);
                CHECK(0);
            }
        for (j = 0; j < nother; j++)
            if (same_pin(adcp[i], others[j])) {
                printf("  %s: ADC input %d is also input/peripheral pin %d\n", name, i, j);
                CHECK(0);
            }
        for (j = 0; j < nw; j++)
            if (same_pin(adcp[i], w[j])) {
                printf("  %s: ADC input %d is wiring pin %d\n", name, i, j);
                CHECK(0);
            }
    }
    for (i = 0; i < nhold; i++) {
        for (j = 0; j < nout; j++)
            if (same_pin(hold[i], outs[j])) {
                printf("  %s: held pin %d is output %d\n", name, i, j + 1);
                CHECK(0);
            }
        for (j = 0; j < nother; j++)
            if (same_pin(hold[i], others[j])) {
                printf("  %s: held pin %d is also input/peripheral pin %d\n", name, i, j);
                CHECK(0);
            }
        for (j = 0; j < nadc; j++)
            if (same_pin(hold[i], adcp[j])) {
                printf("  %s: held pin %d is ADC input %d\n", name, i, j);
                CHECK(0);
            }
        for (j = i + 1; j < nhold; j++)
            if (same_pin(hold[i], hold[j])) {
                printf("  %s: held pins %d and %d are the same\n", name, i, j);
                CHECK(0);
            }
    }
}

/* expands in a function body after board.h, board_check_post.h and adc_pin.h; the board
   defines BOARD_WIRING_PINS */
#define BOARD_WIRING_CHECK() do { \
        static const pin outs_w_[] = BOARD_OUTS; \
        static const pin others_w_[] = { PIN_CRANK, PIN_CAM, PIN_VSS_ PIN_FLEX_ PIN_SW_AC_ \
                                         PIN_SW_CLU_ PIN_N2O_ PIN_KNOCK_ PIN_DRV_EN_ \
                                         PIN_LEDS_ PIN_CAN_ PIN_SD_ PIN_NONE }; \
        static const pin wiring_[] = BOARD_WIRING_PINS; \
        static const pin adc1_w_[] = H743_ADC1_PINS; \
        static const unsigned char adcch_w_[] = BOARD_ADC_CH; \
        static const pin hold_[] = SAFE_HIGH_; \
        static const pin pwr_ = PWR_EN_; \
        pin adcp_[N_OF(adcch_w_)], hold2_[N_OF(hold_) + 1]; \
        int q_; \
        for (q_ = 0; q_ < N_OF(adcch_w_); q_++) \
            adcp_[q_] = adc1_w_[adcch_w_[q_]]; \
        for (q_ = 0; q_ < N_OF(hold_); q_++) \
            hold2_[q_] = hold_[q_]; \
        hold2_[N_OF(hold_)] = pwr_; \
        board_wiring_check(BOARD_NAME, outs_w_, N_OF(outs_w_), others_w_, N_OF(others_w_), \
                           wiring_, N_OF(wiring_)); \
        board_adc_safe_check(BOARD_NAME, outs_w_, N_OF(outs_w_), others_w_, N_OF(others_w_), \
                             wiring_, N_OF(wiring_), adcp_, N_OF(adcch_w_), hold2_, \
                             N_OF(hold_) + 1); \
    } while (0)

#endif
