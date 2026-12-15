/* board_check.h - host checks of one board header (src/boards/<name>/board.h), for
 * the test_board_*.c files. Each includes this, then its board.h, then calls
 * BOARD_CHECK(). Ports are stand-in numbers; only distinctness matters. */
#ifndef BOARD_CHECK_H
#define BOARD_CHECK_H

#include <stdio.h>
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "ce_etype.h"
#include "ce_bigbuf.h"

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
/* highest ADC1 channel number a board may name: 15 on the F4, a test of an H7 board sets 19 */
#ifndef BOARD_ADC_MAX
#define BOARD_ADC_MAX 15u
#endif

static int same_pin(pin a, pin b)
{
    return a.port != 0UL && a.port == b.port && a.bit == b.bit;
}

/* outs: the board's outputs; others: every other fitted pin it names */
static void board_check(const char *name, const pin *outs, int nout, const pin *others, int nother,
                        const unsigned char *adc, int nadc, int all_pins, ce_cfg *c)
{
    int i, j, k;
    p_u8 aux[CE_NAUX_PINS];
    const char *err = ce_cfg_check(c);

    if (err) {
        printf("  %s: factory tune refused: %s\n", name, err);
        CHECK(0);
    }
    CHECK(nout >= 1 && nout <= 32);
    for (k = 0; k < CE_MAXCYL; k++) {
        CHECK(c->inj_pin[k] <= nout);
        CHECK(c->ign_pin[k] <= nout);
    }
    ce_cfg_aux_pins(c, aux);
    for (k = 0; k < CE_NAUX_PINS; k++)
        CHECK(aux[k] <= nout);
    CHECK(c->pin_tach <= nout);
    /* no MCU pin twice, among the outputs or between outputs and the rest */
    for (i = 0; i < nout; i++) {
#ifdef BOARD_NO_ENGINE_IO
        CHECK(outs[i].port == 0UL);              /* a safe-by-default board: only the unfitted placeholder */
        (void)all_pins;
#else
        CHECK((outs[i].port != 0UL || !all_pins) && outs[i].bit < 16u);
#endif
        for (j = i + 1; j < nout; j++)
            if (same_pin(outs[i], outs[j])) {
                printf("  %s: outputs %d and %d are the same pin\n", name, i + 1, j + 1);
                CHECK(0);
            }
        for (j = 0; j < nother; j++)
            if (same_pin(outs[i], others[j])) {
                printf("  %s: output %d is also input/peripheral pin %d\n", name, i + 1, j);
                CHECK(0);
            }
    }
    for (i = 0; i < nother; i++)
        for (j = i + 1; j < nother; j++)
            if (same_pin(others[i], others[j])) {
                printf("  %s: pins %d and %d are the same\n", name, i, j);
                CHECK(0);
            }
    /* ADC1 channels 0..15 are pins (the H7 board test raises the limit to 19) */
    EQ(nadc, 10);
    for (i = 0; i < nadc; i++)
        CHECK(adc[i] <= BOARD_ADC_MAX);
}

/* the board's sensor calibration survived the car preset: the CLT and IAT tables equal
   `ntc_mv` exactly (voltage at the pin for the board's pull-up), and the MAP line is
   (v0 mV, p0 0.1 kPa) to (v1 mV, p1 0.1 kPa) */
#define BOARD_CHECK_CAL(c, ntc_mv, v0, p0, v1, p1) do { \
        int ci_; \
        for (ci_ = 0; ci_ < 16; ci_++) { \
            EQ((c)->clt_mv[ci_], (ntc_mv)[ci_]); \
            EQ((c)->iat_mv[ci_], (ntc_mv)[ci_]); \
        } \
        EQ((c)->map_v0, (v0)); \
        EQ((c)->map_p0, (p0)); \
        EQ((c)->map_v1, (v1)); \
        EQ((c)->map_p1, (p1)); \
    } while (0)

#define N_OF(a) ((int)(sizeof(a) / sizeof((a)[0])))

/* every rusEFI engine preset over the board's own part of the tune (BOARD_TUNE_BOARD), as the engine type command
   applies it (ce_etype_apply), with the board's cam inputs (ce_etype_preset fits them to CE_BOARD_CAM_INPUTS, 4 in the
   host build, and ce_etype_fit_cams then to the board's `ncam`, as the firmware's build does at once): the tune check
   accepts every one but the `refused` ones, and refuses those */
static void board_check_etypes(const char *name, void (*brd)(ce_cfg *), p_u32 pu, p_u32 vsup, int ncam,
                               const int *refused, int nref)
{
    static ce_cfg c;
    static ce_bigbuf keep;
    int n, j, owner = ce_bigbuf_owner();
    ce_bigbuf *bb;

    /* the tune check builds the trigger shape in the big buffer: lend it from a test that left it taken (its contents
       are put back after) */
    if (owner != CE_BB_NONE) {
        bb = ce_bigbuf_take(owner);
        if (bb != 0)
            memcpy(&keep, bb, sizeof(keep));
        ce_bigbuf_give(owner);
    }
    for (j = 0; j < nref; j++)
        CHECK(ce_etype_name(refused[j]) != 0);
    for (n = 0; n < ce_etype_count(); n++) {
        int id = ce_etype_id(n), listed = 0;
        const char *err;

        for (j = 0; j < nref; j++)
            if (refused[j] == id)
                listed = 1;
        CHECK(ce_etype_apply(&c, id, brd, pu, vsup));
        ce_etype_fit_cams(&c, ncam);
        err = ce_cfg_check(&c);
        if ((err != 0) != listed) {
            printf("  %s: engine type %d (%s) %s%s\n", name, id, ce_etype_name(id),
                   err != 0 ? "refused: " : "accepted, but listed as refused", err != 0 ? err : "");
            CHECK(0);
        }
    }
    if (owner != CE_BB_NONE) {
        bb = ce_bigbuf_take(owner);
        CHECK(bb != 0);
        if (bb != 0)
            memcpy(bb, &keep, sizeof(keep));
    }
}

/* expands in a function body after board.h */
#define BOARD_CHECK() do { \
        static const pin outs_[] = BOARD_OUTS; \
        static const pin others_[] = { PIN_CRANK, PIN_CAM, PIN_CAMS_ PIN_VSS_ PIN_FLEX_ PIN_SW_AC_ \
                                       PIN_SW_CLU_ PIN_N2O_ PIN_KNOCK_ PIN_DRV_EN_ PIN_PWR_EN_ \
                                       PIN_LEDS_ PIN_CAN_ PIN_SD_ PIN_NONE }; \
        static const unsigned char adc_[] = BOARD_ADC_CH; \
        static ce_cfg c_; \
        ce_cfg_defaults(&c_); \
        BOARD_TUNE_DEFAULTS(&c_); \
        board_check(BOARD_NAME, outs_, N_OF(outs_), others_, N_OF(others_), adc_, N_OF(adc_), \
                    OUTS_ARE_PINS_, &c_); \
        BIAS_CHECK_(&c_); \
        { \
            static const int refused_[] = BOARD_ETYPE_REFUSED; \
            board_check_etypes(BOARD_NAME, board_part_, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV, BOARD_NCAM_, \
                               refused_, N_OF(refused_)); \
        } \
    } while (0)

#endif
