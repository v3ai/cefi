/* board_check_post.h - after a board.h: the optional pins it defines, as list items */
#if defined(PIN_CAM4)
#define PIN_CAMS_ PIN_CAM2, PIN_CAM3, PIN_CAM4,
#define BOARD_NCAM_ 4
#elif defined(PIN_CAM3)
#define PIN_CAMS_ PIN_CAM2, PIN_CAM3,
#define BOARD_NCAM_ 3
#elif defined(PIN_CAM2)
#define PIN_CAMS_ PIN_CAM2,
#define BOARD_NCAM_ 2
#else
#define PIN_CAMS_
#define BOARD_NCAM_ 1      /* the cam channel (build.sh cam_inputs) */
#endif
#ifdef PIN_VSS
#define PIN_VSS_ PIN_VSS,
#else
#define PIN_VSS_
#endif
#ifdef PIN_FLEX
#define PIN_FLEX_ PIN_FLEX,
#else
#define PIN_FLEX_
#endif
#ifdef PIN_SW_AC
#define PIN_SW_AC_ PIN_SW_AC,
#else
#define PIN_SW_AC_
#endif
#ifdef PIN_SW_CLU
#define PIN_SW_CLU_ PIN_SW_CLU,
#else
#define PIN_SW_CLU_
#endif
#ifdef PIN_N2O
#define PIN_N2O_ PIN_N2O,
#else
#define PIN_N2O_
#endif
#ifdef PIN_KNOCK
#define PIN_KNOCK_ PIN_KNOCK,
#else
#define PIN_KNOCK_
#endif
#ifdef PIN_PWR_EN
#define PIN_PWR_EN_ PIN_PWR_EN,
#else
#define PIN_PWR_EN_
#endif
/* the pins held at a level from reset (board_cfg.h defaults them to none) */
#ifdef BOARD_SAFE_HIGH
#define SAFE_HIGH_ BOARD_SAFE_HIGH
#else
#define SAFE_HIGH_ { PIN_NONE }
#endif
#ifdef PIN_PWR_EN
#define PWR_EN_ PIN_PWR_EN
#else
#define PWR_EN_ PIN_NONE
#endif
#ifdef PIN_DRV_EN
#define PIN_DRV_EN_ PIN_DRV_EN,
#else
#define PIN_DRV_EN_
#endif
#ifdef PIN_LED_RUN
#define PIN_LEDS_ PIN_LED_RUN, PIN_LED_COMM, PIN_LED_WARN, PIN_LED_ERR,
#else
#define PIN_LEDS_
#endif
#if defined(BOARD_CAN) && BOARD_CAN
#define PIN_CAN_ PIN_CAN_RX, PIN_CAN_TX,
#else
#define PIN_CAN_
#endif
#if defined(BOARD_SD_SPI) && BOARD_SD_SPI
#define PIN_SD_ PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS,
#else
#define PIN_SD_
#endif
/* a Hellen board's pull-up is in both places, the NTC tables and the sensor layer's bias resistors, also after a year
   preset (BOARD_NTC_PULLUP 0: rusEFI does not force one on the small CAN board; its tables are the 4700 ohm ones) */
#ifdef HELLEN_TUNE
#define BIAS_WANT_ (BOARD_NTC_PULLUP ? BOARD_NTC_PULLUP : 4700)
#define BIAS_CHECK_(c) do { EQ((c)->clt_bias_resistor, BIAS_WANT_); EQ((c)->iat_bias_resistor, BIAS_WANT_); } while (0)
#else
#define BIAS_CHECK_(c) (void)(c)
#endif
/* every output is an MCU pin, except on a board whose smart chips have SPI-only channels
   (board_check_smart.h checks that such a slot is one) */
#ifdef BOARD_SMART_OUTS
#define OUTS_ARE_PINS_ 0
#else
#define OUTS_ARE_PINS_ 1
#endif
/* a board without a car in its factory tune: the board part is all of it (board_cfg.h does the same) */
#ifndef BOARD_TUNE_BOARD
#define BOARD_TUNE_BOARD(c) BOARD_TUNE_DEFAULTS(c)
#endif
/* the pull-up rusEFI's board forces; 0 = none (board_cfg.h does the same) */
#ifndef BOARD_NTC_PULLUP
#define BOARD_NTC_PULLUP 0
#endif
#ifndef BOARD_NTC_VSUP_MV
#define BOARD_NTC_VSUP_MV 5000
#endif
#if BOARD_NTC_VSUP_MV > 5000 || BOARD_NTC_PULLUP > 80000
#error "BOARD_NTC_VSUP_MV must be <= 5000 and BOARD_NTC_PULLUP <= 80000"
#endif
/* the rusEFI engine presets the tune check refuses on this board (BOARD_CHECK runs them all): trigger shapes without a
   single sync tooth (1 MIATA_PROTEUS_TCU, 7 FORD_INLINE_6_1995, 98 GM_SBC), an odd cylinder count on a crank
   wheel with no cam connected (8 GY6_139QMB, 77 VAG_5_CYL), Honda K's exhaust cam sync on a board without a second cam
   input (90). A board test defines its own list before this header where its tune differs. */
#ifndef BOARD_ETYPE_REFUSED
#if BOARD_NCAM_ >= 2
#define BOARD_ETYPE_REFUSED { 1, 7, 8, 77, 98 }
#else
#define BOARD_ETYPE_REFUSED { 1, 7, 8, 77, 90, 98 }
#endif
#endif
/* the board's part of the tune, the engine type command's board callback (main.c board_only) */
static void board_part_(ce_cfg *c)
{
    BOARD_TUNE_BOARD(c);
}
#ifdef BOARD_CONTROLS
#include "ce_p2_boards.h"
/* the board switches the tune sets (BOARD_CONTROLS): with the factory tune each has the level hw_outputs_safe gives it
   from reset (BOARD_INIT_HIGH, BOARD_SAFE_LOW, or low as an output); a switch on an output's pin is allowed only while
   that output has no job (hw.c ctl_write leaves the pin to an output with one: the 4chan's D2 pull-down on output 21);
   there is one for every safe-low pin, every such output and the temperature pull-up (a board's switches are its
   safe-low pins and the pull-up it drives high) */
#ifdef BOARD_SAFE_LOW
#define BC_SAFE_LOW_ BOARD_SAFE_LOW
#else
#define BC_SAFE_LOW_ { PIN_NONE }
#endif
#ifdef BOARD_INIT_HIGH
#define BC_INIT_HIGH_ BOARD_INIT_HIGH
#else
#define BC_INIT_HIGH_ { PIN_NONE }
#endif
typedef struct bc_ctl {
    pin p[16];
    int on[16];
    int n;
} bc_ctl;

static void bc_ctl_add(bc_ctl *t, p_u32 port, unsigned bit, int on)
{
    CHECK(t->n < 16);
    if (t->n < 16) {
        t->p[t->n].port = port;
        t->p[t->n].bit = bit;
        t->on[t->n++] = on != 0;
    }
}

/* how many of the fitted pins of l[] are p (0 or 1 in a list without repeats) */
static int bc_in(const pin *l, int n, pin p)
{
    int i, k = 0;

    for (i = 0; i < n; i++)
        if (same_pin(l[i], p))
            k++;
    return k;
}

static int bc_fitted(const pin *l, int n)
{
    int i, k = 0;

    for (i = 0; i < n; i++)
        if (l[i].port != 0UL)
            k++;
    return k;
}

/* output slot n (1-based) has a job in the tune: an injector or coil of a cylinder, the tach or an aux output, as
   hw_map_outputs assigns them */
static int bc_job(const ce_cfg *c, unsigned n)
{
    p_u8 aux[CE_NAUX_PINS];
    int k;

    for (k = 0; k < c->cylinders && k < (int)sizeof(c->inj_pin); k++)
        if (c->inj_pin[k] == n || c->ign_pin[k] == n)
            return 1;
    if (c->pin_tach == n)
        return 1;
    ce_cfg_aux_pins(c, aux);
    for (k = 0; k < CE_NAUX_PINS; k++)
        if (aux[k] == n)
            return 1;
    return 0;
}

/* the output slot (1-based) on pin p, 0 for none */
static unsigned bc_slot(const pin *l, int n, pin p)
{
    int i;

    for (i = 0; i < n; i++)
        if (same_pin(l[i], p))
            return (unsigned)i + 1u;
    return 0u;
}

#define BC_CTL(port_, bit_, on_) bc_ctl_add(&ctl_, (port_), (bit_), (on_))
#define BOARD_CHECK_CONTROLS(c) do { \
        static const pin slow_[] = BC_SAFE_LOW_; \
        static const pin ihigh_[] = BC_INIT_HIGH_; \
        static const pin outs_[] = BOARD_OUTS; \
        bc_ctl ctl_; \
        int i_, j_, o_ = 0; \
        unsigned s_; \
        ctl_.n = 0; \
        BOARD_CONTROLS(c, BC_CTL); \
        for (i_ = 0; i_ < ctl_.n; i_++) { \
            s_ = bc_slot(outs_, N_OF(outs_), ctl_.p[i_]); \
            if (s_ != 0u) { \
                EQ(bc_job(c, s_), 0); \
                EQ(bc_in(slow_, N_OF(slow_), ctl_.p[i_]), 0); \
                o_++; \
            } \
            EQ(bc_in(ihigh_, N_OF(ihigh_), ctl_.p[i_]), ctl_.on[i_]); \
            EQ(bc_in(slow_, N_OF(slow_), ctl_.p[i_]) + (s_ != 0u), !ctl_.on[i_]); \
            for (j_ = 0; j_ < i_; j_++) \
                CHECK(!same_pin(ctl_.p[i_], ctl_.p[j_])); \
        } \
        EQ(ctl_.n, bc_fitted(slow_, N_OF(slow_)) + 1 + o_); \
    } while (0)
/* a year preset (the CE_CMD_PRESET button: ce_cfg_preset_board with the board's hook) gives the board switches back
   their board values, as rusEFI's reset re-applies the board's defaults: with every switch bit turned over by the user
   first, the controls pass after each preset */
#define BC_FLIP_(name, byte, bit, off, on, since) CE_SETB(&py_, name, !CE_B(&py_, name));
#define BOARD_CHECK_CONTROLS_PRESETS(c) do { \
        static ce_cfg py_; \
        int k_; \
        for (k_ = 1; k_ <= CE_NPRESETS; k_++) { \
            py_ = *(c); \
            CE_P2_BOARDS_BITS(BC_FLIP_) \
            EQ(ce_cfg_preset_board(&py_, k_, board_part_), 1); \
            BOARD_CHECK_CONTROLS(&py_); \
            CHECK(ce_cfg_check(&py_) == 0); \
        } \
    } while (0)
#endif
