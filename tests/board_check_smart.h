/* board_check_smart.h - host checks of the wiring data a board header gives besides its
 * outputs: smart output chips (BOARD_CHIPS, BOARD_SMART_OUTS, shared/smart.h), ETB bridges,
 * the pins driven from reset (BOARD_SAFE_LOW / BOARD_SAFE_HIGH / BOARD_INIT_HIGH) and the
 * other pins the board names (BOARD_EXTRA_PINS). Use after board_check.h, the board's board.h
 * and board_check_post.h, in the same file as BOARD_CHECK():
 *
 *     BOARD_CHECK();
 *     BOARD_CHECK_WIRING();
 */
#ifndef BOARD_CHECK_SMART_H
#define BOARD_CHECK_SMART_H

#ifdef BOARD_SAFE_LOW
#define BW_SAFE_LOW BOARD_SAFE_LOW
#else
#define BW_SAFE_LOW { PIN_NONE }
#endif
#ifdef BOARD_SAFE_HIGH
#define BW_SAFE_HIGH BOARD_SAFE_HIGH
#else
#define BW_SAFE_HIGH { PIN_NONE }
#endif
#ifdef BOARD_INIT_HIGH
#define BW_INIT_HIGH BOARD_INIT_HIGH
#else
#define BW_INIT_HIGH { PIN_NONE }
#endif
#ifdef BOARD_ETBS
#define BW_ETBS BOARD_ETBS
#else
#define BW_ETBS { { PIN_NONE, PIN_NONE, PIN_NONE } }
#endif
#ifdef BOARD_EXTRA_PINS
#define BW_EXTRA BOARD_EXTRA_PINS
#else
#define BW_EXTRA
#endif

static int bw_valid(pin p)
{
    return p.port != 0UL;
}

/* the ADC1 pin of channel ch: 0..7 PA0..7, 8..9 PB0..1, 10..15 PC0..5 */
static pin bw_adc_pin(unsigned char ch)
{
    pin p;
    p.port = ch <= 7u ? GPIOA : (ch <= 9u ? GPIOB : GPIOC);
    p.bit = ch <= 7u ? ch : (ch <= 9u ? (unsigned)(ch - 8u) : (unsigned)(ch - 10u));
    return p;
}

static int bw_in(const pin *l, int n, pin p)
{
    int i;
    for (i = 0; i < n; i++)
        if (same_pin(l[i], p))
            return 1;
    return 0;
}

/* a pin list holds no fitted pin twice and none of `other` */
static void bw_disjoint(const char *name, const char *what, const pin *l, int n, const pin *other, int nother)
{
    int i, j;
    for (i = 0; i < n; i++) {
        if (!bw_valid(l[i]))
            continue;
        CHECK(l[i].port <= 9UL && l[i].bit < 16u);
        for (j = i + 1; j < n; j++)
            if (same_pin(l[i], l[j])) {
                printf("  %s: %s pin %d listed twice\n", name, what, i);
                CHECK(0);
            }
        if (bw_in(other, nother, l[i])) {
            printf("  %s: %s pin %d is used elsewhere\n", name, what, i);
            CHECK(0);
        }
    }
}

/* io index of a TLE8888 channel in board_chip.io[] (rusEFI smart_gpio.cpp: IN1..IN4 are
   OUT1..OUT4, the remappable IN9..IN12 are mapped to OUT5, OUT6, OUT21, OUT22), -1 = SPI only */
static int bw_tle8888_io(int ch)
{
    if (ch >= 1 && ch <= 4)
        return ch - 1;
    if (ch == 5 || ch == 6)
        return ch - 1;
    if (ch == 21 || ch == 22)
        return ch - 21 + 6;
    return -1;
}

static void board_check_wiring(const char *name, const pin *outs, int nout, const pin *others, int nother,
                               const unsigned char *adc, int nadc,
                               const pin *extra, int nextra, const pin *slow, int nslow,
                               const pin *shigh, int nshigh, const pin *ihigh, int nihigh,
                               const board_etb *etbs, int netb,
                               const board_chip *chips, int nchips,
                               const board_smart_out *sm, int nsm, int spi)
{
    pin etbp[32], ctl[96];
    int i, j, k, n = 0, nu = 0;

    CHECK(netb <= 10 && nextra + nslow + nihigh + nshigh + 3 * netb <= 96);
    if (netb > 10 || nextra + nslow + nihigh + nshigh + 3 * netb > 96)
        return;

    /* the ETB bridges: three distinct fitted pins each, not outputs or inputs */
    for (i = 0; i < netb; i++) {
        if (!bw_valid(etbs[i].pwm))
            continue;
        CHECK(bw_valid(etbs[i].dir) && bw_valid(etbs[i].dis));
        etbp[n++] = etbs[i].pwm;
        etbp[n++] = etbs[i].dir;
        etbp[n++] = etbs[i].dis;
    }
    /* the pins driven or reserved by the board: pairwise distinct, none an output or input */
    for (i = 0; i < nextra; i++)
        ctl[nu++] = extra[i];
    for (i = 0; i < nslow; i++)
        ctl[nu++] = slow[i];
    for (i = 0; i < nihigh; i++)
        ctl[nu++] = ihigh[i];
    for (i = 0; i < nshigh; i++)
        ctl[nu++] = shigh[i];
    for (i = 0; i < n; i++)
        ctl[nu++] = etbp[i];
    bw_disjoint(name, "board", ctl, nu, outs, nout);
    bw_disjoint(name, "board", ctl, nu, others, nother);
    for (i = 0; i < nadc; i++) {
        pin a = bw_adc_pin(adc[i]);
        if (bw_in(ctl, nu, a)) {
            printf("  %s: ADC channel %u is a control pin\n", name, (unsigned)adc[i]);
            CHECK(0);
        }
    }
    /* a control pin driven from reset is not also driven the other way */
    for (i = 0; i < nslow; i++) {
        CHECK(!bw_in(shigh, nshigh, slow[i]));
        CHECK(!bw_in(ihigh, nihigh, slow[i]));
    }
    for (i = 0; i < nshigh; i++)
        CHECK(!bw_in(ihigh, nihigh, shigh[i]));

    /* chips */
    for (i = 0; i < nchips; i++) {
        const board_chip *ch = &chips[i];
        pin p4[3];
        CHECK(ch->kind >= CHIP_TLE9104 && ch->kind < CHIP_NKINDS);
        CHECK(ch->spi >= 1 && ch->spi <= 6);
        /* chip select: a fitted pin, held high from reset */
        CHECK(bw_valid(ch->cs));
        CHECK(bw_in(shigh, nshigh, ch->cs));
        CHECK(!bw_in(outs, nout, ch->cs));
        CHECK(!bw_in(others, nother, ch->cs));
        /* chip enable / reset / aux: not outputs or inputs */
        p4[0] = ch->en; p4[1] = ch->rst; p4[2] = ch->aux1;
        for (j = 0; j < 3; j++) {
            if (!bw_valid(p4[j]))
                continue;
            CHECK(!bw_in(outs, nout, p4[j]));
            CHECK(!bw_in(others, nother, p4[j]));
            CHECK(!bw_in(extra, nextra, p4[j]));
            CHECK(!bw_in(slow, nslow, p4[j]));
            CHECK(!bw_in(shigh, nshigh, p4[j]));
            CHECK(!bw_in(etbp, n, p4[j]));
            for (k = 0; k < nadc; k++)
                CHECK(!same_pin(bw_adc_pin(adc[k]), p4[j]));
            for (k = 0; k < j; k++)
                CHECK(!same_pin(p4[k], p4[j]));
        }
        /* the chips sit on the bus the platform drives */
        CHECK(ch->spi == spi);
        /* a TLE9104's EN and RESN are driven high by the board from reset */
        if (ch->kind == CHIP_TLE9104) {
            CHECK(bw_valid(ch->en) && bw_in(ihigh, nihigh, ch->en));
            CHECK(bw_valid(ch->rst) && bw_in(ihigh, nihigh, ch->rst));
        }
        /* a different chip never has the same chip select */
        for (j = i + 1; j < nchips; j++)
            CHECK(!same_pin(ch->cs, chips[j].cs));
        /* direct inputs are MCU output pins of the board */
        for (j = 0; j < 8; j++)
            if (bw_valid(ch->io[j]))
                CHECK(bw_in(outs, nout, ch->io[j]));
    }

    /* smart output slots */
    for (i = 0; i < nsm; i++) {
        const board_smart_out *s = &sm[i];
        const board_chip *ch = 0;
        int io = -1;
        CHECK(s->slot >= 1 && s->slot <= nout);
        for (j = 0; j < nchips; j++)
            if (chips[j].kind == s->kind && chips[j].inst == s->inst)
                ch = &chips[j];
        CHECK(ch != 0);
        if (ch == 0)
            continue;
        if (s->kind == CHIP_TLE9104) {
            CHECK(s->ch <= 3);
            io = s->ch;
        } else if (s->kind == CHIP_TLE8888) {
            io = bw_tle8888_io(s->ch);
        }
        if (s->direct) {
            CHECK(io >= 0 && io < 8);
            CHECK(bw_valid(outs[s->slot - 1]));
            if (io >= 0 && io < 8)
                CHECK(same_pin(ch->io[io], outs[s->slot - 1]));
        } else {
            /* SPI only: no MCU pin in the slot */
            CHECK(!bw_valid(outs[s->slot - 1]));
        }
        for (k = i + 1; k < nsm; k++) {
            CHECK(sm[k].slot != s->slot);
            CHECK(!(sm[k].kind == s->kind && sm[k].inst == s->inst && sm[k].ch == s->ch));
        }
    }
    /* an empty slot (port 0) in BOARD_OUTS is a smart-chip channel */
    for (i = 0; i < nout; i++)
        if (!bw_valid(outs[i])) {
            int found = 0;
            for (j = 0; j < nsm; j++)
                if (sm[j].slot == i + 1)
                    found = 1;
            CHECK(found);
        }
    /* every chip direct input is some slot's pin */
    for (i = 0; i < nchips; i++)
        for (j = 0; j < 8; j++) {
            int hit = 0;
            if (!bw_valid(chips[i].io[j]))
                continue;
            for (k = 0; k < nsm; k++)
                if (sm[k].kind == chips[i].kind && sm[k].inst == chips[i].inst && sm[k].direct &&
                    same_pin(outs[sm[k].slot - 1], chips[i].io[j]))
                    hit = 1;
            CHECK(hit);
        }
}

#ifdef BOARD_CONTROLS
/* the board switches the tune sets (BOARD_CONTROLS): with the factory tune each has the level hw_outputs_safe gives it
   from reset (BOARD_INIT_HIGH, BOARD_SAFE_LOW), and turning its bit changes that pin only */
typedef struct bw_ctl {
    pin p[16];
    int on[16];
    int n;
} bw_ctl;

static void bw_ctl_add(bw_ctl *t, p_u32 port, unsigned bit, int on)
{
    CHECK(t->n < 16);
    if (t->n < 16) {
        t->p[t->n].port = port;
        t->p[t->n].bit = bit;
        t->on[t->n++] = on != 0;
    }
}

#define BW_CTL(port_, bit_, on_) bw_ctl_add(&ctl_, (port_), (bit_), (on_))
#define BOARD_CHECK_CONTROLS(c) do { \
        static const pin slow_[] = BW_SAFE_LOW; \
        static const pin ihigh_[] = BW_INIT_HIGH; \
        bw_ctl ctl_; \
        int i_; \
        ctl_.n = 0; \
        BOARD_CONTROLS(c, BW_CTL); \
        for (i_ = 0; i_ < ctl_.n; i_++) { \
            EQ(bw_in(ihigh_, N_OF(ihigh_), ctl_.p[i_]), ctl_.on[i_]); \
            EQ(bw_in(slow_, N_OF(slow_), ctl_.p[i_]), !ctl_.on[i_]); \
        } \
        EQ(ctl_.n, N_OF(slow_) + 1);      /* every safe-low pin and the temperature pull-up */ \
    } while (0)
#endif

#define BOARD_CHECK_WIRING() do { \
        static const pin outs_[] = BOARD_OUTS; \
        static const pin others_[] = { PIN_CRANK, PIN_CAM, PIN_VSS_ PIN_FLEX_ PIN_SW_AC_ \
                                       PIN_SW_CLU_ PIN_N2O_ PIN_KNOCK_ PIN_DRV_EN_ PIN_PWR_EN_ \
                                       PIN_LEDS_ PIN_CAN_ PIN_SD_ PIN_NONE }; \
        static const unsigned char adc_[] = BOARD_ADC_CH; \
        static const pin extra_[] = { BW_EXTRA PIN_NONE }; \
        static const pin slow_[] = BW_SAFE_LOW; \
        static const pin shigh_[] = BW_SAFE_HIGH; \
        static const pin ihigh_[] = BW_INIT_HIGH; \
        static const board_etb etbs_[] = BW_ETBS; \
        static const board_chip chips_[] = BOARD_CHIPS; \
        static const board_smart_out sm_[] = BOARD_SMART_OUTS; \
        board_check_wiring(BOARD_NAME, outs_, N_OF(outs_), others_, N_OF(others_), adc_, N_OF(adc_), \
                           extra_, N_OF(extra_), slow_, N_OF(slow_), shigh_, N_OF(shigh_), \
                           ihigh_, N_OF(ihigh_), etbs_, N_OF(etbs_), chips_, N_OF(chips_), \
                           sm_, N_OF(sm_), BOARD_CHIPS_SPI); \
    } while (0)

#endif
