/* board_check7_post.h - after a board.h: its optional pieces, as list items / initialisers
 * for BOARD7_CHECK() in board_check7.h */
/* the optional pieces of a board.h, as list items / initialisers */
#ifdef BOARD_SMART_OUTS
#define B7_SMART BOARD_SMART_OUTS
#else
#define B7_SMART { { 0, 0, 0, 0, 0 } }
#endif
#ifdef BOARD_CHIPS
#define B7_CHIPS BOARD_CHIPS
#else
#define B7_CHIPS { { 0, 0, 0, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE, IO0 } }
#endif
#ifdef BOARD_ETBS
#define B7_ETBS BOARD_ETBS
#else
#define B7_ETBS { { PIN_NONE, PIN_NONE, PIN_NONE } }
#endif
#ifdef BOARD_EXTRA_PINS
#define B7_EXTRA BOARD_EXTRA_PINS
#else
#define B7_EXTRA
#endif
#ifdef BOARD_SAFE_HIGH
#define B7_SAFEHI BOARD_SAFE_HIGH
#else
#define B7_SAFEHI { PIN_NONE }
#endif
#ifdef BOARD_INIT_HIGH
#define B7_INITHI BOARD_INIT_HIGH
#else
#define B7_INITHI { PIN_NONE }
#endif
#ifdef BOARD_SAFE_LOW
#define B7_SAFELO BOARD_SAFE_LOW
#else
#define B7_SAFELO { PIN_NONE }
#endif
/* the chips the platform runs (chips.c): the bus, its pins and the counts the firmware is built with */
#ifdef BOARD_CHIPS_SPI
#define B7_CHSPI BOARD_CHIPS_SPI
#define B7_CHSCK PIN_CHIPS_SCK
#define B7_CHMISO PIN_CHIPS_MISO
#define B7_CHMOSI PIN_CHIPS_MOSI
#define B7_CHCOUNT { 0, CE_CHIPS_N_TLE9104, CE_CHIPS_HAVE_MC33810, CE_CHIPS_HAVE_TLE8888, CE_CHIPS_HAVE_TLE6240, \
                     0, 0, CE_CHIPS_HAVE_L9779 }
#else
#define B7_CHSPI 0
#define B7_CHSCK PIN_NONE
#define B7_CHMISO PIN_NONE
#define B7_CHMOSI PIN_NONE
#define B7_CHCOUNT { 0, 0, 0, 0, 0, 0, 0, 0 }
#endif
/* the factory tune's board part as a function, as the platform passes it */
static void b7_board(ce_cfg *c)
{
    BOARD_TUNE_DEFAULTS(c);
}
#ifdef BOARD_CONTROLS
/* the board switches of the tune: with the factory tune each has the level the pin gets from reset (BOARD_INIT_HIGH, or low:
   BOARD_SAFE_LOW, or an output slot without a job), and every switch pin is there once for each of its writes */
typedef struct b7_ctl { pin p[16]; int on[16]; int n; } b7_ctl;
static void b7_ctl_add(b7_ctl *t, unsigned long port, unsigned bit, int on)
{
    CHECK(t->n < 16);
    if (t->n < 16) {
        t->p[t->n].port = port;
        t->p[t->n].bit = bit;
        t->on[t->n++] = on != 0;
    }
}
#define B7_CTL(port_, bit_, on_) b7_ctl_add(t, (port_), (bit_), (on_))
static void b7_ctl_get(b7_ctl *t, const ce_cfg *c)
{
    t->n = 0;
    BOARD_CONTROLS(c, B7_CTL);
}
/* the number of switch pins, and which of them a tune bit moves: 1 << i per entry */
static unsigned b7_ctl_diff(const b7_ctl *a, const b7_ctl *b)
{
    unsigned d = 0;
    int i;

    for (i = 0; i < a->n; i++)
        if (a->on[i] != b->on[i])
            d |= 1u << i;
    return d;
}
/* output slot n (1-based) has a job in the tune (an injector or coil of a cylinder, the tach, an aux output), as
   hw_map_outputs assigns them: a switch may share an output's pin only while the output has none (hw.c ctl_write) */
static int b7_job(const ce_cfg *c, unsigned n)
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
static void b7_ctl_check(const ce_cfg *c, const pin *hi, int nhi, const pin *lo, int nlo, const pin *outs, int nout)
{
    b7_ctl t;
    int i, j, h, l;

    b7_ctl_get(&t, c);
    for (i = 0; i < t.n; i++) {
        h = l = 0;
        for (j = 0; j < nhi; j++)
            h |= b7_same(t.p[i], hi[j]);
        for (j = 0; j < nlo; j++)
            l |= b7_same(t.p[i], lo[j]);
        for (j = 0; j < nout; j++)
            if (b7_same(t.p[i], outs[j])) {
                EQ(b7_job(c, (unsigned)j + 1u), 0);
                l = 1;
            }
        EQ(h, t.on[i]);
        EQ(l, !t.on[i]);
        for (j = 0; j < i; j++)
            CHECK(!b7_same(t.p[i], t.p[j]));
    }
}
#define B7_CONTROLS(c, hi, nhi, lo, nlo, outs, nout) b7_ctl_check(c, hi, nhi, lo, nlo, outs, nout)
#else
#define B7_CONTROLS(c, hi, nhi, lo, nlo, outs, nout) ((void)0)
#endif
#ifdef PIN_VSS
#define B7_VSS PIN_VSS,
#else
#define B7_VSS
#endif
#ifdef PIN_FLEX
#define B7_FLEX PIN_FLEX,
#else
#define B7_FLEX
#endif
#ifdef PIN_SW_AC
#define B7_SWAC PIN_SW_AC,
#else
#define B7_SWAC
#endif
#ifdef PIN_SW_CLU
#define B7_SWCLU PIN_SW_CLU,
#else
#define B7_SWCLU
#endif
#ifdef PIN_N2O
#define B7_N2O PIN_N2O,
#else
#define B7_N2O
#endif
#ifdef PIN_DRV_EN
#define B7_DRV PIN_DRV_EN,
#else
#define B7_DRV
#endif
#ifdef PIN_PWR_EN
#define B7_PWR PIN_PWR_EN,
#else
#define B7_PWR
#endif
#ifdef PIN_LED_RUN
#define B7_LEDS PIN_LED_RUN, PIN_LED_COMM, PIN_LED_WARN, PIN_LED_ERR,
#else
#define B7_LEDS
#endif
#if defined(BOARD_CAN) && BOARD_CAN
#define B7_CANPINS PIN_CAN_RX, PIN_CAN_TX,
#define B7_CAN BOARD_CAN
#define B7_CANRX PIN_CAN_RX
#define B7_CANTX PIN_CAN_TX
#else
#define B7_CANPINS
#define B7_CAN 0
#define B7_CANRX PIN_NONE
#define B7_CANTX PIN_NONE
#endif
#if defined(BOARD_SD_SPI) && BOARD_SD_SPI
#define B7_SDPINS PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS,
#define B7_SD BOARD_SD_SPI
#define B7_SDSCK PIN_SD_SCK
#define B7_SDMISO PIN_SD_MISO
#define B7_SDMOSI PIN_SD_MOSI
#define B7_SDCS PIN_SD_CS
#else
#define B7_SDPINS
#define B7_SD 0
#define B7_SDSCK PIN_NONE
#define B7_SDMISO PIN_NONE
#define B7_SDMOSI PIN_NONE
#define B7_SDCS PIN_NONE
#endif
#ifdef PIN_KNOCK
#define B7_KNOCK PIN_KNOCK
#define B7_KNOCKCH BOARD_KNOCK_CH
#define B7_KNOCKPIN PIN_KNOCK,
#else
#define B7_KNOCK PIN_NONE
#define B7_KNOCKCH 0u
#define B7_KNOCKPIN
#endif

#ifdef BOARD_HELLEN_ID_PINS
#define B7_HID BOARD_HELLEN_ID_PINS
#else
#define B7_HID { PIN_NONE }
#endif
