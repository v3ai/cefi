/* ce_egt.c - MAX31855 / MAX31856 / MAX6675 EGT converters (universal C).
 * Translated from rusEFI firmware/hw_layer/sensors/max3185x.cpp and max3185x.h at
 * 4185dc5, (C) rusEFI contributors, GPL v3. The ChibiOS thread, SPI configuration and
 * sensor registration are the caller's; the chip detection, fault decoding and
 * conversions are unchanged. Deviation: rusEFI sign-extends with a left shift and an
 * arithmetic right shift of a signed value (implementation-defined); here the sign is
 * handled by subtraction. The result of the read-back in detect() is checked. */
#include "ce_egt.h"

/* bits D17 and D3 of a MAX31855 reply are always zero */
#define MAX31855_RESERVED_BITS 0x20008UL
/* bit D1 is always zero, D15 is a dummy sign bit also zero */
#define MAX6675_RESERVED_BITS 0x8002UL

void ce_egt_defaults(ce_egt_cfg *cfg)
{
    int i;
    for (i = 0; i < CE_EGT_CHANNELS; i++)
        cfg->cs_used[i] = 0;
}

void ce_egt_init(ce_egt *e, const ce_spi *bus, const ce_egt_cfg *cfg)
{
    int i;
    e->bus = *bus;
    e->cfg = *cfg;
    for (i = 0; i < CE_EGT_CHANNELS; i++)
        e->types[i] = CE_EGT_UNKNOWN;
}

static int txrx(ce_egt *e, int ch, const p_u8 *tx, p_u8 *rx, size_t n)
{
    if (ch < 0 || ch >= CE_EGT_CHANNELS || !e->cfg.cs_used[ch])
        return -1;
    return ce_spi_xfer(&e->bus, ch, tx, rx, n);
}

static int detect(ce_egt *e, int ch)
{
    p_u8 tx[4], rx[4];
    p_u32 data;

    tx[0] = 0x80;                  /* write, register 0x00 */
    tx[1] = 0x01;                  /* CR0: 50 Hz mode; the notch is changed only while normally off */
    if (txrx(e, ch, tx, rx, 2) != 0)
        return CE_EGT_UNKNOWN;
    tx[1] = (p_u8)(0x80u | 0x01u | (2u << 4));   /* CR0: automatic conversion, OCFAULT 2, 50 Hz */
    tx[2] = (p_u8)((2u << 4) | 3u);              /* CR1: 4 samples average, K type */
    if (txrx(e, ch, tx, rx, 3) != 0)
        return CE_EGT_UNKNOWN;
    /* read the settings back */
    tx[0] = 0x00;
    tx[3] = 0;
    rx[0] = rx[1] = rx[2] = rx[3] = 0;
    if (txrx(e, ch, tx, rx, 4) != 0)
        return CE_EGT_UNKNOWN;
    if (rx[1] == tx[1] && rx[2] == tx[2])
        return CE_EGT_MAX31856;
    /* a MAX31855 gives its standard reply with a few reserved, always zero, bits */
    data = ((p_u32)rx[0] << 24) | ((p_u32)rx[1] << 16) | ((p_u32)rx[2] << 8) | rx[3];
    if (data == 0xFFFFFFFFUL || data == 0)
        return CE_EGT_UNKNOWN;             /* MISO stuck low or high */
    if ((data >> 16) == (data & 0xFFFFUL))
        return CE_EGT_MAX6675;             /* a MAX6675 replies with 16 bits */
    if ((data & MAX31855_RESERVED_BITS) == 0)
        return CE_EGT_MAX31855;
    return CE_EGT_UNKNOWN;
}

static int max31855_error(p_u32 pk)
{
    if ((pk & MAX31855_RESERVED_BITS) != 0 || pk == 0 || pk == 0xFFFFFFFFUL)
        return CE_EGT_NO_REPLY;
    if (pk & 0x01u)
        return CE_EGT_OPEN_CIRCUIT;
    if (pk & 0x02u)
        return CE_EGT_SHORT_TO_GND;
    if (pk & 0x04u)
        return CE_EGT_SHORT_TO_VCC;
    return CE_EGT_OK;
}

static int read31855(ce_egt *e, int ch, float *temp, float *cj)
{
    p_u8 tx[4], rx[4];
    p_u32 pk;
    int code;
    long t;

    tx[0] = tx[1] = tx[2] = tx[3] = 0;
    if (txrx(e, ch, tx, rx, 4) != 0)
        return CE_EGT_NO_REPLY;
    pk = ((p_u32)rx[0] << 24) | ((p_u32)rx[1] << 16) | ((p_u32)rx[2] << 8) | rx[3];
    code = max31855_error(pk);
    if (code != CE_EGT_OK)
        return code;
    if (temp) {
        t = (long)((pk >> 18) & 0x3FFFu);          /* bits 31:18, 0.25 C */
        if (t & 0x2000L)
            t -= 0x4000L;
        *temp = (float)t * 0.25f;
    }
    if (cj) {
        t = (long)((pk >> 4) & 0xFFFu);            /* bits 15:4, 0.0625 C */
        if (t & 0x800L)
            t -= 0x1000L;
        *cj = (float)t * 0.0625f;
    }
    return CE_EGT_OK;
}

static int read31856(ce_egt *e, int ch, float *temp, float *cj)
{
    p_u8 tx[7], rx[7];
    int i;
    long t;

    for (i = 0; i < 7; i++)
        tx[i] = 0;
    tx[0] = 0x0A;     /* cold junction MSB, LSB, linearized TC temperature (3 bytes), fault status */
    if (txrx(e, ch, tx, rx, 7) != 0)
        return CE_EGT_NO_REPLY;
    if (rx[6] & 0x01u)
        return CE_EGT_OPEN_CIRCUIT;
    if (rx[6] & 0x02u)
        return CE_EGT_SHORT_TO_VCC;
    if (temp) {
        /* 10 bits before the point and 7 after: 19 bit signed */
        t = ((long)rx[3] << 11) | ((long)rx[4] << 3) | (long)(rx[5] >> 5);
        if (t & 0x40000L)
            t -= 0x80000L;
        *temp = (float)t / 128.0f;
    }
    if (cj) {
        t = ((long)rx[1] << 6) | (long)(rx[2] >> 2);   /* 14 bit signed */
        if (t & 0x2000L)
            t -= 0x4000L;
        *cj = (float)t / 64.0f;
    }
    return CE_EGT_OK;
}

static int read6675(ce_egt *e, int ch, float *temp, float *cj)
{
    p_u8 tx[2], rx[2];
    p_u32 pk;

    tx[0] = tx[1] = 0;
    if (txrx(e, ch, tx, rx, 2) != 0)
        return CE_EGT_NO_REPLY;
    pk = ((p_u32)rx[0] << 8) | rx[1];
    if ((pk & MAX6675_RESERVED_BITS) != 0 || pk == 0 || pk == 0xFFFFu)
        return CE_EGT_NO_REPLY;
    if (pk & 0x04u)
        return CE_EGT_OPEN_CIRCUIT;
    if (temp)
        *temp = (float)((pk >> 3) & 0x0FFFu) * 0.25f;   /* bits 14:3, 0.25 C */
    if (cj)
        *cj = -273.15f;                                  /* the chip has none */
    return CE_EGT_OK;
}

int ce_egt_read(ce_egt *e, int ch, float *temp, float *cj)
{
    int ret = CE_EGT_NO_REPLY;

    if (ch < 0 || ch >= CE_EGT_CHANNELS || !e->cfg.cs_used[ch])
        return CE_EGT_NOT_ENABLED;
    if (e->types[ch] == CE_EGT_UNKNOWN)
        e->types[ch] = (p_u8)detect(e, ch);
    if (e->types[ch] == CE_EGT_UNKNOWN)
        return CE_EGT_NO_REPLY;
    if (e->types[ch] == CE_EGT_MAX31855)
        ret = read31855(e, ch, temp, cj);
    else if (e->types[ch] == CE_EGT_MAX31856)
        ret = read31856(e, ch, temp, cj);
    else if (e->types[ch] == CE_EGT_MAX6675)
        ret = read6675(e, ch, temp, cj);
    if (ret == CE_EGT_NO_REPLY)
        e->types[ch] = CE_EGT_UNKNOWN;
    return ret;
}

unsigned ce_egt_refresh_ms(const ce_egt *e)
{
    int i;
    unsigned t = CE_EGT_REFRESH_MS;
    for (i = 0; i < CE_EGT_CHANNELS; i++)
        if (e->types[i] == CE_EGT_MAX6675)
            t = CE_EGT_MAX6675_REFRESH_MS;     /* this one is slow */
    return t;
}

const char *ce_egt_state_name(int s)
{
    switch (s) {
    case CE_EGT_OK: return "Ok";
    case CE_EGT_OPEN_CIRCUIT: return "Open";
    case CE_EGT_SHORT_TO_GND: return "short gnd";
    case CE_EGT_SHORT_TO_VCC: return "short VCC";
    case CE_EGT_NO_REPLY: return "no reply";
    case CE_EGT_NOT_ENABLED: return "not enabled";
    default: return "invalid";
    }
}

const char *ce_egt_type_name(int t)
{
    switch (t) {
    case CE_EGT_MAX31855: return "max31855";
    case CE_EGT_MAX31856: return "max31856";
    case CE_EGT_MAX6675: return "max6675";
    default: return "unknown";
    }
}
