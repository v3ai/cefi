/* ce_lps.c - LPS22HB / LPS22HH / LPS25HB barometer (universal C).
 * Translated from rusEFI firmware/hw_layer/sensors/lps25.cpp and lps25.h at 4185dc5,
 * (C) rusEFI contributors, GPL v3. The bit-banged I2C bus, the StoredValueSensor and the
 * periodic thread are the caller's (call ce_lps_read() every 250 ms); everything the chip
 * is asked and told is unchanged. */
#include "ce_lps.h"

#define CR1_PD 0x80u
#define CR1_ODR_7HZ (2u << 4)
#define CR1_BDU 0x04u
#define CR1_RESET_AZ 0x02u
#define SR_P_DA 0x02u
#define SR_T_DA 0x01u
#define REG_WHOAMI 0x0Fu
#define REG_CR1_LPS22 0x10u
#define REG_CR1_LPS25 0x20u
#define REG_STATUS 0x27u

static p_u8 read_reg(ce_lps *l, p_u8 reg)
{
    /* zero is not a valid WHO_AM_I: a failed transfer must not look like a known chip */
    p_u8 v = 0;
    l->last_status = ce_i2c_write_read(&l->bus, CE_LPS_ADDR, &reg, 1, &v, 1);
    return v;
}

static void write_reg(ce_lps *l, p_u8 reg, p_u8 val)
{
    p_u8 b[2];
    b[0] = reg;
    b[1] = val;
    ce_i2c_write(&l->bus, CE_LPS_ADDR, b, 2);
}

int ce_lps_init(ce_lps *l, const ce_i2c *bus)
{
    p_u8 cr1, who;

    l->bus = *bus;
    l->has_init = 0;
    l->temperature = 0.0f;
    l->pressure_kpa = 0.0f;
    l->last_status = 0;
    l->type = CE_LPS_TYPE_LPS22;
    who = read_reg(l, REG_WHOAMI);
    l->who_am_i = who;
    switch (who) {
    case CE_LPS_ID_LPS22:
    case CE_LPS_ID_LPS22HH:
        l->type = CE_LPS_TYPE_LPS22;
        break;
    case CE_LPS_ID_LPS25:
        l->type = CE_LPS_TYPE_LPS25;
        break;
    default:
        return -1;       /* not detected, or a variant we do not know */
    }
    cr1 = (p_u8)(CR1_ODR_7HZ |      /* 7 Hz update rate */
                 CR1_BDU |          /* output registers update only when read */
                 CR1_RESET_AZ);
    if (l->type == CE_LPS_TYPE_LPS25)
        cr1 = (p_u8)(cr1 | CR1_PD); /* active mode; this bit must be 0 on LPS22 */
    write_reg(l, l->type == CE_LPS_TYPE_LPS22 ? REG_CR1_LPS22 : REG_CR1_LPS25, cr1);
    l->has_init = 1;
    return 0;
}

int ce_lps_read(ce_lps *l, float *kpa)
{
    p_u8 b[6];
    p_u8 addr = (p_u8)(REG_STATUS | 0x80u);   /* high bit: multi-byte read */
    p_u32 counts;
    float p;

    if (!l->has_init)
        return -1;
    if (ce_i2c_write_read(&l->bus, CE_LPS_ADDR, &addr, 1, b, sizeof(b)) != 0)
        return -1;
    if (b[0] & SR_T_DA) {
        long t = (long)(((p_u32)b[5] << 8) | b[4]);
        if (t & 0x8000L)
            t -= 0x10000L;                    /* int16_t */
        if (l->type == CE_LPS_TYPE_LPS25)
            l->temperature = 42.5f + (float)t / 480.0f;   /* 480 LSB/degC, offset 42.5 */
        else
            l->temperature = (float)t / 100.0f;           /* LPS22: 100 LSB/degC */
    }
    if (!(b[0] & SR_P_DA))
        return -1;
    counts = ((p_u32)b[3] << 16) | ((p_u32)b[2] << 8) | b[1];
    /* 4096 counts per hPa = 40960 per kPa */
    p = (float)counts * (1.0f / 40960.0f);
    /* The sensor covers 26-126 kPa; barometric pressure where an engine runs is within
     * 50..120 kPa, anything else is a sensing problem */
    if (p > 120.0f || p < 50.0f)
        return -1;
    l->pressure_kpa = p;
    *kpa = p;
    return 0;
}
