/* ce_ws2812.c - WS2812 LED buffer encoding (universal C). See ce_ws2812.h.
 * Translated from rusEFI firmware/hw_layer/drivers/led/WS2812.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3. */
#include "ce_ws2812.h"
#include "ce_fmath.h"

void ce_ws2812_defaults(ce_ws2812_cfg *c)
{
    c->led_n = 22;
    c->pwm_freq = 84000000UL;
}

void ce_ws2812_init(ce_ws2812 *w, const ce_ws2812_cfg *c, ce_ws2812_rgb *leds, p_u32 *buf)
{
    unsigned i;

    w->cfg = *c;
    w->leds = leds;
    w->buf = buf;
    w->brightness = 20;
    /* WS2812_PWM_PERIOD, WS2812_DUTYCYCLE_0/1: integer divisions as the C preprocessor
     * does them (1e9 / 220 first) */
    w->period = c->pwm_freq / 800000UL;
    w->duty0 = c->pwm_freq / (1000000000UL / 220UL);
    w->duty1 = c->pwm_freq / (1000000000UL / 580UL);
    for (i = 0; i < c->led_n; i++) {
        leds[i].red = 0;
        leds[i].green = 0;
        leds[i].blue = 0;
    }
    for (i = 0; i < CE_WS2812_BUFLEN(c->led_n); i++) {
        buf[i] = 0;
    }
}

void ce_ws2812_calc_buf(ce_ws2812 *w)
{
    size_t pos = 0;
    unsigned num, k, bit;
    /* as rusEFI: float brightness = WS2812_BRIGHTNESS / 100.0 (single precision float) */
    float br = (float)w->brightness / 100.0f;

    /* set timings for all LEDs */
    for (num = 0; num < w->cfg.led_n; num++) {
        unsigned col[3];

        /* the strip wants green, red, blue; each scaled by the brightness */
        col[0] = (unsigned)ce_f2u((float)w->leds[num].green * br);
        col[1] = (unsigned)ce_f2u((float)w->leds[num].red * br);
        col[2] = (unsigned)ce_f2u((float)w->leds[num].blue * br);
        for (k = 0; k < 3; k++) {
            for (bit = 0x80u; bit != 0; bit >>= 1) {
                w->buf[pos++] = (col[k] & bit) ? w->duty1 : w->duty0;
            }
        }
    }
    /* the reset gap at the end stays low */
    while (pos < CE_WS2812_BUFLEN(w->cfg.led_n)) {
        w->buf[pos++] = 0;
    }
}

void ce_ws2812_clear_one(ce_ws2812 *w, p_u32 num)
{
    if (num < w->cfg.led_n) {
        w->leds[num].red = 0;
        w->leds[num].green = 0;
        w->leds[num].blue = 0;
    }
    ce_ws2812_calc_buf(w);
}

void ce_ws2812_clear_all(ce_ws2812 *w)
{
    unsigned num;

    for (num = 0; num < w->cfg.led_n; num++) {
        w->leds[num].red = 0;
        w->leds[num].green = 0;
        w->leds[num].blue = 0;
    }
    ce_ws2812_calc_buf(w);
}

void ce_ws2812_set_one(ce_ws2812 *w, p_u32 num, ce_ws2812_rgb col)
{
    if (num < w->cfg.led_n) {
        w->leds[num] = col;
    }
    ce_ws2812_calc_buf(w);
}

void ce_ws2812_set_all(ce_ws2812 *w, ce_ws2812_rgb col)
{
    unsigned num;

    for (num = 0; num < w->cfg.led_n; num++) {
        w->leds[num] = col;
    }
    ce_ws2812_calc_buf(w);
}

void ce_ws2812_set_brightness(ce_ws2812 *w, p_u8 percent)
{
    w->brightness = percent >= 100 ? 100 : percent;
    ce_ws2812_calc_buf(w);
}
