/* ce_ws2812.h - WS2812 RGB LED strip: the timer/DMA compare buffer that encodes the colours
 * (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/led/WS2812.{h,cpp} and ws2812_conf.h at
 * 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * One timer compare value per bit (800 kHz PWM, a "0" bit is a short pulse and a "1" bit a
 * long one), 24 bits per LED in G, R, B order, MSB first, followed by 4 LEDs of zeros (the
 * reset gap). The platform runs a timer PWM channel from this buffer by DMA (circular, so
 * the strip refreshes continuously); only the encoding is here.
 * Deviation: brightness scaling is exact integer arithmetic, c * brightness / 100, where
 * rusEFI multiplies by the double brightness / 100.0 and truncates, which is one lower than
 * the exact value for 12 of the 25856 (colour, brightness) pairs (e.g. 100 at 29% gives 28). */
#ifndef CE_WS2812_H
#define CE_WS2812_H

#include "port.h"

P_BEGIN_DECLS

#define CE_WS2812_RESET_LEDS 4          /* the "+ 4" in WS2812_BUFLEN */
#define CE_WS2812_BITS       24
#define CE_WS2812_BUFLEN(n)  (((n) + CE_WS2812_RESET_LEDS) * CE_WS2812_BITS)

typedef struct ce_ws2812_rgb {
    p_u8 red, green, blue;
} ce_ws2812_rgb;

typedef struct ce_ws2812_cfg {
    unsigned led_n;             /* WS2812_LED_N, 22 */
    p_u32 pwm_freq;             /* WS2812_PWM_FREQUENCY, Hz: STM32_SYSCLK / 2, 84 MHz at 168 MHz */
} ce_ws2812_cfg;

typedef struct ce_ws2812 {
    ce_ws2812_cfg cfg;
    ce_ws2812_rgb *leds;        /* cfg.led_n entries, owned by the caller */
    p_u32 *buf;                 /* CE_WS2812_BUFLEN(led_n) entries, owned by the caller */
    p_u8 brightness;            /* %, 0..100 */
    p_u32 period;               /* timer period: pwm_freq / 800 kHz */
    p_u32 duty0, duty1;         /* compare value of a 0 bit (220 ns) and a 1 bit (580 ns) */
} ce_ws2812;

void ce_ws2812_defaults(ce_ws2812_cfg *c);
/* leds and buf are cleared; brightness starts at 20 % as in rusEFI */
void ce_ws2812_init(ce_ws2812 *w, const ce_ws2812_cfg *c, ce_ws2812_rgb *leds, p_u32 *buf);
void ce_ws2812_clear_one(ce_ws2812 *w, p_u32 num);
void ce_ws2812_clear_all(ce_ws2812 *w);
void ce_ws2812_set_one(ce_ws2812 *w, p_u32 num, ce_ws2812_rgb col);
void ce_ws2812_set_all(ce_ws2812 *w, ce_ws2812_rgb col);
void ce_ws2812_set_brightness(ce_ws2812 *w, p_u8 percent);      /* clamped to 100 */
/* calcBuf: LED values to the compare buffer (the set/clear functions call it) */
void ce_ws2812_calc_buf(ce_ws2812 *w);

P_END_DECLS

#endif /* CE_WS2812_H */
