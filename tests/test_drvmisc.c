/* test_drvmisc.c - WS2812 encoding, button debounce, SignalDebounce, the ignition voltage
 * and its gatekeeper. Translated from rusEFI unit_tests/tests/lua/test_lua_debounce.cpp
 * (LuaDebounce.DebounceSignal: the same sequence and delays, SignalDebounce(0.1)) at
 * 4185dc5; ButtonDebounce and the WS2812 buffer have no rusEFI unit tests, their cases
 * here are written from debounce.cpp and WS2812.cpp. */
#include <string.h>
#include "t.h"
#include "ce_ws2812.h"
#include "ce_debounce.h"
#include "ce_fmath.h"

/* ---- WS2812 ---- */

static void test_ws2812(void)
{
    ce_ws2812_cfg cfg;
    ce_ws2812 w;
    ce_ws2812_rgb leds[22];
    p_u32 buf[CE_WS2812_BUFLEN(22)];
    ce_ws2812_rgb c;
    unsigned i;

    ce_ws2812_defaults(&cfg);
    EQ(cfg.led_n, 22);
    ce_ws2812_init(&w, &cfg, leds, buf);
    /* 168 MHz / 2 = 84 MHz timer: 800 kHz period, 220 ns and 580 ns pulses */
    EQ(w.period, 105);
    EQ(w.duty0, 18);
    EQ(w.duty1, 48);
    EQ(w.brightness, 20);
    EQ(CE_WS2812_BUFLEN(22), 624);

    /* all red at the default 20 %: 255 * 20 / 100 = 51 = 0b00110011; the strip takes G, R, B */
    c.red = 255; c.green = 0; c.blue = 0;
    ce_ws2812_set_all(&w, c);
    for (i = 0; i < 8; i++) {
        EQ(buf[i], 18);                 /* green: all zero bits */
    }
    {
        static const p_u32 red51[8] = { 18, 18, 48, 48, 18, 18, 48, 48 };
        for (i = 0; i < 8; i++) {
            EQ(buf[8 + i], red51[i]);
        }
    }
    for (i = 16; i < 24; i++) {
        EQ(buf[i], 18);                 /* blue */
    }
    /* LED 21 is the last: the bits of the next 4 LEDs are zero (the reset gap) */
    EQ(buf[21 * 24 + 8 + 2], 48);
    for (i = 22 * 24; i < CE_WS2812_BUFLEN(22); i++) {
        EQ(buf[i], 0);
    }

    /* rusEFI's initWS2812 demo: brightness 5, all red, LED 19 blue, LED 9 green, LED 18 off */
    ce_ws2812_clear_all(&w);
    ce_ws2812_set_brightness(&w, 5);
    c.red = 255; c.green = 0; c.blue = 0;
    ce_ws2812_set_all(&w, c);
    c.red = 0; c.green = 0; c.blue = 255;
    ce_ws2812_set_one(&w, 19, c);
    c.red = 0; c.green = 255; c.blue = 0;
    ce_ws2812_set_one(&w, 9, c);
    ce_ws2812_clear_one(&w, 18);
    /* 255 * 5 / 100 = 12 = 0b00001100 */
    EQ(buf[0 * 24 + 8 + 4], 48);        /* LED 0 red bit 3 */
    EQ(buf[0 * 24 + 8 + 5], 48);
    EQ(buf[0 * 24 + 8 + 6], 18);
    EQ(buf[19 * 24 + 16 + 4], 48);      /* LED 19 blue */
    EQ(buf[19 * 24 + 8 + 4], 18);       /* ... and no red */
    EQ(buf[9 * 24 + 4], 48);            /* LED 9 green */
    EQ(buf[18 * 24 + 8 + 4], 18);       /* LED 18 off */
    EQ(buf[18 * 24 + 4], 18);
    for (i = 0; i < CE_WS2812_BUFLEN(22); i++) {
        t_mix_u32(buf[i]);
    }

    /* brightness is clamped to 100 % and scales exactly: 255 -> 255, 255 at 1 % -> 2 */
    ce_ws2812_set_brightness(&w, 250);
    EQ(w.brightness, 100);
    c.red = 255; c.green = 255; c.blue = 255;
    ce_ws2812_set_all(&w, c);
    for (i = 0; i < 24; i++) {
        EQ(buf[i], 48);
    }
    ce_ws2812_set_brightness(&w, 1);
    ce_ws2812_set_all(&w, c);
    EQ(buf[7], 18);
    EQ(buf[6], 48);                     /* 255 * 1 / 100 = 2 = 0b10 */
    EQ(buf[5], 18);
    /* float scaling as rusEFI: 150 at 42% = 62 (exact integer maths would give 63), 0b00111110 */
    ce_ws2812_set_brightness(&w, 42);
    c.red = 150; c.green = 150; c.blue = 150;
    ce_ws2812_set_all(&w, c);
    EQ(buf[0], 18); EQ(buf[1], 18); EQ(buf[2], 48); EQ(buf[3], 48);
    EQ(buf[4], 48); EQ(buf[5], 48); EQ(buf[6], 48); EQ(buf[7], 18);
    c.red = 255; c.green = 255; c.blue = 255;
    ce_ws2812_set_brightness(&w, 1);
    ce_ws2812_set_all(&w, c);
    /* out of range LEDs are ignored (but the buffer is recalculated) */
    ce_ws2812_set_one(&w, 22, c);
    ce_ws2812_clear_one(&w, 1000);
    EQ(buf[7], 18);

    /* other timer clocks: 180 MHz sysclk */
    cfg.pwm_freq = 90000000UL;
    ce_ws2812_init(&w, &cfg, leds, buf);
    EQ(w.period, 112);
    EQ(w.duty0, 19);
    EQ(w.duty1, 52);
    /* a short strip */
    cfg.led_n = 3;
    {
        ce_ws2812_rgb l3[3];
        p_u32 b3[CE_WS2812_BUFLEN(3)];
        ce_ws2812_init(&w, &cfg, l3, b3);
        c.red = 0x80; c.green = 0x01; c.blue = 0;
        ce_ws2812_set_brightness(&w, 100);
        ce_ws2812_set_one(&w, 2, c);
        EQ(b3[2 * 24 + 7], 52);         /* green bit 0 */
        EQ(b3[2 * 24 + 8], 52);         /* red bit 7 */
        EQ(b3[2 * 24 + 9], 19);
        EQ(b3[3 * 24], 0);
        EQ(CE_WS2812_BUFLEN(3), 7 * 24);
    }
}

/* ---- SignalDebounce, LuaDebounce.DebounceSignal ---- */

static p_u32 g_us;

static void delay_s(float seconds)
{
    g_us += ce_f2u(seconds * 1000000.0f);
}

static void test_sigdebounce(void)
{
    ce_sigdebounce button;
    int i, start;

    g_us = 1000;
    ce_sigdebounce_init(&button, 0.1f, 0);
    /* fast changes should be ignored */
    start = ce_sigdebounce_get(&button);
    for (i = 0; i <= 10; i++) {
        ce_sigdebounce_set(&button, i % 2 == 1, g_us);
        EQ(ce_sigdebounce_get(&button), start);
        delay_s(0.05f);
    }
    /* slow changes - should be ok */
    ce_sigdebounce_set(&button, 1, g_us);
    delay_s(0.15f);
    ce_sigdebounce_set(&button, 1, g_us);
    EQ(ce_sigdebounce_get(&button), 1);
    /* release button */
    ce_sigdebounce_set(&button, 0, g_us);
    delay_s(0.15f);
    ce_sigdebounce_set(&button, 0, g_us);
    EQ(ce_sigdebounce_get(&button), 0);

    /* cefi: initial state true, and the 2-argument constructor of rusEFI */
    ce_sigdebounce_init(&button, 0.1f, 1);
    EQ(ce_sigdebounce_get(&button), 1);
    /* the first change of a brand new instance is accepted at once (timer never reset) */
    ce_sigdebounce_set(&button, 0, 5);
    EQ(ce_sigdebounce_get(&button), 0);

    /* the timer's wrap: 32 bit microseconds */
    ce_sigdebounce_init(&button, 0.1f, 0);
    ce_sigdebounce_set(&button, 0, 0xFFFFFF00UL);          /* reset */
    ce_sigdebounce_set(&button, 1, 0x00001000UL);          /* 4352 us later: too soon */
    EQ(ce_sigdebounce_get(&button), 0);
    ce_sigdebounce_set(&button, 1, 0x00020000UL);          /* 131328 us later */
    EQ(ce_sigdebounce_get(&button), 1);
}

/* ---- ButtonDebounce ---- */

static void test_button(void)
{
    ce_pinrepo repo;
    ce_debounce_list list;
    ce_debounce a, b;
    p_u16 pin_a, pin_b;
    int mode_a, mode_b;
    const p_u16 PA = CE_PIN_ONCHIP_FIRST + 1;
    const p_u16 PB = CE_PIN_ONCHIP_FIRST + 2;
    const p_u16 PC = CE_PIN_ONCHIP_FIRST + 3;
    int ia = PA - CE_PIN_ONCHIP_FIRST, ib = PB - CE_PIN_ONCHIP_FIRST;

    ce_pinrepo_init(&repo, 0, 0);
    list.first = 0;
    ce_debounce_zero(&a, "startStop");
    ce_debounce_zero(&b, "clutch");
    pin_a = PA; mode_a = CE_PI_PULLUP;
    pin_b = PB; mode_b = CE_PI_DEFAULT;
    ce_debounce_init(&a, &list, &repo, 100, &pin_a, &mode_a, 0);
    ce_debounce_init(&b, &list, &repo, 100, &pin_b, &mode_b, 1);
    CHECK(list.first == &b);
    CHECK(b.next == &a);
    CHECK(ce_pin_owner(&repo, PA) != 0);
    CHECK(ce_pin_owner(&repo, PB) != 0);
    /* registering again does not double link */
    ce_debounce_init(&a, &list, &repo, 100, &pin_a, &mode_a, 0);
    CHECK(list.first == &b && b.next == &a && a.next == 0);

    /* pull-up input: the pressed button pulls the line to 0 and reads as pressed */
    repo.mock[ia] = 1;                      /* released */
    CHECK(!ce_debounce_read_state(&a, 1000));
    repo.mock[ia] = 0;                      /* pressed */
    CHECK(ce_debounce_read_state(&a, 2000));
    /* within the threshold the previous state is returned, whatever the pin does */
    repo.mock[ia] = 1;
    CHECK(ce_debounce_read_state(&a, 50000));
    CHECK(ce_debounce_read_state(&a, 101999));
    /* after it, the pin is read again */
    CHECK(!ce_debounce_read_state(&a, 102001));
    /* the event variant gives false inside the threshold */
    repo.mock[ia] = 0;
    CHECK(ce_debounce_read_event(&a, 150000));
    CHECK(!ce_debounce_read_event(&a, 160000));

    /* inverted plain input: the pin level inverted is the state */
    repo.mock[ib] = 0;
    CHECK(ce_debounce_read_state(&b, 1000));
    repo.mock[ib] = 1;
    CHECK(ce_debounce_read_state(&b, 50000));   /* within 100 ms: still pressed */
    CHECK(!ce_debounce_read_state(&b, 200000));

    /* an unassigned pin never reads pressed */
    pin_b = CE_PIN_UNASSIGNED;
    CHECK(!ce_debounce_read_state(&b, 400000));

    /* the configuration changes: stop releases the old pin, start takes the new one */
    pin_a = PC;
    ce_debounce_stop_config_list(&list);
    CHECK(ce_pin_owner(&repo, PA) == 0);
    CHECK(ce_pin_owner(&repo, PB) == 0);        /* b changed too: its pin is now unassigned */
    ce_debounce_start_config_list(&list);
    CHECK(ce_pin_owner(&repo, PC) != 0);
    EQ(a.active_pin, PC);
    /* b's pin changed to unassigned: its old pin was released, and the new one is not valid */
    CHECK(ce_pin_owner(&repo, PB) == 0);
    /* nothing changed: no traffic on the repository */
    ce_debounce_stop_config_list(&list);
    ce_debounce_start_config_list(&list);
    CHECK(ce_pin_owner(&repo, PC) != 0);
    EQ(repo.err.count, 0);

    /* rusEFI's start.startStop (test_start_stop.cpp:295-309): the start/stop button is a
     * pull-up input and the mock pin reads low at start. Time is 1 s after the start. */
    {
        ce_pinrepo r2;
        ce_debounce_list l2;
        ce_debounce ss;
        p_u16 pss = PA;
        int mss = CE_PI_PULLUP;

        ce_pinrepo_init(&r2, 0, 0);
        l2.first = 0;
        ce_debounce_zero(&ss, "startStop");
        ce_debounce_init(&ss, &l2, &r2, 100, &pss, &mss, 0);
        /* pull-up means inverted value: true on start-up */
        CHECK(ce_debounce_read_state(&ss, 1000000UL));
        /* the button line goes high ("this is a pull-up, so true on start-up"): remember
         * about debounce, the same instant still reads pressed */
        r2.mock[ia] = 1;
        CHECK(ce_debounce_read_state(&ss, 1000000UL));
        /* 10 s later the released button is seen */
        CHECK(!ce_debounce_read_state(&ss, 11000000UL));
    }
}

/* ---- timer ---- */

static void test_dtimer(void)
{
    ce_dtimer t;

    ce_dtimer_init(&t);
    CHECK(ce_dtimer_has_elapsed_us(&t, 0, 1000.0f));
    CHECK(ce_dtimer_has_elapsed_us(&t, 5, 4294967296.0f));
    EQ(ce_dtimer_elapsed_us(&t, 123), 0xFFFFFFFFUL);
    ce_dtimer_reset(&t, 1000);
    CHECK(!ce_dtimer_has_elapsed_us(&t, 1500, 1000.0f));
    CHECK(!ce_dtimer_has_elapsed_us(&t, 2000, 1000.0f));    /* strictly greater */
    CHECK(ce_dtimer_has_elapsed_us(&t, 2001, 1000.0f));
    CHECK(ce_dtimer_has_elapsed_us(&t, 2001, 0.0f));        /* the past has passed */
    CHECK(ce_dtimer_has_elapsed_us(&t, 2001, -5.0f));
    CHECK(!ce_dtimer_has_elapsed_us(&t, 2001, 4294967296.0f));
    CHECK(ce_dtimer_has_elapsed_sec(&t, 1000000UL + 1001UL, 1.0f));
    /* wrap: reset 100 us before the counter wraps, read 300 us after */
    ce_dtimer_reset(&t, 0xFFFFFF9CUL);
    EQ(ce_dtimer_elapsed_us(&t, 200), 300);
}

/* ---- ignition voltage ---- */

static void test_ign(void)
{
    ce_pinrepo repo;
    ce_ign_in in;
    ce_ign_gate g;
    const p_u16 KEY = CE_PIN_ONCHIP_FIRST + 7;
    int ik = KEY - CE_PIN_ONCHIP_FIRST;

    ce_pinrepo_init(&repo, 0, 0);
    in.batt_volts = 5.0f;
    ce_ign_in_defaults(&in);
    EQ(in.digital_pin, CE_PIN_UNASSIGNED);
    EQ(in.digital_mode, CE_PI_DEFAULT);
    EQ(in.has_key_sensor, 0);
    CHECK(!ce_ign_voltage(&repo, &in));             /* no battery voltage: no ignition */
    in.batt_volts = 12.0f;
    /* battery voltage above 6 V */
    CHECK(ce_ign_voltage(&repo, &in));
    in.batt_volts = 6.0f;
    CHECK(!ce_ign_voltage(&repo, &in));             /* strictly above */
    in.batt_volts = 6.01f;
    CHECK(ce_ign_voltage(&repo, &in));
    in.batt_volts = 0.0f;                           /* failed sensor reads 0 */
    CHECK(!ce_ign_voltage(&repo, &in));
    /* a separate key sensor takes over from the battery */
    in.has_key_sensor = 1;
    in.batt_volts = 12.0f;
    in.key_volts = 2.0f;
    CHECK(!ce_ign_voltage(&repo, &in));
    in.key_volts = 11.0f;
    CHECK(ce_ign_voltage(&repo, &in));
    /* the digital key pin has priority over both */
    in.digital_pin = KEY;
    in.digital_mode = CE_PI_DEFAULT;
    repo.mock[ik] = 0;
    CHECK(!ce_ign_voltage(&repo, &in));
    repo.mock[ik] = 1;
    CHECK(ce_ign_voltage(&repo, &in));
    in.digital_mode = CE_PI_INVERTED_DEFAULT;
    CHECK(!ce_ign_voltage(&repo, &in));
    /* without a repository the pin is not read */
    in.digital_mode = CE_PI_DEFAULT;
    CHECK(ce_ign_voltage(0, &in));
    in.key_volts = 1.0f;
    CHECK(!ce_ign_voltage(0, &in));

    /* IgnVoltageGatekeeper */
    g.initialized = 0;
    g.last_event = 0;
    CHECK(ce_ign_gate_have_voltage(&g, 1));
    EQ(g.last_event, CE_IGN_GATE_NOTHING);
    CHECK(!ce_ign_gate_have_voltage(&g, 0));
    EQ(g.last_event, CE_IGN_GATE_NEEDS_BAT);        /* "Smart chip needs battery voltage" */
    g.initialized = 1;
    CHECK(!ce_ign_gate_have_voltage(&g, 0));
    EQ(g.last_event, CE_IGN_GATE_POWERLOSS);        /* "Power loss? Would have to re-init" */
    EQ(g.initialized, 0);
    CHECK(!ce_ign_gate_have_voltage(&g, 0));
    EQ(g.last_event, CE_IGN_GATE_NEEDS_BAT);
}

void test_drvmisc(void)
{
    test_ws2812();
    test_sigdebounce();
    test_button();
    test_dtimer();
    test_ign();
}
