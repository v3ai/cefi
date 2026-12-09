/* blt_gpio.h - the pin handling the bootloaders of the F7, H7 and AT32 share (the GPIO block
 * is the STM32F4's on all three): outputs low at reset, LEDs, alternate functions. Included
 * by <mcu>/blt_mcu.c after board_cfg.h and the platform's register header, with
 * BLT_GPIO_CLOCKS_ON() defined (the RCC enable of the GPIO ports) and BLT_LED_OFF (the level
 * of an LED that is off). Same as the F4 bootloader's main.c and the platforms' hw.c
 * hw_outputs_safe(). Platform code (C99). */
#ifndef BLT_GPIO_H
#define BLT_GPIO_H

#include <stdint.h>

static const pin blt_outs[] = BOARD_OUTS;
static const pin blt_safe_low[] = BOARD_SAFE_LOW;
static const pin blt_drv = PIN_DRV_EN;
static const pin blt_led[4] = { PIN_LED_RUN, PIN_LED_COMM, PIN_LED_WARN, PIN_LED_ERR };

static void gpio_mode(pin p, uint32_t mode, uint32_t otype, uint32_t pull)
{
    uint32_t s2 = 2u * p.bit;

    if (!p.port)
        return;
    GPIO_OTYPER(p.port) = (GPIO_OTYPER(p.port) & ~(1u << p.bit)) | (otype << p.bit);
    GPIO_OSPEEDR(p.port) &= ~(3u << s2);
    GPIO_PUPDR(p.port) = (GPIO_PUPDR(p.port) & ~(3u << s2)) | (pull << s2);
    GPIO_MODER(p.port) = (GPIO_MODER(p.port) & ~(3u << s2)) | (mode << s2);
}

static void gpio_write(pin p, int on)
{
    if (p.port)
        GPIO_BSRR(p.port) = on ? (1u << p.bit) : (1u << (p.bit + 16u));
}

static void gpio_low(pin p)
{
    gpio_write(p, 0);
    gpio_mode(p, 1u, 0u, 0u);
}

static void gpio_af(pin p, uint32_t af)
{
    uint32_t s4 = 4u * (p.bit & 7u);

    if (p.bit < 8u)
        GPIO_AFRL(p.port) = (GPIO_AFRL(p.port) & ~(0xFu << s4)) | (af << s4);
    else
        GPIO_AFRH(p.port) = (GPIO_AFRH(p.port) & ~(0xFu << s4)) | (af << s4);
    GPIO_OSPEEDR(p.port) = (GPIO_OSPEEDR(p.port) & ~(3u << (2u * p.bit))) | (2u << (2u * p.bit));
    gpio_mode(p, 2u, 0u, 0u);
}

/* Called from reset (before RAM is set up) by the platform's startup.c: every output of the
   board low, the driver enable released, as the application does it. */
void hw_outputs_safe(void)
{
    unsigned i;

    BLT_GPIO_CLOCKS_ON();
    if (blt_drv.port) {
        GPIO_BSRR(blt_drv.port) = 1u << blt_drv.bit;
        gpio_mode(blt_drv, 1u, 1u, 0u);
    }
    for (i = 0; i < sizeof(blt_outs) / sizeof(blt_outs[0]); i++)
        gpio_low(blt_outs[i]);
    for (i = 0; i < sizeof(blt_safe_low) / sizeof(blt_safe_low[0]); i++)
        gpio_low(blt_safe_low[i]);
    for (i = 0; i < 4u; i++) {
        gpio_write(blt_led[i], BLT_LED_OFF);
        gpio_mode(blt_led[i], 1u, 0u, 0u);
    }
}

void blt_mcu_led(unsigned idx, int on)
{
    if (idx < 4u)
        gpio_write(blt_led[idx], BLT_LED_OFF ? !on : on);
}

#endif
