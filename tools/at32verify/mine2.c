/* the same bit positions, as the AT32 platform code writes them (src/plat/at32f435/*.c) */
#include <stdint.h>
#include "tab.h"

#define B(name, v) { name, (uintptr_t)(v) }
const tab_ent my_bits[] = {
    B("AHB1.GPIOA", 0), B("AHB1.GPIOH", 7),                 /* hw.c: RCC_AHB1ENR |= 0xFF */
    B("AHB1.DMA2", 24), B("AHB2.OTGFS", 7),                  /* hw.c, usb.c */
    B("APB1.TIM2", 0), B("APB1.USART3", 18), B("APB1.CAN1", 25), B("APB1.CAN2", 26),
    B("APB1.PWR", 28), B("APB1.SPI2", 14), B("APB1.SPI3", 15),
    B("APB2.ADC1", 8), B("APB2.ADC3", 10), B("APB2.SPI1", 12), B("APB2.SYSCFG", 14),
    B("CR.HSEON", 16), B("CR.HSERDY", 17), B("CR.HSEBYP", 18), B("CR.PLLON", 24), B("CR.PLLRDY", 25),
    B("PLL.M", 0), B("PLL.N", 6), B("PLL.P", 16), B("PLL.SRC", 22),   /* clock.c */
    B("CFGR.SWS", 2), B("CFGR.HPRE", 4), B("CFGR.PPRE1", 10), B("CFGR.PPRE2", 13),
    B("CFGR.SW_PLL", 2), B("CFGR.APB_DIV2", 4), B("CFGR.APB_DIV1", 0), B("CFGR.APB2_DIV2", 4),
    B("MISC2.AUTOSTEP", 4), B("MISC2.AUTOSTEP_MASK", 3), B("MISC2.USBDIV", 12),
    B("MISC2.USBDIV6", 11), B("MISC2.USBDIV1_5", 0), B("MISC2.USBDIV7", 12), B("MISC2.USBDIV3", 5),
    B("PWR.LDO13", 1), B("PWR.DBP", 8), B("BDCR.LSEON", 0),
    B("FL.PRGM", 0), B("FL.SECERS", 1), B("FL.ERSTR", 6), B("FL.LOCK", 7),    /* hw.c */
    B("FL.OBF", 0), B("FL.PRGMERR", 2), B("FL.EPPERR", 4), B("FL.ODF", 5),
    B("TIM.PMEN", 10), B("ADC.ADON", 0), B("ADC.CONT", 1), B("ADC.DMA", 8), B("ADC.DDS", 9), B("ADC.SWSTART", 30),
    B("ADC.SCAN", 8), B("ADC.SQR1L", 20), B("ADC.EOC", 1),
    B("USART.TE", 3), B("USART.RE", 2), B("USART.UE", 13), B("USART.M", 12), B("USART.PCE", 10),
    B("USART.RXNE", 5), B("USART.TXE", 7),
    B("OTG.PWRDWN", 16), B("OTG.NOVBUSSENS", 21),
    { 0, 0 }
};
