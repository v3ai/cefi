/* stm32h723_regcheck.c - checks what cefi's STM32H7 platform (src/plat/stm32h7, built with
 * -DSTM32H723xx for a board whose `plat` file names h723) uses on the STM32H723, against ST's
 * CMSIS device header stm32h723xx.h that ChibiOS (and so rusEFI) carries. The registers
 * the H723 shares with the H743 are checked by stm32h7_regcheck.c against the H743 header;
 * this file checks the ones the H723 differs in: one flash bank, the single USB OTG
 * (OTG_HS1 at 0x40040000), the D2 SRAM clock bits, the RCC / PWR / FLASH / DBGMCU / ADC1-2
 * / FDCAN1-2 / SPI1-3 / EXTI addresses and IRQ numbers the clock, flash, USB and SD code
 * write. Nothing is built or run: every check is a static assertion. Not part of
 * ./build.sh (the CMSIS header is not in this repository); run it with the CMSIS directories
 * of a rusEFI checkout:
 *
 *   C=<rusefi>/firmware/ChibiOS/os/common/ext
 *   arm-none-eabi-gcc -std=gnu11 -mcpu=cortex-m7 -mthumb -fsyntax-only -DSTM32H723xx \
 *       -I$C/ARM/CMSIS/Core/Include -I$C/ST/STM32H7xx -Isrc/plat/stm32h7 \
 *       tools/stm32h723_regcheck.c
 *
 * Host tool (C11 with GNU enums). Checked against ChibiOS at rusEFI 4185dc5. */
#include <stddef.h>
#include "stm32h723xx.h"

/* ST's values, frozen before cefi's macros of the same names replace them */
enum {
    S_RCC = RCC_BASE, S_PWR = PWR_BASE, S_FLASH = FLASH_R_BASE, S_OTG = USB1_OTG_HS_PERIPH_BASE,
    S_DBGMCU = DBGMCU_BASE, S_ADC1 = ADC1_BASE, S_ADC12C = ADC12_COMMON_BASE, S_IWDG = IWDG1_BASE,
    S_FDCAN1 = FDCAN1_BASE, S_FDCAN2 = FDCAN2_BASE, S_SRAMCAN = SRAMCAN_BASE,
    S_SPI1 = SPI1_BASE, S_SPI2 = SPI2_BASE, S_SPI3 = SPI3_BASE, S_EXTI = EXTI_BASE,
    S_SYSCFG = SYSCFG_BASE, S_TIM2 = TIM2_BASE, S_TIM17 = TIM17_BASE, S_DMA2 = DMA2_BASE,
    S_GPIOA = GPIOA_BASE, S_GPIOK = GPIOK_BASE,
    S_SRAM1 = D2_AHBSRAM1_BASE, S_SRAM2 = D2_AHBSRAM2_BASE, S_DTCM = D1_DTCMRAM_BASE,
    S_FLASH1 = FLASH_BANK1_BASE, S_FLASH_END = FLASH_END,
    M_USBOTG = RCC_AHB1ENR_USB1OTGHSEN, M_SRAM1 = RCC_AHB2ENR_SRAM1EN, M_SRAM2 = RCC_AHB2ENR_SRAM2EN,
    M_LDOEN = PWR_CR3_LDOEN, M_USBREGEN = PWR_CR3_USBREGEN, M_USB33DEN = PWR_CR3_USB33DEN,
    M_VOS = PWR_D3CR_VOS, M_VOSRDY = PWR_D3CR_VOSRDY, M_ACTVOSRDY = PWR_CSR1_ACTVOSRDY,
    M_SER = FLASH_CR_SER, M_PG = FLASH_CR_PG, M_START = FLASH_CR_START, M_LOCK = FLASH_CR_LOCK,
    M_QW = FLASH_SR_QW, M_WBNE = FLASH_SR_WBNE, M_BSY = FLASH_SR_BSY,
    M_PHYSEL = USB_OTG_GUSBCFG_PHYSEL, M_PWRDWN = USB_OTG_GCCFG_PWRDWN, M_VBDEN = USB_OTG_GCCFG_VBDEN,
    I_EXTI0 = EXTI0_IRQn, I_EXTI4 = EXTI4_IRQn, I_EXTI9_5 = EXTI9_5_IRQn, I_TIM2 = TIM2_IRQn,
    I_EXTI15_10 = EXTI15_10_IRQn, I_FDCAN1_IT0 = FDCAN1_IT0_IRQn, I_FDCAN2_IT0 = FDCAN2_IT0_IRQn,
    I_DMA2_S0 = DMA2_Stream0_IRQn
};
#undef RCC_BASE
#undef PWR_BASE
#undef TIM2_BASE
#undef TIM17_BASE
#undef ADC1_BASE
#undef DMA2_BASE
#undef SPI1_BASE
#undef SPI2_BASE
#undef SPI3_BASE
#undef FDCAN1_BASE
#undef FDCAN2_BASE
#undef SRAMCAN_BASE
#undef GPIOA
#undef GPIOB
#undef GPIOC
#undef GPIOD
#undef GPIOE
#undef GPIOF
#undef GPIOG
#undef GPIOH
#undef GPIOI
#undef GPIOJ
#undef GPIOK
#undef IWDG_KR
#undef ADC12_COMMON
#undef ADC3_BASE
#undef ADC3_COMMON
#undef FDCAN_CCU_BASE
#undef USART3_BASE
#include "stm32h7.h"

#define A(x) ((uint32_t)(uintptr_t)&(x))
#define CHK(mine, base, type, field) \
    _Static_assert(A(mine) == (uint32_t)(base) + offsetof(type, field), #mine)
#define BIT(mine, theirs) _Static_assert((uint32_t)(mine) == (uint32_t)(theirs), #mine)

CHK(RCC_CR, S_RCC, RCC_TypeDef, CR);
CHK(RCC_PLLCKSELR, S_RCC, RCC_TypeDef, PLLCKSELR);
CHK(RCC_PLLCFGR, S_RCC, RCC_TypeDef, PLLCFGR);
CHK(RCC_PLL1DIVR, S_RCC, RCC_TypeDef, PLL1DIVR);
CHK(RCC_PLL3DIVR, S_RCC, RCC_TypeDef, PLL3DIVR);
CHK(RCC_D1CCIPR, S_RCC, RCC_TypeDef, D1CCIPR);
CHK(RCC_D2CCIP1R, S_RCC, RCC_TypeDef, D2CCIP1R);
CHK(RCC_D2CCIP2R, S_RCC, RCC_TypeDef, D2CCIP2R);
CHK(RCC_D3CCIPR, S_RCC, RCC_TypeDef, D3CCIPR);
CHK(RCC_RSR, S_RCC, RCC_TypeDef, RSR);
CHK(RCC_AHB1ENR, S_RCC, RCC_TypeDef, AHB1ENR);
CHK(RCC_AHB2ENR, S_RCC, RCC_TypeDef, AHB2ENR);
CHK(RCC_AHB4ENR, S_RCC, RCC_TypeDef, AHB4ENR);
CHK(RCC_APB1LENR, S_RCC, RCC_TypeDef, APB1LENR);
CHK(RCC_APB2ENR, S_RCC, RCC_TypeDef, APB2ENR);
CHK(FLASH_ACR, S_FLASH, FLASH_TypeDef, ACR);
CHK(FLASH_KEYR1, S_FLASH, FLASH_TypeDef, KEYR1);
CHK(FLASH_CR1, S_FLASH, FLASH_TypeDef, CR1);
CHK(FLASH_SR1, S_FLASH, FLASH_TypeDef, SR1);
CHK(FLASH_CCR1, S_FLASH, FLASH_TypeDef, CCR1);
CHK(PWR_CR1, S_PWR, PWR_TypeDef, CR1);
CHK(PWR_CSR1, S_PWR, PWR_TypeDef, CSR1);
CHK(PWR_CR3, S_PWR, PWR_TypeDef, CR3);
CHK(PWR_D3CR, S_PWR, PWR_TypeDef, D3CR);
_Static_assert(A(DBGMCU_IDCODE) == S_DBGMCU + offsetof(DBGMCU_TypeDef, IDCODE), "DBGMCU_IDCODE");

/* the one USB OTG: the registers usb.c writes, against ST's OTG struct (global at the
   base, device registers at +0x800, endpoints at +0x900 / +0xB00, FIFOs at +0x1000) */
_Static_assert(OTG == S_OTG, "OTG");
CHK(OTG_GOTGCTL, S_OTG, USB_OTG_GlobalTypeDef, GOTGCTL);
CHK(OTG_GAHBCFG, S_OTG, USB_OTG_GlobalTypeDef, GAHBCFG);
CHK(OTG_GUSBCFG, S_OTG, USB_OTG_GlobalTypeDef, GUSBCFG);
CHK(OTG_GRSTCTL, S_OTG, USB_OTG_GlobalTypeDef, GRSTCTL);
CHK(OTG_GINTSTS, S_OTG, USB_OTG_GlobalTypeDef, GINTSTS);
CHK(OTG_GINTMSK, S_OTG, USB_OTG_GlobalTypeDef, GINTMSK);
CHK(OTG_GRXSTSP, S_OTG, USB_OTG_GlobalTypeDef, GRXSTSP);
CHK(OTG_GRXFSIZ, S_OTG, USB_OTG_GlobalTypeDef, GRXFSIZ);
CHK(OTG_DIEPTXF0, S_OTG, USB_OTG_GlobalTypeDef, DIEPTXF0_HNPTXFSIZ);
CHK(OTG_GCCFG, S_OTG, USB_OTG_GlobalTypeDef, GCCFG);
CHK(OTG_DIEPTXF(1), S_OTG, USB_OTG_GlobalTypeDef, DIEPTXF[0]);
CHK(OTG_DCFG, S_OTG + USB_OTG_DEVICE_BASE, USB_OTG_DeviceTypeDef, DCFG);
CHK(OTG_DCTL, S_OTG + USB_OTG_DEVICE_BASE, USB_OTG_DeviceTypeDef, DCTL);
CHK(OTG_DIEPMSK, S_OTG + USB_OTG_DEVICE_BASE, USB_OTG_DeviceTypeDef, DIEPMSK);
CHK(OTG_DOEPMSK, S_OTG + USB_OTG_DEVICE_BASE, USB_OTG_DeviceTypeDef, DOEPMSK);
CHK(OTG_DAINT, S_OTG + USB_OTG_DEVICE_BASE, USB_OTG_DeviceTypeDef, DAINT);
CHK(OTG_DAINTMSK, S_OTG + USB_OTG_DEVICE_BASE, USB_OTG_DeviceTypeDef, DAINTMSK);
CHK(OTG_DIEPCTL(1), S_OTG + USB_OTG_IN_ENDPOINT_BASE + USB_OTG_EP_REG_SIZE, USB_OTG_INEndpointTypeDef, DIEPCTL);
CHK(OTG_DOEPCTL(1), S_OTG + USB_OTG_OUT_ENDPOINT_BASE + USB_OTG_EP_REG_SIZE, USB_OTG_OUTEndpointTypeDef, DOEPCTL);
_Static_assert(OTG + 0xE00u == S_OTG + USB_OTG_PCGCCTL_BASE, "PCGCCTL");
_Static_assert(RCC_USB_OTG_EN == M_USBOTG, "RCC_USB_OTG_EN");
_Static_assert(RCC_USB_ALL_EN == M_USBOTG, "RCC_USB_ALL_EN");
BIT(USB_OTG_FIFO_BASE, 0x1000u);
BIT(M_PHYSEL, 1u << 6);
BIT(M_PWRDWN, 1u << 16);
BIT(M_VBDEN, 1u << 21);

/* the D2 SRAM clock bits and the memory the linker script uses */
_Static_assert(RCC_SRAM_EN == (M_SRAM1 | M_SRAM2), "RCC_SRAM_EN");
BIT(S_SRAM1, 0x30000000u);
BIT(S_SRAM2, 0x30004000u);                 /* contiguous with SRAM1: the 32 KB DMA window */
BIT(S_DTCM, 0x20000000u);
BIT(S_FLASH1, 0x08000000u);
BIT(S_FLASH_END, 0x080FFFFFu);             /* one 1 MB bank: the tune sectors are 0x080C0000 and 0x080E0000 */

/* the bits clock.c / flash.c write by number */
BIT(M_LDOEN, 1u << 1);
BIT(M_USBREGEN, 1u << 25);
BIT(M_USB33DEN, 1u << 24);
BIT(M_ACTVOSRDY, 1u << 13);
BIT(M_VOSRDY, 1u << 13);
BIT(M_VOS, 3u << 14);
BIT(M_LOCK, 1u << 0);
BIT(M_PG, 1u << 1);
BIT(M_SER, 1u << 2);
BIT(M_START, 1u << 7);
BIT(M_BSY, 1u << 0);
BIT(M_WBNE, 1u << 1);
BIT(M_QW, 1u << 2);

/* the interrupt numbers the vector table uses */
BIT(IRQ_EXTI0, I_EXTI0);
BIT(IRQ_EXTI0 + 4u, I_EXTI4);
BIT(IRQ_EXTI9_5, I_EXTI9_5);
BIT(IRQ_TIM2, I_TIM2);
BIT(IRQ_EXTI15_10, I_EXTI15_10);
BIT(IRQ_FDCAN1_IT0, I_FDCAN1_IT0);
BIT(IRQ_FDCAN2_IT0, I_FDCAN2_IT0);
BIT(IRQ_DMA2_S0, I_DMA2_S0);

/* the peripherals the same on both parts keep their addresses */
_Static_assert(ADC1_BASE == S_ADC1, "ADC1");
_Static_assert(FDCAN1_BASE == S_FDCAN1, "FDCAN1");
_Static_assert(FDCAN2_BASE == S_FDCAN2, "FDCAN2");
_Static_assert(SRAMCAN_BASE == S_SRAMCAN, "SRAMCAN");
_Static_assert(SPI1_BASE == S_SPI1 && SPI2_BASE == S_SPI2 && SPI3_BASE == S_SPI3, "SPI");
_Static_assert(TIM17_BASE == S_TIM17 && TIM2_BASE == S_TIM2, "TIM");
_Static_assert(DMA2_BASE == S_DMA2, "DMA2");

/* IWDG1: the flash erase stretches the watchdog on the H723 (one bank, the CPU stalls), so
   its registers are checked here too */
CHK(IWDG_PR, S_IWDG, IWDG_TypeDef, PR);
CHK(IWDG_RLR, S_IWDG, IWDG_TypeDef, RLR);
CHK(IWDG_SR, S_IWDG, IWDG_TypeDef, SR);
BIT(0x58004800u, S_IWDG);
