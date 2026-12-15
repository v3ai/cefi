/* stm32h7.h - the STM32H743 registers this firmware uses, from ST RM0433 (checked
 * against the CMSIS stm32h743xx.h that ChibiOS carries, the H7 device header ChibiOS
 * and rusEFI build with). Platform code (UNIVERSAL_C.md section 11): C99, not universal.
 * No vendor headers. Same shape as stm32f4.h.
 *
 * STM32H723 (RM0468, CMSIS stm32h723xx.h): build with -DSTM32H723xx (build.sh does, for a
 * board whose `plat` file names h723). The registers are the H743's except what is under
 * #ifdef STM32H723xx below: one 1 MB flash bank (no bank 2 registers), one USB OTG (the
 * OTG_HS1 core at 0x40040000 with its on-chip full-speed PHY on PA11/PA12: the H743's
 * USB2 OTG_FS does not exist), SRAM1/SRAM2 only in the D2 domain (no SRAM3). */
#ifndef STM32H7_H
#define STM32H7_H

#include <stdint.h>

#define REG(a) (*(volatile uint32_t *)(uintptr_t)(a))

/* ---- core (Cortex-M7) ---- */
#define SCB_VTOR        REG(0xE000ED08u)
#define SCB_AIRCR       REG(0xE000ED0Cu)
#define SCB_CCR         REG(0xE000ED14u)
#define SCB_CPACR       REG(0xE000ED88u)
#define SCB_CCSIDR      REG(0xE000ED80u)
#define SCB_CSSELR      REG(0xE000ED84u)
#define SCB_ICIALLU     REG(0xE000EF50u)
#define SCB_DCIMVAC     REG(0xE000EF5Cu)
#define SCB_DCISW       REG(0xE000EF60u)
#define SCB_DCCMVAC     REG(0xE000EF68u)
#define SCB_ICSR        REG(0xE000ED04u)
#define SCB_SHPR3       REG(0xE000ED20u)
#define SYST_CSR        REG(0xE000E010u)
#define SYST_RVR        REG(0xE000E014u)
#define SYST_CVR        REG(0xE000E018u)
#define MPU_CTRL        REG(0xE000ED94u)
#define MPU_RNR         REG(0xE000ED98u)
#define MPU_RBAR        REG(0xE000ED9Cu)
#define MPU_RASR        REG(0xE000EDA0u)
#define NVIC_ISER(n)    REG(0xE000E100u + 4u * (n))
#define NVIC_ICER(n)    REG(0xE000E180u + 4u * (n))
#define NVIC_IPR8(n)    (*(volatile uint8_t *)(uintptr_t)(0xE000E400u + (n)))

static inline void irq_disable(void) { __asm__ volatile ("cpsid i" ::: "memory"); }
static inline void irq_enable(void)  { __asm__ volatile ("cpsie i" ::: "memory"); }
static inline void dsb(void)         { __asm__ volatile ("dsb" ::: "memory"); }
static inline void isb(void)         { __asm__ volatile ("isb" ::: "memory"); }
static inline void nvic_enable(unsigned irq, unsigned prio)
{
    NVIC_IPR8(irq) = (uint8_t)(prio << 4);      /* 4 priority bits, as on the F4 */
    NVIC_ISER(irq >> 5) = 1u << (irq & 31u);
}

/* IRQ numbers (RM0433 table 144) */
#define IRQ_EXTI0        6u    /* EXTI1..4 are 7..10 */
#define IRQ_FDCAN1_IT0  19u
#define IRQ_FDCAN2_IT0  20u
#define IRQ_EXTI9_5     23u
#define IRQ_TIM2        28u
#define IRQ_EXTI15_10   40u
#define IRQ_DMA2_S0     56u
#define IRQ_OTG_FS     101u    /* polled, not enabled (H723: OTG_HS is 77) */
#define N_IRQ          150u    /* 0..149 */

/* ---- RCC (0x58024400) ---- */
#define RCC_BASE        0x58024400u
#define RCC_CR          REG(RCC_BASE + 0x00u)
#define RCC_CFGR        REG(RCC_BASE + 0x10u)
#define RCC_D1CFGR      REG(RCC_BASE + 0x18u)
#define RCC_D2CFGR      REG(RCC_BASE + 0x1Cu)
#define RCC_D3CFGR      REG(RCC_BASE + 0x20u)
#define RCC_PLLCKSELR   REG(RCC_BASE + 0x28u)
#define RCC_PLLCFGR     REG(RCC_BASE + 0x2Cu)
#define RCC_PLL1DIVR    REG(RCC_BASE + 0x30u)
#define RCC_PLL1FRACR   REG(RCC_BASE + 0x34u)
#define RCC_PLL3DIVR    REG(RCC_BASE + 0x40u)
#define RCC_PLL3FRACR   REG(RCC_BASE + 0x44u)
#define RCC_D1CCIPR     REG(RCC_BASE + 0x4Cu)
#define RCC_D2CCIP1R    REG(RCC_BASE + 0x50u)
#define RCC_D2CCIP2R    REG(RCC_BASE + 0x54u)
#define RCC_D3CCIPR     REG(RCC_BASE + 0x58u)
#define RCC_BDCR        REG(RCC_BASE + 0x70u)
#define RCC_RSR         REG(RCC_BASE + 0xD0u)    /* reset status: RMVF bit 16, BORRSTF 21, PORRSTF 23, SFTRSTF 24 */
#define RCC_AHB1ENR     REG(RCC_BASE + 0xD8u)
#define RCC_AHB2ENR     REG(RCC_BASE + 0xDCu)
#define RCC_AHB4ENR     REG(RCC_BASE + 0xE0u)
#define RCC_APB1LENR    REG(RCC_BASE + 0xE8u)
#define RCC_APB1HENR    REG(RCC_BASE + 0xECu)
#define RCC_APB2ENR     REG(RCC_BASE + 0xF0u)
#define RCC_APB4ENR     REG(RCC_BASE + 0xF4u)

/* ---- FLASH interface (0x52002000): two banks of 8 x 128 KB sectors, 256-bit flash words
   (the H723 has one 1 MB bank: 8 sectors, no second register set) ---- */
#define FLASH_BASE_R    0x52002000u
#define FLASH_ACR       REG(FLASH_BASE_R + 0x00u)
#define FLASH_KEYR1     REG(FLASH_BASE_R + 0x04u)
#define FLASH_CR1       REG(FLASH_BASE_R + 0x0Cu)
#define FLASH_SR1       REG(FLASH_BASE_R + 0x10u)
#define FLASH_CCR1      REG(FLASH_BASE_R + 0x14u)
#ifndef STM32H723xx
#define FLASH_KEYR2     REG(FLASH_BASE_R + 0x104u)
#define FLASH_CR2       REG(FLASH_BASE_R + 0x10Cu)
#define FLASH_SR2       REG(FLASH_BASE_R + 0x110u)
#define FLASH_CCR2      REG(FLASH_BASE_R + 0x114u)
#endif

/* ---- PWR (0x58024800) ---- */
#define PWR_BASE        0x58024800u
#define PWR_CR1         REG(PWR_BASE + 0x00u)
#define PWR_CSR1        REG(PWR_BASE + 0x04u)   /* PVDO bit 4, ACTVOSRDY bit 13 */
#define DBGMCU_IDCODE   REG(0x5C001000u)         /* DEV_ID 11:0, REV_ID 31:16 (0x2003 = revision V) */
#define PWR_CR3         REG(PWR_BASE + 0x0Cu)
#define PWR_D3CR        REG(PWR_BASE + 0x18u)

/* ---- IWDG1 (0x58004800), LSI ---- */
#define IWDG_KR         REG(0x58004800u)
#define IWDG_PR         REG(0x58004804u)
#define IWDG_RLR        REG(0x58004808u)
#define IWDG_SR         REG(0x5800480Cu)

/* ---- GPIO: AHB4, ports A..K every 0x400 (same registers as the F4) ---- */
#define GPIOA 0x58020000u
#define GPIOB 0x58020400u
#define GPIOC 0x58020800u
#define GPIOD 0x58020C00u
#define GPIOE 0x58021000u
#define GPIOF 0x58021400u
#define GPIOG 0x58021800u
#define GPIOH 0x58021C00u
#define GPIOI 0x58022000u
#define GPIOJ 0x58022400u
#define GPIOK 0x58022800u
#define GPIO_INDEX(p)   (((p) - GPIOA) / 0x400u)   /* A = 0: the EXTICR port code */
#define GPIO_MODER(p)   REG((p) + 0x00u)
#define GPIO_OTYPER(p)  REG((p) + 0x04u)
#define GPIO_OSPEEDR(p) REG((p) + 0x08u)
#define GPIO_PUPDR(p)   REG((p) + 0x0Cu)
#define GPIO_IDR(p)     REG((p) + 0x10u)
#define GPIO_ODR(p)     REG((p) + 0x14u)
#define GPIO_BSRR(p)    REG((p) + 0x18u)
#define GPIO_AFRL(p)    REG((p) + 0x20u)
#define GPIO_AFRH(p)    REG((p) + 0x24u)

/* ---- SYSCFG (0x58000400) / EXTI (0x58000000, CPU1 masks at +0x80) ---- */
#define SYSCFG_EXTICR(n) REG(0x58000408u + 4u * (n))     /* n = 0..3 */
#define EXTI_RTSR1      REG(0x58000000u)
#define EXTI_FTSR1      REG(0x58000004u)
#define EXTI_C1IMR1     REG(0x58000080u)
#define EXTI_C1PR1      REG(0x58000088u)

/* ---- TIM2 (32-bit, APB1, timer clock 200 MHz) ---- */
#define TIM2_BASE       0x40000000u
#define TIM2_CR1        REG(TIM2_BASE + 0x00u)
#define TIM2_DIER       REG(TIM2_BASE + 0x0Cu)
#define TIM2_SR         REG(TIM2_BASE + 0x10u)
#define TIM2_EGR        REG(TIM2_BASE + 0x14u)
#define TIM2_CCMR1      REG(TIM2_BASE + 0x18u)
#define TIM2_CNT        REG(TIM2_BASE + 0x24u)
#define TIM2_PSC        REG(TIM2_BASE + 0x28u)
#define TIM2_ARR        REG(TIM2_BASE + 0x2Cu)
#define TIM2_CCR1       REG(TIM2_BASE + 0x34u)
#define TIM2_CCR2       REG(TIM2_BASE + 0x38u)
#define TIM2_CCR3       REG(TIM2_BASE + 0x3Cu)

/* ---- TIM17: input 1 can be the HSE 1 MHz clock (HSE / RTCPRE), to measure the crystal ---- */
#define TIM17_BASE      0x40014800u
#define TIM17_CR1       REG(TIM17_BASE + 0x00u)
#define TIM17_SR        REG(TIM17_BASE + 0x10u)
#define TIM17_CCMR1     REG(TIM17_BASE + 0x18u)
#define TIM17_CCER      REG(TIM17_BASE + 0x20u)
#define TIM17_CNT       REG(TIM17_BASE + 0x24u)
#define TIM17_PSC       REG(TIM17_BASE + 0x28u)
#define TIM17_ARR       REG(TIM17_BASE + 0x2Cu)
#define TIM17_CCR1      REG(TIM17_BASE + 0x34u)
#define TIM17_TISEL     REG(TIM17_BASE + 0x68u)

/* ---- ADC1 (+ADC2, common block) and ADC3: ADCv4 ---- */
#define ADC1_BASE       0x40022000u
#define ADC12_COMMON    0x40022300u
#define ADC3_BASE       0x58026000u
#define ADC3_COMMON     0x58026300u
#define ADC_ISR(b)      REG((b) + 0x00u)
#define ADC_CR(b)       REG((b) + 0x08u)
#define ADC_CFGR(b)     REG((b) + 0x0Cu)
#define ADC_CFGR2(b)    REG((b) + 0x10u)
#define ADC_SMPR1(b)    REG((b) + 0x14u)       /* channels 0..9 */
#define ADC_SMPR2(b)    REG((b) + 0x18u)       /* channels 10..19 */
#define ADC_PCSEL(b)    REG((b) + 0x1Cu)
#define ADC_SQR1(b)     REG((b) + 0x30u)
#define ADC_SQR2(b)     REG((b) + 0x34u)
#define ADC_SQR3(b)     REG((b) + 0x38u)
#define ADC_SQR4(b)     REG((b) + 0x3Cu)
#define ADC_DR_ADDR(b)  ((b) + 0x40u)
#define ADC_DIFSEL(b)   REG((b) + 0xC0u)
#define ADC_CCR(c)      REG((c) + 0x08u)

/* ---- DMA2 + DMAMUX1: stream n of DMA2 is DMAMUX1 channel 8 + n ---- */
#define DMA2_BASE       0x40020400u
#define DMA2_LIFCR      REG(DMA2_BASE + 0x08u)
#define DMA2_S0CR       REG(DMA2_BASE + 0x10u)
#define DMA2_S0NDTR     REG(DMA2_BASE + 0x14u)
#define DMA2_S0PAR      REG(DMA2_BASE + 0x18u)
#define DMA2_S0M0AR     REG(DMA2_BASE + 0x1Cu)
#define DMA2_S0FCR      REG(DMA2_BASE + 0x24u)
#define DMA2_S1CR       REG(DMA2_BASE + 0x28u)
#define DMA2_S1NDTR     REG(DMA2_BASE + 0x2Cu)
#define DMA2_S1PAR      REG(DMA2_BASE + 0x30u)
#define DMA2_S1M0AR     REG(DMA2_BASE + 0x34u)
#define DMA2_S1FCR      REG(DMA2_BASE + 0x3Cu)
#define DMAMUX1_CCR(n)  REG(0x40020800u + 4u * (n))
#define DMAREQ_ADC1     9u
#define DMAREQ_ADC3     115u

/* ---- USB OTG_FS (the H743's USB2 OTG FS, 0x40080000, 1.25 KB FIFO RAM like the F4's core;
   on the H723 the one OTG, OTG_HS1 at 0x40040000, used with its full-speed PHY: the
   registers used here are the same) ---- */
#ifdef STM32H723xx
#define OTG             0x40040000u
#define RCC_USB_OTG_EN  (1u << 25)      /* AHB1ENR USB1OTGHSEN */
#define RCC_USB_ALL_EN  (1u << 25)
#define RCC_SRAM_EN     (3u << 29)      /* AHB2ENR SRAM1EN, SRAM2EN */
#else
#define OTG             0x40080000u
#define RCC_USB_OTG_EN  (1u << 27)      /* AHB1ENR USB2OTGFSEN */
#define RCC_USB_ALL_EN  ((1u << 25) | (1u << 27))   /* USB1OTGHSEN, USB2OTGFSEN */
#define RCC_SRAM_EN     (7u << 29)      /* AHB2ENR SRAM1EN, SRAM2EN, SRAM3EN */
#endif
#define OTG_GOTGCTL     REG(OTG + 0x000u)
#define OTG_GAHBCFG     REG(OTG + 0x008u)
#define OTG_GUSBCFG     REG(OTG + 0x00Cu)
#define OTG_GRSTCTL     REG(OTG + 0x010u)
#define OTG_GINTSTS     REG(OTG + 0x014u)
#define OTG_GINTMSK     REG(OTG + 0x018u)
#define OTG_GRXSTSP     REG(OTG + 0x020u)
#define OTG_GRXFSIZ     REG(OTG + 0x024u)
#define OTG_DIEPTXF0    REG(OTG + 0x028u)
#define OTG_GCCFG       REG(OTG + 0x038u)
#define OTG_DIEPTXF(n)  REG(OTG + 0x100u + 4u * (n))     /* n = 1..3 */
#define OTG_DCFG        REG(OTG + 0x800u)
#define OTG_DCTL        REG(OTG + 0x804u)
#define OTG_DSTS        REG(OTG + 0x808u)
#define OTG_DIEPMSK     REG(OTG + 0x810u)
#define OTG_DOEPMSK     REG(OTG + 0x814u)
#define OTG_DAINT       REG(OTG + 0x818u)
#define OTG_DAINTMSK    REG(OTG + 0x81Cu)
#define OTG_DIEPCTL(n)  REG(OTG + 0x900u + 0x20u * (n))
#define OTG_DIEPINT(n)  REG(OTG + 0x908u + 0x20u * (n))
#define OTG_DIEPTSIZ(n) REG(OTG + 0x910u + 0x20u * (n))
#define OTG_DTXFSTS(n)  REG(OTG + 0x918u + 0x20u * (n))
#define OTG_DOEPCTL(n)  REG(OTG + 0xB00u + 0x20u * (n))
#define OTG_DOEPINT(n)  REG(OTG + 0xB08u + 0x20u * (n))
#define OTG_DOEPTSIZ(n) REG(OTG + 0xB10u + 0x20u * (n))
#define OTG_PCGCCTL     REG(OTG + 0xE00u)
#define OTG_FIFO(n)     REG(OTG + 0x1000u * ((n) + 1u))

/* ---- SPI v2 (SPI1 APB2, SPI2/3 APB1; kernel clock PLL1_Q = 80 MHz) ---- */
#define SPI1_BASE       0x40013000u
#define SPI2_BASE       0x40003800u
#define SPI3_BASE       0x40003C00u
#define SPI_CR1(b)      REG((b) + 0x00u)
#define SPI_CR2(b)      REG((b) + 0x04u)
#define SPI_CFG1(b)     REG((b) + 0x08u)
#define SPI_CFG2(b)     REG((b) + 0x0Cu)
#define SPI_SR(b)       REG((b) + 0x14u)
#define SPI_IFCR(b)     REG((b) + 0x18u)
#define SPI_TXDR8(b)    (*(volatile uint8_t *)(uintptr_t)((b) + 0x20u))   /* byte access: one frame */
#define SPI_RXDR8(b)    (*(volatile uint8_t *)(uintptr_t)((b) + 0x30u))

/* ---- FDCAN (APB1H; the message RAM SRAMCAN is shared by both) ---- */
#define FDCAN1_BASE     0x4000A000u
#define FDCAN2_BASE     0x4000A400u
#define FDCAN_CCU_BASE  0x4000A800u
#define SRAMCAN_BASE    0x4000AC00u
#define SRAMCAN_WORDS   2560u            /* 10 KB */
#define FDCAN_CCCR(b)   REG((b) + 0x18u)
#define FDCAN_NBTP(b)   REG((b) + 0x1Cu)
#define FDCAN_PSR(b)    REG((b) + 0x44u)
#define FDCAN_IR(b)     REG((b) + 0x50u)
#define FDCAN_IE(b)     REG((b) + 0x54u)
#define FDCAN_ILS(b)    REG((b) + 0x58u)
#define FDCAN_ILE(b)    REG((b) + 0x5Cu)
#define FDCAN_GFC(b)    REG((b) + 0x80u)
#define FDCAN_SIDFC(b)  REG((b) + 0x84u)
#define FDCAN_XIDFC(b)  REG((b) + 0x88u)
#define FDCAN_RXF0C(b)  REG((b) + 0xA0u)
#define FDCAN_RXF0S(b)  REG((b) + 0xA4u)
#define FDCAN_RXF0A(b)  REG((b) + 0xA8u)
#define FDCAN_RXBC(b)   REG((b) + 0xACu)
#define FDCAN_RXF1C(b)  REG((b) + 0xB0u)
#define FDCAN_RXESC(b)  REG((b) + 0xBCu)
#define FDCAN_TXBC(b)   REG((b) + 0xC0u)
#define FDCAN_TXFQS(b)  REG((b) + 0xC4u)
#define FDCAN_TXESC(b)  REG((b) + 0xC8u)
#define FDCAN_TXBAR(b)  REG((b) + 0xD0u)
#define FDCAN_TXBCR(b)  REG((b) + 0xD4u)
#define FDCAN_TXEFC(b)  REG((b) + 0xF0u)
#define FDCAN_CCFG      REG(FDCAN_CCU_BASE + 0x04u)   /* CDIV in bits 19:16: 0 = kernel clock /1 */

/* ---- USART3 (the wideband controller's bootloader), USART v2 ---- */
#define USART3_BASE     0x40004800u
#define USART3_CR1      REG(USART3_BASE + 0x00u)
#define USART3_BRR      REG(USART3_BASE + 0x0Cu)
#define USART3_ISR      REG(USART3_BASE + 0x1Cu)
#define USART3_ICR      REG(USART3_BASE + 0x20u)
#define USART3_RDR      REG(USART3_BASE + 0x24u)
#define USART3_TDR      REG(USART3_BASE + 0x28u)

#endif
