/* at32f435.h - the Artery AT32F435/437 registers this firmware uses. Platform code
 * (UNIVERSAL_C.md section 11): C99, not universal. No vendor headers.
 *
 * Source: the register layout and bit positions of the AT32F4xx header that rusEFI's
 * ChibiOS tree carries (firmware/ChibiOS/os/common/ext/Artery/AT32F4xx/at32f435xx.h at
 * 4185dc5), and ChibiOS's AT32 port (os/hal/ports/AT32/AT32F4xx: hal_lld.c, hal_efl_lld.c,
 * at32_registry.h) and ADCv2 driver, which rusEFI runs on this chip. The AT32F435 is
 * register-compatible with the STM32F4 for GPIO, EXTI, bxCAN, SPI, USART and OTG_FS,
 * and for the timers except that TMR2/TMR5 are 32-bit only with PMEN (TIM_CR1_PMEN), so those blocks keep the names stm32f4.h uses and the shared firmware
 * code is a copy of src/plat/stm32f4 with the differences below:
 *   - clock control is CRM, not RCC (same offsets and enable bits as written here, except
 *     DMA2EN, which is AHB1 bit 24 here), with the PLL fields and MISC1/MISC2 of Artery;
 *   - flash has two banks with their own registers, sector erase by address;
 *   - the ADC divider is HCLK / (code + 2) and the ADC wants RDY after ADON;
 *   - DMA is channel based (CCR, CNDTR, CPAR, CMAR) with a DMAMUX request id per channel;
 *   - the unique id, flash size and DFU ROM addresses differ.
 * No register here has been run on hardware by cefi: see docs/AT32F435.md. */
#ifndef AT32F435_H
#define AT32F435_H

#include <stdint.h>

#define REG(a) (*(volatile uint32_t *)(uintptr_t)(a))

/* ---- core ---- */
#define SCB_VTOR        REG(0xE000ED08u)
#define SCB_AIRCR       REG(0xE000ED0Cu)
#define SCB_CPACR       REG(0xE000ED88u)
#define NVIC_ISER(n)    REG(0xE000E100u + 4u * (n))
#define NVIC_ICER(n)    REG(0xE000E180u + 4u * (n))
#define NVIC_IPR8(n)    (*(volatile uint8_t *)(uintptr_t)(0xE000E400u + (n)))

static inline void irq_disable(void) { __asm__ volatile ("cpsid i" ::: "memory"); }
static inline void irq_enable(void)  { __asm__ volatile ("cpsie i" ::: "memory"); }
static inline void nvic_enable(unsigned irq, unsigned prio)
{
    NVIC_IPR8(irq) = (uint8_t)(prio << 4);
    NVIC_ISER(irq >> 5) = 1u << (irq & 31u);
}

#define IRQ_EXTI0      6u    /* EXTI1..4 are 7..10 */
#define IRQ_CAN1_RX0  20u
#define IRQ_EXTI9_5   23u
#define IRQ_TIM2      28u
#define IRQ_EXTI15_10 40u
#define IRQ_CAN2_RX0  64u
#define IRQ_DMA2_CH1 108u    /* at32_registry.h STM32_DMA2_CH1_NUMBER: past the STM32F4's table */

/* ---- CRM (named RCC_* like the STM32 block it mirrors; Artery: CRM_CTRL, PLLCFG, CFG,
   AHBEN1/2, APB1EN, APB2EN, BPDC, CTRLSTS, MISC1, MISC2) ---- */
#define RCC_BASE        0x40023800u
#define RCC_CR          REG(RCC_BASE + 0x00u)
#define RCC_PLLCFGR     REG(RCC_BASE + 0x04u)
#define RCC_CFGR        REG(RCC_BASE + 0x08u)
#define RCC_AHB1ENR     REG(RCC_BASE + 0x30u)
#define RCC_AHB2ENR     REG(RCC_BASE + 0x34u)
#define RCC_APB1ENR     REG(RCC_BASE + 0x40u)
#define RCC_APB2ENR     REG(RCC_BASE + 0x44u)
#define RCC_BDCR        REG(RCC_BASE + 0x70u)
#define RCC_CSR         REG(RCC_BASE + 0x74u)       /* CRM_CTRLSTS: reset flags in bits 26..31 */
#define RCC_MISC1       REG(RCC_BASE + 0xA0u)
#define RCC_MISC2       REG(RCC_BASE + 0xA4u)       /* AUTO_STEP_EN bits 5:4, USB_DIV bits 15:12 */

/* ---- FLASH interface: bank 1 at +0x00, bank 2 at +0x40 for UNLOCK/STS/CTRL/ADDR ----
   CTRL bits: PRGM 0, SECERS 1, BANKERS 2, ERSTR 6, LOCK 7. STS bits: OBF 0 (busy),
   PRGMERR 2, EPPERR 4, ODF 5 (operation done). Program by 32-bit writes into the flash
   with PRGM set. */
#define FLASH_BASE_R    0x40023C00u
#define FLASH_PSR       REG(FLASH_BASE_R + 0x00u)
#define FLASH_KEYR      REG(FLASH_BASE_R + 0x04u)
#define FLASH_STS       REG(FLASH_BASE_R + 0x0Cu)
#define FLASH_CTRL      REG(FLASH_BASE_R + 0x10u)
#define FLASH_ADDR      REG(FLASH_BASE_R + 0x14u)
#define FLASH_KEYR2     REG(FLASH_BASE_R + 0x44u)   /* UNLOCK2 */
#define FLASH_STS2      REG(FLASH_BASE_R + 0x4Cu)
#define FLASH_CTRL2     REG(FLASH_BASE_R + 0x50u)
#define FLASH_ADDR2     REG(FLASH_BASE_R + 0x54u)
#define FLASH_SIZE_KB   (*(volatile const uint16_t *)(uintptr_t)0x1FFFF7E0u)   /* FLASHSIZE_BASE */
#define UID_BASE        0x1FFFF7E8u                 /* 96-bit unique id */
#define DBGMCU_IDCODE   REG(0xE0042000u)
#define USD_EOPB0       (*(volatile const uint16_t *)(uintptr_t)0x1FFFC010u)   /* user system data */

/* ---- PWR: CR as STM32 (DBP bit 8); LDOOV at +8: 1 = 1.3 V, needed for 288 MHz ---- */
#define PWR_CR          REG(0x40007000u)
#define PWR_LDOOV       REG(0x40007008u)

/* ---- IWDG ---- */
#define IWDG_KR         REG(0x40003000u)
#define IWDG_PR         REG(0x40003004u)
#define IWDG_RLR        REG(0x40003008u)
#define IWDG_SR         REG(0x4000300Cu)

/* ---- GPIO ---- */
#define GPIOA 0x40020000u
#define GPIOB 0x40020400u
#define GPIOC 0x40020800u
#define GPIOD 0x40020C00u
#define GPIOE 0x40021000u
#define GPIOF 0x40021400u
#define GPIOG 0x40021800u
#define GPIOH 0x40021C00u
#define GPIOI 0x40022000u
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

/* ---- SYSCFG / EXTI ---- */
#define SYSCFG_EXTICR(n) REG(0x40013808u + 4u * (n))     /* n = 0..3 */
#define EXTI_IMR        REG(0x40013C00u)
#define EXTI_RTSR       REG(0x40013C08u)
#define EXTI_FTSR       REG(0x40013C0Cu)
#define EXTI_PR         REG(0x40013C14u)

/* ---- TIM2 (32-bit) ---- */
#define TIM2_BASE       0x40000000u
#define TIM2_CR1        REG(TIM2_BASE + 0x00u)
/* Plus mode enable: TMR2 and TMR5 count 32 bits only with it set (CTRL1 bit 10). From
   rusEFI's ChibiOS os/hal/ports/STM32/LLD/TIMv1/stm32_tim.h:51-52 (AT32_TIM_CR1_PMEN) and
   hal_pwm_lld.c:607-611, which sets it on every Artery part. Not in Artery's header, so
   tools/at32verify holds it as a fixed expectation. */
#define TIM_CR1_PMEN    (1u << 10)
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

/* ---- ADC1 / ADC3 (STM32F4 register layout; SR bit 6 RDY after ADON; the common
   register's ADCDIV is 4 bits at 16: ADC clock = HCLK / (code + 2)) ---- */
#define ADC1_BASE       0x40012000u
#define ADC1_SR         REG(ADC1_BASE + 0x00u)
#define ADC1_CR1        REG(ADC1_BASE + 0x04u)
#define ADC1_CR2        REG(ADC1_BASE + 0x08u)
#define ADC1_SMPR1      REG(ADC1_BASE + 0x0Cu)
#define ADC1_SMPR2      REG(ADC1_BASE + 0x10u)
#define ADC1_SQR1       REG(ADC1_BASE + 0x2Cu)
#define ADC1_SQR2       REG(ADC1_BASE + 0x30u)
#define ADC1_SQR3       REG(ADC1_BASE + 0x34u)
#define ADC1_DR_ADDR    (ADC1_BASE + 0x4Cu)
#define ADC_CCR         REG(0x40012304u)
#define ADC_SR_RDY      (1u << 6)

/* ---- DMA2, channel based: ISR/IFCR, then per channel n (1..7) CCR, CNDTR, CPAR, CMAR at
   0x08 + 0x14 * (n - 1); flags of channel n in ISR/IFCR bits 4 * (n - 1) (GIF, TCIF, HTIF,
   TEIF). MUXSEL (0x100) = 1 selects the flexible request mapping; MUXC (0x104 + 4 * (n - 1))
   holds the request id of channel n (ADC1 5, ADC3 37: ChibiOS stm32_dmamux.h). CCR: EN 0,
   DIR 4 (1 memory to peripheral), CIRC 5, PINC 6, MINC 7, PSIZE 9:8, MSIZE 11:10. ---- */
#define DMA2_BASE       0x40026600u
#define DMA2_IFCR       REG(DMA2_BASE + 0x04u)
#define DMA_CCR(n)      REG(DMA2_BASE + 0x08u + 0x14u * ((n) - 1u))
#define DMA_CNDTR(n)    REG(DMA2_BASE + 0x0Cu + 0x14u * ((n) - 1u))
#define DMA_CPAR(n)     REG(DMA2_BASE + 0x10u + 0x14u * ((n) - 1u))
#define DMA_CMAR(n)     REG(DMA2_BASE + 0x14u + 0x14u * ((n) - 1u))
#define DMA2_MUXSEL     REG(DMA2_BASE + 0x100u)
#define DMA_MUXC(n)     REG(DMA2_BASE + 0x104u + 4u * ((n) - 1u))
#define DMAMUX_ADC1     5u
#define DMAMUX_ADC3     37u

/* ---- USB OTG FS ---- */
#define OTG             0x50000000u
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

/* ---- ADC3 (knock) on DMA2 channel 2, request id ADC3 ---- */
#define ADC3_BASE       0x40012200u
#define ADC3_SR         REG(ADC3_BASE + 0x00u)
#define ADC3_CR1        REG(ADC3_BASE + 0x04u)
#define ADC3_CR2        REG(ADC3_BASE + 0x08u)
#define ADC3_SMPR1      REG(ADC3_BASE + 0x0Cu)
#define ADC3_SMPR2      REG(ADC3_BASE + 0x10u)
#define ADC3_SQR1       REG(ADC3_BASE + 0x2Cu)
#define ADC3_SQR3       REG(ADC3_BASE + 0x34u)
#define ADC3_DR_ADDR    (ADC3_BASE + 0x4Cu)

/* ---- SPI (SD card) ---- */
#define SPI1_BASE       0x40013000u     /* APB2, 84 MHz */
#define SPI2_BASE       0x40003800u     /* APB1, 42 MHz */
#define SPI3_BASE       0x40003C00u     /* APB1, 42 MHz */
#define SPI_CR1(b)      REG((b) + 0x00u)
#define SPI_CR2(b)      REG((b) + 0x04u)
#define SPI_SR(b)       REG((b) + 0x08u)
#define SPI_DR(b)       REG((b) + 0x0Cu)

/* ---- TIM11: input 1 can be the HSE / RTCPRE clock, to measure the crystal ---- */
#define TIM11_BASE      0x40014800u
#define TIM11_CR1       REG(TIM11_BASE + 0x00u)
#define TIM11_SR        REG(TIM11_BASE + 0x10u)
#define TIM11_CCMR1     REG(TIM11_BASE + 0x18u)
#define TIM11_CCER      REG(TIM11_BASE + 0x20u)
#define TIM11_CNT       REG(TIM11_BASE + 0x24u)
#define TIM11_PSC       REG(TIM11_BASE + 0x28u)
#define TIM11_ARR       REG(TIM11_BASE + 0x2Cu)
#define TIM11_CCR1      REG(TIM11_BASE + 0x34u)
#define TIM11_OR        REG(TIM11_BASE + 0x50u)

/* ---- bxCAN: CAN2 uses CAN1's filter bank ---- */
#define CAN1_BASE       0x40006400u
#define CAN2_BASE       0x40006800u
#define CAN_MCR(b)      REG((b) + 0x000u)
#define CAN_MSR(b)      REG((b) + 0x004u)
#define CAN_TSR(b)      REG((b) + 0x008u)
#define CAN_RF0R(b)     REG((b) + 0x00Cu)
#define CAN_IER(b)      REG((b) + 0x014u)
#define CAN_ESR(b)      REG((b) + 0x018u)
#define CAN_BTR(b)      REG((b) + 0x01Cu)
#define CAN_TIR(b, m)   REG((b) + 0x180u + 0x10u * (m))
#define CAN_TDTR(b, m)  REG((b) + 0x184u + 0x10u * (m))
#define CAN_TDLR(b, m)  REG((b) + 0x188u + 0x10u * (m))
#define CAN_TDHR(b, m)  REG((b) + 0x18Cu + 0x10u * (m))
#define CAN_RI0R(b)     REG((b) + 0x1B0u)
#define CAN_RDT0R(b)    REG((b) + 0x1B4u)
#define CAN_RDL0R(b)    REG((b) + 0x1B8u)
#define CAN_RDH0R(b)    REG((b) + 0x1BCu)
#define CAN_FMR         REG(CAN1_BASE + 0x200u)
#define CAN_FM1R        REG(CAN1_BASE + 0x204u)
#define CAN_FS1R        REG(CAN1_BASE + 0x20Cu)
#define CAN_FFA1R       REG(CAN1_BASE + 0x214u)
#define CAN_FA1R        REG(CAN1_BASE + 0x21Cu)
#define CAN_FR1(i)      REG(CAN1_BASE + 0x240u + 8u * (i))
#define CAN_FR2(i)      REG(CAN1_BASE + 0x244u + 8u * (i))

/* ---- USART3 (the wideband controller's bootloader) ---- */
#define USART3_BASE     0x40004800u
#define USART3_SR       REG(USART3_BASE + 0x00u)
#define USART3_DR       REG(USART3_BASE + 0x04u)
#define USART3_BRR      REG(USART3_BASE + 0x08u)
#define USART3_CR1      REG(USART3_BASE + 0x0Cu)

#endif
