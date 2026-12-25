/*
 * stm32f1.h - Dinh nghia thanh ghi toi thieu cho STM32F103 (Blue Pill).
 *
 * Nhom viet truc tiep thanh ghi (khong dung HAL) de:
 *  - thay ro ngat UART, ghi flash, nhay sang app lam gi o tung buoc;
 *  - bootloader nho, build bang arm-none-eabi-gcc khong can CubeIDE.
 * Dia chi lay tu RM0008 (Reference Manual STM32F10x).
 */
#ifndef STM32F1_H
#define STM32F1_H

#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))

/* ---- RCC ---- */
#define RCC_BASE      0x40021000u
#define RCC_CR        REG32(RCC_BASE + 0x00)
#define RCC_CFGR      REG32(RCC_BASE + 0x04)
#define RCC_CIR       REG32(RCC_BASE + 0x08)
#define RCC_APB2ENR   REG32(RCC_BASE + 0x18)
#define RCC_APB1ENR   REG32(RCC_BASE + 0x1C)
#define RCC_CSR       REG32(RCC_BASE + 0x24)   /* co nguyen nhan reset */

#define RCC_CR_HSION      (1u << 0)
#define RCC_CR_HSIRDY     (1u << 1)
#define RCC_CR_PLLON      (1u << 24)
#define RCC_CR_PLLRDY     (1u << 25)

#define RCC_APB2ENR_AFIOEN   (1u << 0)
#define RCC_APB2ENR_IOPAEN   (1u << 2)
#define RCC_APB2ENR_IOPBEN   (1u << 3)
#define RCC_APB2ENR_IOPCEN   (1u << 4)
#define RCC_APB2ENR_ADC1EN   (1u << 9)
#define RCC_APB2ENR_USART1EN (1u << 14)
#define RCC_APB1ENR_BKPEN    (1u << 27)
#define RCC_APB1ENR_PWREN    (1u << 28)
#define RCC_CSR_RMVF         (1u << 24)   /* ghi 1: xoa cac co reset */
#define RCC_CSR_IWDGRSTF     (1u << 29)   /* lan reset vua roi do watchdog */

/* ---- FLASH ---- */
#define FLASH_BASE_R  0x40022000u
#define FLASH_ACR     REG32(FLASH_BASE_R + 0x00)
#define FLASH_KEYR    REG32(FLASH_BASE_R + 0x04)
#define FLASH_SR      REG32(FLASH_BASE_R + 0x0C)
#define FLASH_CR      REG32(FLASH_BASE_R + 0x10)
#define FLASH_AR      REG32(FLASH_BASE_R + 0x14)

#define FLASH_KEY1    0x45670123u
#define FLASH_KEY2    0xCDEF89ABu
#define FLASH_SR_BSY      (1u << 0)
#define FLASH_SR_PGERR    (1u << 2)
#define FLASH_SR_WRPRTERR (1u << 4)
#define FLASH_SR_EOP      (1u << 5)
#define FLASH_CR_PG       (1u << 0)
#define FLASH_CR_PER      (1u << 1)
#define FLASH_CR_STRT     (1u << 6)
#define FLASH_CR_LOCK     (1u << 7)

/* ---- GPIO ---- */
#define GPIOA_BASE    0x40010800u
#define GPIOB_BASE    0x40010C00u
#define GPIOC_BASE    0x40011000u
#define GPIO_CRL(b)   REG32((b) + 0x00)
#define GPIO_CRH(b)   REG32((b) + 0x04)
#define GPIO_IDR(b)   REG32((b) + 0x08)
#define GPIO_ODR(b)   REG32((b) + 0x0C)
#define GPIO_BSRR(b)  REG32((b) + 0x10)
#define GPIO_BRR(b)   REG32((b) + 0x14)

/* Cau hinh 4 bit moi chan: [CNF1 CNF0 MODE1 MODE0] */
#define GPIO_MODE_OUT_PP_2MHZ  0x2u   /* output push-pull */
#define GPIO_MODE_AF_PP_50MHZ  0xBu   /* alternate function push-pull (UART TX) */
#define GPIO_MODE_IN_FLOATING  0x4u   /* input tha noi (UART RX) */
#define GPIO_MODE_IN_PULLUP    0x8u   /* input co tro keo (ODR=1 -> keo len) */
#define GPIO_MODE_ANALOG       0x0u   /* analog (ADC) */

/* ---- USART1 (APB2) ---- */
#define USART1_BASE   0x40013800u
#define USART1_SR     REG32(USART1_BASE + 0x00)
#define USART1_DR     REG32(USART1_BASE + 0x04)
#define USART1_BRR    REG32(USART1_BASE + 0x08)
#define USART1_CR1    REG32(USART1_BASE + 0x0C)
#define USART1_CR2    REG32(USART1_BASE + 0x10)
#define USART1_CR3    REG32(USART1_BASE + 0x14)

#define USART_SR_ORE    (1u << 3)
#define USART_SR_RXNE   (1u << 5)
#define USART_SR_TC     (1u << 6)
#define USART_SR_TXE    (1u << 7)
#define USART_CR1_RE    (1u << 2)
#define USART_CR1_TE    (1u << 3)
#define USART_CR1_RXNEIE (1u << 5)
#define USART_CR1_UE    (1u << 13)

/* ---- ADC1 ---- */
#define ADC1_BASE     0x40012400u
#define ADC1_SR       REG32(ADC1_BASE + 0x00)
#define ADC1_CR1      REG32(ADC1_BASE + 0x04)
#define ADC1_CR2      REG32(ADC1_BASE + 0x08)
#define ADC1_SMPR2    REG32(ADC1_BASE + 0x10)
#define ADC1_SQR1     REG32(ADC1_BASE + 0x2C)
#define ADC1_SQR3     REG32(ADC1_BASE + 0x34)
#define ADC1_DR       REG32(ADC1_BASE + 0x4C)

#define ADC_SR_EOC       (1u << 1)
#define ADC_CR2_ADON     (1u << 0)
#define ADC_CR2_CAL      (1u << 2)
#define ADC_CR2_RSTCAL   (1u << 3)
#define ADC_CR2_EXTSEL_SW (7u << 17)
#define ADC_CR2_EXTTRIG  (1u << 20)
#define ADC_CR2_SWSTART  (1u << 22)

/* ---- PWR / BKP (thanh ghi backup giu gia tri qua reset) ---- */
#define PWR_CR        REG32(0x40007000u)
#define PWR_CR_DBP    (1u << 8)
#define BKP_DR1       REG32(0x40006C04u)
#define BKP_DR2       REG32(0x40006C08u)
#define BKP_DR3       REG32(0x40006C0Cu)
#define BKP_DR4       REG32(0x40006C10u)

/* ---- IWDG: watchdog doc lap, chay bang LSI ~40kHz, da bat thi chi reset moi tat ---- */
#define IWDG_KR       REG32(0x40003000u)
#define IWDG_PR       REG32(0x40003004u)
#define IWDG_RLR      REG32(0x40003008u)
#define IWDG_SR       REG32(0x4000300Cu)
static inline void iwdg_kick(void) { IWDG_KR = 0xAAAAu; }   /* nap lai bo dem; watchdog chua bat thi khong sao */

/* ---- Loi Cortex-M3 ---- */
#define SYST_CSR      REG32(0xE000E010u)
#define SYST_RVR      REG32(0xE000E014u)
#define SYST_CVR      REG32(0xE000E018u)
#define NVIC_ISER(n)  REG32(0xE000E100u + 4u * (n))
#define NVIC_ICER(n)  REG32(0xE000E180u + 4u * (n))
#define NVIC_ICPR(n)  REG32(0xE000E280u + 4u * (n))
#define NVIC_IPR8(n)  (*(volatile uint8_t *)(0xE000E400u + (n)))
#define SCB_VTOR      REG32(0xE000ED08u)
#define SCB_AIRCR     REG32(0xE000ED0Cu)

#define USART1_IRQn   37u

static inline void irq_enable_all(void)  { __asm volatile ("cpsie i" ::: "memory"); }
static inline void irq_disable_all(void) { __asm volatile ("cpsid i" ::: "memory"); }

static inline void nvic_enable(uint32_t irq)  { NVIC_ISER(irq >> 5) = 1u << (irq & 31u); }
static inline void nvic_disable(uint32_t irq) { NVIC_ICER(irq >> 5) = 1u << (irq & 31u); }

static inline void system_reset(void)
{
    __asm volatile ("dsb" ::: "memory");
    SCB_AIRCR = 0x05FA0004u;          /* VECTKEY | SYSRESETREQ */
    __asm volatile ("dsb" ::: "memory");
    for (;;) { }
}

#endif
