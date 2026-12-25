#include "system.h"

static volatile uint32_t s_ms;

void clock_init_64mhz(void)
{
    /* Flash cham hon CPU: 48-72MHz can 2 wait state, bat prefetch */
    FLASH_ACR = (1u << 4) | 2u;

    RCC_CR |= RCC_CR_HSION;
    while (!(RCC_CR & RCC_CR_HSIRDY)) { }

    /* PLL nguon HSI/2 = 4MHz, nhan 16 -> 64MHz.
     * AHB /1, APB1 /2 (32MHz, toi da 36MHz), APB2 /1, ADC /6 (10.7MHz, toi da 14MHz) */
    RCC_CFGR = (14u << 18)      /* PLLMUL x16 */
             | (0u << 16)       /* PLLSRC = HSI/2 */
             | (2u << 14)       /* ADCPRE /6 */
             | (0u << 11)       /* PPRE2 /1 */
             | (4u << 8)        /* PPRE1 /2 */
             | (0u << 4);       /* HPRE /1 */
    RCC_CR |= RCC_CR_PLLON;
    while (!(RCC_CR & RCC_CR_PLLRDY)) { }

    RCC_CFGR = (RCC_CFGR & ~3u) | 2u;          /* SW = PLL */
    while (((RCC_CFGR >> 2) & 3u) != 2u) { }   /* doi SWS = PLL */
}

void clock_deinit(void)
{
    RCC_CFGR &= ~3u;                           /* SW = HSI */
    while (((RCC_CFGR >> 2) & 3u) != 0u) { }
    RCC_CR &= ~RCC_CR_PLLON;
    while (RCC_CR & RCC_CR_PLLRDY) { }
    RCC_CFGR = 0;
    RCC_CIR = 0;
}

void systick_init(void)
{
    SYST_RVR = SYSCLK_HZ / 1000u - 1u;   /* ngat moi 1ms */
    SYST_CVR = 0;
    SYST_CSR = 7u;                       /* CLKSOURCE=CPU, TICKINT, ENABLE */
}

void SysTick_Handler(void)
{
    s_ms++;
}

uint32_t millis(void)
{
    return s_ms;
}

void delay_ms(uint32_t ms)
{
    uint32_t start = s_ms;
    while ((uint32_t)(s_ms - start) < ms) { }
}

void gpio_config(uint32_t port, uint32_t pin, uint32_t mode)
{
    volatile uint32_t *cr = (pin < 8u) ? &GPIO_CRL(port) : &GPIO_CRH(port);
    uint32_t shift = (pin & 7u) * 4u;
    *cr = (*cr & ~(0xFu << shift)) | (mode << shift);
}
