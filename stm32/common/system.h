/*
 * system.h - Xung nhip 64MHz, dem ms bang SysTick, GPIO tien ich.
 */
#ifndef SYSTEM_H
#define SYSTEM_H

#include <stdint.h>
#include <stdbool.h>
#include "stm32f1.h"

#define SYSCLK_HZ  64000000u   /* HSI 8MHz /2 x16 (khong phu thuoc thach anh) */
#define PCLK2_HZ   64000000u   /* APB2: USART1, ADC */

void     clock_init_64mhz(void);
void     clock_deinit(void);    /* tra ve HSI 8MHz truoc khi nhay sang app */
void     systick_init(void);
uint32_t millis(void);
void     delay_ms(uint32_t ms);

void gpio_config(uint32_t port, uint32_t pin, uint32_t mode);
static inline void gpio_set(uint32_t port, uint32_t pin)   { GPIO_BSRR(port) = 1u << pin; }
static inline void gpio_clear(uint32_t port, uint32_t pin) { GPIO_BRR(port) = 1u << pin; }
static inline void gpio_write(uint32_t port, uint32_t pin, bool on)
{
    if (on) gpio_set(port, pin); else gpio_clear(port, pin);
}
static inline void gpio_toggle(uint32_t port, uint32_t pin) { GPIO_ODR(port) ^= 1u << pin; }

#endif
