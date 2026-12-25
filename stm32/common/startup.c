/*
 * startup.c - Bang vector ngat va Reset_Handler cho STM32F103.
 *
 * Dung chung cho bootloader va app. Bang vector dat o dau vung flash cua
 * tung chuong trinh (linker script quyet dinh), Reset_Handler dat VTOR tro
 * vao bang do. Vi vay app o 0x08004000 van nhan dung ngat cua minh.
 */
#include <stdint.h>
#include "stm32f1.h"

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
extern int main(void);

void Reset_Handler(void);
void Default_Handler(void);

void NMI_Handler(void)          __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler(void)    __attribute__((weak, alias("Default_Handler")));
void MemManage_Handler(void)    __attribute__((weak, alias("Default_Handler")));
void BusFault_Handler(void)     __attribute__((weak, alias("Default_Handler")));
void UsageFault_Handler(void)   __attribute__((weak, alias("Default_Handler")));
void SVC_Handler(void)          __attribute__((weak, alias("Default_Handler")));
void DebugMon_Handler(void)     __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler(void)       __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void)      __attribute__((weak, alias("Default_Handler")));
void USART1_IRQHandler(void)    __attribute__((weak, alias("Default_Handler")));

#define NUM_IRQS 43u   /* STM32F103 medium density */

__attribute__((section(".isr_vector"), used))
const void *const g_vectors[16 + NUM_IRQS] = {
    [0]  = &_estack,
    [1]  = (void *)Reset_Handler,
    [2]  = (void *)NMI_Handler,
    [3]  = (void *)HardFault_Handler,
    [4]  = (void *)MemManage_Handler,
    [5]  = (void *)BusFault_Handler,
    [6]  = (void *)UsageFault_Handler,
    [11] = (void *)SVC_Handler,
    [12] = (void *)DebugMon_Handler,
    [14] = (void *)PendSV_Handler,
    [15] = (void *)SysTick_Handler,
    [16 + USART1_IRQn] = (void *)USART1_IRQHandler,
};

void Reset_Handler(void)
{
    /* Bang vector cua chinh chuong trinh nay (0x08000000 hoac 0x08004000) */
    SCB_VTOR = (uint32_t)&g_vectors[0];

    uint32_t *src = &_sidata;
    for (uint32_t *dst = &_sdata; dst < &_edata; ) {
        *dst++ = *src++;
    }
    for (uint32_t *dst = &_sbss; dst < &_ebss; ) {
        *dst++ = 0;
    }

    main();
    for (;;) { }
}

void Default_Handler(void)
{
    for (;;) { }
}
