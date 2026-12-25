#include "uart1.h"
#include "system.h"

ring_buffer_t g_uart_rx;
volatile uint32_t g_uart_ore;

void uart1_init(uint32_t baud)
{
    RCC_APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_AFIOEN | RCC_APB2ENR_USART1EN;

    gpio_config(GPIOA_BASE, 9, GPIO_MODE_AF_PP_50MHZ);   /* PA9  TX */
    gpio_config(GPIOA_BASE, 10, GPIO_MODE_IN_PULLUP);    /* PA10 RX, keo len khi chua noi day */
    gpio_set(GPIOA_BASE, 10);

    rb_init(&g_uart_rx);
    g_uart_ore = 0;

    USART1_BRR = (PCLK2_HZ + baud / 2u) / baud;          /* 64MHz/115200 = 556 */
    USART1_CR2 = 0;
    USART1_CR3 = 0;
    USART1_CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    NVIC_IPR8(USART1_IRQn) = 0x40;   /* muc uu tien 4 (so nho = uu tien cao); SysTick muc 0 nhung chi tang 1 bien dem */
    nvic_enable(USART1_IRQn);
}

void uart1_deinit(void)
{
    nvic_disable(USART1_IRQn);
    USART1_CR1 = 0;
    NVIC_ICPR(USART1_IRQn >> 5) = 1u << (USART1_IRQn & 31u);
}

/*
 * NGAT UART: moi byte toi la vao day. Chi lam viec it nhat co the:
 * doc DR, cat vao circular buffer. Phan tich goi de vong lap chinh lam.
 */
void USART1_IRQHandler(void)
{
    uint32_t sr = USART1_SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
        uint8_t b = (uint8_t)USART1_DR;   /* doc SR roi DR: xoa RXNE va ORE */
        if (sr & USART_SR_ORE) {
            g_uart_ore++;                  /* phan cung da mat byte truoc do */
        }
        rb_put(&g_uart_rx, b);
    }
}

void uart1_write(const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        while (!(USART1_SR & USART_SR_TXE)) { }
        USART1_DR = data[i];
    }
}

void uart1_flush(void)
{
    while (!(USART1_SR & USART_SR_TC)) { }
}
