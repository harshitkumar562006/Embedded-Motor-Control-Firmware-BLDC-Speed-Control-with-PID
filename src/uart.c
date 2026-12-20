/* uart.c - tiny blocking UART transmit-only driver for status messages.
 * No printf (it is big and needs a C library), just three small functions. */
#include "stm32f4xx.h"
#include "config.h"
#include "uart.h"

#define UART_BAUD 115200UL

void uart_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    GPIOA->MODER   = (GPIOA->MODER & ~GPIO_MODER_MODER2) | GPIO_MODER_MODER2_1;   /* PA2 = alternate function */
    GPIOA->AFR[0]  = (GPIOA->AFR[0] & ~(0xFUL << 8)) | (7UL << 8);                /* AF7 = USART2 */

    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    USART2->BRR = (APB1_CLOCK_HZ + UART_BAUD / 2UL) / UART_BAUD;   /* baud divider (rounded): 42e6/115200 = 365 */
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE;                      /* UART enable + transmitter enable */
}

static void uart_putc(char c)
{
    while ((USART2->SR & USART_SR_TXE) == 0) { }   /* wait until the data register is empty */
    USART2->DR = (uint32_t)c;
}

void uart_puts(const char *s)
{
    while (*s != '\0') { uart_putc(*s++); }
}

void uart_put_i32(int32_t v)
{
    char buf[12];
    int n = 0;
    uint32_t u;
    if (v < 0) { uart_putc('-'); u = (uint32_t)(-(v + 1)) + 1u; }   /* safe for INT32_MIN */
    else       { u = (uint32_t)v; }
    do { buf[n++] = (char)('0' + (u % 10u)); u /= 10u; } while (u != 0u);   /* digits, last first */
    while (n > 0) { uart_putc(buf[--n]); }                                    /* print in right order */
}
