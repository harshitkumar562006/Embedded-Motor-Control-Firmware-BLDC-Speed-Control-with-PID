#ifndef UART_H
#define UART_H
#include <stdint.h>
void uart_init(void);                 /* USART2 TX on PA2, 115200 baud, 8N1 */
void uart_puts(const char *s);
void uart_put_i32(int32_t v);         /* print a signed integer in decimal */
#endif
