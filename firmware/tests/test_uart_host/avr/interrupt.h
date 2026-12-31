#pragma once
#include <stdint.h>

#define F_CPU 16000000UL
#define ISR(vector) void vector()
#define _BV(bit) (1U << (bit))

enum { U2X2 = 1, FE2 = 4, DOR2 = 3, UCSZ20 = 1, UCSZ21 = 2,
       RXCIE2 = 7, UDRIE2 = 5, RXEN2 = 4, TXEN2 = 3 };
extern volatile uint8_t UCSR2A, UCSR2B, UCSR2C, UBRR2H, UBRR2L, UDR2;
void USART2_RX_vect();
void USART2_UDRE_vect();
