#include <assert.h>
#include <stdio.h>
#include <avr/interrupt.h>
#include "../../arduino/src/config.h"
#include "../../arduino/src/drivers/PiUart.h"

volatile uint8_t UCSR2A, UCSR2B, UCSR2C, UBRR2H, UBRR2L, UDR2;

static void receive(uint8_t byte, uint8_t status = 0) {
    UCSR2A = status;
    UDR2 = byte;
    USART2_RX_vect();
}

static void transmit(uint8_t expected) {
    assert(UCSR2B & _BV(UDRIE2));
    USART2_UDRE_vect();
    assert(UDR2 == expected);
}

int main() {
    PiUart::begin();
    assert(UBRR2H == 0 && UBRR2L == 9 && UCSR2A == _BV(U2X2));
    assert(UCSR2B == (_BV(RXCIE2) | _BV(RXEN2) | _BV(TXEN2)));
    assert(UCSR2C == (_BV(UCSZ21) | _BV(UCSZ20)));

    const unsigned capacity = RPI_UART_RX_BUFFER_SIZE - 1;
    for (unsigned round = 0; round < 5; ++round) {
        for (unsigned i = 0; i < capacity; ++i) receive(i + round);
        assert(PiUart::available() == capacity);
        receive(99);
        assert(PiUart::takeDroppedBytes() == 1 && PiUart::takeDroppedBytes() == 0);
        for (unsigned i = 0; i < capacity; ++i) assert(PiUart::read() == (uint8_t)(i + round));
        assert(PiUart::read() == -1);
    }

    receive(1, _BV(DOR2));
    receive(2, _BV(FE2));
    uint32_t dor, fe;
    PiUart::faultCounts(dor, fe);
    assert(dor == 1 && fe == 1 && PiUart::takeDroppedBytes() == 1);
    assert(PiUart::read() == 1 && PiUart::read() == -1);

    assert(!PiUart::queueFrame(0) && !PiUart::queueFrame(257));
    for (unsigned round = 0; round < 20; ++round) {
        uint8_t *first = PiUart::beginFrame();
        assert(first);
        for (unsigned i = 0; i < 256; ++i) first[i] = i;
        assert(PiUart::queueFrame(256));
        uint8_t *second = PiUart::beginFrame();
        assert(second && second != first);
        second[0] = 42;
        assert(PiUart::queueFrame(1));
        assert(!PiUart::beginFrame() && !PiUart::queueFrame(1));
        assert(PiUart::pendingBytes() == 257);
        for (unsigned i = 0; i < 256; ++i) {
            assert(!PiUart::beginFrame());
            transmit(i);
            receive(UDR2);
            assert(PiUart::read() == (int)i);
        }
        assert(PiUart::beginFrame() == first && PiUart::pendingBytes() == 1);
        first[0] = 43;
        assert(PiUart::queueFrame(1));
        transmit(42);
        transmit(43);
        assert(PiUart::pendingBytes() == 0 && !(UCSR2B & _BV(UDRIE2)));
    }
    puts("PASS USART2 RX wrap, errors, TX ordering, capacity and restart");
}
