#include "PiUart.h"
#include "../config.h"
#include <avr/interrupt.h>
#include <util/atomic.h>

namespace {
constexpr uint16_t rxMask = RPI_UART_RX_BUFFER_SIZE - 1U;
static_assert(RPI_UART_RX_BUFFER_SIZE >= 64 && RPI_UART_RX_BUFFER_SIZE <= 512 &&
              (RPI_UART_RX_BUFFER_SIZE & rxMask) == 0,
              "USART2 RX size must be a power of two from 64 to 512");

uint8_t rx[RPI_UART_RX_BUFFER_SIZE];
volatile uint16_t rxHead, rxTail, dropped;
volatile uint32_t overruns, framingErrors;

uint8_t tx[2][PiUart::frameCapacity];
volatile uint16_t remaining[2];
uint8_t writeSlot, readSlot, readOffset;
static_assert(PiUart::frameCapacity <= 256, "TX offset must fit in one byte");
}

void PiUart::begin() {
    constexpr uint16_t divisor = (F_CPU / 4UL / RPI_BAUD_RATE - 1UL) / 2UL;
    UCSR2B = 0;
    rxHead = rxTail = dropped = 0;
    overruns = framingErrors = 0;
    remaining[0] = remaining[1] = 0;
    readSlot = writeSlot = readOffset = 0;
    UCSR2A = _BV(U2X2);
    UBRR2H = divisor >> 8;
    UBRR2L = (uint8_t)divisor;
    UCSR2C = _BV(UCSZ21) | _BV(UCSZ20);
    UCSR2B = _BV(RXEN2) | _BV(TXEN2) | _BV(RXCIE2);
}

ISR(USART2_RX_vect) {
    const uint8_t status = UCSR2A;
    const uint8_t byte = UDR2;
    if (status & _BV(DOR2)) ++overruns;
    if (status & _BV(FE2)) ++framingErrors;

    const uint16_t head = rxHead;
    const uint16_t next = (head + 1U) & rxMask;
    if (next == rxTail || (status & _BV(FE2))) {
        if (dropped != UINT16_MAX) ++dropped;
        return;
    }
    rx[head] = byte;
    rxHead = next;
}

uint16_t PiUart::available() {
    uint16_t count;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        count = (rxHead - rxTail) & rxMask;
    }
    return count;
}

int PiUart::read() {
    int result = -1;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        const uint16_t tail = rxTail;
        if (tail != rxHead) {
            result = rx[tail];
            rxTail = (tail + 1U) & rxMask;
        }
    }
    return result;
}

uint16_t PiUart::takeDroppedBytes() {
    uint16_t count;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        count = dropped;
        dropped = 0;
    }
    return count;
}

void PiUart::faultCounts(uint32_t &dor, uint32_t &fe) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        dor = overruns;
        fe = framingErrors;
    }
}

uint8_t *PiUart::beginFrame() {
    uint16_t busy;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        busy = remaining[writeSlot];
    }
    return busy ? nullptr : tx[writeSlot];
}

bool PiUart::queueFrame(uint16_t length) {
    if (length == 0 || length > frameCapacity) return false;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        if (remaining[writeSlot]) return false;
        remaining[writeSlot] = length;
        writeSlot ^= 1;
        UCSR2B |= _BV(UDRIE2);
    }
    return true;
}

ISR(USART2_UDRE_vect) {
    UDR2 = tx[readSlot][readOffset++];
    if (--remaining[readSlot] == 0) {
        readOffset = 0;
        readSlot ^= 1;
        if (!remaining[readSlot]) UCSR2B &= ~_BV(UDRIE2);
    }
}

uint16_t PiUart::pendingBytes() {
    uint16_t count;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        count = remaining[0] + remaining[1];
    }
    return count;
}
