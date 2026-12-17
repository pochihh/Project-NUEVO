#include "src/config.h"
#include "src/drivers/PiUart.h"

static bool queuePattern(uint16_t size, uint8_t seed) {
    uint8_t *buffer = PiUart::beginFrame();
    if (!buffer) return false;
    for (uint16_t i = 0; i < size; ++i) buffer[i] = seed + i;
    return PiUart::queueFrame(size);
}

static bool loopback(uint8_t seed) {
    const uint16_t first = PiUart::frameCapacity;
    const uint16_t second = first - 1;
    if (!queuePattern(first, seed) || !queuePattern(second, seed + 1)) return false;
    if (PiUart::beginFrame() != nullptr) return false;

    const uint32_t start = millis();
    for (uint16_t i = 0; i < first + second; ++i) {
        int byte;
        do {
            if (millis() - start > 500) return false;
            byte = PiUart::read();
        } while (byte < 0);
        const uint8_t expected = i < first ? seed + i : seed + 1 + i - first;
        if (byte != expected) return false;
    }
    uint32_t dor, fe;
    PiUart::faultCounts(dor, fe);
    return !dor && !fe && !PiUart::takeDroppedBytes() && !PiUart::pendingBytes();
}

void setup() {
    Serial.begin(DEBUG_BAUD_RATE);
    Serial.println(F("USART2 loopback, disconnect Pi and jumper TX2 to RX2"));
    PiUart::begin();
    for (uint8_t i = 0; i < 32; ++i) {
        if (!loopback(i)) {
            Serial.println(F("FAIL USART2 loopback"));
            return;
        }
    }
    Serial.println(F("PASS USART2 loopback"));
}

void loop() {}
