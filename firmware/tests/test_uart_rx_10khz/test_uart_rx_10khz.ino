#include "src/config.h"
#include "src/drivers/PiUart.h"
#include "src/modules/StepperManager.h"

ISR(TIMER3_OVF_vect) {
    StepperManager::timerISR();
}

void setup() {
    Serial.begin(DEBUG_BAUD_RATE);
    StepperManager::init();
    PiUart::begin();
    Serial.println(F("USART2 RX under idle stepper timer load"));
}

void loop() {
    static uint32_t lastReport, bytes, dropped;
    static uint16_t peak;
    const uint16_t available = PiUart::available();
    if (available > peak) peak = available;
    for (uint16_t i = 0; i < available; ++i) {
        if (PiUart::read() >= 0) ++bytes;
    }
    if (millis() - lastReport < 1000) return;
    lastReport = millis();
    dropped += PiUart::takeDroppedBytes();
    uint32_t dor, fe;
    PiUart::faultCounts(dor, fe);
    Serial.print(F("bytes=")); Serial.print(bytes);
    Serial.print(F(" peak=")); Serial.print(peak);
    Serial.print(F(" dropped=")); Serial.print(dropped);
    Serial.print(F(" overrun=")); Serial.print(dor);
    Serial.print(F(" framing=")); Serial.println(fe);
}
