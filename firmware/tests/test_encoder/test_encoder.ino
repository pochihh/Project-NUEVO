#include "src/config.h"
#include "src/pins.h"
#include "src/modules/EncoderCounter.h"

#if ENCODER_1_MODE == ENCODER_2X
EncoderCounter2x encoder1;
#else
EncoderCounter4x encoder1;
#endif

#if ENCODER_2_MODE == ENCODER_2X
EncoderCounter2x encoder2;
#else
EncoderCounter4x encoder2;
#endif

#if ENCODER_3_MODE == ENCODER_2X
EncoderCounter2x encoder3;
#else
EncoderCounter4x encoder3;
#endif

#if ENCODER_4_MODE == ENCODER_2X
EncoderCounter2x encoder4;
#else
EncoderCounter4x encoder4;
#endif

void encoderISR_M1() {
    encoder1.onInterruptA();
}

void encoderISR_M2() {
    encoder2.onInterruptA();
}

#if ENCODER_1_MODE == ENCODER_4X
void encoderISR_M1_B() {
    encoder1.onInterruptB();
}
#endif

#if ENCODER_2_MODE == ENCODER_4X
void encoderISR_M2_B() {
    encoder2.onInterruptB();
}
#endif

volatile uint8_t prevPINK_enc = 0;
ISR(PCINT2_vect) {
    uint8_t curPINK = PINK;
    uint8_t changed  = curPINK ^ prevPINK_enc;
    prevPINK_enc = curPINK;
    if (changed & (1 << 6)) encoder3.onInterruptA();
    if (changed & (1 << 7)) encoder3.onInterruptB();
}

volatile uint8_t prevPINB_enc = 0;
ISR(PCINT0_vect) {
    uint8_t curPINB = PINB;
    uint8_t changed  = curPINB ^ prevPINB_enc;
    prevPINB_enc = curPINB;
    if (changed & (1 << 5)) encoder4.onInterruptA();
    if (changed & (1 << 6)) encoder4.onInterruptB();
}

void setup() {
    Serial.begin(DEBUG_BAUD_RATE);
    while (!Serial && millis() < 2000);

    Serial.println();
    Serial.println(F("========================================"));
    Serial.println(F("  Encoder Counter Test - Phase 3"));
    Serial.println(F("========================================"));

    encoder1.init(PIN_M1_ENC_A, PIN_M1_ENC_B, ENCODER_1_DIR_INVERTED);
    encoder2.init(PIN_M2_ENC_A, PIN_M2_ENC_B, ENCODER_2_DIR_INVERTED);

    encoder3.init(PIN_M3_ENC_A, PIN_M3_ENC_B, ENCODER_3_DIR_INVERTED);
    encoder4.init(PIN_M4_ENC_A, PIN_M4_ENC_B, ENCODER_4_DIR_INVERTED);

    Serial.println(F("[Setup] Encoders initialized"));

    attachInterrupt(digitalPinToInterrupt(PIN_M1_ENC_A), encoderISR_M1, CHANGE);
#if ENCODER_1_MODE == ENCODER_4X
    attachInterrupt(digitalPinToInterrupt(PIN_M1_ENC_B), encoderISR_M1_B, CHANGE);
#endif

    attachInterrupt(digitalPinToInterrupt(PIN_M2_ENC_A), encoderISR_M2, CHANGE);
#if ENCODER_2_MODE == ENCODER_4X
    attachInterrupt(digitalPinToInterrupt(PIN_M2_ENC_B), encoderISR_M2_B, CHANGE);
#endif

    prevPINK_enc = PINK;
    PCICR  |= (1 << PCIE2);
    PCMSK2 |= (1 << PCINT22) | (1 << PCINT23);

    prevPINB_enc = PINB;
    PCICR  |= (1 << PCIE0);
    PCMSK0 |= (1 << PCINT5) | (1 << PCINT6);

    Serial.println(F("[Setup] Encoder interrupts attached"));

    Serial.print(F("  - Motor 1: "));
    Serial.print(ENCODER_1_MODE);
    Serial.print(F("x mode ("));
    Serial.print(encoder1.getResolutionMultiplier() * ENCODER_PPR / ENCODER_4X);
    Serial.println(F(" counts/rev)"));

    Serial.print(F("  - Motor 2: "));
    Serial.print(ENCODER_2_MODE);
    Serial.print(F("x mode ("));
    Serial.print(encoder2.getResolutionMultiplier() * ENCODER_PPR / ENCODER_4X);
    Serial.println(F(" counts/rev)"));

    Serial.print(F("  - Motor 3: "));
    Serial.print(ENCODER_3_MODE);
    Serial.print(F("x mode ("));
    Serial.print(encoder3.getResolutionMultiplier() * ENCODER_PPR / ENCODER_4X);
    Serial.println(F(" counts/rev)"));

    Serial.print(F("  - Motor 4: "));
    Serial.print(ENCODER_4_MODE);
    Serial.print(F("x mode ("));
    Serial.print(encoder4.getResolutionMultiplier() * ENCODER_PPR / ENCODER_4X);
    Serial.println(F(" counts/rev)"));

    Serial.println();
    Serial.println(F("Test Instructions:"));
    Serial.println(F("  1. Manually rotate motor shafts"));
    Serial.println(F("  2. Verify count increases for forward rotation"));
    Serial.println(F("  3. Verify count decreases for backward rotation"));
    Serial.println(F("  4. Check timestamps update on each edge"));
    Serial.println();
    Serial.println(F("Reading encoder counts..."));
    Serial.println(F("========================================"));
}

void loop() {
    int32_t count1 = encoder1.getCount();
    int32_t count2 = encoder2.getCount();
    uint32_t time1 = encoder1.getLastEdgeUs();
    uint32_t time2 = encoder2.getLastEdgeUs();

    Serial.print(F("M1: "));
    Serial.print(count1);
    Serial.print(F(" ["));
    Serial.print(time1);
    Serial.print(F("µs]  |  M2: "));
    Serial.print(count2);
    Serial.print(F(" ["));
    Serial.print(time2);
    Serial.print(F("µs]"));

    int32_t count3 = encoder3.getCount();
    uint32_t time3 = encoder3.getLastEdgeUs();
    Serial.print(F("  |  M3: "));
    Serial.print(count3);
    Serial.print(F(" ["));
    Serial.print(time3);
    Serial.print(F("µs]"));

    int32_t count4 = encoder4.getCount();
    uint32_t time4 = encoder4.getLastEdgeUs();
    Serial.print(F("  |  M4: "));
    Serial.print(count4);
    Serial.print(F(" ["));
    Serial.print(time4);
    Serial.print(F("µs]"));

    Serial.println();

    delay(200);
}
