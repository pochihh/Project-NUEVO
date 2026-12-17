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

enum MotorState {
    STATE_FORWARD,
    STATE_BRAKE_AFTER_FWD,
    STATE_REVERSE,
    STATE_BRAKE_AFTER_REV
};

MotorState currentState = STATE_FORWARD;
uint32_t lastStateChange = 0;
const uint32_t STATE_DURATION_MS = 2000;

const int16_t TEST_PWM_FORWARD = 64;
const int16_t TEST_PWM_REVERSE = -64;

void encoderISR_M1() {
    encoder1.onInterruptA();
}

void encoderISR_M2() {
    encoder2.onInterruptA();
}

void setMotorPWM(uint8_t motorId, int16_t pwm) {
    uint8_t pinEN, pinIN1, pinIN2, dir;

    switch (motorId) {
        case 0:
            pinEN = PIN_M1_EN;
            pinIN1 = PIN_M1_IN1;
            pinIN2 = PIN_M1_IN2;
            dir = DC_MOTOR_1_DIR_INVERTED;
            break;
        case 1:
            pinEN = PIN_M2_EN;
            pinIN1 = PIN_M2_IN1;
            pinIN2 = PIN_M2_IN2;
            dir = DC_MOTOR_2_DIR_INVERTED;
            break;
        case 2:
            pinEN = PIN_M3_EN;
            pinIN1 = PIN_M3_IN1;
            pinIN2 = PIN_M3_IN2;
            dir = DC_MOTOR_3_DIR_INVERTED;
            break;
        case 3:
            pinEN = PIN_M4_EN;
            pinIN1 = PIN_M4_IN1;
            pinIN2 = PIN_M4_IN2;
            dir = DC_MOTOR_4_DIR_INVERTED;
            break;
        default:
            return;
    }

    if (pwm > 255) pwm = 255;
    if (pwm < -255) pwm = -255;

    pwm = dir ? -pwm : pwm;

    if (pwm > 0) {
        digitalWrite(pinIN1, HIGH);
        digitalWrite(pinIN2, LOW);
        analogWrite(pinEN, (uint8_t)pwm);
    } else if (pwm < 0) {
        digitalWrite(pinIN1, LOW);
        digitalWrite(pinIN2, HIGH);
        analogWrite(pinEN, (uint8_t)(-pwm));
    } else {
        digitalWrite(pinIN1, LOW);
        digitalWrite(pinIN2, LOW);
        analogWrite(pinEN, 0);
    }
}

void setup() {
    Serial.begin(DEBUG_BAUD_RATE);
    while (!Serial && millis() < 2000);

    Serial.println();
    Serial.println(F("========================================"));
    Serial.println(F("  DC Motor PWM Test - Phase 3"));
    Serial.println(F("========================================"));

    pinMode(PIN_M1_EN, OUTPUT);
    pinMode(PIN_M1_IN1, OUTPUT);
    pinMode(PIN_M1_IN2, OUTPUT);

    pinMode(PIN_M2_EN, OUTPUT);
    pinMode(PIN_M2_IN1, OUTPUT);
    pinMode(PIN_M2_IN2, OUTPUT);

    pinMode(PIN_M3_EN, OUTPUT);
    pinMode(PIN_M3_IN1, OUTPUT);
    pinMode(PIN_M3_IN2, OUTPUT);

    pinMode(PIN_M4_EN, OUTPUT);
    pinMode(PIN_M4_IN1, OUTPUT);
    pinMode(PIN_M4_IN2, OUTPUT);

    setMotorPWM(0, 0);
    setMotorPWM(1, 0);
    setMotorPWM(2, 0);
    setMotorPWM(3, 0);

    Serial.println(F("[Setup] Motor control pins configured"));

    encoder1.init(PIN_M1_ENC_A, PIN_M1_ENC_B, ENCODER_1_DIR_INVERTED);
    encoder2.init(PIN_M2_ENC_A, PIN_M2_ENC_B, ENCODER_2_DIR_INVERTED);

    attachInterrupt(digitalPinToInterrupt(PIN_M1_ENC_A), encoderISR_M1, CHANGE);
#if ENCODER_1_MODE == ENCODER_4X
    attachInterrupt(digitalPinToInterrupt(PIN_M1_ENC_B), encoderISR_M1, CHANGE);
#endif
    attachInterrupt(digitalPinToInterrupt(PIN_M2_ENC_A), encoderISR_M2, CHANGE);
#if ENCODER_2_MODE == ENCODER_4X
    attachInterrupt(digitalPinToInterrupt(PIN_M2_ENC_B), encoderISR_M2, CHANGE);
#endif

    Serial.println(F("[Setup] Encoders initialized"));

    Serial.println();
    Serial.println(F("Test Sequence (2s per state):"));
    Serial.print(F("  1. Forward @ PWM "));
    Serial.println(TEST_PWM_FORWARD);
    Serial.println(F("  2. Brake"));
    Serial.print(F("  3. Reverse @ PWM "));
    Serial.println(TEST_PWM_REVERSE);
    Serial.println(F("  4. Brake"));
    Serial.println(F("  (Repeat)"));
    Serial.println();
    Serial.println(F("Safety: Starting with 25% PWM"));
    Serial.println(F("========================================"));

    lastStateChange = millis();
}

void loop() {
    uint32_t currentTime = millis();

    if (currentTime - lastStateChange >= STATE_DURATION_MS) {
        lastStateChange = currentTime;

        switch (currentState) {
            case STATE_FORWARD:
                currentState = STATE_BRAKE_AFTER_FWD;
                setMotorPWM(0, 0);
                setMotorPWM(1, 0);
                Serial.println(F("[State] BRAKE (after forward)"));
                break;

            case STATE_BRAKE_AFTER_FWD:
                currentState = STATE_REVERSE;
                setMotorPWM(0, TEST_PWM_REVERSE);
                setMotorPWM(1, TEST_PWM_REVERSE);
                Serial.print(F("[State] REVERSE @ PWM "));
                Serial.println(TEST_PWM_REVERSE);
                break;

            case STATE_REVERSE:
                currentState = STATE_BRAKE_AFTER_REV;
                setMotorPWM(0, 0);
                setMotorPWM(1, 0);
                Serial.println(F("[State] BRAKE (after reverse)"));
                break;

            case STATE_BRAKE_AFTER_REV:
                currentState = STATE_FORWARD;
                setMotorPWM(0, TEST_PWM_FORWARD);
                setMotorPWM(1, TEST_PWM_FORWARD);
                Serial.print(F("[State] FORWARD @ PWM "));
                Serial.println(TEST_PWM_FORWARD);
                break;
        }
    }

    static uint32_t lastPrint = 0;
    if (currentTime - lastPrint >= 200) {
        lastPrint = currentTime;

        int32_t count1 = encoder1.getCount();
        int32_t count2 = encoder2.getCount();

        Serial.print(F("  Encoder M1: "));
        Serial.print(count1);
        Serial.print(F("  |  M2: "));
        Serial.println(count2);
    }
}
