#include "src/config.h"
#include "src/pins.h"

const uint8_t MOTOR_PIN_EN[4]  = {PIN_M1_EN,  PIN_M2_EN,  PIN_M3_EN,  PIN_M4_EN};
const uint8_t MOTOR_PIN_IN1[4] = {PIN_M1_IN1, PIN_M2_IN1, PIN_M3_IN1, PIN_M4_IN1};
const uint8_t MOTOR_PIN_IN2[4] = {PIN_M1_IN2, PIN_M2_IN2, PIN_M3_IN2, PIN_M4_IN2};
const uint8_t MOTOR_PIN_CT[4]  = {PIN_M1_CT,  PIN_M2_CT,  PIN_M3_CT,  PIN_M4_CT};

uint8_t currentMotorIndex = 0;

uint8_t testPinEN;
uint8_t testPinIN1;
uint8_t testPinIN2;
uint8_t testPinCT;

const float CT_MA_PER_VOLT = 1000.0f / 0.155f;

enum TestMode {
    MODE_STOPPED,
    MODE_FORWARD,
    MODE_REVERSE,
    MODE_AUTO_SWEEP
};

TestMode currentMode = MODE_STOPPED;
uint8_t currentPWM = 0;

const uint32_t SWEEP_INTERVAL_MS = 2000;
uint32_t lastSweepTime = 0;
uint8_t sweepPWMlevels[] = {0, 50, 100, 150, 200, 255};
uint8_t sweepIndex = 0;

bool useBipolarOffset = false;
bool useFiltering = true;

int16_t filteredCurrentMa = 0;

void setMotorPWM(int16_t pwm);
void printCurrentReadings(bool applyOffset);

void selectMotor(uint8_t motorIndex) {
    setMotorPWM(0);
    currentMode = MODE_STOPPED;

    currentMotorIndex = motorIndex;

    testPinEN  = MOTOR_PIN_EN[motorIndex];
    testPinIN1 = MOTOR_PIN_IN1[motorIndex];
    testPinIN2 = MOTOR_PIN_IN2[motorIndex];
    testPinCT  = MOTOR_PIN_CT[motorIndex];

    Serial.println();
    Serial.println(F("========================================"));
    Serial.print(F("  Selected Motor "));
    Serial.println(motorIndex + 1);
    Serial.println(F("========================================"));
    Serial.print(F("  EN  Pin: "));
    Serial.println(testPinEN);
    Serial.print(F("  IN1 Pin: "));
    Serial.println(testPinIN1);
    Serial.print(F("  IN2 Pin: "));
    Serial.println(testPinIN2);
    Serial.print(F("  CT  Pin: A"));
    Serial.println(testPinCT - A0);
    Serial.println(F("========================================"));
    Serial.println();

    Serial.println(F("Initial readings (motor stopped):"));
    for (int i = 0; i < 5; i++) {
        printCurrentReadings(useBipolarOffset);
        delay(100);
    }
    Serial.println();
}

void setMotorPWM(int16_t pwm) {
    if (pwm > 0) {
        digitalWrite(testPinIN1, HIGH);
        digitalWrite(testPinIN2, LOW);
        analogWrite(testPinEN, pwm);
    } else if (pwm < 0) {
        digitalWrite(testPinIN1, LOW);
        digitalWrite(testPinIN2, HIGH);
        analogWrite(testPinEN, -pwm);
    } else {
        digitalWrite(testPinIN1, LOW);
        digitalWrite(testPinIN2, LOW);
        analogWrite(testPinEN, 0);
    }
}

void readCurrentSensor(int *rawADC, float *voltage, int16_t *currentMa, bool applyOffset = false) {
    uint32_t adcSum = 0;
    const uint8_t NUM_SAMPLES = useFiltering ? 8 : 1;

    for (uint8_t i = 0; i < NUM_SAMPLES; i++) {
        adcSum += analogRead(testPinCT);
    }

    *rawADC = adcSum / NUM_SAMPLES;

    *voltage = (*rawADC / 1023.0f) * 5.0f;

    float voltageOffset = *voltage;
    if (applyOffset) {
        voltageOffset = *voltage - 2.5f;
    }

    int16_t newCurrentMa = (int16_t)(voltageOffset * CT_MA_PER_VOLT);

    if (useFiltering && currentPWM == 0 && abs(newCurrentMa) < 50) {
        newCurrentMa = 0;
    }

    if (useFiltering) {
        const float ALPHA = 0.3f;
        filteredCurrentMa = (int16_t)((ALPHA * newCurrentMa) + ((1.0f - ALPHA) * filteredCurrentMa));
        *currentMa = filteredCurrentMa;
    } else {
        *currentMa = newCurrentMa;
    }
}

void printCurrentReadings(bool applyOffset = false) {
    int rawADC;
    float voltage;
    int16_t currentMa;

    readCurrentSensor(&rawADC, &voltage, &currentMa, applyOffset);

    Serial.print(F("M"));
    Serial.print(currentMotorIndex + 1);
    Serial.print(F(" | PWM="));
    Serial.print(currentPWM);
    Serial.print(F("  |  ADC="));
    Serial.print(rawADC);
    Serial.print(F("  |  V="));
    Serial.print(voltage, 3);
    Serial.print(F("V  |  I="));
    Serial.print(currentMa);
    Serial.print(F("mA"));

    if (currentMode == MODE_FORWARD) {
        Serial.print(F("  [FWD]"));
    } else if (currentMode == MODE_REVERSE) {
        Serial.print(F("  [REV]"));
    } else {
        Serial.print(F("  [STOP]"));
    }

    if (useFiltering) {
        Serial.print(F(" [FILT]"));
    }

    Serial.println();
}

void printMenu() {
    Serial.println();
    Serial.println(F("========================================"));
    Serial.println(F("  Motor Current Sensing Test"));
    Serial.println(F("========================================"));
    Serial.println(F("Motor Selection:"));
    Serial.println(F("  1-4 - Select motor to test"));
    Serial.println();
    Serial.println(F("Motor Control:"));
    Serial.println(F("  f - Forward direction"));
    Serial.println(F("  r - Reverse direction"));
    Serial.println(F("  s - Stop motor"));
    Serial.println(F("  a - Auto sweep PWM (0->255)"));
    Serial.println();
    Serial.println(F("PWM Level:"));
    Serial.println(F("  0 - PWM=0   (0%)"));
    Serial.println(F("  5 - PWM=128 (50%)"));
    Serial.println(F("  9 - PWM=255 (100%)"));
    Serial.println();
    Serial.println(F("Configuration:"));
    Serial.println(F("  u - Toggle bipolar offset (2.5V)"));
    Serial.println(F("  n - Toggle noise filtering"));
    Serial.println(F("  h - Show this menu"));
    Serial.println(F("========================================"));
    Serial.println();
}

void setup() {
    Serial.begin(DEBUG_BAUD_RATE);
    while (!Serial && millis() < 2000);

    Serial.println();
    Serial.println(F("========================================"));
    Serial.println(F("  Current Sensing Test - All Motors"));
    Serial.println(F("========================================"));
    Serial.print(F("[Setup] Current sensor scaling: "));
    Serial.print(CT_MA_PER_VOLT);
    Serial.println(F(" mA/V"));
    Serial.println(F("[Setup] CT formula: V = I(A) × 0.155"));
    Serial.println(F("[Setup] Noise filtering: ENABLED"));
    Serial.println(F("  - 8x ADC averaging"));
    Serial.println(F("  - Low-pass filter (Alpha=0.3)"));
    Serial.println(F("  - 50mA deadband when stopped"));
    Serial.println();

    for (uint8_t i = 0; i < 4; i++) {
        pinMode(MOTOR_PIN_EN[i], OUTPUT);
        pinMode(MOTOR_PIN_IN1[i], OUTPUT);
        pinMode(MOTOR_PIN_IN2[i], OUTPUT);

        digitalWrite(MOTOR_PIN_IN1[i], LOW);
        digitalWrite(MOTOR_PIN_IN2[i], LOW);
        analogWrite(MOTOR_PIN_EN[i], 0);
    }

    Serial.println(F("[Setup] All motor pins initialized"));

    selectMotor(0);

    printMenu();
}

void loop() {
    static uint32_t lastPrintTime = 0;
    uint32_t currentTime = millis();

    if (currentTime - lastPrintTime >= 100) {
        lastPrintTime = currentTime;
        printCurrentReadings(useBipolarOffset);
    }

    if (currentMode == MODE_AUTO_SWEEP) {
        if (currentTime - lastSweepTime >= SWEEP_INTERVAL_MS) {
            lastSweepTime = currentTime;
            sweepIndex++;

            if (sweepIndex >= sizeof(sweepPWMlevels)) {
                sweepIndex = 0;
                currentMode = MODE_STOPPED;
                currentPWM = 0;
                setMotorPWM(0);
                Serial.println(F("\n*** Auto sweep complete ***\n"));
            } else {
                currentPWM = sweepPWMlevels[sweepIndex];
                setMotorPWM(currentPWM);
                Serial.print(F("\n*** Sweep step "));
                Serial.print(sweepIndex);
                Serial.print(F("/"));
                Serial.print(sizeof(sweepPWMlevels) - 1);
                Serial.print(F(": PWM="));
                Serial.print(currentPWM);
                Serial.println(F(" ***\n"));
            }
        }
    }

    if (Serial.available()) {
        char cmd = Serial.read();

        switch (cmd) {
            case '1':
                selectMotor(0);
                break;
            case '2':
                selectMotor(1);
                break;
            case '3':
                selectMotor(2);
                break;
            case '4':
                selectMotor(3);
                break;

            case 'f':
            case 'F':
                currentMode = MODE_FORWARD;
                if (currentPWM == 0) currentPWM = 128;
                setMotorPWM(currentPWM);
                Serial.print(F("\n*** M"));
                Serial.print(currentMotorIndex + 1);
                Serial.print(F(" FORWARD at PWM="));
                Serial.print(currentPWM);
                Serial.println(F(" ***\n"));
                break;

            case 'r':
            case 'R':
                currentMode = MODE_REVERSE;
                if (currentPWM == 0) currentPWM = 128;
                setMotorPWM(-currentPWM);
                Serial.print(F("\n*** M"));
                Serial.print(currentMotorIndex + 1);
                Serial.print(F(" REVERSE at PWM="));
                Serial.print(currentPWM);
                Serial.println(F(" ***\n"));
                break;

            case 's':
            case 'S':
                currentMode = MODE_STOPPED;
                currentPWM = 0;
                setMotorPWM(0);
                Serial.print(F("\n*** M"));
                Serial.print(currentMotorIndex + 1);
                Serial.println(F(" STOPPED ***\n"));
                break;

            case 'a':
            case 'A':
                currentMode = MODE_AUTO_SWEEP;
                sweepIndex = 0;
                currentPWM = sweepPWMlevels[0];
                lastSweepTime = millis();
                setMotorPWM(currentPWM);
                Serial.print(F("\n*** M"));
                Serial.print(currentMotorIndex + 1);
                Serial.println(F(" AUTO SWEEP STARTED ***\n"));
                break;

            case 'u':
            case 'U':
                useBipolarOffset = !useBipolarOffset;
                Serial.print(F("\n*** Bipolar offset: "));
                Serial.print(useBipolarOffset ? F("ENABLED") : F("DISABLED"));
                Serial.println(F(" (2.5V) ***\n"));
                break;

            case 'n':
            case 'N':
                useFiltering = !useFiltering;
                filteredCurrentMa = 0;
                Serial.print(F("\n*** Noise filtering: "));
                Serial.print(useFiltering ? F("ENABLED") : F("DISABLED"));
                Serial.println(F(" ***"));
                if (useFiltering) {
                    Serial.println(F("  - 8x ADC averaging"));
                    Serial.println(F("  - Exponential filter (Alpha=0.3)"));
                    Serial.println(F("  - 50mA deadband when stopped"));
                }
                Serial.println();
                break;

            case 'h':
            case 'H':
                printMenu();
                break;

            case '0':
                {
                    currentPWM = 0;
                    if (currentMode != MODE_STOPPED) {
                        if (currentMode == MODE_FORWARD) {
                            setMotorPWM(currentPWM);
                        } else if (currentMode == MODE_REVERSE) {
                            setMotorPWM(-currentPWM);
                        }
                    }
                    Serial.println(F("\n*** PWM=0 ***\n"));
                }
                break;

            case '5':
                {
                    currentPWM = 128;
                    if (currentMode == MODE_STOPPED) {
                        currentMode = MODE_FORWARD;
                    }
                    if (currentMode == MODE_FORWARD) {
                        setMotorPWM(currentPWM);
                    } else if (currentMode == MODE_REVERSE) {
                        setMotorPWM(-currentPWM);
                    }
                    Serial.println(F("\n*** PWM=128 (50%) ***\n"));
                }
                break;

            case '6': case '7': case '8': case '9':
                {
                    uint8_t level = cmd - '0';
                    currentPWM = map(level, 0, 9, 0, 255);

                    if (currentMode == MODE_STOPPED) {
                        currentMode = MODE_FORWARD;
                    }

                    if (currentMode == MODE_FORWARD) {
                        setMotorPWM(currentPWM);
                    } else if (currentMode == MODE_REVERSE) {
                        setMotorPWM(-currentPWM);
                    }

                    Serial.print(F("\n*** PWM level "));
                    Serial.print(level);
                    Serial.print(F(" ("));
                    Serial.print(currentPWM);
                    Serial.println(F(") ***\n"));
                }
                break;

            default:

                break;
        }
    }
}
