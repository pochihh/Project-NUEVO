#include "src/config.h"
#include "src/ISRScheduler.h"
#include "src/modules/DCMotorBringup.h"
#include "src/modules/MotorControlCoordinator.h"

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

DCMotor dcMotors[NUM_DC_MOTORS];

volatile bool running;

void edge1A() { encoder1.onInterruptA(); }
void edge1B() { encoder1.onInterruptB(); }
void edge2A() { encoder2.onInterruptA(); }
void edge2B() { encoder2.onInterruptB(); }
ISR(PCINT2_vect) { encoder3.onInterruptA(); }
ISR(PCINT0_vect) { encoder4.onInterruptA(); }

ISR(TIMER1_OVF_vect) {
    MotorControlCoordinator::servicePidIsrSlice(dcMotors, NUM_DC_MOTORS, running);
}

void setup() {
    Serial.begin(DEBUG_BAUD_RATE);
    MotorControlCoordinator::init();
    DCMotorBringup::initAll(dcMotors, encoder1, encoder2, encoder3, encoder4);
    ISRScheduler::attachDcEncoderInterrupts(edge1A, edge1B, edge2A, edge2B);
    ISRScheduler::attachDcEncoderPcints();
    ISRScheduler::init();
    Serial.println(F("Lift all wheels. Send g to run all four motors, s to stop."));
}

void setPhase(uint8_t phase) {
    for (DCMotor &motor : dcMotors) {
        switch (phase) {
        case 0:
            motor.enable(DC_MODE_VELOCITY);
            motor.setTargetVelocity(500);
            break;
        case 1: motor.setTargetVelocity(-500); break;
        case 2: motor.setTargetVelocity(0); break;
        case 3:
            motor.resetPosition();
            motor.enable(DC_MODE_POSITION);
            motor.setTargetPosition(720);
            break;
        case 4: motor.setTargetPosition(-720); break;
        default: motor.disable(); break;
        }
    }
    running = phase < 5;
    Serial.print(F("Phase ")); Serial.println(phase);
}

void loop() {
    static uint32_t start, lastPrint, lastFeedback;
    static uint8_t phase;
    const uint32_t now = millis();
    const int command = Serial.read();
    if (command == 's') setPhase(5);
    if (!running && command == 'g') {
        start = now;
        phase = 0;
        setPhase(phase);
    }
    if (!running) return;
    if (now - start >= 5000) {
        start = now;
        setPhase(++phase);
        return;
    }

    uint32_t request;
    uint8_t slot;
    if (MotorControlCoordinator::beginCompute(request, slot)) {
        dcMotors[slot].service();
        MotorControlCoordinator::finishCompute(request);
    }
    if (now - lastFeedback >= 1000 / MOTOR_UPDATE_FREQ_HZ) {
        lastFeedback = now;
        for (DCMotor &motor : dcMotors) motor.refreshFeedback();
    }
    if (now - lastPrint >= 200) {
        lastPrint = now;
        const auto info = MotorControlCoordinator::snapshot();
        Serial.print(F("missed=")); Serial.print(info.faults.missed);
        for (DCMotor &motor : dcMotors) {
            Serial.print(F(" | ")); Serial.print(motor.getPosition());
            Serial.print(' '); Serial.print((int)motor.getVelocity());
            Serial.print(' '); Serial.print(motor.getPWMOutput());
        }
        Serial.println();
    }
}
