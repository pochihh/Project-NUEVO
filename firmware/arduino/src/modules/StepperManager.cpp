#include "StepperManager.h"
#include "../pins.h"

StepperMotor StepperManager::steppers_[NUM_STEPPERS];
bool StepperManager::initialized_ = false;

void StepperManager::init() {
    if (initialized_) return;

    for (uint8_t i = 0; i < NUM_STEPPERS; i++) {
        steppers_[i].init(i);
    }

    steppers_[0].setPins(PIN_ST1_STEP, PIN_ST1_DIR, PIN_ST1_EN);
#if defined(PIN_ST1_LIMIT)
    steppers_[0].setLimitPin(PIN_ST1_LIMIT, LIMIT_ACTIVE_LOW ? LOW : HIGH);
#endif

    steppers_[1].setPins(PIN_ST2_STEP, PIN_ST2_DIR, PIN_ST2_EN);
#if defined(PIN_ST2_LIMIT)
    steppers_[1].setLimitPin(PIN_ST2_LIMIT, LIMIT_ACTIVE_LOW ? LOW : HIGH);
#endif

    steppers_[2].setPins(PIN_ST3_STEP, PIN_ST3_DIR, PIN_ST3_EN);
#if defined(PIN_ST3_LIMIT)
    steppers_[2].setLimitPin(PIN_ST3_LIMIT, LIMIT_ACTIVE_LOW ? LOW : HIGH);
#endif

    steppers_[3].setPins(PIN_ST4_STEP, PIN_ST4_DIR, PIN_ST4_EN);
#if defined(PIN_ST4_LIMIT)
    steppers_[3].setLimitPin(PIN_ST4_LIMIT, LIMIT_ACTIVE_LOW ? LOW : HIGH);
#endif

    noInterrupts();

    TCCR3A = (1 << WGM31);
    TCCR3B = (1 << WGM33) | (1 << WGM32) | (1 << CS31);
    ICR3   = (uint16_t)((F_CPU / (8UL * STEPPER_TIMER_FREQ_HZ)) - 1);
    TCNT3  = 0;

#if defined(PIN_M1_EN_IS_OC3A)
    TCCR3A |= (1 << COM3A1);
    OCR3A   = 0;
#elif defined(PIN_LED_RED_IS_OC3A)
    TCCR3A |= (1 << COM3A1);
    OCR3A   = 0;
#endif

    TIMSK3 = (1 << TOIE3);

    interrupts();

    initialized_ = true;

#ifdef DEBUG_STEPPER
    DEBUG_SERIAL.println(F("[StepperManager] Timer3 @ 10kHz (Fast PWM mode 14)"));
    DEBUG_SERIAL.print(F("  - ICR3 = "));
    DEBUG_SERIAL.println(ICR3);
#endif
}

StepperMotor* StepperManager::getStepper(uint8_t stepperId) {
    if (stepperId >= NUM_STEPPERS) {
        return nullptr;
    }
    return &steppers_[stepperId];
}

void StepperManager::timerISR() {
#if DEBUG_PINS_ENABLED
    digitalWrite(DEBUG_PIN_STEPPER_ISR, HIGH);
#endif

    for (uint8_t i = 0; i < NUM_STEPPERS; i++) {
        steppers_[i].timerCallback();
    }

#if DEBUG_PINS_ENABLED
    digitalWrite(DEBUG_PIN_STEPPER_ISR, LOW);
#endif
}

void StepperManager::emergencyStopAll() {
    for (uint8_t i = 0; i < NUM_STEPPERS; i++) {
        steppers_[i].stop();
    }

#ifdef DEBUG_STEPPER
    DEBUG_SERIAL.println(F("[StepperManager] Emergency stop ALL"));
#endif
}

void StepperManager::disableAll() {
    for (uint8_t i = 0; i < NUM_STEPPERS; i++) {
        steppers_[i].disable();
    }

#ifdef DEBUG_STEPPER
    DEBUG_SERIAL.println(F("[StepperManager] Disabled ALL"));
#endif
}

bool StepperManager::anyMoving() {
    for (uint8_t i = 0; i < NUM_STEPPERS; i++) {
        if (steppers_[i].isMoving()) {
            return true;
        }
    }
    return false;
}

bool StepperManager::anyEnabled() {
    for (uint8_t i = 0; i < NUM_STEPPERS; i++) {
        if (steppers_[i].isEnabled()) {
            return true;
        }
    }
    return false;
}
