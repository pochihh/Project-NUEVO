#include "ISRScheduler.h"
#include "pins.h"
#include "config.h"

void ISRScheduler::attachDcEncoderInterrupts(void (*m1a)(void),
                                             void (*m1b)(void),
                                             void (*m2a)(void),
                                             void (*m2b)(void)) {
    attachInterrupt(digitalPinToInterrupt(PIN_M1_ENC_A), m1a, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_M1_ENC_B), m1b, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_M2_ENC_A), m2a, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_M2_ENC_B), m2b, CHANGE);
}

void ISRScheduler::attachDcEncoderPcints() {
    PCIFR |= _BV(PCIF2);
    PCMSK2 |= _BV(PCINT22);
#if ENCODER_3_MODE == ENCODER_4X
    PCMSK2 |= _BV(PCINT23);
#endif
    PCICR |= _BV(PCIE2);

    PCIFR |= _BV(PCIF0);
    PCMSK0 |= _BV(PCINT5);
#if ENCODER_4_MODE == ENCODER_4X
    PCMSK0 |= _BV(PCINT6);
#endif
    PCICR |= _BV(PCIE0);
}

void ISRScheduler::configureTimer1DcSlotISR() {
    TCCR1A = (1 << WGM11);
    TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);
    ICR1   = (uint16_t)((F_CPU / (8UL * DC_PID_FREQ_HZ)) - 1);
    TCNT1  = 0;

#if defined(PIN_LED_RED_IS_OC1A)
    TCCR1A |= (1 << COM1A1);
    OCR1A   = 0;
#endif

    TIMSK1 = (1 << TOIE1);
}

void ISRScheduler::configureTimer2PwmOnly() {
    TCCR2B = 0;
    TCNT2 = 0;
    OCR2A = 0;
    OCR2B = 0;
    TIMSK2 = 0;

    TCCR2A = (1 << COM2A1) | (1 << COM2B1) | (1 << WGM21) | (1 << WGM20);

    TCCR2B = (1 << CS21);
}

void ISRScheduler::configureTimer4PwmOnly() {
    TCCR4A = (1 << WGM41);
    TCCR4B = (1 << WGM43) | (1 << WGM42) | (1 << CS41);
    ICR4   = (uint16_t)((F_CPU / (8UL * STEPPER_TIMER_FREQ_HZ)) - 1);
    TCNT4  = 0;

    TCCR4A |= (1 << COM4A1);
    OCR4A   = 0;

#if defined(PIN_M2_EN_IS_OC4B)
    TCCR4A |= (1 << COM4B1);
    OCR4B   = 0;
#endif

    TIMSK4 = 0;
}

void ISRScheduler::init() {
    noInterrupts();
    configureTimer1DcSlotISR();
    configureTimer2PwmOnly();
    configureTimer4PwmOnly();

    interrupts();
}
