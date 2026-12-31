#include "utility.h"
#include "config.h"

namespace Utility {
uint16_t clampElapsedUs(uint32_t elapsedUs) {
    return (elapsedUs > 0xFFFFUL) ? 0xFFFFU : (uint16_t)elapsedUs;
}

uint16_t readTimer1CounterTicks() {
    return TCNT1;
}

uint16_t readTimer3CounterTicks() {
    return TCNT3;
}

uint16_t timerTicksToUs(uint16_t ticks) {
    return (uint16_t)((ticks + 1U) >> 1);
}

void printStartupBanner() {
    DEBUG_SERIAL.println();
    DEBUG_SERIAL.println(F("========================================"));
    DEBUG_SERIAL.print(F("  NUEVO firmware v"));
    DEBUG_SERIAL.print((uint8_t)(FIRMWARE_VERSION >> 24));
    DEBUG_SERIAL.print('.');
    DEBUG_SERIAL.print((uint8_t)(FIRMWARE_VERSION >> 16));
    DEBUG_SERIAL.print('.');
    DEBUG_SERIAL.println((uint8_t)(FIRMWARE_VERSION >> 8));
    DEBUG_SERIAL.println(F("========================================"));
    DEBUG_SERIAL.println();
}

void initDebugPins() {
#if DEBUG_PINS_ENABLED
    pinMode(DEBUG_PIN_ENCODER_ISR, OUTPUT);
    pinMode(DEBUG_PIN_STEPPER_ISR, OUTPUT);
    pinMode(DEBUG_PIN_UART_LATE,   OUTPUT);
    pinMode(DEBUG_PIN_PID_LOOP,    OUTPUT);
    pinMode(DEBUG_PIN_UART_TASK,   OUTPUT);
    pinMode(DEBUG_PIN_UART_RX,     OUTPUT);
    pinMode(DEBUG_PIN_UART_TX,     OUTPUT);
    digitalWrite(DEBUG_PIN_ENCODER_ISR, LOW);
    digitalWrite(DEBUG_PIN_STEPPER_ISR, LOW);
    digitalWrite(DEBUG_PIN_UART_LATE,   LOW);
    digitalWrite(DEBUG_PIN_PID_LOOP,    LOW);
    digitalWrite(DEBUG_PIN_UART_TASK,   LOW);
    digitalWrite(DEBUG_PIN_UART_RX,     LOW);
    digitalWrite(DEBUG_PIN_UART_TX,     LOW);
    DEBUG_SERIAL.println(F("[Setup] Debug pins configured (A7-A13)"));
#endif
}

void printStartupSummary() {
    DEBUG_SERIAL.println();
    DEBUG_SERIAL.println(F("[Setup] Initialization complete!"));
    DEBUG_SERIAL.print(F("  DC slots/s: "));
    DEBUG_SERIAL.print(DC_PID_FREQ_HZ);
    DEBUG_SERIAL.print(F("  Stepper ticks/s: "));
    DEBUG_SERIAL.println(STEPPER_TIMER_FREQ_HZ);
    DEBUG_SERIAL.print(F("  Soft RT: UART@"));
    DEBUG_SERIAL.print(UART_COMMS_FREQ_HZ);
    DEBUG_SERIAL.print(F("Hz, Safety@"));
    DEBUG_SERIAL.print(SENSOR_UPDATE_FREQ_HZ);
    DEBUG_SERIAL.print(F("Hz, MotorFeedback@"));
    DEBUG_SERIAL.print(MOTOR_UPDATE_FREQ_HZ);
    DEBUG_SERIAL.print(F("Hz, Sensors@"));
    DEBUG_SERIAL.print(SENSOR_UPDATE_FREQ_HZ);
    DEBUG_SERIAL.print(F("Hz, UserIO@"));
    DEBUG_SERIAL.print(USER_IO_FREQ_HZ);
    DEBUG_SERIAL.print(F("Hz, Status@"));
#if DEBUG_REPORT_VERBOSE
    DEBUG_SERIAL.print(STATUS_REPORT_HZ);
    DEBUG_SERIAL.println(F("Hz"));
#else
    DEBUG_SERIAL.println(F("off"));
#endif
    DEBUG_SERIAL.println(F("[Setup] Entered main loop."));
    DEBUG_SERIAL.println();
}
}
