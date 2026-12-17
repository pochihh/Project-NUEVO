#ifndef LOOP_MONITOR_H
#define LOOP_MONITOR_H

#include <stdint.h>
#include "../config.h"

enum LoopSlot : uint8_t {
    SLOT_PID_ISR,
    SLOT_STEPPER_ISR,
    SLOT_MOTOR_TASK,
    SLOT_SENSOR_TASK,
    SLOT_UART_TASK,
    SLOT_USERIO,
    SLOT_PID_ROUND,
    LOOP_SLOT_COUNT
};

enum LoopFault : uint8_t {
    LOOP_FAULT_PID_ISR     = 1U << SLOT_PID_ISR,
    LOOP_FAULT_STEPPER_ISR = 1U << SLOT_STEPPER_ISR,
    LOOP_FAULT_MOTOR_TASK  = 1U << SLOT_MOTOR_TASK,
    LOOP_FAULT_SENSOR_TASK = 1U << SLOT_SENSOR_TASK,
    LOOP_FAULT_UART_TASK   = 1U << SLOT_UART_TASK,
    LOOP_FAULT_USERIO      = 1U << SLOT_USERIO,
    LOOP_FAULT_PID_ROUND   = 1U << SLOT_PID_ROUND
};

namespace LoopMonitor {
    void record(LoopSlot slot, uint16_t us);
    uint8_t consumeFaultEventMask();
    void clearFaults();
    uint16_t getFaultCount(LoopSlot slot);
#if DEBUG_REPORT_VERBOSE
    uint8_t getLiveFaultMask();
    uint16_t getBudgetUs(LoopSlot slot);
    uint16_t getAvgUs(LoopSlot slot);
    uint16_t getPeakUs(LoopSlot slot);
    uint16_t getMaxUs(LoopSlot slot);
    void clearPeaks();
#endif
}
#endif
