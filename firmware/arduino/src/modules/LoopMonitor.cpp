#include "LoopMonitor.h"
#include "../config.h"
#include <util/atomic.h>

namespace {
constexpr uint16_t budgets[] = {
    PID_ISR_UART_BUDGET_US, STEPPER_ISR_UART_BUDGET_US, 5000, 8000,
    UART_TASK_BUDGET_US, 40000, PID_ROUND_BUDGET_US
};
static_assert(sizeof(budgets) / sizeof(*budgets) == LOOP_SLOT_COUNT, "Missing timing budget");

struct Timing {
#if DEBUG_REPORT_VERBOSE
    uint16_t avgUs, peakUs, maxUs;
    bool seeded;
#endif
    uint16_t faults;
};

volatile Timing timings[LOOP_SLOT_COUNT];
volatile uint8_t liveFaults, events;

uint16_t readCounter(const volatile uint16_t &counter) {
    uint16_t value;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        value = counter;
    }
    return value;
}
}

void LoopMonitor::record(LoopSlot slot, uint16_t us) {
    volatile Timing &t = timings[slot];
#if DEBUG_REPORT_VERBOSE
    t.avgUs = t.seeded ? t.avgUs - (t.avgUs >> 3) + (us >> 3) : us;
    t.seeded = true;
    if (us > t.peakUs) t.peakUs = us;
    if (us > t.maxUs) t.maxUs = us;
#endif
    if (us <= budgets[slot]) return;
    if (t.faults < UINT16_MAX) ++t.faults;
    const uint8_t bit = 1U << slot;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        liveFaults |= bit;
        events |= bit;
    }
}

uint8_t LoopMonitor::consumeFaultEventMask() {
    uint8_t value;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        value = events;
        events = 0;
    }
    return value;
}

void LoopMonitor::clearFaults() {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        liveFaults = events = 0;
    }
}

uint16_t LoopMonitor::getFaultCount(LoopSlot slot) {
    return readCounter(timings[slot].faults);
}

#if DEBUG_REPORT_VERBOSE
uint8_t LoopMonitor::getLiveFaultMask() { return liveFaults; }
uint16_t LoopMonitor::getBudgetUs(LoopSlot slot) { return budgets[slot]; }
uint16_t LoopMonitor::getAvgUs(LoopSlot slot) { return readCounter(timings[slot].avgUs); }
uint16_t LoopMonitor::getPeakUs(LoopSlot slot) { return readCounter(timings[slot].peakUs); }
uint16_t LoopMonitor::getMaxUs(LoopSlot slot) { return readCounter(timings[slot].maxUs); }

void LoopMonitor::clearPeaks() {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        for (uint8_t i = 0; i < LOOP_SLOT_COUNT; ++i) timings[i].peakUs = 0;
        liveFaults = 0;
    }
}
#endif
