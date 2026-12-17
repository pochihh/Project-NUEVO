#ifndef UTILITY_H
#define UTILITY_H

#include <Arduino.h>
#include <stdint.h>

namespace Utility {
uint16_t clampElapsedUs(uint32_t elapsedUs);

uint16_t readTimer1CounterTicks();

uint16_t readTimer3CounterTicks();

uint16_t timerTicksToUs(uint16_t ticks);

void printStartupBanner();

void initDebugPins();

void printStartupSummary();
}
#endif
