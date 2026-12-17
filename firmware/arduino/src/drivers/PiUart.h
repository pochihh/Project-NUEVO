#pragma once

#include <stdint.h>

namespace PiUart {
constexpr uint16_t frameCapacity = 256;

void begin();
uint16_t available();
int read();
uint16_t takeDroppedBytes();
void faultCounts(uint32_t &overruns, uint32_t &framingErrors);

uint8_t *beginFrame();
bool queueFrame(uint16_t length);
uint16_t pendingBytes();
}
