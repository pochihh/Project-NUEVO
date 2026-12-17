#pragma once

#include <stdint.h>

namespace Scheduler {
using TaskCallback = void (*)();

void init();
int8_t registerTask(TaskCallback callback, uint16_t periodMs, uint8_t priority);
bool tick();
}
