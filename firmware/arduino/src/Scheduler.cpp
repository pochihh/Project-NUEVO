#include "Scheduler.h"
#include <Arduino.h>

namespace {
struct Task {
    Scheduler::TaskCallback callback;
    uint16_t periodMs;
    uint32_t lastRunMs;
    uint8_t priority;
};

Task tasks[8];
uint8_t count;
}

void Scheduler::init() {
    count = 0;
}

int8_t Scheduler::registerTask(TaskCallback callback, uint16_t periodMs, uint8_t priority) {
    if (!callback || !periodMs || priority > 7 || count >= sizeof(tasks) / sizeof(tasks[0])) {
        return -1;
    }
    tasks[count] = {callback, periodMs, millis(), priority};
    return count++;
}

bool Scheduler::tick() {
    const uint32_t now = millis();
    Task *next = nullptr;
    for (uint8_t i = 0; i < count; ++i) {
        Task &task = tasks[i];
        if (now - task.lastRunMs >= task.periodMs && (!next || task.priority < next->priority)) {
            next = &task;
        }
    }
    if (!next) return false;
    next->lastRunMs = now;
    next->callback();
    return true;
}
