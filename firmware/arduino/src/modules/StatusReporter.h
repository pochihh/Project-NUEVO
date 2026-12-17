#ifndef STATUS_REPORTER_H
#define STATUS_REPORTER_H

#include <Arduino.h>

class StatusReporter {
public:
    static void reportFaults();
    static void recordLoopGap();
    static void updateWindowPeaks();
    static void task();
    static void emitChunk();
    static void recordFlushTimingUs(uint16_t elapsedUs);
};
#endif
