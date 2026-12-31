#ifndef ISR_SCHEDULER_H
#define ISR_SCHEDULER_H

#include <Arduino.h>

class ISRScheduler {
public:
    static void attachDcEncoderInterrupts(void (*m1a)(void),
                                          void (*m1b)(void),
                                          void (*m2a)(void),
                                          void (*m2b)(void));
    static void attachDcEncoderPcints();
    static void configureTimer1DcSlotISR();
    static void configureTimer2PwmOnly();
    static void configureTimer4PwmOnly();
    static void init();
};
#endif
