#ifndef STEPPERMANAGER_H
#define STEPPERMANAGER_H

#include <Arduino.h>
#include <stdint.h>
#include "../drivers/StepperMotor.h"
#include "../config.h"

class StepperManager {
public:
    static void init();
    static StepperMotor* getStepper(uint8_t stepperId);
    static void timerISR();
    static void emergencyStopAll();
    static void disableAll();
    static bool anyMoving();
    static bool anyEnabled();

private:
    static StepperMotor steppers_[NUM_STEPPERS];

    static bool initialized_;
};
#endif
