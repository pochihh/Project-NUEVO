#ifndef STEPPERMOTOR_H
#define STEPPERMOTOR_H

#include <Arduino.h>
#include <stdint.h>
#include "../messages/TLV_Payloads.h"

class StepperMotor {
public:
    StepperMotor();
    void init(uint8_t stepperId);
    void setPins(uint8_t pinStep, uint8_t pinDir, uint8_t pinEnable);
    void setLimitPin(uint8_t pinLimit, uint8_t activeState);
    void enable();
    void disable();
    bool isEnabled() const { return enabled_; }

    void setMaxVelocity(uint16_t stepsPerSec);
    void setAcceleration(uint16_t stepsPerSecSq);
    uint16_t getMaxVelocity() const { return maxVelocity_; }

    uint16_t getAcceleration() const { return acceleration_; }

    void moveSteps(int32_t steps);
    void moveToPosition(int32_t position);
    void home(int8_t direction);
    void stop();
    void smoothStop();

    StepperMotionState getState() const { return state_; }

    bool isMoving() const { return state_ != STEPPER_IDLE; }

    int32_t getPosition() const { return currentPosition_; }

    int32_t getTargetPosition() const { return targetPosition_; }

    int32_t getStepsRemaining() const { return stepsRemaining_; }

    void setPosition(int32_t position);
    uint32_t getCurrentSpeed() const;
    bool isHomeLimitTriggered() const { return isLimitTriggered(); }

    uint8_t getStepperId() const { return stepperId_; }

    void timerCallback();

private:
    uint8_t stepperId_;
    uint8_t pinStep_;
    uint8_t pinDir_;
    uint8_t pinEnable_;
    uint8_t pinLimit_;
    uint8_t limitActiveState_;
    bool    hasLimit_;
    bool    enabled_;
    volatile uint8_t *stepOutReg_;
    volatile uint8_t *dirOutReg_;
    volatile uint8_t *enableOutReg_;
    volatile const uint8_t *limitInReg_;
    uint8_t stepMask_;
    uint8_t dirMask_;
    uint8_t enableMask_;
    uint8_t limitMask_;

    uint16_t maxVelocity_;
    uint16_t acceleration_;

    StepperMotionState state_;
    int32_t currentPosition_;
    int32_t targetPosition_;
    int32_t stepsRemaining_;
    int8_t  direction_;

    uint16_t stepInterval_;
    uint16_t stepCounter_;
    uint16_t minInterval_;
    uint16_t startInterval_;
    uint32_t intervalQ16_;
    uint32_t accelDeltaQ16_;
    uint32_t decelDeltaQ16_;

    uint32_t accelSteps_;
    uint32_t decelSteps_;
    uint32_t cruiseSteps_;
    uint32_t stepCount_;
    uint16_t currentVelocity_;

    void calculateProfile(int32_t totalSteps);
    void updateAccelInterval();
    void updateDecelInterval();
    bool isLimitTriggered() const;
};
#endif
