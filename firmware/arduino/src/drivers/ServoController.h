#ifndef SERVOCONTROLLER_H
#define SERVOCONTROLLER_H

#include <Arduino.h>
#include <stdint.h>
#include "../lib/PCA9685.h"
#include "../config.h"

class ServoController {
public:
    static void init();
    static void enable();
    static void disable();
    static bool isInitialized();
    static bool isEnabled();
    static void setPositionUs(uint8_t channel, uint16_t pulseWidthUs);
    static void setPositionDeg(uint8_t channel, float degrees);
    static void setMultiplePositionsUs(uint8_t startChannel, uint8_t numChannels,
                                        const uint16_t *pulseWidthsUs);
    static void setChannelOff(uint8_t channel);
    static void setAllOff();
    static void setPulseWidthRange(uint16_t minUs, uint16_t maxUs);
    static void setAngleRange(float minDeg, float maxDeg);
    static uint16_t getPositionUs(uint8_t channel);
    static uint16_t readChannelPWM(uint8_t channel);
    static byte getLastI2CError();
    static bool hasI2CError();
    static void clearI2CError();

private:
    static void beginBusAccess();
    static void updateI2CHealth();
    static PCA9685 pca9685_;

    static uint16_t minPulseUs_;
    static uint16_t maxPulseUs_;
    static float minAngleDeg_;
    static float maxAngleDeg_;

    static bool enabled_;
    static bool initialized_;
    static bool i2cError_;
    static uint16_t channelPulseUs_[16];

    static uint16_t pulseToPWM(uint16_t pulseWidthUs);
    static uint16_t angleToPulse(float degrees);
};
#endif
