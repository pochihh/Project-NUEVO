#include "ServoController.h"
#include "../pins.h"
#include <Wire.h>

PCA9685 ServoController::pca9685_(0x00, Wire, 100000);

uint16_t ServoController::minPulseUs_ = 500;
uint16_t ServoController::maxPulseUs_ = 2500;

float ServoController::minAngleDeg_ = 0.0f;
float ServoController::maxAngleDeg_ = 180.0f;

bool ServoController::enabled_ = false;
bool ServoController::initialized_ = false;
bool ServoController::i2cError_ = false;
uint16_t ServoController::channelPulseUs_[16] = {0};

void ServoController::init() {
    if (initialized_) return;

    beginBusAccess();

    pca9685_.init(
        PCA9685_OutputDriverMode_TotemPole,
        PCA9685_OutputEnabledMode_Normal,
        PCA9685_OutputDisabledMode_Low
    );

    pca9685_.setPWMFreqServo();

    pca9685_.getChannelPWM(0);
    updateI2CHealth();
    if (i2cError_) {
        i2cError_ = true;

#ifdef DEBUG_SERVO
        DEBUG_SERIAL.print(F("[ServoController] PCA9685 not responding — I2C error "));
        DEBUG_SERIAL.println(pca9685_.getLastI2CError());
#endif
        return;
    }

#ifdef PIN_SERVO_OE
    pinMode(PIN_SERVO_OE, OUTPUT);
    digitalWrite(PIN_SERVO_OE, HIGH);
#endif

    for (uint8_t i = 0; i < 16; i++) {
        pca9685_.setChannelOff(i);
        channelPulseUs_[i] = 0;
    }

    initialized_ = true;
    enabled_ = false;

#ifdef DEBUG_SERVO
    DEBUG_SERIAL.println(F("[ServoController] Initialized"));
    DEBUG_SERIAL.print(F("  - I2C Address: 0x"));
    DEBUG_SERIAL.println(pca9685_.getI2CAddress(), HEX);
    DEBUG_SERIAL.print(F("  - Pulse range: "));
    DEBUG_SERIAL.print(minPulseUs_);
    DEBUG_SERIAL.print(F("-"));
    DEBUG_SERIAL.print(maxPulseUs_);
    DEBUG_SERIAL.println(F("µs"));
#endif
}

void ServoController::enable() {
#ifdef PIN_SERVO_OE
    digitalWrite(PIN_SERVO_OE, LOW);
#endif
    enabled_ = true;

#ifdef DEBUG_SERVO
    DEBUG_SERIAL.println(F("[ServoController] Outputs enabled"));
#endif
}

void ServoController::disable() {
#ifdef PIN_SERVO_OE
    digitalWrite(PIN_SERVO_OE, HIGH);
#endif
    enabled_ = false;

#ifdef DEBUG_SERVO
    DEBUG_SERIAL.println(F("[ServoController] Outputs disabled"));
#endif
}

bool ServoController::isInitialized() {
    return initialized_;
}

bool ServoController::isEnabled() {
    return enabled_;
}

void ServoController::setPositionUs(uint8_t channel, uint16_t pulseWidthUs) {
    if (channel >= 16) return;
    if (!initialized_) return;

    beginBusAccess();

    if (pulseWidthUs < 100) pulseWidthUs = 100;
    if (pulseWidthUs > 3000) pulseWidthUs = 3000;

    uint16_t pwmValue = pulseToPWM(pulseWidthUs);

    pca9685_.setChannelPWM(channel, pwmValue);

    updateI2CHealth();

    channelPulseUs_[channel] = pulseWidthUs;

#ifdef DEBUG_SERVO
    DEBUG_SERIAL.print(F("[Servo "));
    DEBUG_SERIAL.print(channel);
    DEBUG_SERIAL.print(F("] "));
    DEBUG_SERIAL.print(pulseWidthUs);
    DEBUG_SERIAL.print(F("µs (PWM="));
    DEBUG_SERIAL.print(pwmValue);
    DEBUG_SERIAL.println(F(")"));
#endif
}

void ServoController::setPositionDeg(uint8_t channel, float degrees) {
    uint16_t pulseUs = angleToPulse(degrees);

    setPositionUs(channel, pulseUs);
}

void ServoController::setMultiplePositionsUs(uint8_t startChannel, uint8_t numChannels,
                                              const uint16_t *pulseWidthsUs) {
    if (!initialized_) return;
    if (startChannel >= 16) return;
    if (startChannel + numChannels > 16) {
        numChannels = 16 - startChannel;
    }

    beginBusAccess();

    uint16_t pwmValues[16];
    for (uint8_t i = 0; i < numChannels; i++) {
        uint16_t pulseUs = pulseWidthsUs[i];
        if (pulseUs < 100) pulseUs = 100;
        if (pulseUs > 3000) pulseUs = 3000;

        pwmValues[i] = pulseToPWM(pulseUs);
        channelPulseUs_[startChannel + i] = pulseUs;
    }

    pca9685_.setChannelsPWM(startChannel, numChannels, pwmValues);
    updateI2CHealth();
}

void ServoController::setChannelOff(uint8_t channel) {
    if (channel >= 16) return;
    if (!initialized_) return;

    beginBusAccess();
    pca9685_.setChannelOff(channel);
    updateI2CHealth();
    channelPulseUs_[channel] = 0;
}

void ServoController::setAllOff() {
    if (!initialized_) return;

    for (uint8_t i = 0; i < 16; i++) {
        beginBusAccess();
        pca9685_.setChannelOff(i);
        updateI2CHealth();
        channelPulseUs_[i] = 0;
    }
}

void ServoController::setPulseWidthRange(uint16_t minUs, uint16_t maxUs) {
    minPulseUs_ = minUs;
    maxPulseUs_ = maxUs;
}

void ServoController::setAngleRange(float minDeg, float maxDeg) {
    minAngleDeg_ = minDeg;
    maxAngleDeg_ = maxDeg;
}

uint16_t ServoController::getPositionUs(uint8_t channel) {
    if (channel >= 16) return 0;
    return channelPulseUs_[channel];
}

uint16_t ServoController::readChannelPWM(uint8_t channel) {
    if (channel >= 16) return 0;
    if (!initialized_) return 0;
    beginBusAccess();
    uint16_t value = pca9685_.getChannelPWM(channel);
    updateI2CHealth();
    return value;
}

byte ServoController::getLastI2CError() {
    return pca9685_.getLastI2CError();
}

bool ServoController::hasI2CError() {
    return i2cError_;
}

void ServoController::clearI2CError() {
    i2cError_ = false;
}

void ServoController::beginBusAccess() {
    Wire.setClock(SERVO_I2C_CLOCK_HZ);
}

void ServoController::updateI2CHealth() {
    i2cError_ = (pca9685_.getLastI2CError() != 0);
}

uint16_t ServoController::pulseToPWM(uint16_t pulseWidthUs) {
    uint32_t pwm = ((uint32_t)pulseWidthUs * 4096UL + 10000UL) / 20000UL;

    if (pwm > 4095) pwm = 4095;

    return (uint16_t)pwm;
}

uint16_t ServoController::angleToPulse(float degrees) {
    if (degrees < minAngleDeg_) degrees = minAngleDeg_;
    if (degrees > maxAngleDeg_) degrees = maxAngleDeg_;

    float angleRange = maxAngleDeg_ - minAngleDeg_;
    if (angleRange < 0.001f) angleRange = 0.001f;

    float ratio = (degrees - minAngleDeg_) / angleRange;
    float pulseUs = minPulseUs_ + ratio * (maxPulseUs_ - minPulseUs_);

    return (uint16_t)pulseUs;
}
