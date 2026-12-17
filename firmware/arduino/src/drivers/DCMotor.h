#ifndef DCMOTOR_H
#define DCMOTOR_H

#include <Arduino.h>
#include <stdint.h>
#include "../config.h"
#include "../modules/EncoderCounter.h"
#include "../messages/TLV_Payloads.h"

class DCMotor {
public:
    DCMotor();
    void init(uint8_t motorId, IEncoderCounter *encoder, bool invertDir = false);
    void setPins(uint8_t pinEN, uint8_t pinIN1, uint8_t pinIN2);
    void setLimitPin(uint8_t pinLimit, uint8_t activeState);
    void setCurrentPin(uint8_t pinCT, float maPerVolt);
    void enable(DCMotorMode mode);
    void disable();
    bool isEnabled() const;

    DCMotorMode getMode() const { return mode_; }

    void setTargetPosition(int32_t position);
    void setTargetVelocity(float velocity);
    void setPositionVelocityLimit(int32_t maxVelocityTicksPerSec);
    void setPositionPID(float kp, float ki, float kd);
    void setVelocityPID(float kp, float ki, float kd);
    void setDirectPWM(int16_t pwm);
    void resetPosition(int32_t position = 0);
    void home(int8_t direction, int32_t homeVelocityTicksPerSec);
    float getPosKp() const { return positionGains_.kp; }
    float getPosKi() const { return positionGains_.ki; }
    float getPosKd() const { return positionGains_.kd; }
    float getVelKp() const { return velocityGains_.kp; }
    float getVelKi() const { return velocityGains_.ki; }
    float getVelKd() const { return velocityGains_.kd; }

    void update();
    void service();
    void latchFeedbackISR();
    void publishStagedOutputISR();
    void refreshFeedback();
    int32_t getPosition() const;
    float getVelocity() const;
    int32_t getTargetPosition() const { return targetPosition_; }

    float getTargetVelocity() const { return targetVelocity_; }

    int16_t getPWMOutput() const { return pwmOutput_; }

    int16_t getCurrent() const { return currentMa_; }

    uint8_t getMotorId() const { return motorId_; }

    bool isEncoderFailed() const { return encoderFailed_; }
    bool hasHomeLimit() const { return hasLimit_; }
    bool isHomeLimitTriggered() const { return isLimitTriggered(); }

    bool consumeEncoderResetEvent();

private:
    uint8_t motorId_;
    uint8_t pinEN_;
    uint8_t pinIN1_;
    uint8_t pinIN2_;
    uint8_t pinCT_;
    uint8_t pinLimit_;
    uint8_t limitActiveState_;
    bool invertDir_;
    bool hasCurrentSense_;
    bool hasLimit_;

    volatile DCMotorMode mode_;
    int32_t targetPosition_;
    float targetVelocity_;
    int16_t directPwm_;
    int16_t pwmOutput_;
    int16_t currentMa_;
    float maPerVolt_;

    struct Gains { float kp, ki, kd; };
    Gains positionGains_ = {};
    Gains velocityGains_ = {};

    IEncoderCounter *encoder_;

    volatile int32_t targetVelocityQ16_;
    volatile int32_t positionVelLimitQ16_;
    volatile int32_t feedbackVelocityQ16_;
    volatile int32_t latchedPosition_;
    volatile bool    positionLatched_;
    volatile uint16_t pendingDuty_;
    volatile uint8_t  pendingDrive_;
    volatile uint16_t stagedDuty_;
    volatile uint8_t  stagedDrive_;
    int32_t          posKpQ16_;
    int32_t          posKiDtQ16_;
    int32_t          posKdDivDtQ16_;
    int32_t          velKpQ16_;
    int32_t          velKiDtQ16_;
    int32_t          velKdDivDtQ16_;
    int32_t          posIAccQ16_;
    int32_t          posPrevErrQ16_;
    int32_t          velIAccQ16_;
    int32_t          velPrevErrQ16_;
    int32_t          prevPosition_;
    uint32_t         prevEdgeUs_;
    bool             feedbackSeeded_;

    volatile uint8_t *in1OutReg_;
    volatile uint8_t *in2OutReg_;
    volatile const uint8_t *limitInReg_;
    uint8_t           in1Mask_;
    uint8_t           in2Mask_;
    uint8_t           limitMask_;

    bool     encoderFailed_;
    int32_t  lastCheckedPos_;
    uint32_t stuckStartMs_;
    bool     stuckTracking_;
    bool     encoderResetEvent_;

    void prepareOutput(int16_t pwm, uint8_t &drive, uint16_t &duty) const;
    void applyOutput(uint8_t drive, uint16_t duty);
    bool isLimitTriggered() const;
};
#endif
