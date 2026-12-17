#ifndef ROBOT_KINEMATICS_H
#define ROBOT_KINEMATICS_H

#include <stdint.h>

class RobotKinematics {
public:
    static bool setParameters(float wheelDiameterMm, float wheelBaseMm, float initialThetaDeg,
                              uint8_t leftMotorId, bool leftMotorDirInverted,
                              uint8_t rightMotorId, bool rightMotorDirInverted,
                              int32_t leftTicks, int32_t rightTicks);
    static void reset(int32_t leftTicks, int32_t rightTicks);
    static void reseed(int32_t leftTicks, int32_t rightTicks);
    static void update(int32_t leftTicks, int32_t rightTicks,
                       float leftVelTps, float rightVelTps);
    static uint8_t getLeftMotorId() { return leftMotorId_; }

    static uint8_t getRightMotorId() { return rightMotorId_; }

    static float getWheelDiameterMm() { return wheelDiameterMm_; }

    static float getWheelBaseMm() { return wheelBaseMm_; }

    static float getInitialThetaDeg() { return initialThetaRad_ * 180.0f / 3.14159265358979323846f; }

    static bool isLeftMotorDirInverted() { return leftMotorDirInverted_; }

    static bool isRightMotorDirInverted() { return rightMotorDirInverted_; }

    static float getX()      { return x_; }

    static float getY()      { return y_; }

    static float getTheta()  { return theta_; }

    static float getVx()     { return vx_; }

    static float getVy()     { return vy_; }

    static float getVTheta() { return vTheta_; }

private:
    static void refreshDerivedParameters();
    static float   x_;
    static float   y_;
    static float   theta_;
    static float   vx_;
    static float   vy_;
    static float   vTheta_;
    static float   wheelDiameterMm_;
    static float   wheelBaseMm_;
    static float   initialThetaRad_;
    static uint8_t leftMotorId_;
    static uint8_t rightMotorId_;
    static bool    leftMotorDirInverted_;
    static bool    rightMotorDirInverted_;
    static float   leftMmPerTick_;
    static float   rightMmPerTick_;
    static float   invWheelBase_;
    static int32_t prevLeftTicks_;
    static int32_t prevRightTicks_;
};
#endif
