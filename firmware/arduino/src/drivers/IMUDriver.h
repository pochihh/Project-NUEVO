#ifndef IMUDRIVER_H
#define IMUDRIVER_H

#include <Arduino.h>
#include <Wire.h>
#include <stdint.h>
#include "../config.h"

#if IMU_ENABLED
  #include "../lib/SparkFun_9DoF_IMU_Breakout_-_ICM_20948_-_Arduino_Library/src/ICM_20948.h"
#endif

class IMUDriver {
public:
    IMUDriver();
    bool init(uint8_t ad0Val = IMU_AD0_VAL);
    bool isConnected() const { return initialized_; }

    bool dataReady();
    bool update(bool includeMag = true);
    float getAccX() const { return accX_; }
    float getAccY() const { return accY_; }
    float getAccZ() const { return accZ_; }

    float getGyrX() const { return gyrX_; }
    float getGyrY() const { return gyrY_; }
    float getGyrZ() const { return gyrZ_; }

    float getMagX() const { return magX_; }
    float getMagY() const { return magY_; }
    float getMagZ() const { return magZ_; }

    float getTemp() const { return temp_; }

    int16_t getRawAccX() const { return (int16_t)accX_; }
    int16_t getRawAccY() const { return (int16_t)accY_; }
    int16_t getRawAccZ() const { return (int16_t)accZ_; }

    int16_t getRawGyrX() const { return (int16_t)(gyrX_ * 10.0f); }
    int16_t getRawGyrY() const { return (int16_t)(gyrY_ * 10.0f); }
    int16_t getRawGyrZ() const { return (int16_t)(gyrZ_ * 10.0f); }

    int16_t getRawMagX() const { return (int16_t)magX_; }
    int16_t getRawMagY() const { return (int16_t)magY_; }
    int16_t getRawMagZ() const { return (int16_t)magZ_; }

    void setMagCalibration(float ox, float oy, float oz, const float matrix[9]);
    void clearMagCalibration();
    void getMagCalibration(float& ox, float& oy, float& oz, float matrix[9]) const;
    void setMagOffset(float ox, float oy, float oz);
    void getMagOffset(float& ox, float& oy, float& oz) const;

private:
#if IMU_ENABLED
    ICM_20948_I2C imu_;
#endif

    bool initialized_;

    float accX_, accY_, accZ_;
    float gyrX_, gyrY_, gyrZ_;
    float magX_, magY_, magZ_;
    float temp_;

    float magOffX_, magOffY_, magOffZ_;
    float magMatrix_[9];
};
#endif
