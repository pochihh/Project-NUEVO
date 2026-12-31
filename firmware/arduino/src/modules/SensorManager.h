#ifndef SENSORMANAGER_H
#define SENSORMANAGER_H

#include <Arduino.h>
#include <stdint.h>
#include "../config.h"
#include "../drivers/IMUDriver.h"
#include "../lib/Fusion/FusionWrapper.h"
#include "../messages/TLV_Payloads.h"
#include "PersistentStorage.h"

struct MagCalData {
    MagCalState state;
    uint16_t    sampleCount;
    float       minX, maxX;
    float       minY, maxY;
    float       minZ, maxZ;
    float       offsetX, offsetY, offsetZ;
    bool        savedToEeprom;
};

class SensorManager {
public:
    static void init();
    static void tick();
    static void getQuaternion(float& w, float& x, float& y, float& z);
    static void getEarthAcceleration(float& x, float& y, float& z);
    static bool isIMUAvailable() { return imuInitialized_; }

    static bool isMagCalibrated() { return magCal_.state == MAG_CAL_STATE_SAVED; }

    static int16_t getRawAccX();
    static int16_t getRawAccY();
    static int16_t getRawAccZ();
    static int16_t getRawGyrX();
    static int16_t getRawGyrY();
    static int16_t getRawGyrZ();
    static int16_t getRawMagX();
    static int16_t getRawMagY();
    static int16_t getRawMagZ();
    static int16_t getRawTempDeciC();
    static uint16_t getImuTimingAvgUs() { return imuTimingAvgUs_; }
    static uint16_t getImuTimingPeakUs() { return imuTimingPeakUs_; }
    static uint16_t getImuTimingMaxUs() { return imuTimingMaxUs_; }
    static void clearTimingPeaks();
    static float getBatteryVoltage();
    static float get5VRailVoltage();
    static float getServoVoltage();
    static bool  isServoRailPresent() { return servoVoltage_ >= VSERVO_MIN_PRESENT_V; }

    static bool  isBatteryPresent() { return batteryVoltage_ >= VBAT_MIN_PRESENT_V; }

    static bool  isBatteryLow(float threshold = VBAT_LOW_THRESHOLD);
    static bool  isBatteryCritical();
    static bool  isBatteryOvervoltage();
    static void startMagCalibration();
    static void cancelMagCalibration();
    static bool saveMagCalibration();
    static void applyMagCalibration(float ox, float oy, float oz, const float matrix[9]);
    static void clearMagCalibration();
    static const MagCalData& getMagCalData() { return magCal_; }

    static uint32_t getUpdateCount()    { return updateCount_; }
    static uint32_t getLastUpdateTime() { return lastUpdateTime_; }

private:
    static IMUDriver    imu_;
    static FusionWrapper fusion_;
    static bool imuInitialized_;
    static uint32_t lastFusionMicros_;
    static bool     imuSamplePending_;
    static uint16_t imuTimingAvgUs_;
    static uint16_t imuTimingPeakUs_;
    static uint16_t imuTimingMaxUs_;

    static float batteryVoltage_;
    static float rail5VVoltage_;
    static float servoVoltage_;

    static MagCalData magCal_;
    static bool       magCalBackupValid_;
    static float      magCalBackupOffset_[3];
    static float      magCalBackupMatrix_[9];

    static bool     initialized_;
    static uint32_t updateCount_;
    static uint32_t lastUpdateTime_;

    static void updateImu();
    static void initMagCalFromStorage();
    static void restoreMagCalibrationBackup();
    static void updateVoltages();
    static void updateMagCalSampling();
    static uint16_t readADCAverage(uint8_t pin, uint8_t numSamples = 4);
    static float    adcToVoltage(uint16_t adcValue, float dividerRatio);
};
#endif
