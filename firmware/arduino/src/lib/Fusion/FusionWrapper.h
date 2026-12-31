#pragma once

#include "Fusion.h"

class FusionWrapper {
public:

    FusionWrapper(float sample_rate_hz = 100.0f, float gyroscope_recovery_dps = 0.0f);

    void reset();

    void update(float gyro_x, float gyro_y, float gyro_z,
                float accel_x, float accel_y, float accel_z,
                float mag_x, float mag_y, float mag_z,
                float delta_time_s);

    void updateNoMag(float gyro_x, float gyro_y, float gyro_z,
                     float accel_x, float accel_y, float accel_z,
                     float delta_time_s);

    void getEulerAngles(float& roll, float& pitch, float& yaw) const;

    void getQuaternion(float& w, float& x, float& y, float& z) const;

    void getEarthAcceleration(float& x, float& y, float& z) const;

    void getLinearAcceleration(float& x, float& y, float& z) const;

    void setSettings(float gain = 0.5f,
                     float accel_rejection_deg = 10.0f,
                     float mag_rejection_deg = 10.0f,
                     float recovery_period_s = 5.0f);

private:
    FusionBias bias_;
    FusionAhrs ahrs_;
    float sample_rate_hz_;
    float gyroscope_recovery_dps_;
};
