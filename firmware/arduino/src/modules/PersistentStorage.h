#ifndef PERSISTENTSTORAGE_H
#define PERSISTENTSTORAGE_H

#include <Arduino.h>
#include <stdint.h>

#define PS_MAGIC            0xDEAD2026UL
#define PS_VERSION          3
#define PS_BASE_ADDR        0

#define PS_OFF_MAGIC        0
#define PS_OFF_VERSION      4
#define PS_OFF_MAG_VALID    5

#define PS_OFF_MAG_X        8
#define PS_OFF_MAG_Y        12
#define PS_OFF_MAG_Z        16
#define PS_OFF_MAG_MATRIX   20

#define PS_LAYOUT_SIZE      56

class PersistentStorage {
public:
    static void init();
    static void reset();
    static bool isValid() { return valid_; }

    static uint8_t getVersion();
    static bool getMagCalibration(float& ox, float& oy, float& oz, float matrix[9]);
    static void setMagCalibration(float ox, float oy, float oz, const float matrix[9]);
    static void clearMagCalibration();
    static bool hasMagCalibration();

private:
    static bool valid_;

    static void writeHeader();
};
#endif
