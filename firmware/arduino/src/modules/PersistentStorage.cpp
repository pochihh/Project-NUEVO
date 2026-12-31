#include "PersistentStorage.h"
#include <EEPROM.h>
#include <math.h>

namespace {
void setIdentityMatrix(float matrix[9]) {
    for (uint8_t i = 0; i < 9; i++) {
        matrix[i] = 0.0f;
    }
    matrix[0] = 1.0f;
    matrix[4] = 1.0f;
    matrix[8] = 1.0f;
}
}

bool PersistentStorage::valid_ = false;

void PersistentStorage::init() {
    uint32_t magic = 0;
    uint8_t version = 0;
    EEPROM.get(PS_BASE_ADDR + PS_OFF_MAGIC, magic);
    EEPROM.get(PS_BASE_ADDR + PS_OFF_VERSION, version);

    if (magic == PS_MAGIC && version == PS_VERSION) {
        valid_ = true;
        return;
    }

    writeHeader();

    float zero = 0.0f;
    float identity[9];
    setIdentityMatrix(identity);
    EEPROM.put(PS_BASE_ADDR + PS_OFF_MAG_VALID, (uint8_t)0);
    EEPROM.put(PS_BASE_ADDR + PS_OFF_MAG_X, zero);
    EEPROM.put(PS_BASE_ADDR + PS_OFF_MAG_Y, zero);
    EEPROM.put(PS_BASE_ADDR + PS_OFF_MAG_Z, zero);
    EEPROM.put(PS_BASE_ADDR + PS_OFF_MAG_MATRIX, identity);

    valid_ = true;
}

void PersistentStorage::reset() {
    uint32_t invalid = 0xFFFFFFFFUL;
    EEPROM.put(PS_BASE_ADDR + PS_OFF_MAGIC, invalid);

    for (int i = 1; i < PS_LAYOUT_SIZE; i++) {
        EEPROM.update(PS_BASE_ADDR + i, 0x00);
    }

    valid_ = false;
    init();
}

uint8_t PersistentStorage::getVersion() {
    if (!valid_) return 0;
    uint8_t v = 0;
    EEPROM.get(PS_BASE_ADDR + PS_OFF_VERSION, v);
    return v;
}

bool PersistentStorage::getMagCalibration(float& ox, float& oy, float& oz, float matrix[9]) {
    if (!valid_) return false;
    uint8_t valid = 0;
    EEPROM.get(PS_BASE_ADDR + PS_OFF_MAG_VALID, valid);
    if (valid != 1) return false;
    EEPROM.get(PS_BASE_ADDR + PS_OFF_MAG_X, ox);
    EEPROM.get(PS_BASE_ADDR + PS_OFF_MAG_Y, oy);
    EEPROM.get(PS_BASE_ADDR + PS_OFF_MAG_Z, oz);
    for (uint8_t i = 0; i < 9; i++) {
        EEPROM.get(PS_BASE_ADDR + PS_OFF_MAG_MATRIX + (int)(i * sizeof(float)), matrix[i]);
        if (!isfinite(matrix[i])) {
            return false;
        }
    }
    return true;
}

void PersistentStorage::setMagCalibration(float ox, float oy, float oz, const float matrix[9]) {
    if (!valid_) return;
    EEPROM.put(PS_BASE_ADDR + PS_OFF_MAG_X, ox);
    EEPROM.put(PS_BASE_ADDR + PS_OFF_MAG_Y, oy);
    EEPROM.put(PS_BASE_ADDR + PS_OFF_MAG_Z, oz);
    for (uint8_t i = 0; i < 9; i++) {
        EEPROM.put(PS_BASE_ADDR + PS_OFF_MAG_MATRIX + (int)(i * sizeof(float)), matrix[i]);
    }
    EEPROM.put(PS_BASE_ADDR + PS_OFF_MAG_VALID, (uint8_t)1);
}

void PersistentStorage::clearMagCalibration() {
    if (!valid_) return;
    EEPROM.put(PS_BASE_ADDR + PS_OFF_MAG_VALID, (uint8_t)0);
}

bool PersistentStorage::hasMagCalibration() {
    if (!valid_) return false;
    uint8_t v = 0;
    EEPROM.get(PS_BASE_ADDR + PS_OFF_MAG_VALID, v);
    return (v == 1);
}

void PersistentStorage::writeHeader() {
    uint32_t magic   = PS_MAGIC;
    uint8_t  version = PS_VERSION;
    EEPROM.put(PS_BASE_ADDR + PS_OFF_MAGIC,   magic);
    EEPROM.put(PS_BASE_ADDR + PS_OFF_VERSION, version);
}
