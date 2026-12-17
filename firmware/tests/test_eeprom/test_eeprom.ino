#include <EEPROM.h>
#include "src/modules/PersistentStorage.h"

const float testMatrix[9] = {1.1f, 0.02f, 0.03f, 0.02f, 0.9f, 0.04f, 0.03f, 0.04f, 1.0f};

void verify() {
    float x, y, z, matrix[9];
    if (!PersistentStorage::getMagCalibration(x, y, z, matrix)) {
        Serial.println(F("No valid calibration"));
        return;
    }
    const bool match = x == -12.34f && y == 45.67f && z == -8.90f &&
                       memcmp(matrix, testMatrix, sizeof(matrix)) == 0;
    Serial.println(match ? F("PASS calibration round trip") : F("Stored calibration differs from test values"));
}

void setup() {
    Serial.begin(115200);
    PersistentStorage::init();
    Serial.println(F("w overwrites calibration, v verifies, d dumps, r resets storage"));
    verify();
}

void loop() {
    switch (Serial.read()) {
    case 'w':
    case 'W':
        PersistentStorage::setMagCalibration(-12.34f, 45.67f, -8.90f, testMatrix);
        verify();
        break;
    case 'v':
    case 'V':
        verify();
        break;
    case 'r':
    case 'R':
        PersistentStorage::reset();
        Serial.println(PersistentStorage::hasMagCalibration() ? F("FAIL reset") : F("PASS reset"));
        break;
    case 'd':
    case 'D':
        for (int i = 0; i < PS_LAYOUT_SIZE; ++i) {
            Serial.print(EEPROM.read(PS_BASE_ADDR + i), HEX);
            Serial.print(' ');
        }
        Serial.println();
        break;
    }
}
