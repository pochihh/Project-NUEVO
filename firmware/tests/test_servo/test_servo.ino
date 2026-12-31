#include "src/config.h"
#include "src/pins.h"
#include "src/drivers/ServoController.h"
#include <Wire.h>

char commandBuffer[64];
uint8_t bufferIndex = 0;

uint32_t lastStatusTime = 0;
const uint32_t STATUS_PERIOD_MS = 5000;

bool sweepActive = false;
uint8_t sweepChannel = 0;
bool sweepAllChannels = false;
uint32_t sweepLastUpdate = 0;
const uint32_t SWEEP_STEP_MS = 20;
float sweepAngle = 90.0f;
float sweepDirection = 1.0f;
const float SWEEP_STEP = 2.0f;

void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 2000) {
        ;
    }

    Serial.println();
    Serial.println(F("========================================"));
    Serial.println(F("  Servo Controller Test - Phase 4"));
    Serial.println(F("  PCA9685 16-Channel PWM"));
    Serial.println(F("========================================"));
    Serial.println();

    Serial.println(F("[Setup] Initializing servo controller..."));
    ServoController::init();

    ServoController::setPulseWidthRange(500, 2500);
    ServoController::setAngleRange(0.0f, 180.0f);

    Serial.println(F("  - PCA9685 initialized"));
    Serial.println(F("  - I2C Address: 0x40 (default)"));
    Serial.println(F("  - PWM Frequency: 50Hz (servo standard)"));
    Serial.println(F("  - Pulse Range: 500-2500µs"));
    Serial.println(F("  - Angle Range: 0-180°"));
    Serial.println();

    Serial.println(F("[Setup] Initialization complete!"));
    Serial.println(F("[Setup] Note: Servo outputs are DISABLED by default"));
    Serial.println(F("[Setup] Use 'e' command to enable outputs"));
    Serial.println();
    Serial.println(F("Type 'help' for command list"));
    Serial.println();
}

void loop() {
    processSerialCommands();

    if (sweepActive) {
        updateSweep();
    }

    if (millis() - lastStatusTime >= STATUS_PERIOD_MS) {
        lastStatusTime = millis();
        printStatus();
    }
}

void processSerialCommands() {
    while (Serial.available() > 0) {
        char c = Serial.read();

        if (c == '\n' || c == '\r') {
            if (bufferIndex > 0) {
                commandBuffer[bufferIndex] = '\0';
                executeCommand(commandBuffer);
                bufferIndex = 0;
            }
        }

        else if (bufferIndex < sizeof(commandBuffer) - 1) {
            commandBuffer[bufferIndex++] = c;
        }

        else {
            Serial.println(F("ERROR: Command too long"));
            bufferIndex = 0;
        }
    }
}

void executeCommand(const char* cmd) {
    if (cmd[0] == '\0') return;

    if (strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
        printHelp();
        return;
    }

    if (strcmp(cmd, "e") == 0) {
        Serial.println(F(">>> Enable servo outputs"));
        ServoController::enable();
        return;
    }

    if (strcmp(cmd, "d") == 0) {
        Serial.println(F(">>> Disable servo outputs"));
        ServoController::disable();
        sweepActive = false;
        return;
    }

    if (strcmp(cmd, "V") == 0 || strcmp(cmd, "v") == 0) {
        printHardwareDiagnostic();
        return;
    }

    if (strcmp(cmd, "W") == 0) {
        Serial.println(F(">>> Sweep ALL channels (press any key to stop)"));
        sweepActive = true;
        sweepAllChannels = true;
        sweepAngle = 90.0f;
        sweepDirection = 1.0f;
        return;
    }

    if (strlen(cmd) == 1) {
        char c = cmd[0];
        uint8_t channel = 255;

        if (c >= '0' && c <= '9') {
            channel = c - '0';
        } else if (c >= 'A' && c <= 'F') {
            channel = 10 + (c - 'A');
        } else if (c >= 'a' && c <= 'f') {
            channel = 10 + (c - 'a');
        }

        if (channel < 16) {
            Serial.print(F(">>> Center channel "));
            Serial.println(channel);
            ServoController::setPositionDeg(channel, 90.0f);
            return;
        }
    }

    char cmdChar = cmd[0];
    uint8_t channel = 255;
    int32_t value = 0;

    int parsed = sscanf(cmd + 1, "%hhu,%ld", &channel, &value);

    if (channel >= 16) {
        Serial.print(F("ERROR: Invalid channel "));
        Serial.println(channel);
        return;
    }

    switch (cmdChar) {
        case 's':
            if (parsed >= 2) {
                Serial.print(F(">>> Set channel "));
                Serial.print(channel);
                Serial.print(F(" to "));
                Serial.print(value);
                Serial.println(F("µs"));
                ServoController::setPositionUs(channel, (uint16_t)value);
                sweepActive = false;
            } else {
                Serial.println(F("ERROR: Format: s<ch>,<us>"));
            }
            break;

        case 'a':
            if (parsed >= 2) {
                Serial.print(F(">>> Set channel "));
                Serial.print(channel);
                Serial.print(F(" to "));
                Serial.print(value);
                Serial.println(F("°"));
                ServoController::setPositionDeg(channel, (float)value);
                sweepActive = false;
            } else {
                Serial.println(F("ERROR: Format: a<ch>,<deg>"));
            }
            break;

        case 'c':
            if (parsed >= 1) {
                Serial.print(F(">>> Center channel "));
                Serial.println(channel);
                ServoController::setPositionDeg(channel, 90.0f);
                sweepActive = false;
            } else {
                Serial.println(F("ERROR: Format: c<ch>"));
            }
            break;

        case 'w':
            if (parsed >= 1) {
                Serial.print(F(">>> Sweep channel "));
                Serial.print(channel);
                Serial.println(F(" (press any key to stop)"));
                sweepActive = true;
                sweepChannel = channel;
                sweepAllChannels = false;
                sweepAngle = 90.0f;
                sweepDirection = 1.0f;
            } else {
                Serial.println(F("ERROR: Format: w<ch>"));
            }
            break;

        default:
            Serial.print(F("ERROR: Unknown command '"));
            Serial.print(cmdChar);
            Serial.println(F("'"));
            break;
    }
}

void updateSweep() {
    if (millis() - sweepLastUpdate < SWEEP_STEP_MS) {
        return;
    }
    sweepLastUpdate = millis();

    sweepAngle += sweepDirection * SWEEP_STEP;

    if (sweepAngle >= 180.0f) {
        sweepAngle = 180.0f;
        sweepDirection = -1.0f;
    } else if (sweepAngle <= 0.0f) {
        sweepAngle = 0.0f;
        sweepDirection = 1.0f;
    }

    if (sweepAllChannels) {
        for (uint8_t ch = 0; ch < 16; ch++) {
            ServoController::setPositionDeg(ch, sweepAngle);
        }
    } else {
        ServoController::setPositionDeg(sweepChannel, sweepAngle);
    }

    if (Serial.available() > 0) {
        Serial.read();
        Serial.println(F(">>> Sweep stopped"));
        sweepActive = false;
    }
}

void printHardwareDiagnostic() {
    Serial.println(F("----------------------------------------"));
    Serial.println(F("Hardware Diagnostic (reads back from PCA9685 over I2C):"));

    byte err = ServoController::getLastI2CError();
    Serial.print(F("  Last I2C error: "));
    Serial.print(err);
    switch (err) {
        case 0: Serial.println(F(" (OK — no error)")); break;
        case 1: Serial.println(F(" (ERR — data too long for TX buffer)")); break;
        case 2: Serial.println(F(" (ERR — NACK on address — device not found!)")); break;
        case 3: Serial.println(F(" (ERR — NACK on data)")); break;
        default: Serial.println(F(" (ERR — unknown)")); break;
    }

    Serial.println(F("  Channel readback (stored µs => expected ticks => actual hw ticks):"));
    for (uint8_t ch = 0; ch < 4; ch++) {
        uint16_t storedUs  = ServoController::getPositionUs(ch);
        uint16_t expected  = ((uint32_t)storedUs * 4096UL + 10000UL) / 20000UL;
        uint16_t hwTicks   = ServoController::readChannelPWM(ch);
        byte     rdErr     = ServoController::getLastI2CError();

        Serial.print(F("    Ch"));
        Serial.print(ch);
        Serial.print(F(": "));
        Serial.print(storedUs);
        Serial.print(F("µs => "));
        Serial.print(expected);
        Serial.print(F(" ticks expected, "));
        Serial.print(hwTicks);
        Serial.print(F(" actual"));
        if (rdErr != 0) {
            Serial.print(F("  [I2C ERR="));
            Serial.print(rdErr);
            Serial.print(F("]"));
        } else if (hwTicks == expected || hwTicks == expected + 1 || hwTicks == expected - 1) {
            Serial.print(F("  [MATCH]"));
        } else if (storedUs == 0 && hwTicks == 0) {
            Serial.print(F("  [OFF]"));
        } else {
            Serial.print(F("  [MISMATCH!]"));
        }
        Serial.println();
    }

    Serial.println(F(""));
    Serial.println(F("  If I2C ERR=2: PCA9685 not found — check wiring/address"));
    Serial.println(F("  If all MISMATCH: writes reaching chip but not stored (clock issue?)"));
    Serial.println(F("  If MATCH but no servo movement: check OE pin (bridge to GND if floating)"));
    Serial.println(F("  If MATCH and OE ok: check servo power and signal wire continuity"));
    Serial.println(F("----------------------------------------"));
}

void printStatus() {
    Serial.println(F("----------------------------------------"));
    Serial.println(F("Servo Controller Status:"));
    Serial.print(F("  Outputs: "));
    Serial.println(ServoController::isEnabled() ? F("ENABLED") : F("DISABLED"));
    Serial.println();
    Serial.println(F("Channel Positions (µs):"));

    for (uint8_t ch = 0; ch < 16; ch++) {
        uint16_t pulseUs = ServoController::getPositionUs(ch);

        Serial.print(F("  Ch"));
        if (ch < 10) Serial.print(F(" "));
        Serial.print(ch);
        Serial.print(F(": "));

        if (pulseUs == 0) {
            Serial.println(F("OFF"));
        } else {
            Serial.print(pulseUs);
            Serial.println(F("µs"));
        }
    }

    Serial.println(F("----------------------------------------"));
}

void printHelp() {
    Serial.println();
    Serial.println(F("========================================"));
    Serial.println(F("  Servo Controller Test Commands"));
    Serial.println(F("========================================"));
    Serial.println(F("Control:"));
    Serial.println(F("  e              - Enable servo outputs"));
    Serial.println(F("  d              - Disable servo outputs"));
    Serial.println(F("  s<ch>,<us>     - Set pulse width (µs)"));
    Serial.println(F("  a<ch>,<deg>    - Set angle (degrees)"));
    Serial.println(F("  c<ch>          - Center servo (90° / 1500µs)"));
    Serial.println(F("  w<ch>          - Sweep single channel"));
    Serial.println(F("  W              - Sweep all channels"));
    Serial.println();
    Serial.println(F("Quick Commands:"));
    Serial.println(F("  0-9, A-F       - Center channel 0-15"));
    Serial.println();
    Serial.println(F("Info:"));
    Serial.println(F("  ?              - Print status (auto every 5s)"));
    Serial.println(F("  V              - Hardware verify (readback PCA9685 registers + I2C errors)"));
    Serial.println(F("  help           - Show this help"));
    Serial.println();
    Serial.println(F("Examples:"));
    Serial.println(F("  e              - Enable outputs"));
    Serial.println(F("  c0             - Center servo on channel 0"));
    Serial.println(F("  a0,0           - Move channel 0 to 0°"));
    Serial.println(F("  a0,180         - Move channel 0 to 180°"));
    Serial.println(F("  s0,1000        - Set channel 0 to 1000µs"));
    Serial.println(F("  s0,2000        - Set channel 0 to 2000µs"));
    Serial.println(F("  w0             - Sweep channel 0"));
    Serial.println(F("  W              - Sweep all channels"));
    Serial.println(F("  0              - Quick center channel 0"));
    Serial.println(F("  5              - Quick center channel 5"));
    Serial.println(F("  A              - Quick center channel 10"));
    Serial.println(F("  F              - Quick center channel 15"));
    Serial.println(F("========================================"));
    Serial.println();
}
