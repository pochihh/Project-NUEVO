#include "src/config.h"
#include "src/pins.h"
#include "src/modules/UserIO.h"

uint32_t lastStatusTime = 0;
const uint32_t STATUS_PERIOD_MS = 2000;

bool btnWasPressed[10] = {false};
uint8_t neoPixelColorIndex = 0;

static void setDemoNeoPixelColor(uint8_t colorIndex) {
    switch (colorIndex) {
        case 0: UserIO::setNeoPixelColor(0, 90, 25); break;
        case 1: UserIO::setNeoPixelColor(0, 120, 140); break;
        case 2: UserIO::setNeoPixelColor(255, 180, 0); break;
        case 3: UserIO::setNeoPixelColor(255, 0, 0); break;
        default: UserIO::setNeoPixelColor(0, 0, 0); break;
    }
}

void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 2000) {
        ;
    }

    Serial.println();
    Serial.println(F("========================================"));
    Serial.println(F("  User I/O Test - Phase 5"));
    Serial.println(F("  Buttons, LEDs, NeoPixel"));
    Serial.println(F("========================================"));
    Serial.println();

    Serial.println(F("[Setup] Initializing User I/O..."));
    UserIO::init();

    UserIO::setNeoAutoAnimate(false);
    Serial.println(F("  - Buttons initialized"));
    Serial.println(F("  - LEDs initialized"));
    Serial.println(F("  - NeoPixel initialized (manual color mode)"));
    Serial.println();

    Serial.println(F("[Setup] Initialization complete!"));
    Serial.println();

    Serial.println(F("[Demo] Testing LED modes..."));

    Serial.println(F("  - RED LED on"));
    UserIO::setLED(LED_RED, LED_ON, 255, 0);
    delay(500);
    UserIO::setLED(LED_RED, LED_OFF, 0, 0);

    Serial.println(F("  - GREEN LED on"));
    UserIO::setLED(LED_GREEN, LED_ON, 255, 0);
    delay(500);
    UserIO::setLED(LED_GREEN, LED_OFF, 0, 0);

    Serial.println(F("  - BLUE LED on"));
    UserIO::setLED(LED_BLUE, LED_ON, 255, 0);
    delay(500);
    UserIO::setLED(LED_BLUE, LED_OFF, 0, 0);

    Serial.println(F("  - ORANGE LED on"));
    UserIO::setLED(LED_ORANGE, LED_ON, 255, 0);
    delay(500);
    UserIO::setLED(LED_ORANGE, LED_OFF, 0, 0);

    Serial.println(F("  - PURPLE LED on"));
    UserIO::setLED(LED_PURPLE, LED_ON, 255, 0);
    delay(500);
    UserIO::setLED(LED_PURPLE, LED_OFF, 0, 0);

    Serial.println(F("  - NeoPixel RED"));
    UserIO::setNeoPixelColor(255, 0, 0);
    delay(500);

    Serial.println(F("  - NeoPixel GREEN"));
    UserIO::setNeoPixelColor(0, 90, 25);
    delay(500);

    Serial.println(F("  - NeoPixel BLUE"));
    UserIO::setNeoPixelColor(0, 0, 255);
    delay(500);

    Serial.println(F("  - NeoPixel YELLOW"));
    UserIO::setNeoPixelColor(255, 180, 0);
    delay(500);

    Serial.println(F("  - NeoPixel OFF"));
    UserIO::setNeoPixelColor(0, 0, 0);

    Serial.println();
    Serial.println(F("[Demo] LED test complete!"));
    Serial.println();
    Serial.println(F("Interactive Test:"));
    Serial.println(F("  - Press BTN1-5: Toggle LED (RED/GREEN/BLUE/ORANGE/PURPLE)"));
    Serial.println(F("  - Press BTN6-9: Cycle NeoPixel status colors"));
    Serial.println(F("  - Press BTN10: Turn all LEDs off"));
    Serial.println();
    Serial.println(F("Type 'h' for command help"));
    Serial.println(F("========================================"));
    Serial.println();
}

void loop() {
    UserIO::readButtons();

    UserIO::update();

    handleButtons();

    if (millis() - lastStatusTime >= STATUS_PERIOD_MS) {
        lastStatusTime = millis();
        printStatus();
    }

    processSerialCommands();
}

void handleButtons() {
    bool btnPressed[10];
    for (uint8_t i = 0; i < 10; i++) {
        btnPressed[i] = UserIO::isButtonPressed(i);
    }

    for (uint8_t i = 0; i < 10; i++) {
        if (btnPressed[i] != btnWasPressed[i]) {
            Serial.print(F("[BTN"));
            Serial.print(i + 1);
            if (i >= 2) {
                Serial.print(F("/LIM"));
                Serial.print(i - 1);
            }
            Serial.print(F("] "));
            Serial.println(btnPressed[i] ? F("PRESSED") : F("released"));
        }
    }

    const LEDId ledMap[] = {LED_RED, LED_GREEN, LED_BLUE, LED_ORANGE, LED_PURPLE};
    const char* ledNames[] = {"RED", "GREEN", "BLUE", "ORANGE", "PURPLE"};
    static bool ledOn[5] = {false};

    for (uint8_t i = 0; i < 5; i++) {
        if (btnPressed[i] && !btnWasPressed[i]) {
            ledOn[i] = !ledOn[i];
            Serial.print(F("[BTN"));
            Serial.print(i + 1);
            Serial.print(F("] Pressed - Toggle "));
            Serial.print(ledNames[i]);
            Serial.println(F(" LED"));
            UserIO::setLED(ledMap[i], ledOn[i] ? LED_ON : LED_OFF, 255, 0);
        }
    }

    for (uint8_t i = 5; i < 9; i++) {
        if (btnPressed[i] && !btnWasPressed[i]) {
            const char* colorNames[] = {"GREEN (OK)", "CYAN (BUSY)", "YELLOW (WARNING)", "RED (ERROR)"};

            neoPixelColorIndex = (neoPixelColorIndex + 1) % 4;

            Serial.print(F("[BTN"));
            Serial.print(i + 1);
            Serial.print(F("] Pressed - NeoPixel: "));
            Serial.println(colorNames[neoPixelColorIndex]);

            setDemoNeoPixelColor(neoPixelColorIndex);
        }
    }

    if (btnPressed[9] && !btnWasPressed[9]) {
        Serial.println(F("[BTN10] Pressed - All LEDs OFF"));
        UserIO::setAllLEDsOff();
        for (uint8_t i = 0; i < 5; i++) {
            ledOn[i] = false;
        }
    }

    for (uint8_t i = 0; i < 10; i++) {
        btnWasPressed[i] = btnPressed[i];
    }
}

void processSerialCommands() {
    if (Serial.available() == 0) return;

    String cmd = Serial.readStringUntil('\n');
    cmd.trim();

    if (cmd.length() == 0) return;

    char cmdChar1 = cmd.charAt(0);
    char cmdChar2 = cmd.length() > 1 ? cmd.charAt(1) : '\0';

    if (cmdChar1 == 'h' || cmdChar1 == 'H' || cmdChar1 == '?') {
        printHelp();
        return;
    }

    if (cmdChar1 == 'r' || cmdChar1 == 'R') {
        handleLEDCommand(LED_RED, "RED", cmdChar2);
    } else if (cmdChar1 == 'g' || cmdChar1 == 'G') {
        handleLEDCommand(LED_GREEN, "GREEN", cmdChar2);
    } else if (cmdChar1 == 'b' || cmdChar1 == 'B') {
        handleLEDCommand(LED_BLUE, "BLUE", cmdChar2);
    } else if (cmdChar1 == 'o' || cmdChar1 == 'O') {
        handleLEDCommand(LED_ORANGE, "ORANGE", cmdChar2);
    } else if (cmdChar1 == 'p' || cmdChar1 == 'P') {
        handleLEDCommand(LED_PURPLE, "PURPLE", cmdChar2);
    }

    else if (cmdChar1 == 'n' || cmdChar1 == 'N') {
        if (cmdChar2 >= '0' && cmdChar2 <= '7') {
            uint8_t color = cmdChar2 - '0';
            handleNeoPixelCommand(color);
        } else {
            Serial.println(F("ERROR: Format n<0-7>"));
        }
    }

    else if (cmdChar1 == 's' || cmdChar1 == 'S') {
        if (cmdChar2 >= '0' && cmdChar2 <= '3') {
            uint8_t statusIdx = cmdChar2 - '0';
            const char* statusNames[] = {"GREEN", "CYAN", "YELLOW", "RED"};
            Serial.print(F(">>> NeoPixel color: "));
            Serial.println(statusNames[statusIdx]);
            setDemoNeoPixelColor(statusIdx);
        } else {
            Serial.println(F("ERROR: Format s<0-3>"));
        }
    } else {
        Serial.print(F("ERROR: Unknown command '"));
        Serial.print(cmdChar1);
        Serial.println(F("'"));
    }
}

void handleLEDCommand(LEDId led, const char* name, char mode) {
    switch (mode) {
        case '0':
            Serial.print(F(">>> "));
            Serial.print(name);
            Serial.println(F(" LED: OFF"));
            UserIO::setLED(led, LED_OFF, 0, 0);
            break;

        case '1':
            Serial.print(F(">>> "));
            Serial.print(name);
            Serial.println(F(" LED: ON"));
            UserIO::setLED(led, LED_ON, 255, 0);
            break;

        case 'b':
        case 'B':
            Serial.print(F(">>> "));
            Serial.print(name);
            Serial.println(F(" LED: BLINK"));
            UserIO::setLED(led, LED_BLINK, 255, 500);
            break;

        case 't':
        case 'T':
            Serial.print(F(">>> "));
            Serial.print(name);
            Serial.println(F(" LED: BREATHE"));
            UserIO::setLED(led, LED_BREATHE, 255, 2000);
            break;

        default:
            Serial.println(F("ERROR: Mode 0=off, 1=on, b=blink, t=breathe"));
            break;
    }
}

void handleNeoPixelCommand(uint8_t color) {
    const char* colorNames[] = {"OFF", "RED", "GREEN", "BLUE", "YELLOW", "CYAN", "MAGENTA", "WHITE"};

    Serial.print(F(">>> NeoPixel: "));
    Serial.println(colorNames[color]);

    switch (color) {
        case 0:
            UserIO::setNeoPixelColor(0, 0, 0);
            break;
        case 1:
            UserIO::setNeoPixelColor(255, 0, 0);
            break;
        case 2:
            UserIO::setNeoPixelColor(0, 255, 0);
            break;
        case 3:
            UserIO::setNeoPixelColor(0, 0, 255);
            break;
        case 4:
            UserIO::setNeoPixelColor(255, 255, 0);
            break;
        case 5:
            UserIO::setNeoPixelColor(0, 255, 255);
            break;
        case 6:
            UserIO::setNeoPixelColor(255, 0, 255);
            break;
        case 7:
            UserIO::setNeoPixelColor(255, 255, 255);
            break;
    }
}

void printStatus() {
    Serial.println(F("----------------------------------------"));
    Serial.println(F("User I/O Status:"));
    Serial.println();

    Serial.println(F("  Buttons / Limit switches:"));
    uint16_t buttonStates = UserIO::getButtonStates();
    uint8_t  limitStates  = UserIO::getLimitStates();
    for (uint8_t i = 0; i < 10; i++) {
        bool pressed = (buttonStates & (1u << i)) != 0;
        Serial.print(F("    BTN"));
        if (i < 9) Serial.print(F(" "));
        Serial.print(i + 1);
        if (i >= 2) {
            Serial.print(F(" / LIM"));
            Serial.print(i - 1);
            bool lim = (limitStates & (1u << (i - 2))) != 0;
            Serial.print(pressed ? F(": PRESSED") : F(": Released"));
            Serial.print(F("  LIM="));
            Serial.println(lim ? F("triggered") : F("clear"));
        } else {
            Serial.println(pressed ? F(": PRESSED") : F(": Released"));
        }
    }

    Serial.println();
    Serial.println(F("  LEDs: Use commands to control"));
    Serial.println(F("    r/g/b/o/p + 0/1/b/t"));
    Serial.println();
    Serial.println(F("  NeoPixel: Showing system status"));
    Serial.println(F("    n<0-7> or s<0-3>"));

    Serial.println(F("----------------------------------------"));
}

void printHelp() {
    Serial.println();
    Serial.println(F("========================================"));
    Serial.println(F("User I/O Test Commands:"));
    Serial.println(F("========================================"));
    Serial.println(F("LED Control (5 LEDs):"));
    Serial.println(F("  r0/r1 - RED LED off/on"));
    Serial.println(F("  g0/g1 - GREEN LED off/on"));
    Serial.println(F("  b0/b1 - BLUE LED off/on"));
    Serial.println(F("  o0/o1 - ORANGE LED off/on"));
    Serial.println(F("  p0/p1 - PURPLE LED off/on"));
    Serial.println();
    Serial.println(F("  rb/gb/bb/ob/pb - Blink LED"));
    Serial.println(F("  rt/gt/bt/ot/pt - Breathe LED"));
    Serial.println();
    Serial.println(F("NeoPixel:"));
    Serial.println(F("  n0 - OFF       n1 - RED"));
    Serial.println(F("  n2 - GREEN     n3 - BLUE"));
    Serial.println(F("  n4 - YELLOW    n5 - CYAN"));
    Serial.println(F("  n6 - MAGENTA   n7 - WHITE"));
    Serial.println();
    Serial.println(F("System Status:"));
    Serial.println(F("  s0 - OK (green)"));
    Serial.println(F("  s1 - BUSY (cyan)"));
    Serial.println(F("  s2 - WARNING (yellow)"));
    Serial.println(F("  s3 - ERROR (red)"));
    Serial.println();
    Serial.println(F("Info:"));
    Serial.println(F("  ?  - Print all button/LED status"));
    Serial.println(F("  h  - Show this help"));
    Serial.println();
    Serial.println(F("Interactive (10 Buttons):"));
    Serial.println(F("  BTN1-5:  Toggle LED (R/G/B/O/P)"));
    Serial.println(F("  BTN6-9:  Cycle NeoPixel colors"));
    Serial.println(F("  BTN10:   All LEDs off"));
    Serial.println(F("========================================"));
    Serial.println();
}
