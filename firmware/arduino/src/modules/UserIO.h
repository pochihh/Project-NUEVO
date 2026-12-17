#ifndef USERIO_H
#define USERIO_H

#include <Arduino.h>
#include <stdint.h>
#include "../drivers/NeoPixelDriver.h"
#include "../messages/TLV_Payloads.h"
#include "../config.h"

enum LEDId {
    LED_RED = 0,
    LED_GREEN = 1,
    LED_BLUE = 2,
    LED_ORANGE = 3,
    LED_PURPLE = 4,
    LED_COUNT = 5
};

class UserIO {
public:
    static void init();
    static void update();
    static void sampleInputs();
    static void serviceTask();
    static void syncOutputs();
    static void readButtons();
    static bool isButtonPressed(uint8_t buttonId);
    static uint16_t getButtonStates();
    static bool wasButtonPressed(uint8_t buttonId);
    static bool isLimitTriggered(uint8_t limitId);
    static uint8_t getLimitStates();
    static void setLED(LEDId ledId,
                       LEDMode mode,
                       uint8_t brightness = 255,
                       uint16_t periodMs = 1000,
                       uint16_t dutyCycle = 500);
    static void setAllLEDsOff();
    static uint8_t getLEDBrightness(uint8_t ledId);
    static void setPixelStateInit();
    static void setPixelStateIdle();
    static void setPixelStateRunning();
    static void setPixelStateError();
    static void setPixelStateEstop();
    static void setNeoPixelColor(uint32_t color);
    static void setNeoPixelColor(uint8_t r, uint8_t g, uint8_t b);
    static void setNeoPixelBrightness(uint8_t brightness);
    static uint32_t getNeoPixelColor(uint8_t index);
    static void setNeoAutoAnimate(bool enable);

private:
    static NeoPixelDriver neopixel_;

    struct LEDState {
        LEDMode mode;
        uint8_t pin;
        uint8_t brightness;
        uint16_t periodMs;
        uint16_t dutyCycle;
        uint32_t lastToggle;
        bool state;
        uint8_t breathePhase;
    };
    static LEDState leds_[LED_COUNT];

    static volatile uint16_t buttonStates_;
    static volatile uint16_t prevButtonStates_;

    static uint8_t limitStates_;

    static uint8_t              animPhase_;
    static volatile SystemState pixelState_;
    static volatile bool        pixelStateDirty_;
    static bool                 neoAutoAnimate_;
    static uint32_t             neoPixelColors_[(NEOPIXEL_COUNT > 0) ? NEOPIXEL_COUNT : 1];

    static bool initialized_;

    static void updateLEDs();
    static void updateNeoPixelAnimation();
    static void queuePixelState(SystemState state);
    static void setBufferedNeoPixel(uint8_t index, uint8_t r, uint8_t g, uint8_t b);
    static void hsvToRgb(uint8_t h, uint8_t s, uint8_t v,
                         uint8_t& r, uint8_t& g, uint8_t& b);
    static void updateLED(LEDState& led);
};
#endif
