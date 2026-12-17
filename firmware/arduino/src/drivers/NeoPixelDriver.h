#ifndef NEOPIXELDRIVER_H
#define NEOPIXELDRIVER_H

#include <Arduino.h>
#include <stdint.h>

class Adafruit_NeoPixel;

const uint32_t COLOR_OFF       = 0x000000;
const uint32_t COLOR_RED        = 0xFF0000;
const uint32_t COLOR_GREEN      = 0x00FF00;
const uint32_t COLOR_BLUE       = 0x0000FF;
const uint32_t COLOR_YELLOW     = 0xFFFF00;
const uint32_t COLOR_CYAN       = 0x00FFFF;
const uint32_t COLOR_MAGENTA    = 0xFF00FF;
const uint32_t COLOR_WHITE      = 0xFFFFFF;
const uint32_t COLOR_ORANGE     = 0xFF8000;
const uint32_t COLOR_PURPLE     = 0x8000FF;

const uint32_t STATUS_OK        = COLOR_GREEN;
const uint32_t STATUS_WARNING   = COLOR_YELLOW;
const uint32_t STATUS_ERROR     = COLOR_RED;
const uint32_t STATUS_IDLE      = COLOR_BLUE;
const uint32_t STATUS_BUSY      = COLOR_CYAN;

class NeoPixelDriver {
public:
    NeoPixelDriver();
    ~NeoPixelDriver();
    void init(uint8_t pin, uint16_t numPixels, uint8_t brightness = 128);
    void setPixel(uint16_t index, uint8_t r, uint8_t g, uint8_t b);
    void setPixel(uint16_t index, uint32_t color);
    void setAll(uint8_t r, uint8_t g, uint8_t b);
    void setAll(uint32_t color);
    void clear();
    void show();
    void setBrightness(uint8_t brightness);
    uint8_t getBrightness() const;
    uint16_t getNumPixels() const;
    uint32_t getPixelColor(uint16_t index) const;
    static uint32_t colorHSV(uint16_t hue, uint8_t sat, uint8_t val);
    static uint32_t color(uint8_t r, uint8_t g, uint8_t b);
    static uint32_t dimColor(uint32_t color, uint8_t factor);

private:
    Adafruit_NeoPixel* strip_;
    bool initialized_;
};
#endif
