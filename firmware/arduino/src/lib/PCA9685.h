#ifndef PCA9685_H
#define PCA9685_H

#if defined(ARDUINO) && ARDUINO >= 100
#include <Arduino.h>
#else
#include <WProgram.h>
#endif

#ifndef PCA9685_ENABLE_SOFTWARE_I2C
#include <Wire.h>
#if BUFFER_LENGTH
#define PCA9685_I2C_BUFFER_LENGTH   BUFFER_LENGTH
#elif I2C_BUFFER_LENGTH
#define PCA9685_I2C_BUFFER_LENGTH   I2C_BUFFER_LENGTH
#else
#warning "i2c buffer length not defined - using default value of 32, which may not be correct for your microcontroller. Check Wire.h (or similar) for your hardware and manually define BUFFER_LENGTH or I2C_BUFFER_LENGTH to remove this warning."
#define PCA9685_I2C_BUFFER_LENGTH   32
#endif
#else
#include <avr/io.h>
#define PCA9685_USE_SOFTWARE_I2C
#endif

#define PCA9685_I2C_DEF_ALLCALL_PROXYADR    (byte)0xE0
#define PCA9685_I2C_DEF_SUB1_PROXYADR       (byte)0xE2
#define PCA9685_I2C_DEF_SUB2_PROXYADR       (byte)0xE4
#define PCA9685_I2C_DEF_SUB3_PROXYADR       (byte)0xE8

enum PCA9685_OutputDriverMode {
    PCA9685_OutputDriverMode_OpenDrain,
    PCA9685_OutputDriverMode_TotemPole,

    PCA9685_OutputDriverMode_Count,
    PCA9685_OutputDriverMode_Undefined = -1
};

enum PCA9685_OutputEnabledMode {
    PCA9685_OutputEnabledMode_Normal,
    PCA9685_OutputEnabledMode_Inverted,

    PCA9685_OutputEnabledMode_Count,
    PCA9685_OutputEnabledMode_Undefined = -1
};

enum PCA9685_OutputDisabledMode {
    PCA9685_OutputDisabledMode_Low,
    PCA9685_OutputDisabledMode_High,
    PCA9685_OutputDisabledMode_Floating,

    PCA9685_OutputDisabledMode_Count,
    PCA9685_OutputDisabledMode_Undefined = -1
};

enum PCA9685_ChannelUpdateMode {
    PCA9685_ChannelUpdateMode_AfterStop,
    PCA9685_ChannelUpdateMode_AfterAck,

    PCA9685_ChannelUpdateMode_Count,
    PCA9685_ChannelUpdateMode_Undefined = -1
};

enum PCA9685_PhaseBalancer {
    PCA9685_PhaseBalancer_None,
    PCA9685_PhaseBalancer_Linear,

    PCA9685_PhaseBalancer_Count,
    PCA9685_PhaseBalancer_Undefined = -1
};

class PCA9685 {
public:
#ifndef PCA9685_USE_SOFTWARE_I2C

    PCA9685(byte i2cAddress = B000000, TwoWire& i2cWire = Wire, uint32_t i2cSpeed = 400000);

    PCA9685(TwoWire& i2cWire, uint32_t i2cSpeed = 400000, byte i2cAddress = B000000);

#else

    PCA9685(byte i2cAddress = B000000);

#endif

    void resetDevices();

    void init(PCA9685_OutputDriverMode driverMode = PCA9685_OutputDriverMode_TotemPole,
              PCA9685_OutputEnabledMode enabledMode = PCA9685_OutputEnabledMode_Normal,
              PCA9685_OutputDisabledMode disabledMode = PCA9685_OutputDisabledMode_Low,
              PCA9685_ChannelUpdateMode updateMode = PCA9685_ChannelUpdateMode_AfterStop,
              PCA9685_PhaseBalancer phaseBalancer = PCA9685_PhaseBalancer_None);

    void init(PCA9685_PhaseBalancer phaseBalancer,
              PCA9685_OutputDriverMode driverMode = PCA9685_OutputDriverMode_TotemPole,
              PCA9685_OutputEnabledMode enabledMode = PCA9685_OutputEnabledMode_Normal,
              PCA9685_OutputDisabledMode disabledMode = PCA9685_OutputDisabledMode_Low,
              PCA9685_ChannelUpdateMode updateMode = PCA9685_ChannelUpdateMode_AfterStop);

    void initAsProxyAddresser();

    byte getI2CAddress();
    uint32_t getI2CSpeed();
    PCA9685_OutputDriverMode getOutputDriverMode();
    PCA9685_OutputEnabledMode getOutputEnabledMode();
    PCA9685_OutputDisabledMode getOutputDisabledMode();
    PCA9685_ChannelUpdateMode getChannelUpdateMode();
    PCA9685_PhaseBalancer getPhaseBalancer();

    void setPWMFrequency(float pwmFrequency = 200);

    void setPWMFreqServo();

    void setChannelOn(int channel);
    void setChannelOff(int channel);

    void setChannelPWM(int channel, uint16_t pwmAmount);
    void setChannelsPWM(int begChannel, int numChannels, const uint16_t *pwmAmounts);

    void setAllChannelsPWM(uint16_t pwmAmount);

    uint16_t getChannelPWM(int channel);

    void enableAllCallAddress(byte i2cAddressAllCall = PCA9685_I2C_DEF_ALLCALL_PROXYADR);
    void enableSub1Address(byte i2cAddressSub1 = PCA9685_I2C_DEF_SUB1_PROXYADR);
    void enableSub2Address(byte i2cAddressSub2 = PCA9685_I2C_DEF_SUB2_PROXYADR);
    void enableSub3Address(byte i2cAddressSub3 = PCA9685_I2C_DEF_SUB3_PROXYADR);
    void disableAllCallAddress();
    void disableSub1Address();
    void disableSub2Address();
    void disableSub3Address();

    void enableExtClockLine();

    byte getLastI2CError();

#ifdef PCA9685_ENABLE_DEBUG_OUTPUT
    int getWireInterfaceNumber();
    void printModuleInfo();
    void checkForErrors();
#endif

protected:
    byte _i2cAddress;
#ifndef PCA9685_USE_SOFTWARE_I2C
    TwoWire* _i2cWire;
    uint32_t _i2cSpeed;
#endif
    PCA9685_OutputDriverMode _driverMode;
    PCA9685_OutputEnabledMode _enabledMode;
    PCA9685_OutputDisabledMode _disabledMode;
    PCA9685_ChannelUpdateMode _updateMode;
    PCA9685_PhaseBalancer _phaseBalancer;
    bool _isProxyAddresser;
    byte _lastI2CError;

    byte getMode2Value();
    void getPhaseCycle(int channel, uint16_t pwmAmount, uint16_t *phaseBegin, uint16_t *phaseEnd);

    void writeChannelBegin(int channel);
    void writeChannelPWM(uint16_t phaseBegin, uint16_t phaseEnd);
    void writeChannelEnd();

    void writeRegister(byte regAddress, byte value);
    byte readRegister(byte regAddress);

#ifdef PCA9685_USE_SOFTWARE_I2C
    uint8_t _readBytes;
#endif
    void i2cWire_begin();
    void i2cWire_beginTransmission(uint8_t);
    uint8_t i2cWire_endTransmission(void);
    uint8_t i2cWire_requestFrom(uint8_t, uint8_t);
    size_t i2cWire_write(uint8_t);
    uint8_t i2cWire_read(void);
};

class PCA9685_ServoEval {
public:

    PCA9685_ServoEval(uint16_t minPWMAmount = 102, uint16_t maxPWMAmount = 512);

    PCA9685_ServoEval(uint16_t minPWMAmount, uint16_t midPWMAmount, uint16_t maxPWMAmount);

    ~PCA9685_ServoEval();

    uint16_t pwmForAngle(float angle);

    uint16_t pwmForSpeed(float speed);

private:
    float *_coeff;
    bool _isCSpline;
};

#endif
