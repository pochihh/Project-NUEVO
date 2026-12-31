#include "EncoderCounter.h"
#include <util/atomic.h>

EncoderCounter2x::EncoderCounter2x()
    : count_(0)
    , lastEdgeUs_(0)
    , invertDir_(false)
    , pinA_(0)
    , pinB_(0)
    , pinAInReg_(nullptr)
    , pinBInReg_(nullptr)
    , pinAMask_(0)
    , pinBMask_(0)
{
}

void EncoderCounter2x::init(uint8_t pinA, uint8_t pinB, bool invertDir) {
    pinA_ = pinA;
    pinB_ = pinB;
    invertDir_ = invertDir;

    pinMode(pinA_, INPUT_PULLUP);
    pinMode(pinB_, INPUT_PULLUP);

    pinAInReg_ = portInputRegister(digitalPinToPort(pinA_));
    pinBInReg_ = portInputRegister(digitalPinToPort(pinB_));
    pinAMask_ = digitalPinToBitMask(pinA_);
    pinBMask_ = digitalPinToBitMask(pinB_);

    count_ = 0;
    lastEdgeUs_ = 0;
}

int32_t EncoderCounter2x::getCount() const {
    int32_t value;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        value = count_;
    }
    return value;
}

void EncoderCounter2x::snapshot(int32_t &count, uint32_t &lastEdgeUs) const {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        count = count_;
        lastEdgeUs = lastEdgeUs_;
    }
}

void EncoderCounter2x::resetCount() {
    setCount(0);
}

void EncoderCounter2x::setCount(int32_t count) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        count_ = count;
    }
}

void EncoderCounter2x::onInterruptA() {
    uint8_t a = (pinAInReg_ && ((*pinAInReg_ & pinAMask_) != 0U)) ? 1U : 0U;
    uint8_t b = (pinBInReg_ && ((*pinBInReg_ & pinBMask_) != 0U)) ? 1U : 0U;

    bool forward = (a ^ b);

    count_ += invertDir_ ? (forward ? -1 : 1) : (forward ? 1 : -1);
    lastEdgeUs_ = micros();
}

void EncoderCounter2x::onInterruptB() {
}

uint32_t EncoderCounter2x::getLastEdgeUs() const {
    uint32_t value;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        value = lastEdgeUs_;
    }
    return value;
}

uint8_t EncoderCounter2x::getResolutionMultiplier() const {
    return 2;
}

EncoderCounter4x::EncoderCounter4x()
    : count_(0)
    , lastEdgeUs_(0)
    , prevState_(0)
    , invertDir_(false)
    , pinA_(0)
    , pinB_(0)
    , pinAInReg_(nullptr)
    , pinBInReg_(nullptr)
    , pinAMask_(0)
    , pinBMask_(0)
{
}

void EncoderCounter4x::init(uint8_t pinA, uint8_t pinB, bool invertDir) {
    pinA_ = pinA;
    pinB_ = pinB;
    invertDir_ = invertDir;

    pinMode(pinA_, INPUT_PULLUP);
    pinMode(pinB_, INPUT_PULLUP);

    pinAInReg_ = portInputRegister(digitalPinToPort(pinA_));
    pinBInReg_ = portInputRegister(digitalPinToPort(pinB_));
    pinAMask_ = digitalPinToBitMask(pinA_);
    pinBMask_ = digitalPinToBitMask(pinB_);

    uint8_t a = (pinAInReg_ && ((*pinAInReg_ & pinAMask_) != 0U)) ? 1U : 0U;
    uint8_t b = (pinBInReg_ && ((*pinBInReg_ & pinBMask_) != 0U)) ? 1U : 0U;
    prevState_ = (a << 1) | b;

    count_ = 0;
    lastEdgeUs_ = 0;
}

int32_t EncoderCounter4x::getCount() const {
    int32_t value;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        value = count_;
    }
    return value;
}

void EncoderCounter4x::snapshot(int32_t &count, uint32_t &lastEdgeUs) const {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        count = count_;
        lastEdgeUs = lastEdgeUs_;
    }
}

void EncoderCounter4x::resetCount() {
    setCount(0);
}

void EncoderCounter4x::setCount(int32_t count) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        count_ = count;
    }
}

void EncoderCounter4x::onInterruptA() {
    processEdge();
}

void EncoderCounter4x::onInterruptB() {
    processEdge();
}

void EncoderCounter4x::processEdge() {
    uint8_t a = (pinAInReg_ && ((*pinAInReg_ & pinAMask_) != 0U)) ? 1U : 0U;
    uint8_t b = (pinBInReg_ && ((*pinBInReg_ & pinBMask_) != 0U)) ? 1U : 0U;
    uint8_t currState = (a << 1) | b;

    static const int8_t stateTable[16] = {
         0,  1, -1,  0,
        -1,  0,  0,  1,
         1,  0,  0, -1,
         0, -1,  1,  0
    };

    uint8_t index = (prevState_ << 2) | currState;
    int8_t delta = stateTable[index];

    count_ += invertDir_ ? -delta : delta;
    if (delta != 0) {
        lastEdgeUs_ = micros();
    }

    prevState_ = currState;
}

uint32_t EncoderCounter4x::getLastEdgeUs() const {
    uint32_t value;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        value = lastEdgeUs_;
    }
    return value;
}

uint8_t EncoderCounter4x::getResolutionMultiplier() const {
    return 4;
}
