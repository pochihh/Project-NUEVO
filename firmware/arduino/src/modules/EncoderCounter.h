#ifndef ENCODERCOUNTER_H
#define ENCODERCOUNTER_H

#include <Arduino.h>
#include <stdint.h>

class IEncoderCounter {
public:
    virtual ~IEncoderCounter() {}

    virtual void init(uint8_t pinA, uint8_t pinB, bool invertDir = false) = 0;
    virtual int32_t getCount() const = 0;
    virtual void snapshot(int32_t &count, uint32_t &lastEdgeUs) const = 0;
    virtual void resetCount() = 0;
    virtual void setCount(int32_t count) = 0;
    virtual void onInterruptA() = 0;
    virtual void onInterruptB() = 0;
    virtual uint32_t getLastEdgeUs() const = 0;
    virtual uint8_t getResolutionMultiplier() const = 0;
};

class EncoderCounter2x : public IEncoderCounter {
public:
    EncoderCounter2x();
    void init(uint8_t pinA, uint8_t pinB, bool invertDir = false) override;
    int32_t getCount() const override;
    void snapshot(int32_t &count, uint32_t &lastEdgeUs) const override;
    void resetCount() override;
    void setCount(int32_t count) override;
    void onInterruptA() override;
    void onInterruptB() override;
    uint32_t getLastEdgeUs() const override;
    uint8_t getResolutionMultiplier() const override;

private:
    volatile int32_t count_;
    volatile uint32_t lastEdgeUs_;
    bool invertDir_;
    uint8_t pinA_;
    uint8_t pinB_;
    volatile uint8_t *pinAInReg_;
    volatile uint8_t *pinBInReg_;
    uint8_t pinAMask_;
    uint8_t pinBMask_;
};

class EncoderCounter4x : public IEncoderCounter {
public:
    EncoderCounter4x();
    void init(uint8_t pinA, uint8_t pinB, bool invertDir = false) override;
    int32_t getCount() const override;
    void snapshot(int32_t &count, uint32_t &lastEdgeUs) const override;
    void resetCount() override;
    void setCount(int32_t count) override;
    void onInterruptA() override;
    void onInterruptB() override;
    uint32_t getLastEdgeUs() const override;
    uint8_t getResolutionMultiplier() const override;

private:
    volatile int32_t count_;
    volatile uint32_t lastEdgeUs_;
    volatile uint8_t prevState_;
    bool invertDir_;
    uint8_t pinA_;
    uint8_t pinB_;
    volatile uint8_t *pinAInReg_;
    volatile uint8_t *pinBInReg_;
    uint8_t pinAMask_;
    uint8_t pinBMask_;

    void processEdge();
};
#endif
