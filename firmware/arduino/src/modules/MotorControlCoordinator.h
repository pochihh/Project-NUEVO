#ifndef MOTOR_CONTROL_COORDINATOR_H
#define MOTOR_CONTROL_COORDINATOR_H

#include <Arduino.h>
#include <stdint.h>

class DCMotor;

class MotorControlCoordinator {
public:
    static void init();

    struct Faults {
        uint32_t missed, late, reused, crossed;
        bool any() const { return missed || late || reused || crossed; }
    };

    struct Snapshot {
        uint32_t round, requested, computed, applied;
        uint8_t slot, computeSeq, appliedSeq;
        bool busy;
        Faults faults;
    };

    static Snapshot snapshot();
    static Faults changesSince(Faults &previous, const Faults &current);
    static bool hasPendingRound();
    static uint16_t servicePidIsrSlice(DCMotor *motors, uint8_t motorCount, bool running);
    static void resetForNonRunningTask();
    static bool beginCompute(uint32_t &requestedRound, uint8_t &slotSnapshot);
    static void finishCompute(uint32_t requestedRound);

private:
    static constexpr uint8_t kMaxMotorSlots = 4U;

    static volatile uint32_t roundCount_;
    static volatile uint32_t requestedRound_;
    static volatile uint32_t computedRound_;
    static volatile uint32_t appliedRound_;
    static volatile uint8_t currentSlot_;
    static volatile uint8_t isrSlot_;
    static volatile uint32_t roundStartUs_;
    static volatile uint8_t computeSeq_;
    static volatile uint8_t appliedSeq_;
    static volatile uint32_t missedRoundCount_;
    static volatile uint32_t lateComputeCount_;
    static volatile uint32_t reusedOutputCount_;
    static volatile uint32_t crossRoundComputeCount_;
    static volatile uint32_t requestedSeqBySlot_[kMaxMotorSlots];
    static volatile uint32_t preparedSeqBySlot_[kMaxMotorSlots];
    static volatile uint8_t pendingMask_;
    static volatile bool computeBusy_;
    static volatile uint8_t computeSlot_;
    static volatile uint32_t computeRequestSeq_;

    static void clearPendingState();
};
#endif
