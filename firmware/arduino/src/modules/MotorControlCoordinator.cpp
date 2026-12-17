#include "MotorControlCoordinator.h"

#include <util/atomic.h>

#include "../config.h"
#include "../drivers/DCMotor.h"

volatile uint32_t MotorControlCoordinator::roundCount_ = 0;
volatile uint32_t MotorControlCoordinator::requestedRound_ = 0;
volatile uint32_t MotorControlCoordinator::computedRound_ = 0;
volatile uint32_t MotorControlCoordinator::appliedRound_ = 0;
volatile uint8_t MotorControlCoordinator::currentSlot_ = 0;
volatile uint8_t MotorControlCoordinator::isrSlot_ = 0;
volatile uint32_t MotorControlCoordinator::roundStartUs_ = 0;
volatile uint8_t MotorControlCoordinator::computeSeq_ = 0;
volatile uint8_t MotorControlCoordinator::appliedSeq_ = 0;
volatile uint32_t MotorControlCoordinator::missedRoundCount_ = 0;
volatile uint32_t MotorControlCoordinator::lateComputeCount_ = 0;
volatile uint32_t MotorControlCoordinator::reusedOutputCount_ = 0;
volatile uint32_t MotorControlCoordinator::crossRoundComputeCount_ = 0;
volatile uint32_t MotorControlCoordinator::requestedSeqBySlot_[MotorControlCoordinator::kMaxMotorSlots] = {};
volatile uint32_t MotorControlCoordinator::preparedSeqBySlot_[MotorControlCoordinator::kMaxMotorSlots] = {};
volatile uint8_t MotorControlCoordinator::pendingMask_ = 0;
volatile bool MotorControlCoordinator::computeBusy_ = false;
volatile uint8_t MotorControlCoordinator::computeSlot_ = 0;
volatile uint32_t MotorControlCoordinator::computeRequestSeq_ = 0;

void MotorControlCoordinator::clearPendingState() {
    pendingMask_ = 0;
    computeBusy_ = false;
    computeSlot_ = 0;
    computeRequestSeq_ = 0;
    isrSlot_ = 0;
    currentSlot_ = 0;
    for (uint8_t i = 0; i < kMaxMotorSlots; i++) {
        requestedSeqBySlot_[i] = 0;
        preparedSeqBySlot_[i] = 0;
    }
}

void MotorControlCoordinator::init() {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        roundCount_ = 0;
        requestedRound_ = 0;
        computedRound_ = 0;
        appliedRound_ = 0;
        currentSlot_ = 0;
        isrSlot_ = 0;
        roundStartUs_ = 0;
        computeSeq_ = 0;
        appliedSeq_ = 0;
        missedRoundCount_ = 0;
        lateComputeCount_ = 0;
        reusedOutputCount_ = 0;
        crossRoundComputeCount_ = 0;
        clearPendingState();
    }
}

MotorControlCoordinator::Snapshot MotorControlCoordinator::snapshot() {
    Snapshot result;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        result = {roundCount_, requestedRound_, computedRound_, appliedRound_, currentSlot_,
                computeSeq_, appliedSeq_, computeBusy_,
                {missedRoundCount_, lateComputeCount_, reusedOutputCount_, crossRoundComputeCount_}};
    }
    return result;
}

MotorControlCoordinator::Faults MotorControlCoordinator::changesSince(Faults &previous, const Faults &current) {
    const Faults delta = {current.missed - previous.missed, current.late - previous.late,
                          current.reused - previous.reused, current.crossed - previous.crossed};
    previous = current;
    return delta;
}

bool MotorControlCoordinator::hasPendingRound() {
    bool value;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        value = (pendingMask_ != 0U) || computeBusy_;
    }
    return value;
}

uint16_t MotorControlCoordinator::servicePidIsrSlice(DCMotor *motors,
                                                     uint8_t motorCount,
                                                     bool running) {
    if (motors == nullptr || motorCount == 0U) {
        return 0U;
    }

    static bool wasRunning = false;
    if (!running) {
        if (wasRunning) {
            resetForNonRunningTask();
            wasRunning = false;
            appliedSeq_ = computeSeq_;
        }
        return 0;
    }

    wasRunning = true;
    const uint8_t slot = isrSlot_;
    if (slot == 0U) {
        roundStartUs_ = micros();
        roundCount_++;
    }

    const uint8_t slotBit = (uint8_t)(1U << slot);
    const uint32_t expectedSeq = requestedSeqBySlot_[slot];

    if (expectedSeq != 0U) {
        if (preparedSeqBySlot_[slot] == expectedSeq) {
            motors[slot].publishStagedOutputISR();
            appliedRound_ = expectedSeq;
            appliedSeq_ = (uint8_t)appliedRound_;
        } else {
            reusedOutputCount_++;
        }
    }

    motors[slot].latchFeedbackISR();
    motors[slot].update();

    if (motors[slot].isEnabled()) {
        if ((pendingMask_ & slotBit) != 0U || (computeBusy_ && computeSlot_ == slot)) {
            missedRoundCount_++;
        }
        if (++requestedRound_ == 0) ++requestedRound_;
        requestedSeqBySlot_[slot] = requestedRound_;
        pendingMask_ |= slotBit;
    } else {
        pendingMask_ &= (uint8_t)~slotBit;
        requestedSeqBySlot_[slot] = 0U;
        preparedSeqBySlot_[slot] = 0U;
    }

    uint16_t completedRoundUs = 0U;
    if (slot == motorCount - 1U) {
        uint32_t elapsedUs = micros() - roundStartUs_;
        completedRoundUs = (elapsedUs > 0xFFFFUL) ? 0xFFFFU : (uint16_t)elapsedUs;
    }

    isrSlot_ = slot + 1U == motorCount ? 0 : slot + 1U;
    currentSlot_ = isrSlot_;
    return completedRoundUs;
}

void MotorControlCoordinator::resetForNonRunningTask() {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        clearPendingState();
        requestedRound_ = roundCount_;
        computedRound_ = roundCount_;
        appliedRound_ = roundCount_;
    }
}

bool MotorControlCoordinator::beginCompute(uint32_t &requestedRound, uint8_t &slotSnapshot) {
    bool shouldRun = false;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        if (pendingMask_ != 0U && !computeBusy_) {
            uint8_t oldestSlot = 0xFFU;
            uint32_t oldestSeq = 0xFFFFFFFFUL;
            for (uint8_t i = 0; i < kMaxMotorSlots; i++) {
                const uint8_t slotBit = (uint8_t)(1U << i);
                if ((pendingMask_ & slotBit) == 0U) {
                    continue;
                }
                const uint32_t seq = requestedSeqBySlot_[i];
                if (seq && (oldestSlot == 0xFFU || (int32_t)(seq - oldestSeq) < 0)) {
                    oldestSeq = seq;
                    oldestSlot = i;
                }
            }

            if (oldestSlot != 0xFFU) {
                requestedRound = oldestSeq;
                slotSnapshot = oldestSlot;
                computeSlot_ = oldestSlot;
                computeRequestSeq_ = oldestSeq;
                currentSlot_ = oldestSlot;
                shouldRun = true;
            }
        }

        if (shouldRun) {
            computeBusy_ = true;
            if (requestedRound_ - requestedRound >= NUM_DC_MOTORS) ++lateComputeCount_;
        }
    }
    return shouldRun;
}

void MotorControlCoordinator::finishCompute(uint32_t requestedRound) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        const uint8_t slot = computeSlot_;
        const uint8_t slotBit = (uint8_t)(1U << slot);

        if (computeRequestSeq_ != requestedRound) {
            computeBusy_ = false;
            computeSlot_ = 0U;
            computeRequestSeq_ = 0U;
            return;
        }

        if (requestedSeqBySlot_[slot] != requestedRound) {
            crossRoundComputeCount_++;
        } else {
            preparedSeqBySlot_[slot] = requestedRound;
            pendingMask_ &= (uint8_t)~slotBit;
            computedRound_ = requestedRound;
            computeSeq_ = (uint8_t)computedRound_;
        }

        computeBusy_ = false;
        computeSlot_ = 0U;
        computeRequestSeq_ = 0U;
    }
}
