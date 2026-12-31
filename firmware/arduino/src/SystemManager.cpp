#include "SystemManager.h"
#include "modules/LoopMonitor.h"
#include "modules/MessageCenter.h"
#include "modules/SensorManager.h"
#include "modules/UserIO.h"
#include <avr/interrupt.h>

namespace {
void queueUserIoState(SystemState state)
{
    switch (state) {
        case SYS_STATE_INIT:
            UserIO::setPixelStateInit();
            break;
        case SYS_STATE_IDLE:
            UserIO::setPixelStateIdle();
            break;
        case SYS_STATE_RUNNING:
            UserIO::setPixelStateRunning();
            break;
        case SYS_STATE_ERROR:
            UserIO::setPixelStateError();
            break;
        case SYS_STATE_ESTOP:
            UserIO::setPixelStateEstop();
            break;
        default:
            break;
    }
}
}

volatile SystemState SystemManager::state_ = SYS_STATE_INIT;
bool SystemManager::batteryFaultArmed_ = false;

void SystemManager::init() {
    state_ = SYS_STATE_INIT;
    batteryFaultArmed_ = false;
}

SystemState SystemManager::getState() {
    return state_;
}

bool SystemManager::triggerBootCompleted() {
    resetRunningPowerMonitor();
    if (!requestTransition(SYS_STATE_IDLE)) {
        return false;
    }
    MessageCenter::scheduleSysInfoBroadcast();
    queueUserIoState(SYS_STATE_IDLE);
    return true;
}

bool SystemManager::triggerStartCommand() {
    if (!requestTransition(SYS_STATE_RUNNING)) {
        return false;
    }

    batteryFaultArmed_ = SensorManager::isBatteryPresent();
    queueUserIoState(SYS_STATE_RUNNING);
    return true;
}

bool SystemManager::triggerStopCommand() {
    if (!requestTransition(SYS_STATE_IDLE)) {
        return false;
    }

    resetRunningPowerMonitor();
    MessageCenter::disableAllActuators();
    MessageCenter::cancelDeferredActions();
    queueUserIoState(SYS_STATE_IDLE);
    return true;
}

bool SystemManager::triggerResetCommand() {
    if (!requestTransition(SYS_STATE_IDLE)) {
        return false;
    }

    resetRunningPowerMonitor();
    MessageCenter::disableAllActuators();
    MessageCenter::cancelDeferredActions();
    MessageCenter::clearFaultLatch();
    LoopMonitor::clearFaults();
    queueUserIoState(SYS_STATE_IDLE);
    return true;
}

bool SystemManager::triggerEstopCommand() {
    resetRunningPowerMonitor();
    MessageCenter::disableAllActuators();
    MessageCenter::cancelDeferredActions();
    if (!requestTransition(SYS_STATE_ESTOP)) {
        return false;
    }
    queueUserIoState(SYS_STATE_ESTOP);
    return true;
}

void SystemManager::triggerSafetyFault(uint8_t triggerFlags) {
    resetRunningPowerMonitor();
    MessageCenter::disableAllActuators();
    MessageCenter::latchFaultFlags(triggerFlags);
    queueUserIoState(SYS_STATE_ERROR);
    forceState(SYS_STATE_ERROR);
}

bool SystemManager::canEnableDriveActuator() {
    return canRunDriveActuator();
}

bool SystemManager::canRunDriveActuator() {
    return SensorManager::isBatteryPresent() &&
           (getState() == SYS_STATE_RUNNING);
}

bool SystemManager::canEnableServoActuator() {
    SystemState st = getState();
    return (st == SYS_STATE_IDLE || st == SYS_STATE_RUNNING);
}

bool SystemManager::shouldTripHeartbeatFault() {
    return (getState() == SYS_STATE_RUNNING);
}

bool SystemManager::shouldTripBatteryFault() {
    if (getState() != SYS_STATE_RUNNING) {
        return false;
    }

    const bool batteryPresent = SensorManager::isBatteryPresent();
    const bool batteryCritical = SensorManager::isBatteryCritical();
    const bool batteryOvervoltage = SensorManager::isBatteryOvervoltage();

    if (batteryPresent) {
        batteryFaultArmed_ = true;
    }

    if (!batteryFaultArmed_) {
        return false;
    }

    return (!batteryPresent) || batteryCritical || batteryOvervoltage;
}

bool SystemManager::shouldWarnNoBattery() {
    if (SensorManager::isBatteryPresent()) {
        return false;
    }
    return !(getState() == SYS_STATE_RUNNING && batteryFaultArmed_);
}

uint8_t SystemManager::getBatteryFaultFlags() {
    uint8_t flags = 0;
    if (!SensorManager::isBatteryPresent() || SensorManager::isBatteryCritical()) {
        flags |= ERR_UNDERVOLTAGE;
    }
    if (SensorManager::isBatteryOvervoltage()) {
        flags |= ERR_OVERVOLTAGE;
    }
    return flags;
}

bool SystemManager::requestTransition(SystemState newState) {
    uint8_t savedSREG = SREG;
    cli();

    SystemState cur = state_;
    bool ok = false;

    switch (newState) {
        case SYS_STATE_IDLE:

            ok = (cur == SYS_STATE_INIT   ||
                  cur == SYS_STATE_RUNNING ||
                  cur == SYS_STATE_ERROR   ||
                  cur == SYS_STATE_ESTOP);
            break;

        case SYS_STATE_RUNNING:

            ok = (cur == SYS_STATE_IDLE);
            break;

        case SYS_STATE_ESTOP:

            ok = true;
            break;

        case SYS_STATE_ERROR:

            ok = (cur != SYS_STATE_INIT && cur != SYS_STATE_ESTOP);
            break;

        default:
            break;
    }

    if (ok) state_ = newState;
    SREG = savedSREG;
    return ok;
}

void SystemManager::forceState(SystemState s) {
    state_ = s;
}

void SystemManager::resetRunningPowerMonitor() {
    batteryFaultArmed_ = false;
}
