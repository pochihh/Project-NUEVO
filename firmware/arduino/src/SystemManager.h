#ifndef SYSTEMMANAGER_H
#define SYSTEMMANAGER_H

#include <Arduino.h>
#include <stdint.h>
#include "messages/TLV_Payloads.h"

class SystemManager {
public:
    static void init();
    static SystemState getState();
    static bool triggerBootCompleted();
    static bool triggerStartCommand();
    static bool triggerStopCommand();
    static bool triggerResetCommand();
    static bool triggerEstopCommand();
    static void triggerSafetyFault(uint8_t triggerFlags);
    static bool canEnableDriveActuator();
    static bool canRunDriveActuator();
    static bool canEnableServoActuator();
    static bool shouldTripHeartbeatFault();
    static bool shouldTripBatteryFault();
    static bool shouldWarnNoBattery();
    static uint8_t getBatteryFaultFlags();

private:
    static bool requestTransition(SystemState newState);
    static void forceState(SystemState s);
    static void resetRunningPowerMonitor();
    static volatile SystemState state_;
    static bool batteryFaultArmed_;
};
#endif
