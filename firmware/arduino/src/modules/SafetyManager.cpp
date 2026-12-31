#include "SafetyManager.h"
#include "MessageCenter.h"
#include "SensorManager.h"
#include "../SystemManager.h"

void SafetyManager::check() {
    SystemState state = SystemManager::getState();

    if (state == SYS_STATE_ERROR ||
        state == SYS_STATE_ESTOP ||
        state == SYS_STATE_INIT) {
        return;
    }

    bool heartbeatFault = SystemManager::shouldTripHeartbeatFault() &&
                          !MessageCenter::isHeartbeatValid();

    bool batteryFault = SystemManager::shouldTripBatteryFault();

    if (!heartbeatFault && !batteryFault) return;

    uint8_t triggerFlags = 0;
    if (heartbeatFault)                      triggerFlags |= ERR_LIVENESS_LOST;
    triggerFlags |= SystemManager::getBatteryFaultFlags();

    SystemManager::triggerSafetyFault(triggerFlags);
}
