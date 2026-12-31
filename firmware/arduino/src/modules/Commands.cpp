#include "MessageCenter.h"
#include "DebugLog.h"
#include "RobotKinematics.h"
#include "SensorManager.h"
#include "UserIO.h"
#include "../SystemManager.h"
#include "../drivers/DCMotor.h"
#include "../drivers/StepperMotor.h"
#include "../drivers/ServoController.h"
#include "StepperManager.h"
#include <string.h>

extern DCMotor dcMotors[NUM_DC_MOTORS];

namespace {
void getOdomMotorTicks(int32_t &leftTicks, int32_t &rightTicks)
{
    const uint8_t leftMotorId = RobotKinematics::getLeftMotorId();
    const uint8_t rightMotorId = RobotKinematics::getRightMotorId();
    leftTicks = dcMotors[leftMotorId].getPosition();
    rightTicks = dcMotors[rightMotorId].getPosition();
}

void reseedOdometryIfDriveMotor(uint8_t motorId)
{
    const uint8_t leftMotorId = RobotKinematics::getLeftMotorId();
    const uint8_t rightMotorId = RobotKinematics::getRightMotorId();
    if (motorId != leftMotorId && motorId != rightMotorId) {
        return;
    }

    int32_t leftTicks = 0;
    int32_t rightTicks = 0;
    getOdomMotorTicks(leftTicks, rightTicks);
    RobotKinematics::reseed(leftTicks, rightTicks);
}
}

void MessageCenter::routeMessage(uint8_t type, const uint8_t *payload, uint8_t length)
{
    bool wasHeartbeatValid = heartbeatValid_;
    uint32_t previousAgeMs = getTimeSinceHeartbeat();
    uint32_t nowMs = millis();
    lastHeartbeatMs_ = nowMs;
    heartbeatValid_ = true;
    if (!wasHeartbeatValid) {
        DebugLog::printf_P(PSTR("[hb] restored age=%lu ms\n"),
                           (unsigned long)previousAgeMs);
    }

    if (type != SYS_HEARTBEAT)
    {
        lastCmdMs_ = nowMs;
    }

    SystemState state = SystemManager::getState();

    bool allowMotorCmds = (state == SYS_STATE_RUNNING);

    bool allowConfig = (state == SYS_STATE_IDLE);

    bool allowPID = (state == SYS_STATE_IDLE || state == SYS_STATE_RUNNING);
    bool allowQueries = (state != SYS_STATE_INIT);

    switch (type)
    {
    case SYS_HEARTBEAT:
        if (rxHeartbeatsWindow_ != 0xFFFFU) {
            rxHeartbeatsWindow_++;
        }
        if (length == sizeof(PayloadHeartbeat))
            handleHeartbeat((const PayloadHeartbeat *)payload);
        break;

    case SYS_CMD:
        if (length == sizeof(PayloadSysCmd))
            handleSysCmd((const PayloadSysCmd *)payload);
        break;

    case SYS_INFO_REQ:
        if (allowQueries && length == sizeof(PayloadSysInfoReq))
            pendingSysInfoRsp_ = true;
        break;

    case SYS_CONFIG_REQ:
        if (allowQueries && length == sizeof(PayloadSysConfigReq))
            pendingSysConfigRsp_ = true;
        break;

    case SYS_CONFIG_SET:
        if (allowConfig && length == sizeof(PayloadSysConfigSet))
            handleSysConfigSet((const PayloadSysConfigSet *)payload);
        break;

    case SYS_DIAG_REQ:
        if (allowQueries && length == sizeof(PayloadSysDiagReq))
            pendingSysDiagRsp_ = true;
        break;

    case SYS_ODOM_RESET:
        if (allowQueries && length == sizeof(PayloadSysOdomReset))
            handleSysOdomReset((const PayloadSysOdomReset *)payload);
        break;

    case SYS_ODOM_PARAM_REQ:
        if (allowQueries && length == sizeof(PayloadSysOdomParamReq))
            pendingSysOdomParamRsp_ = true;
        break;

    case SYS_ODOM_PARAM_SET:
        if (allowConfig && length == sizeof(PayloadSysOdomParamSet))
            handleSysOdomParamSet((const PayloadSysOdomParamSet *)payload);
        break;

    case DC_ENABLE:
        if (length == sizeof(PayloadDCEnable))
            handleDCEnable((const PayloadDCEnable *)payload);
        break;

    case DC_SET_POSITION:
        if (allowMotorCmds && length == sizeof(PayloadDCSetPosition))
            handleDCSetPosition((const PayloadDCSetPosition *)payload);
        break;

    case DC_SET_VELOCITY:
        if (allowMotorCmds && length == sizeof(PayloadDCSetVelocity))
            handleDCSetVelocity((const PayloadDCSetVelocity *)payload);
        break;

    case DC_SET_PWM:
        if (allowMotorCmds && length == sizeof(PayloadDCSetPWM))
            handleDCSetPWM((const PayloadDCSetPWM *)payload);
        break;

    case DC_RESET_POSITION:
        if (allowQueries && length == sizeof(PayloadDCResetPosition))
            handleDCResetPosition((const PayloadDCResetPosition *)payload);
        break;

    case DC_HOME:
        if (allowMotorCmds && length == sizeof(PayloadDCHome))
            handleDCHome((const PayloadDCHome *)payload);
        break;

    case STEP_ENABLE:
        if (length == sizeof(PayloadStepEnable))
            handleStepEnable((const PayloadStepEnable *)payload);
        break;

    case DC_PID_REQ:
        if (allowQueries && length == sizeof(PayloadDCPidReq))
            handleDCPidReq((const PayloadDCPidReq *)payload);
        break;

    case DC_PID_SET:
        if (allowPID && length == sizeof(PayloadDCPidSet))
            handleDCPidSet((const PayloadDCPidSet *)payload);
        break;

    case STEP_CONFIG_REQ:
        if (allowQueries && length == sizeof(PayloadStepConfigReq))
            handleStepConfigReq((const PayloadStepConfigReq *)payload);
        break;

    case STEP_CONFIG_SET:
        if (allowPID && length == sizeof(PayloadStepConfigSet))
            handleStepConfigSet((const PayloadStepConfigSet *)payload);
        break;

    case STEP_MOVE:
        if (allowMotorCmds && length == sizeof(PayloadStepMove))
            handleStepMove((const PayloadStepMove *)payload);
        break;

    case STEP_HOME:
        if (allowMotorCmds && length == sizeof(PayloadStepHome))
            handleStepHome((const PayloadStepHome *)payload);
        break;

    case SERVO_ENABLE:
        if (length == sizeof(PayloadServoEnable))
            handleServoEnable((const PayloadServoEnable *)payload);
        break;

    case SERVO_SET:
        if (length == sizeof(PayloadServoSetSingle))
        {
            handleServoSet((const PayloadServoSetSingle *)payload);
        }
        else if (length == sizeof(PayloadServoSetBulk))
        {
            handleServoSetBulk((const PayloadServoSetBulk *)payload);
        }
        break;

    case IO_SET_LED:
        if (length == sizeof(PayloadSetLED))
            handleSetLED((const PayloadSetLED *)payload);
        break;

    case IO_SET_NEOPIXEL:
        if (length == sizeof(PayloadSetNeoPixel))
            handleSetNeoPixel((const PayloadSetNeoPixel *)payload);
        break;

    case SENSOR_MAG_CAL_CMD:
        if (allowConfig && length == sizeof(PayloadMagCalCmd))
            handleMagCalCmd((const PayloadMagCalCmd *)payload);
        break;

    default:
#ifdef DEBUG_TLV_PACKETS
        DEBUG_LOG.print(F("[RX] Unknown type: "));
        DEBUG_LOG.println(type);
#endif
        break;
    }
}

void MessageCenter::handleHeartbeat(const PayloadHeartbeat *payload)
{
    (void)payload;
#ifdef DEBUG_TLV_PACKETS
    DEBUG_LOG.print(F("[RX] Heartbeat ts="));
    DEBUG_LOG.println(payload->timestamp);
#endif
}

void MessageCenter::handleSysCmd(const PayloadSysCmd *payload)
{
    switch ((SysCmdType)payload->command)
    {
    case SYS_CMD_START:
        if (SystemManager::triggerStartCommand())
        {
            DebugLog::writeFlashLine(F("[SYS] CMD_START -> RUNNING OK"));
        }
        else
        {
            DebugLog::printf_P(PSTR("[SYS] CMD_START rejected state=%u\n"),
                               (unsigned)SystemManager::getState());
        }
        break;

    case SYS_CMD_STOP:
        if (SystemManager::triggerStopCommand())
        {
            DebugLog::writeFlashLine(F("[SYS] CMD_STOP -> IDLE"));
        }
        else
        {
            DebugLog::printf_P(PSTR("[SYS] CMD_STOP rejected state=%u\n"),
                               (unsigned)SystemManager::getState());
        }
        break;

    case SYS_CMD_RESET:
        if (SystemManager::triggerResetCommand())
        {
            DebugLog::writeFlashLine(F("[SYS] CMD_RESET -> IDLE"));
        }
        else
        {
            DebugLog::printf_P(PSTR("[SYS] CMD_RESET rejected state=%u\n"),
                               (unsigned)SystemManager::getState());
        }
        break;

    case SYS_CMD_ESTOP:
        if (SystemManager::triggerEstopCommand()) {
            DebugLog::writeFlashLine(F("[SYS] CMD_ESTOP -> ESTOP"));
        } else {
            DebugLog::printf_P(PSTR("[SYS] CMD_ESTOP rejected state=%u\n"),
                               (unsigned)SystemManager::getState());
        }
        break;

    default:
        DebugLog::printf_P(PSTR("[SYS] unknown command=%u\n"),
                           (unsigned)payload->command);
        break;
    }
}

void MessageCenter::handleSysConfigSet(const PayloadSysConfigSet *payload)
{
    if (payload->neoPixelCount != 0 && payload->neoPixelCount <= NEOPIXEL_COUNT)
        neoPixelCount_ = payload->neoPixelCount;

    if (payload->heartbeatTimeoutMs != 0)
        heartbeatTimeoutMs_ = payload->heartbeatTimeoutMs;

    if (payload->motorDirChangeMask != 0)
    {
        motorDirMask_ = (motorDirMask_ & ~payload->motorDirChangeMask) |
                        (payload->motorDirMask & payload->motorDirChangeMask);
    }

    pendingSysConfigRsp_ = true;
    pendingSysInfoRsp_ = true;
}

void MessageCenter::handleSysOdomReset(const PayloadSysOdomReset *payload)
{
    (void)payload;
    int32_t leftTicks = 0;
    int32_t rightTicks = 0;
    getOdomMotorTicks(leftTicks, rightTicks);
    RobotKinematics::reset(leftTicks, rightTicks);
}

void MessageCenter::handleSysOdomParamSet(const PayloadSysOdomParamSet *payload)
{
    if (payload->leftMotorId >= NUM_DC_MOTORS || payload->rightMotorId >= NUM_DC_MOTORS ||
        payload->leftMotorId == payload->rightMotorId) {
        return;
    }

    if (RobotKinematics::setParameters(
            payload->wheelDiameterMm,
            payload->wheelBaseMm,
            payload->initialThetaDeg,
            payload->leftMotorId,
            payload->leftMotorDirInverted != 0,
            payload->rightMotorId,
            payload->rightMotorDirInverted != 0,
            dcMotors[payload->leftMotorId].getPosition(),
            dcMotors[payload->rightMotorId].getPosition())) {
        pendingSysOdomParamRsp_ = true;
    }
}

void MessageCenter::handleDCPidReq(const PayloadDCPidReq *payload)
{
    if (payload->motorId >= NUM_DC_MOTORS || payload->loopType > DC_PID_LOOP_VELOCITY) {
        return;
    }
    pendingDCPidRspMask_ |= (uint8_t)(1u << (payload->motorId * 2u + payload->loopType));
}

void MessageCenter::handleDCPidSet(const PayloadDCPidSet *payload)
{
    if (payload->motorId >= NUM_DC_MOTORS || payload->loopType > DC_PID_LOOP_VELOCITY)
        return;

    DCMotor &motor = dcMotors[payload->motorId];

    if (payload->loopType == DC_PID_LOOP_POSITION)
    {
        motor.setPositionPID(payload->kp, payload->ki, payload->kd);
    }
    else if (payload->loopType == DC_PID_LOOP_VELOCITY)
    {
        motor.setVelocityPID(payload->kp, payload->ki, payload->kd);
    }

    pendingDCPidRspMask_ |= (uint8_t)(1u << (payload->motorId * 2u + payload->loopType));
}

void MessageCenter::handleDCEnable(const PayloadDCEnable *payload)
{
    if (payload->motorId >= NUM_DC_MOTORS)
        return;

    DCMotor &motor = dcMotors[payload->motorId];

    if (payload->mode == DC_MODE_DISABLED)
    {
        motor.disable();
        pendingDCStatus_ = true;
    }
    else
    {
        if (!SystemManager::canRunDriveActuator()) {
            DEBUG_LOG.println(F("[DC] Enable rejected: RUNNING state with battery required."));
            return;
        }
        motor.enable((DCMotorMode)payload->mode);
        pendingDCStatus_ = true;
    }
}

void MessageCenter::handleDCSetPosition(const PayloadDCSetPosition *payload)
{
    if (payload->motorId >= NUM_DC_MOTORS)
        return;
    if (!SystemManager::canRunDriveActuator()) return;

    DCMotor &motor = dcMotors[payload->motorId];
    if (!motor.isEnabled()) {
        DEBUG_LOG.println(F("[DC] Set position rejected: motor disabled."));
        return;
    }

    if (motor.getMode() != DC_MODE_POSITION)
        motor.enable(DC_MODE_POSITION);

    motor.setPositionVelocityLimit(payload->maxVelTicks);
    motor.setTargetPosition(payload->targetTicks);
}

void MessageCenter::handleDCSetVelocity(const PayloadDCSetVelocity *payload)
{
    if (payload->motorId >= NUM_DC_MOTORS)
        return;
    if (!SystemManager::canRunDriveActuator()) return;

    DCMotor &motor = dcMotors[payload->motorId];
    if (!motor.isEnabled()) {
        DEBUG_LOG.println(F("[DC] Set velocity rejected: motor disabled."));
        return;
    }
    if (motor.getMode() != DC_MODE_VELOCITY)
        motor.enable(DC_MODE_VELOCITY);

    motor.setTargetVelocity((float)payload->targetTicks);
}

void MessageCenter::handleDCSetPWM(const PayloadDCSetPWM *payload)
{
    if (payload->motorId >= NUM_DC_MOTORS)
        return;
    if (!SystemManager::canRunDriveActuator()) return;

    DCMotor &motor = dcMotors[payload->motorId];
    if (!motor.isEnabled()) {
        DEBUG_LOG.println(F("[DC] Set PWM rejected: motor disabled."));
        return;
    }
    if (motor.getMode() != DC_MODE_PWM)
        motor.enable(DC_MODE_PWM);

    motor.setDirectPWM(payload->pwm);
}

void MessageCenter::handleDCResetPosition(const PayloadDCResetPosition *payload)
{
    if (payload->motorId >= NUM_DC_MOTORS) {
        return;
    }

    DCMotor &motor = dcMotors[payload->motorId];
    motor.resetPosition(0);
    reseedOdometryIfDriveMotor(payload->motorId);
    pendingDCStatus_ = true;
}

void MessageCenter::handleDCHome(const PayloadDCHome *payload)
{
    if (payload->motorId >= NUM_DC_MOTORS) {
        return;
    }
    if (!SystemManager::canRunDriveActuator()) {
        return;
    }

    DCMotor &motor = dcMotors[payload->motorId];
    if (!motor.isEnabled()) {
        DEBUG_LOG.println(F("[DC] Home rejected: motor disabled."));
        return;
    }
    if (!motor.hasHomeLimit()) {
        DEBUG_LOG.println(F("[DC] Home rejected: no configured home limit."));
        return;
    }

    motor.home(payload->direction, payload->homeVelocity);
    pendingDCStatus_ = true;
}

void MessageCenter::handleStepEnable(const PayloadStepEnable *payload)
{
    if (payload->stepperId >= NUM_STEPPERS)
        return;

    StepperMotor *s = StepperManager::getStepper(payload->stepperId);
    if (!s) return;

    if (payload->enable)
    {
        if (!SystemManager::canRunDriveActuator()) return;
        s->enable();
    }
    else
    {
        s->disable();
    }
}

void MessageCenter::handleStepConfigReq(const PayloadStepConfigReq *payload)
{
    if (payload->stepperId >= NUM_STEPPERS) {
        return;
    }
    pendingStepConfigRspMask_ |= (uint8_t)(1u << payload->stepperId);
}

void MessageCenter::handleStepConfigSet(const PayloadStepConfigSet *payload)
{
    if (payload->stepperId >= NUM_STEPPERS)
        return;

    StepperMotor *s = StepperManager::getStepper(payload->stepperId);
    if (!s) return;

    s->setMaxVelocity((uint16_t)payload->maxVelocity);
    s->setAcceleration((uint16_t)payload->acceleration);
    pendingStepConfigRspMask_ |= (uint8_t)(1u << payload->stepperId);
}

void MessageCenter::handleStepMove(const PayloadStepMove *payload)
{
    if (payload->stepperId >= NUM_STEPPERS)
        return;

    StepperMotor *s = StepperManager::getStepper(payload->stepperId);
    if (!s) return;

    if (payload->moveType == STEP_MOVE_ABSOLUTE)
        s->moveToPosition(payload->target);
    else if (payload->moveType == STEP_MOVE_RELATIVE)
        s->moveSteps(payload->target);
}

void MessageCenter::handleStepHome(const PayloadStepHome *payload)
{
    if (payload->stepperId >= NUM_STEPPERS)
        return;

    StepperMotor *s = StepperManager::getStepper(payload->stepperId);
    if (!s) return;

    if (payload->homeVelocity > 0)
        s->setMaxVelocity((uint16_t)payload->homeVelocity);

    s->home(payload->direction);
}

void MessageCenter::handleServoEnable(const PayloadServoEnable *payload)
{
    bool canEnable = SystemManager::canEnableServoActuator();

    if (payload->channel == 0xFF)
    {
        if (payload->enable)
        {
            if (!canEnable) {
                DEBUG_LOG.println(F("[SERVO] Enable rejected: invalid state."));
                return;
            }
            servoEnabledMask_ = 0xFFFF;
            servoHardwareDirty_ = true;
            pendingServoStatus_ = true;
        }
        else
        {
            servoEnabledMask_ = 0;
            servoHardwareDirty_ = true;
            servoOffDirtyMask_ = 0xFFFF;
            pendingServoStatus_ = true;
        }
    }
    else if (payload->channel < NUM_SERVO_CHANNELS)
    {
        uint16_t bit = (uint16_t)(1u << payload->channel);
        if (payload->enable)
        {
            if (!canEnable) {
                DEBUG_LOG.println(F("[SERVO] Enable rejected: invalid state."));
                return;
            }
            servoEnabledMask_ |= bit;
            servoHardwareDirty_ = true;
            pendingServoStatus_ = true;
        }
        else
        {
            servoEnabledMask_ &= (uint16_t)~bit;
            servoHardwareDirty_ = true;
            servoOffDirtyMask_ |= bit;
            servoPulseDirtyMask_ &= (uint16_t)~bit;
            pendingServoStatus_ = true;
        }
    }
}

void MessageCenter::handleServoSet(const PayloadServoSetSingle *payload)
{
    if (payload->channel >= NUM_SERVO_CHANNELS)
        return;

    uint16_t bit = (uint16_t)(1u << payload->channel);
    servoPendingPulseUs_[payload->channel] = payload->pulseUs[0];
    servoPulseDirtyMask_ |= bit;
    pendingServoStatus_ = true;
}

void MessageCenter::handleServoSetBulk(const PayloadServoSetBulk *payload)
{
    if (payload->startChannel >= NUM_SERVO_CHANNELS || payload->count == 0) {
        return;
    }

    uint8_t count = payload->count;
    if ((uint16_t)payload->startChannel + count > NUM_SERVO_CHANNELS) {
        count = (uint8_t)(NUM_SERVO_CHANNELS - payload->startChannel);
    }

    for (uint8_t i = 0; i < count; ++i) {
        uint8_t channel = (uint8_t)(payload->startChannel + i);
        servoPendingPulseUs_[channel] = payload->pulseUs[i];
        servoPulseDirtyMask_ |= (uint16_t)(1u << channel);
    }
    pendingServoStatus_ = true;
}

void MessageCenter::handleSetLED(const PayloadSetLED *payload)
{
    if (payload->ledId >= LED_COUNT)
        return;

    UserIO::setLED((LEDId)payload->ledId,
                   (LEDMode)payload->mode,
                   payload->brightness,
                   payload->periodMs,
                   payload->dutyCycle);
    pendingIOOutputState_ = true;
}

void MessageCenter::handleSetNeoPixel(const PayloadSetNeoPixel *payload)
{
    if (payload->index != 0xFF && payload->index >= neoPixelCount_) return;
    UserIO::setNeoPixelColor(payload->red, payload->green, payload->blue);
    pendingIOOutputState_ = true;
}

void MessageCenter::handleMagCalCmd(const PayloadMagCalCmd *payload)
{
    switch ((MagCalCmdType)payload->command)
    {
    case MAG_CAL_START:
        deferredMagCalAction_ = DEFER_MAG_START;
        break;

    case MAG_CAL_STOP:
        deferredMagCalAction_ = DEFER_MAG_STOP;
        break;

    case MAG_CAL_SAVE:
        deferredMagCalAction_ = DEFER_MAG_SAVE;
        break;

    case MAG_CAL_APPLY:
        deferredMagCalOffsetX_ = payload->offsetX;
        deferredMagCalOffsetY_ = payload->offsetY;
        deferredMagCalOffsetZ_ = payload->offsetZ;
        memcpy(deferredMagCalMatrix_, payload->softIronMatrix, sizeof(deferredMagCalMatrix_));
        deferredMagCalAction_ = DEFER_MAG_APPLY;
        break;

    case MAG_CAL_CLEAR:
        deferredMagCalAction_ = DEFER_MAG_CLEAR;
        break;

    default:
        break;
    }
}
