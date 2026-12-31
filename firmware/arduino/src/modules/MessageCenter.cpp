#include "MessageCenter.h"
#include "DebugLog.h"
#include "LoopMonitor.h"
#include "MotorControlCoordinator.h"
#include "RobotKinematics.h"
#include "SensorManager.h"
#include "UserIO.h"
#include "../SystemManager.h"
#include "../pins.h"
#include "../drivers/DCMotor.h"
#include "../drivers/PiUart.h"
#include "../drivers/StepperMotor.h"
#include "../drivers/ServoController.h"
#include "StepperManager.h"
#include <math.h>
#include <string.h>

extern DCMotor dcMotors[NUM_DC_MOTORS];

namespace {
static_assert(NUM_DC_MOTORS == TLV_MAX_DC_MOTORS && NUM_STEPPERS == TLV_MAX_STEPPERS &&
              NUM_SERVO_CHANNELS == TLV_MAX_SERVO_CHANNELS, "Channel counts must match the TLV layout");
static_assert(sizeof(FrameHeader) + 4 * sizeof(TlvHeader) + sizeof(PayloadSysInfoRsp) +
              sizeof(PayloadSysConfigRsp) + sizeof(PayloadSysDiagRsp) +
              sizeof(PayloadSysOdomParamRsp) <= PiUart::frameCapacity,
              "System replies must fit in one transmit frame");

uint16_t limitMaskForGpio(uint8_t gpio)
{
    switch (gpio) {
    case PIN_LIM1: return 0x01U;
    case PIN_LIM2: return 0x02U;
    case PIN_LIM3: return 0x04U;
    case PIN_LIM4: return 0x08U;
    case PIN_LIM5: return 0x10U;
    case PIN_LIM6: return 0x20U;
    case PIN_LIM7: return 0x40U;
    case PIN_LIM8: return 0x80U;
    default:       return 0x0000U;
    }
}
}

#ifdef DEBUG_UART_RX_BYTES
static void logRawRxBurst(const uint8_t *bytes, uint8_t count)
{
    if (bytes == nullptr || count == 0) {
        return;
    }

    DEBUG_LOG.print(F("[RXB]"));
    for (uint8_t i = 0; i < count; ++i) {
        DEBUG_LOG.write(' ');
        if (bytes[i] < 0x10U) {
            DEBUG_LOG.write('0');
        }
        DEBUG_LOG.print((unsigned int)bytes[i], HEX);
    }
    DEBUG_LOG.write('\n');
}
#endif

struct TlvEncodeDescriptor MessageCenter::encodeDesc_;
struct TlvDecodeDescriptor MessageCenter::decodeDesc_;

uint8_t MessageCenter::rxStorage_[RX_MAX_FRAME_ACCEPT_SIZE];
uint8_t MessageCenter::frameNumber_ = 0;
uint32_t MessageCenter::txDroppedFrames_ = 0;

uint32_t MessageCenter::lastHeartbeatMs_ = 0;
uint32_t MessageCenter::lastCmdMs_ = 0;
uint32_t MessageCenter::lastRxByteMs_ = 0;
bool MessageCenter::heartbeatValid_ = false;
uint16_t MessageCenter::heartbeatTimeoutMs_ = HEARTBEAT_TIMEOUT_MS;

uint8_t MessageCenter::motorDirMask_ = 0;
uint8_t MessageCenter::neoPixelCount_ = NEOPIXEL_COUNT;

uint16_t MessageCenter::servoEnabledMask_ = 0;
uint16_t MessageCenter::loopTimeAvgUs_ = 0;
uint16_t MessageCenter::loopTimeMaxUs_ = 0;
uint16_t MessageCenter::uartRxErrors_ = 0;
uint16_t MessageCenter::crcErrorCount_ = 0;
uint16_t MessageCenter::frameLenErrorCount_ = 0;
uint16_t MessageCenter::tlvErrorCount_ = 0;
uint16_t MessageCenter::oversizeErrorCount_ = 0;
uint16_t MessageCenter::rxBytesWindow_ = 0;
uint16_t MessageCenter::rxFramesWindow_ = 0;
uint16_t MessageCenter::rxTlvsWindow_ = 0;
uint16_t MessageCenter::rxHeartbeatsWindow_ = 0;
uint16_t MessageCenter::txBytesWindow_ = 0;
uint16_t MessageCenter::txFramesWindow_ = 0;

uint8_t MessageCenter::telemetrySlot_ = 0;

bool MessageCenter::pendingMagCal_ = false;
bool MessageCenter::pendingServoStatus_ = false;
bool MessageCenter::pendingDCStatus_ = false;
bool MessageCenter::pendingIOInputState_ = false;
bool MessageCenter::pendingSysInfoRsp_ = false;
bool MessageCenter::pendingSysConfigRsp_ = false;
bool MessageCenter::pendingSysDiagRsp_ = false;
bool MessageCenter::pendingSysOdomParamRsp_ = false;
uint8_t MessageCenter::pendingDCPidRspMask_ = 0;
uint8_t MessageCenter::pendingStepConfigRspMask_ = 0;
bool MessageCenter::pendingIOOutputState_ = false;
uint16_t MessageCenter::lastPublishedButtonMask_ = 0;
uint8_t MessageCenter::lastPublishedLimitMask_ = 0;
bool MessageCenter::servoHardwareDirty_ = false;
uint16_t MessageCenter::servoPulseDirtyMask_ = 0;
uint16_t MessageCenter::servoOffDirtyMask_ = 0;
uint16_t MessageCenter::servoPendingPulseUs_[NUM_SERVO_CHANNELS] = {0};
bool MessageCenter::servoUnavailableLogged_ = false;
bool MessageCenter::servoI2CFaultLogged_ = false;
MessageCenter::DeferredMagCalAction MessageCenter::deferredMagCalAction_ = MessageCenter::DEFER_MAG_NONE;
float MessageCenter::deferredMagCalOffsetX_ = 0.0f;
float MessageCenter::deferredMagCalOffsetY_ = 0.0f;
float MessageCenter::deferredMagCalOffsetZ_ = 0.0f;
float MessageCenter::deferredMagCalMatrix_[9] = {
    1.0f, 0.0f, 0.0f,
    0.0f, 1.0f, 0.0f,
    0.0f, 0.0f, 1.0f
};
bool MessageCenter::initialized_ = false;
volatile uint8_t MessageCenter::faultLatchFlags_ = 0;

void MessageCenter::init()
{
    if (initialized_)
        return;

    PiUart::begin();
    initDecodeDescriptor(&decodeDesc_, rxStorage_, sizeof(rxStorage_), ENABLE_CRC_CHECK, decodeCallback);
    lastHeartbeatMs_ = lastCmdMs_ = lastRxByteMs_ = millis();
    RobotKinematics::reset(0, 0);
    initialized_ = true;
}

bool MessageCenter::appendTlv(uint8_t type, uint8_t length, const void *data)
{
    return addTlvPacket(&encodeDesc_, type, length, data);
}

bool MessageCenter::appendTelemetryTlv(uint8_t type, uint8_t length, const void *data)
{
    if (encodeDesc_.numTlvs &&
        encodeDesc_.bufferIndex + sizeof(TlvHeader) + length > TX_FRAME_SOFT_LIMIT) {
        return false;
    }
    return appendTlv(type, length, data);
}

void MessageCenter::sendFrame()
{
    if (!encodeDesc_.numTlvs) return;
    const uint16_t length = wrapupBuffer(&encodeDesc_);
    if (!PiUart::queueFrame(length)) {
        ++txDroppedFrames_;
        return;
    }
    ++frameNumber_;
    ++txFramesWindow_;
    const uint32_t bytes = (uint32_t)txBytesWindow_ + length;
    txBytesWindow_ = bytes > UINT16_MAX ? UINT16_MAX : bytes;
}

void MessageCenter::recordLoopTime(uint32_t elapsedUs) {
    uint32_t clamped = (elapsedUs > 0xFFFF) ? 0xFFFF : elapsedUs;
    if (loopTimeAvgUs_ == 0)
        loopTimeAvgUs_ = (uint16_t)clamped;
    else
        loopTimeAvgUs_ = (uint16_t)(((uint32_t)loopTimeAvgUs_ * 7 + clamped) >> 3);

    if (elapsedUs > loopTimeMaxUs_)
        loopTimeMaxUs_ = (uint16_t)clamped;

    static uint8_t windowTick = 0;
    if (++windowTick >= (uint8_t)(UART_COMMS_FREQ_HZ * 2U)) {
        windowTick    = 0;
        loopTimeMaxUs_ = 0;
    }
}

void MessageCenter::drainUart()
{
    const uint16_t dropped = PiUart::takeDroppedBytes();
    if (dropped) {
        const uint32_t errors = (uint32_t)uartRxErrors_ + dropped;
        uartRxErrors_ = errors > UINT16_MAX ? UINT16_MAX : errors;
    }

    constexpr uint8_t maxBytesPerPass = 64;
    uint8_t count = 0;
#ifdef DEBUG_UART_RX_BYTES
    uint8_t rxBurst[maxBytesPerPass];
#endif
    while (count < maxBytesPerPass) {
        const int byte = PiUart::read();
        if (byte < 0) break;
#ifdef DEBUG_UART_RX_BYTES
        rxBurst[count] = byte;
#endif
        ++count;
        decodePacket(&decodeDesc_, byte);
    }
    if (!count) return;
#ifdef DEBUG_UART_RX_BYTES
    logRawRxBurst(rxBurst, count);
#endif
    lastRxByteMs_ = millis();
    const uint32_t bytes = (uint32_t)rxBytesWindow_ + count;
    rxBytesWindow_ = bytes > UINT16_MAX ? UINT16_MAX : bytes;
}

void MessageCenter::processDeferred()
{
    processDeferredMagCal();
    processDeferredServo();
}

void MessageCenter::processDeferredServo()
{
    if (!servoHardwareDirty_ && servoPulseDirtyMask_ == 0 && servoOffDirtyMask_ == 0) {
        return;
    }

    if (!ServoController::isInitialized()) {
        if (!servoUnavailableLogged_) {
            DEBUG_LOG.println(F("[I2C] Servo controller unavailable."));
            servoUnavailableLogged_ = true;
        }
        servoHardwareDirty_ = false;
        servoPulseDirtyMask_ = 0;
        servoOffDirtyMask_ = 0;
        pendingServoStatus_ = true;
        return;
    }

    servoUnavailableLogged_ = false;

    servoHardwareDirty_ = false;

    if (servoEnabledMask_ == 0) {
        if (ServoController::isEnabled()) {
            ServoController::disable();
        }
    } else if (!ServoController::isEnabled()) {
        ServoController::enable();
    }

    uint16_t offMask = servoOffDirtyMask_;
    servoOffDirtyMask_ = 0;
    for (uint8_t channel = 0; channel < NUM_SERVO_CHANNELS; ++channel) {
        if ((offMask & (uint16_t)(1u << channel)) != 0) {
            ServoController::setChannelOff(channel);
        }
    }

    uint16_t dirtyMask = servoPulseDirtyMask_;
    servoPulseDirtyMask_ = 0;
    uint8_t channel = 0;
    while (channel < NUM_SERVO_CHANNELS) {
        uint16_t bit = (uint16_t)(1u << channel);
        if ((dirtyMask & bit) == 0 || (servoEnabledMask_ & bit) == 0) {
            channel++;
            continue;
        }

        uint8_t start = channel;
        uint8_t count = 0;
        while (channel < NUM_SERVO_CHANNELS && count < NUM_SERVO_CHANNELS) {
            uint16_t runBit = (uint16_t)(1u << channel);
            if ((dirtyMask & runBit) == 0 || (servoEnabledMask_ & runBit) == 0) {
                break;
            }
            count++;
            channel++;
        }

        if (count == 1U) {
            ServoController::setPositionUs(start, servoPendingPulseUs_[start]);
        } else {
            ServoController::setMultiplePositionsUs(start, count, &servoPendingPulseUs_[start]);
        }
    }

    if (ServoController::hasI2CError()) {
        if (!servoI2CFaultLogged_) {
            DEBUG_LOG.println(F("[I2C] Servo controller communication error."));
            servoI2CFaultLogged_ = true;
        }
    } else {
        servoI2CFaultLogged_ = false;
    }

    pendingServoStatus_ = true;
}

void MessageCenter::processDeferredMagCal()
{
    DeferredMagCalAction action = deferredMagCalAction_;
    if (action == DEFER_MAG_NONE) {
        return;
    }

    deferredMagCalAction_ = DEFER_MAG_NONE;

    switch (action)
    {
    case DEFER_MAG_START:
        SensorManager::startMagCalibration();
        break;
    case DEFER_MAG_STOP:
        SensorManager::cancelMagCalibration();
        pendingMagCal_ = true;
        break;
    case DEFER_MAG_SAVE:
        SensorManager::saveMagCalibration();
        pendingMagCal_ = true;
        break;
    case DEFER_MAG_APPLY:
        SensorManager::applyMagCalibration(
            deferredMagCalOffsetX_, deferredMagCalOffsetY_, deferredMagCalOffsetZ_, deferredMagCalMatrix_);
        pendingMagCal_ = true;
        break;
    case DEFER_MAG_CLEAR:
        SensorManager::clearMagCalibration();
        pendingMagCal_ = true;
        break;
    default:
        break;
    }
}

void MessageCenter::snapshotTrafficWindow(uint16_t &rxBytes,
                                          uint16_t &rxFrames,
                                          uint16_t &rxTlvs,
                                          uint16_t &rxHeartbeats,
                                          uint16_t &txBytes,
                                          uint16_t &txFrames)
{
    rxBytes = rxBytesWindow_;
    rxFrames = rxFramesWindow_;
    rxTlvs = rxTlvsWindow_;
    rxHeartbeats = rxHeartbeatsWindow_;
    txBytes = txBytesWindow_;
    txFrames = txFramesWindow_;

    rxBytesWindow_ = 0;
    rxFramesWindow_ = 0;
    rxTlvsWindow_ = 0;
    rxHeartbeatsWindow_ = 0;
    txBytesWindow_ = 0;
    txFramesWindow_ = 0;
}

void MessageCenter::sendTelemetry()
{
    uint8_t *frame = PiUart::beginFrame();
    if (!frame) {
        ++txDroppedFrames_;
        return;
    }
    initEncodeDescriptor(&encodeDesc_, frame, PiUart::frameCapacity, DEVICE_ID, frameNumber_ + 1U, ENABLE_CRC_CHECK);
    SystemState state = SystemManager::getState();

    if (state != SYS_STATE_INIT) {
        UserIO::sampleInputs();
        if (UserIO::getButtonStates() != lastPublishedButtonMask_ ||
            UserIO::getLimitStates() != lastPublishedLimitMask_) {
            pendingIOInputState_ = true;
        }
    }

    if (pendingSysInfoRsp_) {
        pendingSysInfoRsp_ = false;
        sendSysInfoRsp();
    }
    if (pendingSysConfigRsp_) {
        pendingSysConfigRsp_ = false;
        sendSysConfigRsp();
    }
    if (pendingSysDiagRsp_) {
        pendingSysDiagRsp_ = false;
        sendSysDiagRsp();
    }
    if (pendingSysOdomParamRsp_) {
        pendingSysOdomParamRsp_ = false;
        sendSysOdomParamRsp();
    }
    for (uint8_t bit = 0; bit < 2 * NUM_DC_MOTORS; ++bit) {
        if ((pendingDCPidRspMask_ & (uint8_t)(1u << bit)) == 0U) {
            continue;
        }
        if (!sendDCPidRsp(bit / 2U, bit % 2U)) break;
        pendingDCPidRspMask_ &= (uint8_t)~(1u << bit);
    }
    for (uint8_t bit = 0; bit < NUM_STEPPERS; ++bit) {
        if ((pendingStepConfigRspMask_ & (uint8_t)(1u << bit)) == 0U) {
            continue;
        }
        if (!sendStepConfigRsp(bit)) break;
        pendingStepConfigRspMask_ &= (uint8_t)~(1u << bit);
    }
    if (encodeDesc_.numTlvs > 0U) {
        sendFrame();
        return;
    }

    if (!isHeartbeatValid() || state == SYS_STATE_INIT) return;

    if (pendingIOInputState_) {
        pendingIOInputState_ = !sendIOInputState();
    } else if (pendingDCStatus_) {
        pendingDCStatus_ = false;
        sendDCStateAll();
    } else if (pendingServoStatus_) {
        pendingServoStatus_ = false;
        sendServoStateAll();
    } else if (pendingIOOutputState_) {
        pendingIOOutputState_ = false;
        sendIOOutputState();
    } else if (pendingMagCal_) {
        pendingMagCal_ = false;
        sendMagCalStatus();
    } else {
        appendPeriodicTelemetry();
        telemetrySlot_ = (telemetrySlot_ + 1U) % 10U;
    }
    sendFrame();
}

void MessageCenter::appendPeriodicTelemetry()
{
    switch (telemetrySlot_) {
    case 0:
        sendSensorKinematics();
        sendIOInputState();
        break;
    case 1:
        sendDCStateAll();
        break;
    case 2:
        sendStepStateAll();
        break;
    case 3:
        sendSensorIMU();
        sendSysPower();
        break;
    case 4:
        sendSensorKinematics();
        break;
    case 5:
        sendServoStateAll();
        sendSysState();
        break;
    case 6:
        sendDCStateAll();
        sendIOInputState();
        break;
    case 7:
    case 9:
        sendStepStateAll();
        sendSensorKinematics();
        if (telemetrySlot_ == 9 && SensorManager::getMagCalData().state == MAG_CAL_STATE_SAMPLING) {
            sendMagCalStatus();
        }
        break;
    case 8:
        sendSensorIMU();
        sendIOOutputState();
        break;
    }
}

bool MessageCenter::isHeartbeatValid()
{
    return heartbeatValid_;
}

uint32_t MessageCenter::getTimeSinceHeartbeat()
{
    return millis() - lastHeartbeatMs_;
}

void MessageCenter::checkHeartbeatTimeout()
{
    if (getTimeSinceHeartbeat() > (uint32_t)heartbeatTimeoutMs_)
    {
        if (heartbeatValid_) {
            DebugLog::printf_P(PSTR("[hb] timeout age=%lu ms state=%u\n"),
                               (unsigned long)getTimeSinceHeartbeat(),
                               (unsigned)SystemManager::getState());
        }
        heartbeatValid_ = false;
    }
}

void MessageCenter::decodeCallback(DecodeErrorCode error, const FrameHeader *header, const uint8_t *tlvs)
{
    if (error != NoError) {
        ++uartRxErrors_;
        switch (error) {
        case CrcError: ++crcErrorCount_; break;
        case FrameTooLarge: ++oversizeErrorCount_; break;
        case TotalPacketLenError: ++frameLenErrorCount_; break;
        case TlvError:
        case TlvLenError: ++tlvErrorCount_; break;
        default: break;
        }
        return;
    }

    if (rxFramesWindow_ != UINT16_MAX) ++rxFramesWindow_;
    const uint32_t count = (uint32_t)rxTlvsWindow_ + header->numTlvs;
    rxTlvsWindow_ = count > UINT16_MAX ? UINT16_MAX : count;
    for (uint8_t i = 0; i < header->numTlvs; ++i) {
        const uint8_t type = *tlvs++;
        const uint8_t length = *tlvs++;
        routeMessage(type, tlvs, length);
        tlvs += length;
    }
}

void MessageCenter::sendDCStateAll()
{
    PayloadDCStateAll payload;

    for (uint8_t i = 0; i < 4; i++)
    {
        DCMotorState &s = payload.motors[i];
        s.mode = (uint8_t)dcMotors[i].getMode();
        s.faultFlags = 0;
        if (dcMotors[i].isHomeLimitTriggered()) {
            s.faultFlags |= 0x01;
        }
        if (dcMotors[i].isEncoderFailed()) {
            s.faultFlags |= 0x02;
        }
        s.position = dcMotors[i].getPosition();
        s.velocity = (int32_t)dcMotors[i].getVelocity();
        s.targetPos = dcMotors[i].getTargetPosition();
        s.targetVel = (int32_t)dcMotors[i].getTargetVelocity();
        s.pwmOutput = dcMotors[i].getPWMOutput();
        s.currentMa = dcMotors[i].getCurrent();
    }
    payload.timestamp = millis();

    appendTelemetryTlv(DC_STATE_ALL, sizeof(payload), &payload);
}

void MessageCenter::sendStepStateAll()
{
    PayloadStepStateAll payload = {};

    for (uint8_t i = 0; i < 4; i++)
    {
        StepperChannelState &s = payload.steppers[i];
        const StepperMotor *sm = StepperManager::getStepper(i);
        if (!sm) continue;
        s.enabled = sm->isEnabled() ? 1 : 0;
        s.motionState = (uint8_t)sm->getState();
        s.limitFlags = sm->isHomeLimitTriggered() ? 0x01 : 0x00;
        s.reserved = 0;
        s.count = sm->getPosition();
        s.targetCount = sm->getTargetPosition();
        s.currentSpeed = (int32_t)sm->getCurrentSpeed();
    }
    payload.timestamp = millis();

    appendTelemetryTlv(STEP_STATE_ALL, sizeof(payload), &payload);
}

void MessageCenter::sendServoStateAll()
{
    PayloadServoStateAll payload;

    payload.pca9685Connected = ServoController::isInitialized() ? 1 : 0;
    payload.pca9685Error = ServoController::getLastI2CError();
    payload.enabledMask = servoEnabledMask_;

    for (uint8_t i = 0; i < 16; i++)
    {
        if (servoEnabledMask_ & (1u << i))
        {
            payload.pulseUs[i] = ServoController::getPositionUs(i);
        }
        else
        {
            payload.pulseUs[i] = 0;
        }
    }
    payload.timestamp = millis();

    appendTelemetryTlv(SERVO_STATE_ALL, sizeof(payload), &payload);
}

void MessageCenter::sendSensorIMU()
{
    if (!SensorManager::isIMUAvailable())
        return;

    PayloadSensorIMU payload;

    SensorManager::getQuaternion(
        payload.quatW, payload.quatX, payload.quatY, payload.quatZ);
    SensorManager::getEarthAcceleration(
        payload.earthAccX, payload.earthAccY, payload.earthAccZ);

    payload.rawAccX = SensorManager::getRawAccX();
    payload.rawAccY = SensorManager::getRawAccY();
    payload.rawAccZ = SensorManager::getRawAccZ();
    payload.rawGyroX = SensorManager::getRawGyrX();
    payload.rawGyroY = SensorManager::getRawGyrY();
    payload.rawGyroZ = SensorManager::getRawGyrZ();
    payload.magX = SensorManager::getRawMagX();
    payload.magY = SensorManager::getRawMagY();
    payload.magZ = SensorManager::getRawMagZ();

    payload.magCalibrated = SensorManager::isMagCalibrated() ? 1 : 0;
    payload.reserved = 0;
    payload.timestamp = micros();

    appendTelemetryTlv(SENSOR_IMU, sizeof(payload), &payload);
}

void MessageCenter::sendSensorKinematics()
{
    PayloadSensorKinematics payload;
    payload.x = RobotKinematics::getX();
    payload.y = RobotKinematics::getY();
    payload.theta = RobotKinematics::getTheta();
    payload.vx = RobotKinematics::getVx();
    payload.vy = RobotKinematics::getVy();
    payload.vTheta = RobotKinematics::getVTheta();
    payload.timestamp = micros();

    appendTelemetryTlv(SENSOR_KINEMATICS, sizeof(payload), &payload);
}

void MessageCenter::sendSysPower()
{
    PayloadSysPower payload;

    payload.batteryMv = (uint16_t)(SensorManager::getBatteryVoltage() * 1000.0f);
    payload.rail5vMv = (uint16_t)(SensorManager::get5VRailVoltage() * 1000.0f);
    payload.servoRailMv = (uint16_t)(SensorManager::getServoVoltage() * 1000.0f);
    payload.batteryType = (uint8_t)BATTERY_TYPE;
    payload.reserved = 0;
    payload.timestamp = millis();

    appendTelemetryTlv(SYS_POWER, sizeof(payload), &payload);
}

bool MessageCenter::sendIOInputState()
{
    PayloadIOInputState payload;
    payload.buttonMask = UserIO::getButtonStates();
    payload.limitMask = UserIO::getLimitStates();
    payload.timestamp = millis();

    if (!appendTelemetryTlv(IO_INPUT_STATE, sizeof(payload), &payload)) {
        return false;
    }

    lastPublishedButtonMask_ = payload.buttonMask;
    lastPublishedLimitMask_ = payload.limitMask;
    return true;
}

void MessageCenter::sendIOOutputState()
{
    uint8_t buf[sizeof(PayloadIOOutputState) + 3 * NEOPIXEL_COUNT];
    memset(buf, 0, sizeof(buf));

    PayloadIOOutputState *payload = (PayloadIOOutputState *)buf;
    for (uint8_t i = 0; i < LED_COUNT; i++) {
        payload->ledBrightness[i] = UserIO::getLEDBrightness(i);
    }
    payload->neoPixelCount = neoPixelCount_;
    payload->reserved = 0;
    payload->timestamp = millis();

    uint8_t *neoBytes = buf + sizeof(PayloadIOOutputState);
    const uint8_t exportedCount = (neoPixelCount_ > NEOPIXEL_COUNT) ? NEOPIXEL_COUNT : neoPixelCount_;
    for (uint8_t i = 0; i < exportedCount; ++i) {
        uint32_t color = UserIO::getNeoPixelColor(i);
        neoBytes[i * 3U + 0U] = (uint8_t)((color >> 16) & 0xFFU);
        neoBytes[i * 3U + 1U] = (uint8_t)((color >> 8) & 0xFFU);
        neoBytes[i * 3U + 2U] = (uint8_t)(color & 0xFFU);
    }

    const uint8_t sendLen = sizeof(PayloadIOOutputState) + exportedCount * 3U;
    appendTelemetryTlv(IO_OUTPUT_STATE, sendLen, buf);
}

void MessageCenter::sendSysState()
{
    static MotorControlCoordinator::Faults previous = {};
    static bool prevNoBatteryWarning = false;

    PayloadSysState payload;
    memset(&payload, 0, sizeof(payload));

    payload.state = (uint8_t)SystemManager::getState();
    payload.uptimeMs = millis();
    const uint32_t lastRxMs = getTimeSinceHeartbeat();
    const uint32_t lastCmdMs = millis() - lastCmdMs_;
    payload.lastRxMs = (uint16_t)((lastRxMs > 0xFFFFU) ? 0xFFFFU : lastRxMs);
    payload.lastCmdMs = (uint16_t)((lastCmdMs > 0xFFFFU) ? 0xFFFFU : lastCmdMs);

    payload.warningFlags = WARN_NONE;
    if (!heartbeatValid_ && SystemManager::getState() == SYS_STATE_RUNNING) {
        payload.warningFlags |= WARN_LIVENESS_LOST;
    }
    if (LoopMonitor::consumeFaultEventMask() != 0U) {
        payload.warningFlags |= WARN_LOOP_OVERRUN;
    }
    const bool noBatteryWarning = SystemManager::shouldWarnNoBattery();
    if (noBatteryWarning && !prevNoBatteryWarning) {
        payload.warningFlags |= WARN_NO_BATTERY;
    }
    prevNoBatteryWarning = noBatteryWarning;
    if (MotorControlCoordinator::changesSince(previous, MotorControlCoordinator::snapshot().faults).any()) {
        payload.warningFlags |= WARN_CONTROL_MISS;
    }

    payload.errorFlags = faultLatchFlags_;
    if (SensorManager::isBatteryPresent() && SensorManager::isBatteryCritical()) {
        payload.errorFlags |= ERR_UNDERVOLTAGE;
    }
    if (SensorManager::isBatteryOvervoltage()) {
        payload.errorFlags |= ERR_OVERVOLTAGE;
    }
    if (ServoController::hasI2CError()) {
        payload.errorFlags |= ERR_I2C_ERROR;
    }
    for (uint8_t i = 0; i < NUM_DC_MOTORS; i++) {
        if (dcMotors[i].isEncoderFailed()) {
            payload.errorFlags |= ERR_ENCODER_FAIL;
            break;
        }
    }

    payload.runtimeFlags = 0;
    if (heartbeatValid_) payload.runtimeFlags |= RTFLAG_LINK_OK;
    if (!ServoController::hasI2CError()) payload.runtimeFlags |= RTFLAG_I2C_OK;
    if (ServoController::isInitialized()) payload.runtimeFlags |= RTFLAG_SERVO_READY;
    if (SensorManager::isBatteryPresent()) payload.runtimeFlags |= RTFLAG_BATTERY_PRESENT;
    if (SensorManager::isIMUAvailable()) payload.runtimeFlags |= RTFLAG_IMU_READY;

    appendTelemetryTlv(SYS_STATE, sizeof(payload), &payload);
}

void MessageCenter::sendSysInfoRsp()
{
    PayloadSysInfoRsp payload;
    memset(&payload, 0, sizeof(payload));

    payload.firmwareMajor = (FIRMWARE_VERSION >> 24) & 0xFF;
    payload.firmwareMinor = (FIRMWARE_VERSION >> 16) & 0xFF;
    payload.firmwarePatch = (FIRMWARE_VERSION >> 8) & 0xFF;
    payload.protocolMajor = TLV_PROTOCOL_VERSION_MAJOR;
    payload.protocolMinor = TLV_PROTOCOL_VERSION_MINOR;
    payload.boardRevision = BOARD_REVISION;
    payload.featureMask = FEATURE_DC_MOTORS | FEATURE_STEPPERS | FEATURE_USER_LED | FEATURE_NEOPIXEL;
    if (SERVO_CONTROLLER_ENABLED) payload.featureMask |= FEATURE_SERVOS;
    if (IMU_ENABLED) {
        payload.featureMask |= FEATURE_IMU;
    }
    payload.sensorCapabilityMask = 0;
    if (IMU_ENABLED) payload.sensorCapabilityMask |= SENSORCFG_IMU;
    payload.dcMotorCount = NUM_DC_MOTORS;
    payload.stepperCount = NUM_STEPPERS;
    payload.servoChannelCount = NUM_SERVO_CHANNELS;
    payload.ultrasonicMaxCount = 0;
    payload.userLedCount = LED_COUNT;
    payload.maxNeoPixelCount = NEOPIXEL_COUNT;
    payload.limitSwitchMask = 0;
    for (uint8_t i = 0; i < TLV_MAX_STEPPERS; ++i) {
        payload.stepperHomeLimitGpio[i] = 0xFF;
    }
    for (uint8_t i = 0; i < TLV_MAX_DC_MOTORS; ++i) {
        payload.dcHomeLimitGpio[i] = 0xFF;
    }
#if defined(PIN_ST1_LIMIT)
    payload.limitSwitchMask |= limitMaskForGpio(PIN_ST1_LIMIT);
    payload.stepperHomeLimitGpio[0] = PIN_ST1_LIMIT;
#endif
#if defined(PIN_ST2_LIMIT)
    payload.limitSwitchMask |= limitMaskForGpio(PIN_ST2_LIMIT);
    payload.stepperHomeLimitGpio[1] = PIN_ST2_LIMIT;
#endif
#if defined(PIN_ST3_LIMIT)
    payload.limitSwitchMask |= limitMaskForGpio(PIN_ST3_LIMIT);
    payload.stepperHomeLimitGpio[2] = PIN_ST3_LIMIT;
#endif
#if defined(PIN_ST4_LIMIT)
    payload.limitSwitchMask |= limitMaskForGpio(PIN_ST4_LIMIT);
    payload.stepperHomeLimitGpio[3] = PIN_ST4_LIMIT;
#endif
#if defined(PIN_M1_LIMIT)
    payload.limitSwitchMask |= limitMaskForGpio(PIN_M1_LIMIT);
    payload.dcHomeLimitGpio[0] = PIN_M1_LIMIT;
#endif
#if defined(PIN_M2_LIMIT)
    payload.limitSwitchMask |= limitMaskForGpio(PIN_M2_LIMIT);
    payload.dcHomeLimitGpio[1] = PIN_M2_LIMIT;
#endif
#if defined(PIN_M3_LIMIT)
    payload.limitSwitchMask |= limitMaskForGpio(PIN_M3_LIMIT);
    payload.dcHomeLimitGpio[2] = PIN_M3_LIMIT;
#endif
#if defined(PIN_M4_LIMIT)
    payload.limitSwitchMask |= limitMaskForGpio(PIN_M4_LIMIT);
    payload.dcHomeLimitGpio[3] = PIN_M4_LIMIT;
#endif

    appendTlv(SYS_INFO_RSP, sizeof(payload), &payload);
}

void MessageCenter::sendSysConfigRsp()
{
    PayloadSysConfigRsp payload;
    memset(&payload, 0, sizeof(payload));
    payload.motorDirMask = motorDirMask_;
    payload.configuredSensorMask = 0;
    if (IMU_ENABLED) payload.configuredSensorMask |= SENSORCFG_IMU;
    payload.neoPixelCount = neoPixelCount_;
    payload.heartbeatTimeoutMs = heartbeatTimeoutMs_;

    appendTlv(SYS_CONFIG_RSP, sizeof(payload), &payload);
}

void MessageCenter::sendSysDiagRsp()
{
    PayloadSysDiagRsp payload;
    memset(&payload, 0, sizeof(payload));
    payload.freeSram = getFreeRAM();
    payload.loopTimeAvgUs = loopTimeAvgUs_;
    payload.loopTimeMaxUs = loopTimeMaxUs_;
    payload.uartRxErrors = uartRxErrors_;
    payload.crcErrors = crcErrorCount_;
    payload.frameErrors = frameLenErrorCount_;
    payload.tlvErrors = tlvErrorCount_;
    payload.oversizeErrors = oversizeErrorCount_;
    payload.txPendingBytes = PiUart::pendingBytes();
    payload.txDroppedFrames = txDroppedFrames_;

    appendTlv(SYS_DIAG_RSP, sizeof(payload), &payload);
}

void MessageCenter::sendSysOdomParamRsp()
{
    PayloadSysOdomParamRsp payload;
    memset(&payload, 0, sizeof(payload));
    payload.wheelDiameterMm = RobotKinematics::getWheelDiameterMm();
    payload.wheelBaseMm = RobotKinematics::getWheelBaseMm();
    payload.initialThetaDeg = RobotKinematics::getInitialThetaDeg();
    payload.leftMotorId = RobotKinematics::getLeftMotorId();
    payload.leftMotorDirInverted = RobotKinematics::isLeftMotorDirInverted() ? 1U : 0U;
    payload.rightMotorId = RobotKinematics::getRightMotorId();
    payload.rightMotorDirInverted = RobotKinematics::isRightMotorDirInverted() ? 1U : 0U;

    appendTlv(SYS_ODOM_PARAM_RSP, sizeof(payload), &payload);
}

bool MessageCenter::sendDCPidRsp(uint8_t motorId, uint8_t loopType)
{
    if (motorId >= NUM_DC_MOTORS || loopType > DC_PID_LOOP_VELOCITY) {
        return false;
    }

    PayloadDCPidRsp payload;
    memset(&payload, 0, sizeof(payload));
    payload.motorId = motorId;
    payload.loopType = loopType;
    if (loopType == DC_PID_LOOP_POSITION) {
        payload.kp = dcMotors[motorId].getPosKp();
        payload.ki = dcMotors[motorId].getPosKi();
        payload.kd = dcMotors[motorId].getPosKd();
    } else {
        payload.kp = dcMotors[motorId].getVelKp();
        payload.ki = dcMotors[motorId].getVelKi();
        payload.kd = dcMotors[motorId].getVelKd();
    }
    payload.maxOutput = PID_OUTPUT_MAX;
    payload.maxIntegral = PID_OUTPUT_MAX;

    return appendTlv(DC_PID_RSP, sizeof(payload), &payload);
}

bool MessageCenter::sendStepConfigRsp(uint8_t stepperId)
{
    if (stepperId >= NUM_STEPPERS) {
        return false;
    }
    StepperMotor *stepper = StepperManager::getStepper(stepperId);
    if (!stepper) {
        return false;
    }

    PayloadStepConfigRsp payload;
    memset(&payload, 0, sizeof(payload));
    payload.stepperId = stepperId;
    payload.maxVelocity = stepper->getMaxVelocity();
    payload.acceleration = stepper->getAcceleration();

    return appendTlv(STEP_CONFIG_RSP, sizeof(payload), &payload);
}

void MessageCenter::sendMagCalStatus()
{
    const MagCalData &cal = SensorManager::getMagCalData();

    PayloadMagCalStatus payload;
    payload.state = (uint8_t)cal.state;
    payload.sampleCount = cal.sampleCount;
    payload.reserved = 0;
    payload.minX = cal.minX;
    payload.maxX = cal.maxX;
    payload.minY = cal.minY;
    payload.maxY = cal.maxY;
    payload.minZ = cal.minZ;
    payload.maxZ = cal.maxZ;
    payload.offsetX = cal.offsetX;
    payload.offsetY = cal.offsetY;
    payload.offsetZ = cal.offsetZ;
    payload.savedToEeprom = cal.savedToEeprom ? 1 : 0;
    memset(payload.reserved2, 0, sizeof(payload.reserved2));

    appendTelemetryTlv(SENSOR_MAG_CAL_STATUS, sizeof(payload), &payload);
}

void MessageCenter::disableAllActuators()
{
    for (uint8_t i = 0; i < NUM_DC_MOTORS; i++)
    {
        if (dcMotors[i].isEnabled())
            dcMotors[i].disable();
    }
    pendingDCStatus_ = true;
    StepperManager::disableAll();
    ServoController::disable();
    servoEnabledMask_ = 0;
    servoHardwareDirty_ = false;
    servoPulseDirtyMask_ = 0;
    servoOffDirtyMask_ = 0;
    pendingServoStatus_ = true;
    servoUnavailableLogged_ = false;
    servoI2CFaultLogged_ = false;
}

void MessageCenter::cancelDeferredActions()
{
    deferredMagCalAction_ = DEFER_MAG_NONE;
    pendingMagCal_ = false;
}

void MessageCenter::scheduleSysInfoBroadcast()
{
    pendingSysInfoRsp_ = true;
    pendingSysConfigRsp_ = true;
}

void MessageCenter::latchFaultFlags(uint8_t flags)
{
    faultLatchFlags_ |= flags;
}

void MessageCenter::clearFaultLatch()
{
    faultLatchFlags_ = 0;
}

uint16_t MessageCenter::getFreeRAM()
{
    extern int __heap_start, *__brkval;
    uint8_t v;
    const uint8_t *stackPtr = &v;
    const uint8_t *heapEnd = (__brkval == 0)
                                 ? (const uint8_t *)&__heap_start
                                 : (const uint8_t *)__brkval;
    if (stackPtr > heapEnd)
    {
        return (uint16_t)(stackPtr - heapEnd);
    }
    return 0;
}
