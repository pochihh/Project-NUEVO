#ifndef MESSAGECENTER_H
#define MESSAGECENTER_H

#include <Arduino.h>
#include <stdint.h>
#include "../lib/tlvcodec.h"
#include "../messages/TLV_TypeDefs.h"
#include "../messages/TLV_Payloads.h"
#include "../config.h"
#include "RobotKinematics.h"

constexpr uint16_t RX_MAX_FRAME_ACCEPT_SIZE = 320;
constexpr uint16_t TX_FRAME_SOFT_LIMIT = 192;

class MessageCenter
{
public:
    static void init();
    static void drainUart();
    static void checkHeartbeatTimeout();
    static void processDeferred();
    static void sendTelemetry();
    static bool isHeartbeatValid();
    static uint32_t getTimeSinceHeartbeat();
    static void disableAllActuators();
    static void cancelDeferredActions();
    static void scheduleSysInfoBroadcast();
    static void latchFaultFlags(uint8_t flags);
    static void clearFaultLatch();
    static void recordLoopTime(uint32_t elapsedUs);
    static uint16_t getLoopTimeAvgUs()  { return loopTimeAvgUs_; }
    static uint16_t getLoopTimeMaxUs()  { return loopTimeMaxUs_; }
    static uint16_t getUartRxErrors()   { return uartRxErrors_; }
    static uint16_t getCrcErrorCount()  { return crcErrorCount_; }
    static uint16_t getFrameLenErrorCount() { return frameLenErrorCount_; }
    static uint16_t getTlvErrorCount()  { return tlvErrorCount_; }
    static uint16_t getOversizeErrorCount() { return oversizeErrorCount_; }
    static uint32_t getTxDroppedFrames(){ return txDroppedFrames_; }
    static uint32_t getTimeSinceRxByte() { return millis() - lastRxByteMs_; }
    static uint8_t getFaultLatchFlags() { return faultLatchFlags_; }
    static uint16_t getHeartbeatTimeoutMs() { return heartbeatTimeoutMs_; }
    static uint16_t getServoEnabledMask() { return servoEnabledMask_; }
    static uint16_t getFreeRAM();
    static void snapshotTrafficWindow(uint16_t &rxBytes,
                                      uint16_t &rxFrames,
                                      uint16_t &rxTlvs,
                                      uint16_t &rxHeartbeats,
                                      uint16_t &txBytes,
                                      uint16_t &txFrames);

private:
    static struct TlvEncodeDescriptor encodeDesc_;
    static struct TlvDecodeDescriptor decodeDesc_;
    static uint8_t rxStorage_[RX_MAX_FRAME_ACCEPT_SIZE];
    static uint8_t frameNumber_;
    static uint32_t txDroppedFrames_;

    static uint32_t lastHeartbeatMs_;
    static uint32_t lastCmdMs_;
    static uint32_t lastRxByteMs_;
    static bool heartbeatValid_;
    static uint16_t heartbeatTimeoutMs_;

    static volatile uint8_t faultLatchFlags_;

    static uint8_t motorDirMask_;
    static uint8_t neoPixelCount_;

    static uint16_t servoEnabledMask_;

    static uint16_t loopTimeAvgUs_;
    static uint16_t loopTimeMaxUs_;

    static uint16_t uartRxErrors_;
    static uint16_t crcErrorCount_;
    static uint16_t frameLenErrorCount_;
    static uint16_t tlvErrorCount_;
    static uint16_t oversizeErrorCount_;
    static uint16_t rxBytesWindow_;
    static uint16_t rxFramesWindow_;
    static uint16_t rxTlvsWindow_;
    static uint16_t rxHeartbeatsWindow_;
    static uint16_t txBytesWindow_;
    static uint16_t txFramesWindow_;

    static uint8_t telemetrySlot_;

    static bool pendingMagCal_;
    static bool pendingServoStatus_;
    static bool pendingDCStatus_;
    static bool pendingIOInputState_;
    static bool pendingSysInfoRsp_;
    static bool pendingSysConfigRsp_;
    static bool pendingSysDiagRsp_;
    static bool pendingSysOdomParamRsp_;
    static uint8_t pendingDCPidRspMask_;
    static uint8_t pendingStepConfigRspMask_;
    static bool pendingIOOutputState_;
    static uint16_t lastPublishedButtonMask_;
    static uint8_t lastPublishedLimitMask_;

    static bool servoHardwareDirty_;
    static uint16_t servoPulseDirtyMask_;
    static uint16_t servoOffDirtyMask_;
    static uint16_t servoPendingPulseUs_[NUM_SERVO_CHANNELS];
    static bool servoUnavailableLogged_;
    static bool servoI2CFaultLogged_;

    enum DeferredMagCalAction : uint8_t {
        DEFER_MAG_NONE = 0,
        DEFER_MAG_START,
        DEFER_MAG_STOP,
        DEFER_MAG_SAVE,
        DEFER_MAG_APPLY,
        DEFER_MAG_CLEAR,
    };

    static DeferredMagCalAction deferredMagCalAction_;
    static float deferredMagCalOffsetX_;
    static float deferredMagCalOffsetY_;
    static float deferredMagCalOffsetZ_;
    static float deferredMagCalMatrix_[9];

    static bool initialized_;

    static bool appendTlv(uint8_t type, uint8_t length, const void *data);
    static bool appendTelemetryTlv(uint8_t type, uint8_t length, const void *data);
    static void appendPeriodicTelemetry();
    static void sendFrame();
    static void decodeCallback(DecodeErrorCode error, const FrameHeader *header, const uint8_t *tlvs);
    static void routeMessage(uint8_t type, const uint8_t *payload, uint8_t length);
    static void handleHeartbeat(const PayloadHeartbeat *payload);
    static void handleSysCmd(const PayloadSysCmd *payload);
    static void handleSysConfigSet(const PayloadSysConfigSet *payload);
    static void handleSysOdomReset(const PayloadSysOdomReset *payload);
    static void handleSysOdomParamSet(const PayloadSysOdomParamSet *payload);
    static void handleDCEnable(const PayloadDCEnable *payload);
    static void handleDCSetPosition(const PayloadDCSetPosition *payload);
    static void handleDCSetVelocity(const PayloadDCSetVelocity *payload);
    static void handleDCSetPWM(const PayloadDCSetPWM *payload);
    static void handleDCResetPosition(const PayloadDCResetPosition *payload);
    static void handleDCHome(const PayloadDCHome *payload);
    static void handleDCPidReq(const PayloadDCPidReq *payload);
    static void handleDCPidSet(const PayloadDCPidSet *payload);
    static void handleStepEnable(const PayloadStepEnable *payload);
    static void handleStepConfigReq(const PayloadStepConfigReq *payload);
    static void handleStepConfigSet(const PayloadStepConfigSet *payload);
    static void handleStepMove(const PayloadStepMove *payload);
    static void handleStepHome(const PayloadStepHome *payload);
    static void handleServoEnable(const PayloadServoEnable *payload);
    static void handleServoSet(const PayloadServoSetSingle *payload);
    static void handleServoSetBulk(const PayloadServoSetBulk *payload);
    static void handleSetLED(const PayloadSetLED *payload);
    static void handleSetNeoPixel(const PayloadSetNeoPixel *payload);
    static void handleMagCalCmd(const PayloadMagCalCmd *payload);
    static void processDeferredServo();
    static void processDeferredMagCal();
    static void sendDCStateAll();
    static void sendStepStateAll();
    static void sendServoStateAll();
    static void sendSensorIMU();
    static void sendSensorKinematics();
    static void sendSysState();
    static void sendSysPower();
    static void sendSysInfoRsp();
    static void sendSysConfigRsp();
    static void sendSysDiagRsp();
    static void sendSysOdomParamRsp();
    static bool sendIOInputState();
    static void sendIOOutputState();
    static void sendMagCalStatus();
    static bool sendDCPidRsp(uint8_t motorId, uint8_t loopType);
    static bool sendStepConfigRsp(uint8_t stepperId);
};
#endif
