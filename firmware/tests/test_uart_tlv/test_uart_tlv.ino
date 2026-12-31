#include "src/config.h"
#include "src/drivers/PiUart.h"
#include "src/modules/MessageCenter.h"

TlvDecodeDescriptor decoder;
uint8_t rx[RX_MAX_FRAME_ACCEPT_SIZE];
uint32_t frames, errors, replies, lastFrameMs;

void onFrame(DecodeErrorCode error, const FrameHeader *header, const uint8_t *tlvs) {
    if (error != NoError) {
        ++errors;
        return;
    }
    ++frames;
    lastFrameMs = millis();
    uint8_t *tx = PiUart::beginFrame();
    if (!tx) return;
    TlvEncodeDescriptor encoder;
    initEncodeDescriptor(&encoder, tx, PiUart::frameCapacity, DEVICE_ID, header->frameNum, ENABLE_CRC_CHECK);
    PayloadSysState state = {};
    state.uptimeMs = lastFrameMs;
    state.runtimeFlags = RTFLAG_LINK_OK;
    state.state = SYS_STATE_IDLE;
    addTlvPacket(&encoder, SYS_STATE, sizeof(state), &state);
    for (uint8_t i = 0; i < header->numTlvs; ++i) {
        const uint8_t type = *tlvs++;
        const uint8_t length = *tlvs++;
        if (type == SYS_DIAG_REQ && length == sizeof(PayloadSysDiagReq)) {
            PayloadSysDiagRsp diag = {};
            diag.uartRxErrors = errors;
            diag.txPendingBytes = PiUart::pendingBytes();
            addTlvPacket(&encoder, SYS_DIAG_RSP, sizeof(diag), &diag);
            break;
        }
        tlvs += length;
    }
    if (PiUart::queueFrame(wrapupBuffer(&encoder))) ++replies;
}

void setup() {
    Serial.begin(DEBUG_BAUD_RATE);
    initDecodeDescriptor(&decoder, rx, sizeof(rx), ENABLE_CRC_CHECK, onFrame);
    PiUart::begin();
}

void loop() {
    static uint32_t lastReport;
    int byte;
    while ((byte = PiUart::read()) >= 0) decodePacket(&decoder, byte);
    errors += PiUart::takeDroppedBytes();
    if (millis() - lastReport < 1000) return;
    lastReport = millis();
    Serial.print(frames && lastReport - lastFrameMs <= HEARTBEAT_TIMEOUT_MS ? F("OK") : F("LOST"));
    Serial.print(F(" frames=")); Serial.print(frames);
    Serial.print(F(" replies=")); Serial.print(replies);
    Serial.print(F(" errors=")); Serial.println(errors);
}
