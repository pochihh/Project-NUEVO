#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TLV_FLAG_CRC16 0x01U
#define CRC16_BYTES2IGNORE 8U

#pragma pack(push, 1)
struct FrameHeader {
    uint8_t magicNum[4];
    uint16_t numTotalBytes;
    uint16_t checksum;
    uint8_t deviceId;
    uint8_t frameNum;
    uint8_t numTlvs;
    uint8_t flags;
};

struct TlvHeader {
    uint8_t tlvType;
    uint8_t tlvLen;
};
#pragma pack(pop)

struct TlvEncodeDescriptor {
    uint8_t *buffer;
    size_t bufferSize;
    size_t bufferIndex;
    uint8_t deviceId, frameNum, numTlvs, flags;
};

void initEncodeDescriptor(struct TlvEncodeDescriptor *encoder, uint8_t *buffer,
                          size_t capacity, uint8_t deviceId, uint8_t frameNum, bool crc);
bool addTlvPacket(struct TlvEncodeDescriptor *encoder, uint8_t type, uint8_t length, const void *data);
uint16_t wrapupBuffer(struct TlvEncodeDescriptor *encoder);

enum DecodeErrorCode {
    NoError, CrcError, TotalPacketLenError, FrameTooLarge, TlvError, TlvLenError
};

typedef void (*FrameCallback)(enum DecodeErrorCode error, const struct FrameHeader *header,
                              const uint8_t *tlvs);

struct TlvDecodeDescriptor {
    uint8_t *buffer;
    size_t bufferSize;
    size_t bufferIndex;
    uint16_t frameLength;
    bool crc;
    FrameCallback callback;
};

void initDecodeDescriptor(struct TlvDecodeDescriptor *decoder, uint8_t *buffer,
                          size_t capacity, bool crc, FrameCallback callback);
void decodePacket(struct TlvDecodeDescriptor *decoder, uint8_t byte);
void decode(struct TlvDecodeDescriptor *decoder, const uint8_t *data, size_t length);
uint16_t CRC16(const uint8_t *data, size_t length);

#ifdef __cplusplus
}
#endif
