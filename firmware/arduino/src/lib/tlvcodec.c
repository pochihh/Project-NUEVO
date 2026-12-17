#include "tlvcodec.h"
#include <string.h>

static const uint8_t magic[] = {0xAA, 0x55, 0x5A, 0xA5};

static void writeLe16(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8);
}

static uint16_t readLe16(const uint8_t *src)
{
    return src[0] | ((uint16_t)src[1] << 8);
}

uint16_t CRC16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFU;
    while (length--) {
        uint8_t x = (crc >> 8) ^ *data++;
        x ^= x >> 4;
        crc = (uint16_t)((crc << 8) ^ ((uint16_t)x << 12) ^ ((uint16_t)x << 5) ^ x);
    }
    return crc;
}

void initEncodeDescriptor(struct TlvEncodeDescriptor *encoder, uint8_t *buffer,
                          size_t capacity, uint8_t deviceId, uint8_t frameNum, bool crc)
{
    encoder->buffer = buffer;
    encoder->bufferSize = capacity;
    encoder->bufferIndex = sizeof(struct FrameHeader);
    encoder->deviceId = deviceId;
    encoder->frameNum = frameNum;
    encoder->numTlvs = 0;
    encoder->flags = crc ? TLV_FLAG_CRC16 : 0;
}

bool addTlvPacket(struct TlvEncodeDescriptor *encoder, uint8_t type, uint8_t length, const void *data)
{
    const size_t bytes = sizeof(struct TlvHeader) + length;
    if (!encoder->buffer || (length && !data) || encoder->numTlvs == UINT8_MAX ||
        encoder->bufferIndex > encoder->bufferSize || bytes > encoder->bufferSize - encoder->bufferIndex) {
        return false;
    }

    uint8_t *dst = encoder->buffer + encoder->bufferIndex;
    dst[0] = type;
    dst[1] = length;
    if (length) memcpy(dst + sizeof(struct TlvHeader), data, length);
    encoder->bufferIndex += bytes;
    encoder->numTlvs++;
    return true;
}

uint16_t wrapupBuffer(struct TlvEncodeDescriptor *encoder)
{
    uint8_t *dst = encoder->buffer;
    const size_t size = encoder->bufferIndex;
    if (!dst || size < sizeof(struct FrameHeader) || size > encoder->bufferSize) return 0;

    memcpy(dst, magic, sizeof(magic));
    writeLe16(dst + 4, size);
    dst[8] = encoder->deviceId;
    dst[9] = encoder->frameNum;
    dst[10] = encoder->numTlvs;
    dst[11] = encoder->flags;
    const uint16_t checksum = dst[11] & TLV_FLAG_CRC16
        ? CRC16(dst + CRC16_BYTES2IGNORE, size - CRC16_BYTES2IGNORE) : 0;
    writeLe16(dst + 6, checksum);
    return size;
}

void initDecodeDescriptor(struct TlvDecodeDescriptor *decoder, uint8_t *buffer,
                          size_t capacity, bool crc, FrameCallback callback)
{
    decoder->buffer = buffer;
    decoder->bufferSize = capacity;
    decoder->bufferIndex = 0;
    decoder->frameLength = 0;
    decoder->crc = crc;
    decoder->callback = callback;
}

static enum DecodeErrorCode validateFrame(const struct TlvDecodeDescriptor *decoder,
                                          const struct FrameHeader *header)
{
    const uint8_t *data = decoder->buffer;
    const size_t size = header->numTotalBytes;
    const bool hasCrc = (header->flags & TLV_FLAG_CRC16) != 0;
    if (decoder->crc != hasCrc ||
        (hasCrc && header->checksum != CRC16(data + CRC16_BYTES2IGNORE, size - CRC16_BYTES2IGNORE))) {
        return CrcError;
    }

    size_t offset = sizeof(struct FrameHeader);
    for (uint8_t i = 0; i < header->numTlvs; ++i) {
        if (size - offset < sizeof(struct TlvHeader)) return TlvError;
        const uint8_t length = data[offset + 1];
        offset += sizeof(struct TlvHeader);
        if (length > size - offset) return TlvLenError;
        offset += length;
    }
    return offset == size ? NoError : TlvLenError;
}

void decodePacket(struct TlvDecodeDescriptor *decoder, uint8_t byte)
{
    uint8_t *data = decoder->buffer;
    if (!data || decoder->bufferSize < sizeof(struct FrameHeader)) return;

    if (decoder->bufferIndex < sizeof(magic) && byte != magic[decoder->bufferIndex]) {
        decoder->bufferIndex = 0;
        if (byte != magic[0]) return;
    }

    data[decoder->bufferIndex++] = byte;
    if (decoder->bufferIndex == 6) {
        decoder->frameLength = readLe16(data + 4);
        if (decoder->frameLength < sizeof(struct FrameHeader) || decoder->frameLength > decoder->bufferSize) {
            decoder->bufferIndex = 0;
            if (decoder->callback) {
                decoder->callback(decoder->frameLength > decoder->bufferSize ? FrameTooLarge : TotalPacketLenError,
                                  NULL, NULL);
            }
        }
        return;
    }
    if (decoder->bufferIndex < sizeof(struct FrameHeader) || decoder->bufferIndex != decoder->frameLength) return;

    struct FrameHeader header;
    memcpy(header.magicNum, magic, sizeof(magic));
    header.numTotalBytes = decoder->frameLength;
    header.checksum = readLe16(data + 6);
    header.deviceId = data[8];
    header.frameNum = data[9];
    header.numTlvs = data[10];
    header.flags = data[11];
    const enum DecodeErrorCode error = validateFrame(decoder, &header);
    if (decoder->callback) {
        decoder->callback(error, &header, error == NoError ? data + sizeof(header) : NULL);
    }
    decoder->bufferIndex = 0;
}

void decode(struct TlvDecodeDescriptor *decoder, const uint8_t *data, size_t length)
{
    while (length--) decodePacket(decoder, *data++);
}
