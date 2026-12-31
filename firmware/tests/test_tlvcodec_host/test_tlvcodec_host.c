#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../../arduino/src/lib/tlvcodec.h"

static unsigned callbacks, valid;
static enum DecodeErrorCode lastError;
static const uint8_t sample[] = {0x10, 4, 0x78, 0x56, 0x34, 0x12, 0x40, 1, 0xAB};

static void onFrame(enum DecodeErrorCode error, const struct FrameHeader *header, const uint8_t *tlvs)
{
    ++callbacks;
    lastError = error;
    if (error != NoError) {
        assert(!tlvs);
        return;
    }
    ++valid;
    assert(header->deviceId == 1);
    if (header->numTlvs == 2) {
        assert(header->numTotalBytes == 21);
        assert(memcmp(tlvs, sample, sizeof(sample)) == 0);
    } else if (header->numTlvs == 154) {
        assert(header->numTotalBytes == 320);
        for (unsigned i = 0; i < 154; ++i) {
            assert(tlvs[2 * i] == i && tlvs[2 * i + 1] == 0);
        }
    } else {
        assert(header->numTlvs == 1 && header->numTotalBytes == 269);
        assert(tlvs[1] == 255 && tlvs[256] == 0x5A);
    }
}

int main(void)
{
    struct TlvEncodeDescriptor encoder;
    struct TlvDecodeDescriptor decoder;
    uint8_t tx[320], rx[320];
    const uint8_t prefix[] = {0xAA, 0x55, 0x5A, 0xA5, 21, 0};
    assert(CRC16((const uint8_t *)"123456789", 9) == 0x29B1);
    initEncodeDescriptor(&encoder, tx, 21, 1, 0, true);
    assert(addTlvPacket(&encoder, 0x10, 4, sample + 2));
    assert(!addTlvPacket(&encoder, 0x40, 1, NULL));
    assert(addTlvPacket(&encoder, 0x40, 1, sample + 8));
    assert(!addTlvPacket(&encoder, 0, 0, NULL));
    assert(wrapupBuffer(&encoder) == 21);
    assert(!memcmp(tx, prefix, sizeof(prefix)));
    assert(tx[6] == 0x89 && tx[7] == 0x4D);
    assert(tx[8] == 1 && tx[9] == 0 && tx[10] == 2 && tx[11] == TLV_FLAG_CRC16);

    initDecodeDescriptor(&decoder, rx, sizeof(rx), true, onFrame);
    decode(&decoder, tx, 3);
    decode(&decoder, tx, 20);
    assert(callbacks == 0);
    decodePacket(&decoder, tx[20]);
    assert(callbacks == 1 && valid == 1);

    tx[20] ^= 1;
    decode(&decoder, tx, 21);
    assert(lastError == CrcError);
    tx[20] ^= 1;
    tx[19] = 2;
    wrapupBuffer(&encoder);
    decode(&decoder, tx, 21);
    assert(lastError == TlvLenError && valid == 1);
    tx[19] = 1;
    encoder.numTlvs = 3;
    wrapupBuffer(&encoder);
    decode(&decoder, tx, 21);
    assert(lastError == TlvError && valid == 1);
    tx[4] = 11;
    decode(&decoder, tx, 6);
    assert(lastError == TotalPacketLenError);
    tx[4] = 65;
    tx[5] = 1;
    decode(&decoder, tx, 6);
    assert(lastError == FrameTooLarge && callbacks == 6);

    initEncodeDescriptor(&encoder, tx, sizeof(tx), 1, 1, true);
    for (unsigned i = 0; i < 154; ++i) assert(addTlvPacket(&encoder, i, 0, NULL));
    assert(!addTlvPacket(&encoder, 0, 0, NULL));
    assert(wrapupBuffer(&encoder) == 320);
    decode(&decoder, tx, 320);
    decode(&decoder, tx, 320);
    assert(valid == 3 && callbacks == 8);

    uint8_t payload[255];
    memset(payload, 0x5A, sizeof(payload));
    initEncodeDescriptor(&encoder, tx, sizeof(tx), 1, 2, false);
    assert(addTlvPacket(&encoder, 1, sizeof(payload), payload));
    assert(wrapupBuffer(&encoder) == 269);
    decode(&decoder, tx, 269);
    assert(lastError == CrcError);
    initDecodeDescriptor(&decoder, rx, sizeof(rx), false, onFrame);
    decode(&decoder, tx, 269);
    assert(valid == 4 && callbacks == 10);
    puts("PASS TLV frames, CRC, bounds and recovery");
}
