import sys
import os
sys.path.append('../..')
from tlvcodec import Encoder, Decoder

import ctypes

from dataTypes import DataType, get_data_type_struct
import struct

encoder = Encoder(1)
encoder.addPacket(101, 4, ctypes.c_uint32(777))
length, buffer = encoder.wrapupBuffer()

print("Encoded data:")
print(f'length: {length}')
for i in range(length):
    print(f'{buffer[i]:02x}', end=' ')
print("\n")


def decoder_callback(error, frameHeader, tlvs):
    print(f"Decoder_callback: {error}")

    if error.value == 0:
        for i in range(frameHeader.numTlvs):
            if tlvs[i][0] == DataType.CUSTOM_TYPE_1.value:
                uint32_value = struct.unpack('<I', tlvs[i][2])[0]
                print(f'Type CUSTOM_TYPE_1: {uint32_value}')
            elif tlvs[i][0] == DataType.CUSTOM_TYPE_2.value:
                uint32_value = struct.unpack('<I', tlvs[i][2])[0]
                print(f'Type CUSTOM_TYPE_2: {uint32_value}')
            elif tlvs[i][0] == 123:
                uint32_value = struct.unpack('<I', tlvs[i][2])[0]
                print(f'Type 123: {uint32_value}')


decoder = Decoder(decoder_callback)

decoder.decode(buffer[0:length])
