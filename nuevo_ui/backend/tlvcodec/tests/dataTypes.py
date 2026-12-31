import ctypes
from enum import Enum


class DataType(Enum):
    UINT8 = 0
    UINT16 = 1
    UINT32 = 2

    CUSTOM_TYPE_1 = 101
    CUSTOM_TYPE_2 = 254
    CUSTOM_TYPE_3 = 255


def get_data_type_struct(data_type):
    if data_type == DataType.UINT8:
        return ctypes.c_uint8
    elif data_type == DataType.UINT16:
        return ctypes.c_uint16
    elif data_type == DataType.UINT32:
        return ctypes.c_uint32
    elif data_type == DataType.CUSTOM_TYPE_1:
        return ctypes.c_uint32
    elif data_type == DataType.CUSTOM_TYPE_2:
        return ctypes.c_uint32
    elif data_type == DataType.CUSTOM_TYPE_3:
        return ctypes.c_uint32