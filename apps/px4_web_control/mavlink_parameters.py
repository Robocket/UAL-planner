"""PX4 standard MAVLink byte-wise parameter encoding (INT32 and REAL32)."""
import struct


def decode(value, kind):
    if kind == 6:  # MAV_PARAM_TYPE_INT32
        return struct.unpack('<i', struct.pack('<f', value))[0]
    if kind == 9:  # MAV_PARAM_TYPE_REAL32
        return float(value)
    raise ValueError(f'Unsupported PX4 parameter type {kind}')


def encode(value, kind):
    if kind == 6:
        return struct.unpack('<f', struct.pack('<i', int(value)))[0]
    if kind == 9:
        return float(value)
    raise ValueError(f'Unsupported PX4 parameter type {kind}')
