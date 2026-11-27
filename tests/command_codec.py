"""Offline reconstruction of the pinned MotorBridge 0.6 RobStride encoder.

These are predicted adapter frames, NOT a physical CAN capture. The installed
native library is checked against this reconstruction using a hardware-free
CAN sink in tests. Keep encoding/decoding out of the real-time motor loop.
"""
import struct

import numpy as np


def motor_model(joint):
    return 'rs-06' if joint < 3 else 'rs-00'


def limits(joint):
    return (float(np.float32(4) * np.float32(np.pi)),
            50. if joint < 3 else 33., 36. if joint < 3 else 14.,
            5000. if joint < 3 else 500., 100. if joint < 3 else 5.)


def encode_command(joint, command):
    """Reproduce Rust f32 arithmetic and truncation (including center bias)."""
    codes, saturated = [], []
    for i, (value, maximum) in enumerate(zip(command, (limits(joint)[0], limits(joint)[1],
                                                     limits(joint)[3], limits(joint)[4], limits(joint)[2]))):
        v, maximum = np.float32(value), np.float32(maximum)
        low = 0 if i in (2, 3) else -maximum
        saturated.append(bool(v < low or v > maximum))
        ratio = np.float32(np.clip(v, low, maximum) / maximum)
        code = (np.float32(ratio * np.float32(65535)) if i in (2, 3) else
                np.float32(np.float32(ratio + np.float32(1)) * np.float32(32767)))
        codes.append(int(code))
    return {'arbitration_id': (1 << 24) | (codes[4] << 8) | (joint + 1),
            'data_hex': struct.pack('>4H', *codes[:4]).hex(), 'saturated': saturated}


def decode_command(joint, frame):
    """Vendor's documented full 16-bit physical ranges (not SDK inverse)."""
    p, v, kp, kd = struct.unpack('>4H', bytes.fromhex(frame['data_hex']))
    tau = (frame['arbitration_id'] >> 8) & 65535
    pm, vm, tm, kpm, kdm = limits(joint)
    return np.array([(p/65535*2-1)*pm, (v/65535*2-1)*vm,
                     kp/65535*kpm, kd/65535*kdm, (tau/65535*2-1)*tm])
