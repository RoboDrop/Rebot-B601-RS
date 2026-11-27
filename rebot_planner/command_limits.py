"""Precomputed position-input windows for MotorBridge 0.6 RobStride packets.

The SDK truncates (p / pmax + 1) * 32767, while the documented motor decoder
uses all 65535 intervals. Keep decoded endpoint commands inside joint limits.
No packet encoding, collision query or trajectory filtering runs here per tick.
"""
from functools import lru_cache
import numpy as np


@lru_cache(maxsize=16)
def motor_position_window(signs, offsets, finger_scale, lower, upper):
    bounds = np.array([lower, upper], dtype=float)
    bounds[:, 6] /= finger_scale
    bounds = (bounds - offsets) * signs
    lo, hi = bounds.min(axis=0), bounds.max(axis=0)
    maximum = float(np.float32(4) * np.float32(np.pi))
    low_code = np.ceil((lo / maximum + 1) * 65535 / 2)
    high_code = np.floor((hi / maximum + 1) * 65535 / 2)
    if np.any(low_code < 0) or np.any(high_code > 65534) or np.any(low_code > high_code):
        raise ValueError("Joint limits have no representable RobStride command window")
    # Interior of each SDK bin avoids f32/truncation ambiguity at a code edge.
    inputs = np.array([(low_code + .5) / 32767 - 1,
                       (high_code + .5) / 32767 - 1]) * maximum
    decoded_codes = ((inputs.astype(np.float32) / np.float32(maximum) + np.float32(1))
                     * np.float32(32767)).astype(int)
    if not np.array_equal(decoded_codes, np.array([low_code, high_code], dtype=int)):
        raise ValueError("Unstable native endpoint command encoding")
    return inputs[0], inputs[1]
