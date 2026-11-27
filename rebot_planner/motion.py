"""Path-preserving, synchronized motion with continuous, bounded jerk.

Limits here are application limits, not manufacturer/payload ratings.
All coordinates share one scalar profile so retiming cannot cut a corner.
"""

import numpy as np

from .model import VELOCITY, ACCELERATION, bounded

MAX_SPEED = 60.0
LEGACY_MAX_SPEED = 10.0
LEGACY_MAX_VELOCITY = VELOCITY * np.array([LEGACY_MAX_SPEED] * 6 + [1.0])
MAX_VELOCITY = LEGACY_MAX_VELOCITY * (MAX_SPEED / LEGACY_MAX_SPEED)
JERK = np.array([2.0] * 6 + [0.08])
# Exact maxima of the first three derivatives of 35u^4-84u^5+70u^6-20u^7.
PEAKS = np.array([35 / 16, 84 / (5 * np.sqrt(5)), 52.5])


def motion_limits(speed, ramp=1.0):
    speed = bounded(speed, 0.05, MAX_SPEED, "Speed")
    ramp = bounded(ramp, 0.1, 1, "Ramp")
    # Preserve existing settings through the previous maximum. Above that,
    # uniformly retime every moving segment, including gripper and ramps.
    scale = motion_time_scale(speed)
    legacy_speed = min(speed, LEGACY_MAX_SPEED)
    return (np.minimum(VELOCITY * legacy_speed, LEGACY_MAX_VELOCITY) * scale,
            ACCELERATION * min(legacy_speed, 1) * ramp * scale**2,
            JERK * min(legacy_speed, 1) * ramp * scale**3)


def motion_time_scale(speed):
    return max(1.0, speed / LEGACY_MAX_SPEED)


def septic(u):
    # Reflect the upper half to avoid cancellation near the final position.
    x = np.minimum(u, 1 - u)
    value = x**4 * (35 + x * (-84 + x * (70 - 20 * x)))
    return np.where(u <= 0.5, value, 1 - value)


def derivatives(u):
    """Normalized velocity, acceleration, jerk (also accepts NumPy arrays)."""
    return (140 * u**3 * (1 - u)**3,
            420 * u**2 * (1 - u)**2 * (1 - 2 * u),
            840 * u * (1 - u) * (1 - 5 * u + 5 * u**2))


def edge_timing(delta, limits, minimum_duration=0.25):
    distance = np.abs(delta)
    constraints = [minimum_duration, *[
        float(np.max((peak * distance / limit) ** (1 / order)))
        for order, (peak, limit) in enumerate(zip(PEAKS, limits), 1)
    ]]
    duration = max(constraints)
    peaks = [distance * peak / duration**order
             for order, peak in enumerate(PEAKS, 1)]
    return duration, ("minimum duration", "velocity", "acceleration", "jerk")[
        int(np.argmax(constraints))], peaks
