"""Path-preserving, synchronized motion with continuous, bounded jerk.

Limits here are application limits, not manufacturer/payload ratings.
All coordinates share one scalar profile so retiming cannot cut a corner.
"""

import numpy as np

from .model import VELOCITY, ACCELERATION, bounded

MAX_SPEED = 10.0
MAX_VELOCITY = VELOCITY * np.array([MAX_SPEED] * 6 + [1.0])
JERK = np.array([2.0] * 6 + [0.08])
# Exact maxima of the first three derivatives of 35u^4-84u^5+70u^6-20u^7.
PEAKS = np.array([35 / 16, 84 / (5 * np.sqrt(5)), 52.5])


def motion_limits(speed, ramp=1.0):
    speed = bounded(speed, 0.05, MAX_SPEED, "Speed")
    ramp = bounded(ramp, 0.1, 1, "Ramp")
    # Higher arm speed does not increase acceleration, jerk, or gripper speed.
    return (np.minimum(VELOCITY * speed, MAX_VELOCITY),
            ACCELERATION * min(speed, 1) * ramp,
            JERK * min(speed, 1) * ramp)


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


def edge_timing(delta, limits):
    distance = np.abs(delta)
    constraints = [0.25, *[
        float(np.max((peak * distance / limit) ** (1 / order)))
        for order, (peak, limit) in enumerate(zip(PEAKS, limits), 1)
    ]]
    duration = max(constraints)
    peaks = [distance * peak / duration**order
             for order, peak in enumerate(PEAKS, 1)]
    return duration, ("minimum duration", "velocity", "acceleration", "jerk")[
        int(np.argmax(constraints))], peaks
