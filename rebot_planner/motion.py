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


# Exact maxima of the ramp's acceleration and jerk, 30x^2(1-x)^2 and 60x(1-x)(1-2x).
CRUISE_PEAKS = 15 / 8, 10 / np.sqrt(3)


def cruise(u, a):
    """Rest-to-rest progress with a constant-speed middle: speed ramps up over the
    first fraction ``a`` of the time and down over the last (0 < a <= 0.5), with
    continuous jerk. Returns progress and its three derivatives at time ``u``."""
    x = min(u, 1 - u) / a
    speed = 1 / (1 - a)
    if x >= 1:
        return .5 + (u - .5) * speed, speed, 0., 0.
    value = speed * a * x**4 * (2.5 + x * (-3 + x))
    velocity = speed * x**3 * (10 + x * (-15 + 6 * x))
    acceleration = speed / a * 30 * x**2 * (1 - x)**2
    jerk = speed / a**2 * 60 * x * (1 - x) * (1 - 2 * x)
    return (value, velocity, acceleration, jerk) if u <= .5 else (1 - value, velocity, -acceleration, jerk)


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


# Septic with end velocities (zero acceleration and jerk at both ends), for
# blending consecutive joint moves (plan_sequence ``blend``). Position over the
# normalized time u in [0, 1] is
#     q(u) = q0 + delta * S(u) + V0 * H0(u) + V1 * H1(u),   V = velocity * duration,
# where S is the septic above and H0/H1 carry the boundary velocities. With each
# joint's normalized end slope V / delta in [0, 1] (blend_junction_velocity never
# passes a joint faster than its own segment's average) the curve is monotone
# between q0 and q1 and its velocity, acceleration and jerk peaks never exceed the
# rest-to-rest PEAKS, so edge_timing's durations and limits stay valid unchanged.
# Coefficients are ascending powers of u.
SEPTIC_COEFFICIENTS = np.array([0., 0., 0., 0., 35., -84., 70., -20.])
START_VELOCITY_COEFFICIENTS = np.array([0., 1., 0., 0., -20., 45., -36., 10.])
END_VELOCITY_COEFFICIENTS = np.array([0., 0., 0., 0., -15., 39., -34., 10.])
_HERMITE = np.stack([SEPTIC_COEFFICIENTS, START_VELOCITY_COEFFICIENTS, END_VELOCITY_COEFFICIENTS])
_HERMITE_DERIVATIVES = [_HERMITE]
for _ in range(3):
    _HERMITE_DERIVATIVES.append(_HERMITE_DERIVATIVES[-1][:, 1:] * np.arange(1, _HERMITE_DERIVATIVES[-1].shape[1]))


def blended_septic(q0, q1, v0, v1, duration, u):
    """Position, velocity, acceleration and jerk at normalized time ``u`` of a
    septic from q0 to q1 that starts at v0 and ends at v1 (rad/s)."""
    q0 = np.asarray(q0, dtype=float)
    weights = np.stack([np.asarray(q1, dtype=float) - q0,
                        np.asarray(v0, dtype=float) * duration,
                        np.asarray(v1, dtype=float) * duration])
    values = []
    for order, coefficients in enumerate(_HERMITE_DERIVATIVES):
        basis = np.polynomial.polynomial.polyval(u, coefficients.T)  # (3,) at scalar u
        values.append(basis @ weights / duration**order)
    values[0] = q0 + values[0]
    return tuple(values)


def blend_junction_velocity(a, b):
    """Joint velocity through the junction where piece ``a`` ends and ``b`` starts.

    A joint passes through at the smaller of the two pieces' average speeds when
    it keeps its direction, and stops when it reverses or either piece holds it
    still. The finger slot (index 6) always stops.
    """
    average_a = (np.asarray(a["q1"], dtype=float) - a["q0"]) / (a["end"] - a["start"])
    average_b = (np.asarray(b["q1"], dtype=float) - b["q0"]) / (b["end"] - b["start"])
    through = (np.sign(average_a) == np.sign(average_b)) & (average_a != 0) & (average_b != 0)
    velocity = np.where(through, np.sign(average_a) * np.minimum(np.abs(average_a), np.abs(average_b)), 0.)
    velocity[6:] = 0.
    return velocity
