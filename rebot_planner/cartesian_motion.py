"""Continuous joint curves along a Cartesian stroke, with bounded retiming.

IK samples define a smooth path in normalized Cartesian progress. A single
septic time law traverses that path; internal IK points are not motion stops.
Export local polynomial coefficients so preview and hardware use the same curve.
"""
from bisect import bisect_left

import numpy as np
from scipy.interpolate import PPoly, make_interp_spline

from .model import LOWER, UPPER
from .motion import CRUISE_PEAKS, PEAKS, cruise, derivatives, septic


class CannotPass(ValueError):
    """The joint limits do not allow this stroke to pass its shared waypoint at speed."""


def cruise_timing(bounds, limits, cruise_s, ramp_s, moving=None):
    """Shortest (duration, ramp fraction, peaks) of a stroke that spends ``cruise_s`` at its
    capped speed (stroke length / speed) and ramps over at least ``ramp_s``, or None when
    the joint limits need longer ramps than the stroke has. A stroke ``moving`` at its start
    or end has one ramp: it is half of the rest-to-rest law of a stroke twice as long."""
    halves = 2 if moving else 1
    cruise_s *= halves
    def timing(ramp):
        duration = cruise_s + ramp
        a = ramp / duration
        duration /= halves
        v, acc, j = 1 / (1 - a), CRUISE_PEAKS[0] / (a * (1 - a)), CRUISE_PEAKS[1] / (a**2 * (1 - a))
        acc, j = acc / halves, j / halves**2
        d1, d2, d3 = bounds
        peaks = [d1 * v / duration, (d2 * v**2 + d1 * acc) / duration**2,
                 (d3 * v**3 + 3 * d2 * v * acc + d1 * j) / duration**3]
        return all(np.all(p <= limit) for p, limit in zip(peaks, limits)), (duration, a, peaks)
    if ramp_s > cruise_s:
        return None
    fits, result = timing(ramp_s)
    if fits:
        return result
    low, high = ramp_s, cruise_s
    fits, result = timing(high)
    if not fits:
        return None
    for _ in range(40):
        middle = (low + high) / 2
        fits, candidate = timing(middle)
        if fits:
            high, result = middle, candidate
        else:
            low = middle
    return result


def path_progress(piece, u):
    """Path progress and its three derivatives in normalized time, by the piece's time law."""
    moving = piece.get("cruise_moving")
    if moving:  # Half of the rest-to-rest law, at full speed at its moving end.
        p, v, a, j = cruise(u / 2 if moving == "end" else (1 + u) / 2, piece["cruise_ramp"])
        return 2 * p - (moving == "start"), v, a / 2, j / 4
    if "cruise_ramp" in piece:
        return cruise(u, piece["cruise_ramp"])
    return (float(septic(u)), *derivatives(u))


def build_cartesian_motion(path, limits, minimum_duration, cruise_law=None):
    """``cruise_law`` is (seconds at the capped speed, ramp seconds[, moving end]). It replaces
    the septic time law when it is quicker and stays inside the joint limits. A stroke that
    is moving at its ``start`` or ``end`` has no other law: it raises CannotPass instead."""
    values = np.asarray(path, dtype=float)
    progress = np.linspace(0, 1, len(values))
    degree = min(5, len(values) - 1)
    # Short strokes use one global polynomial. Longer ones use a quintic
    # interpolating spline (C4), so velocity, acceleration AND jerk are continuous.
    knots = [0.] * (degree + 1) + [1.] * (degree + 1) if len(values) <= 6 else None
    spline = make_interp_spline(progress, values, k=degree, t=knots)
    constant = np.all(values == values[0], axis=0)
    bounds = []
    for order in range(1, 4):
        if order <= degree:
            derivative = spline.derivative(order)
            # B-spline basis functions are nonnegative and sum to one. These
            # control-point bounds cover all progress values, not a sampled grid.
            bound = np.max(np.abs(derivative.c[:len(derivative.t) - derivative.k - 1]), axis=0)
        else:
            bound = np.zeros(7)
        bound[constant] = 0
        bounds.append(bound)
    d1, d2, d3 = bounds
    v, a, j = PEAKS
    normalized_peaks = [d1 * v, d2 * v**2 + d1 * a,
                        d3 * v**3 + 3 * d2 * v * a + d1 * j]
    constraints = [minimum_duration, *[
        float(np.max((peak / limit) ** (1 / order)))
        for order, (peak, limit) in enumerate(zip(normalized_peaks, limits), 1)
    ]]
    duration = max(constraints) * (1 + 1e-12)
    peaks = [peak / duration**order for order, peak in enumerate(normalized_peaks, 1)]
    limiting = ("minimum duration", "velocity", "acceleration", "jerk")[int(np.argmax(constraints))]
    steady = cruise_timing(bounds, limits, *cruise_law) if cruise_law else None
    moving = cruise_law[2] if cruise_law and len(cruise_law) > 2 else None
    if moving and steady is None:
        raise CannotPass("Joint limits do not allow passing this waypoint at speed")
    if steady is not None and (moving or steady[0] < duration):
        duration, cruise_ramp, peaks = steady
        limiting = "minimum duration"
    else:
        steady = None
    polynomials = [PPoly.from_spline((spline.t, spline.c[:, joint], degree)) for joint in range(7)]
    sections = []
    for i, (start, end) in enumerate(zip(spline.t, spline.t[1:])):
        if end <= start:
            continue
        width = end - start
        coefficients = np.stack([p.c[:, i] for p in polynomials], axis=1)
        coefficients *= width ** np.arange(degree, -1, -1)[:, None]
        coefficients[:, constant] = 0
        coefficients[-1, constant] = values[0, constant]
        # Reject between-waypoint overshoot at polynomial extrema, including
        # limits that a time-sampled check alone could miss.
        for joint in range(7):
            polynomial = np.polynomial.Polynomial(coefficients[::-1, joint])
            roots = polynomial.deriv().roots()
            points = [0., 1., *[r.real for r in roots if abs(r.imag) < 1e-9 and 0 < r.real < 1]]
            positions = polynomial(points)
            if (not np.all(np.isfinite(positions)) or np.any(positions < LOWER[joint] - 1e-9)
                    or np.any(positions > UPPER[joint] + 1e-9)):
                raise ValueError("Smooth Cartesian path exceeds joint limits between waypoints")
        sections.append({"start": float(start), "end": float(end),
                         "coefficients": coefficients.tolist()})
    return {
        "q0": values[0].tolist(), "q1": values[-1].tolist(),
        "cartesian_spline": sections,
        "limiting": limiting,
        **({"cruise_ramp": cruise_ramp} if steady is not None else {}),
        **({"cruise_moving": moving} if moving else {}),
        "peaks": dict(zip(("velocity", "acceleration", "jerk"), [p.tolist() for p in peaks])),
    }, duration, d1


def sample_cartesian_path(sections, progress):
    index = min(len(sections) - 1, bisect_left(sections, progress, key=lambda p: p["end"]))
    section = sections[index]
    width = section["end"] - section["start"]
    x = np.clip((progress - section["start"]) / width, 0, 1)
    q, v, a, j = (np.zeros(7) for _ in range(4))
    # Horner evaluation of position and its three progress derivatives.
    for coefficient in section["coefficients"]:
        j = j * x + 3 * a
        a = a * x + 2 * v
        v = v * x + q
        q = q * x + coefficient
    return q, v / width, a / width**2, j / width**3


def sample_cartesian_piece(piece, u):
    duration = piece["end"] - piece["start"]
    progress, v, a, j = path_progress(piece, u)
    q, q1, q2, q3 = sample_cartesian_path(piece["cartesian_spline"], progress)
    if (u <= 0 and piece.get("cruise_moving") != "start") or (u >= 1 and piece.get("cruise_moving") != "end"):
        return np.array(piece["q0" if u <= 0 else "q1"]), np.zeros(7), np.zeros(7), np.zeros(7)
    return (q, q1 * v / duration, (q2 * v**2 + q1 * a) / duration**2,
            (q3 * v**3 + 3 * q2 * v * a + q1 * j) / duration**3)
