"""External-force guard for live sessions: pure numpy, no I/O, no FK, no planning.

Units and sign conventions (all model coordinates, J1-J6 only):

- ``tau``: measured joint torque in N·m, ``tau = model_sign[:6] * torque_nm[:6]``
  where ``torque_nm`` is the drive-reported torque in the raw motor frame.
- ``baseline``: the torque expected without contact, N·m, same frame. The caller
  supplies it per tick: model baseline = unslewed modeled gravity (worker rigid
  gravity + gravity_bias) + moving friction for the commanded velocity; recorded
  baseline = model baseline + ``lookup(residual, s)``.
- ``d = tau - baseline``: the unexplained (external) joint torque, N·m.
- ``p_map``: the 3x6 force map from ``GravityModel.force_map`` (1/m), base frame.
  ``f = p_map @ d`` is the force in N, robot base frame, that the TCP exerts on its
  surroundings (tau = J^T f is the motor torque that pushes with f). An external
  force pushing on the tool gives ``f`` of equal magnitude and opposite direction.
  Only the magnitude is compared with a threshold.
- ``v_cmd``: commanded joint velocity, rad/s (only its sign is used).
- ``s``: path progress of the active move, 0 at its start and 1 at its end.

The CAN thread calls ``ForceGuard.update`` once per control tick (measured at 50 Hz; live sessions
are refused above hardware.LIVE_MAX_CONTROL_HZ because the smoothing and debounce count ticks); it uses only small
fixed-size arrays and allocates nothing except the trip dict when it trips.
Recorded-pass binning (``PassRecorder.finalize``) belongs off the CAN thread.
"""
from dataclasses import dataclass
from datetime import datetime, timezone
import json
from sys import float_info

import numpy as np

# Rated load (not peak), J1–3 then J4–6. Shared with planned pushes.
# https://www.robstride.com/products/robStride06
# https://robstride.com/products/robStride00
RATED_NM = np.array([11., 11., 11., 5., 5., 5.])
# Peak (transient) torque, same order. RS06 36 N·m, RS00 14 N·m: RS06/RS00 user
# manuals p.3 (docs/wingman-docking-plan.md, "Available torque"), matching the drives'
# limitTorque registers. Only an explicit Dock line `peak_effort` row uses it
# (operator direction 2026-12-19); its stall and 5 s arrival timeouts bound the time.
PEAK_NM = np.array([36., 36., 36., 14., 14., 14.])
# Per-joint floors on |d| (N·m). They catch contact on a link that the TCP force map
# would mis-attribute. Model floors cover the free-air model residuals measured on
# 2026-12-03 (J2 up to ~2 N·m moving); recorded floors cover pass-to-pass repeatability.
MODEL_FLOORS_NM = np.array([1.5, 3.0, 2.5, 1.2, 0.8, 0.8])
RECORDED_FLOORS_NM = np.array([0.6, 1.0, 1.0, 0.35, 0.3, 0.3])
# Floors scale up proportionally when the item force exceeds these TCP forces (N).
MODEL_FORCE_REFERENCE_N = 15.
RECORDED_FORCE_REFERENCE_N = 8.


EWMA_ALPHA = 0.3
TRIP_TICKS = 3
MISSING_TICKS = 3
GRACE_S = 0.3
GRACE_FACTOR = 2.
VELOCITY_DEADBAND_RAD_S = 1e-3

BINS = 64
MIN_BIN_COVERAGE = 0.8
MIN_FINAL_PROGRESS = 0.98
# Short moves (few 50 Hz ticks) cannot fill 80% of 64 bins; they are accepted when
# their samples still span the whole path densely enough to interpolate.
SHORT_PASS_MIN_SAMPLES = 8
SHORT_PASS_MAX_START = 0.05
SHORT_PASS_MAX_GAP = 0.2
SPREAD_PERCENTILE = 90.
Q0_TOLERANCE_RAD = 1e-4
Q1_TOLERANCE_RAD = 1e-6
KEY_FIELDS = ('mode', 'speed', 'tool_identity', 'gravity_sha', 'hardware_sha', 'direction')


@dataclass(frozen=True)
class GuardSettings:
    """Thresholds for one move: TCP force (N), per-joint floors (N·m), baseline kind."""
    force_n: float
    floors_nm: np.ndarray
    baseline: str  # "model" or "recorded"


def contact_threshold(value):
    """An operator-selected trip setting, independent of commanded push."""
    if type(value) not in (int, float) or not 0 < value <= float_info.max:
        raise ValueError('Live contact force must be positive and finite')
    return float(value)


def settings_for(force_n, recorded):
    """Guard settings for an item force (N) with a model or recorded baseline.

    Floors are the model or recorded floors, scaled by force_n / 15 (model) or
    force_n / 8 (recorded) when force_n exceeds that reference, never scaled down.
    """
    force = contact_threshold(force_n)
    floors, reference = ((RECORDED_FLOORS_NM, RECORDED_FORCE_REFERENCE_N) if recorded
                         else (MODEL_FLOORS_NM, MODEL_FORCE_REFERENCE_N))
    floors = floors * max(1., force / reference)
    floors.setflags(write=False)
    return GuardSettings(force, floors, 'recorded' if recorded else 'model')


class ForceGuard:
    """Debounced contact detector for one executing move at a time.

    Per tick: ``d = tau - baseline``, ``e = alpha*d + (1-alpha)*e`` (alpha 0.3, seeded
    with the first d of the move). A tick violates when ANY of
    ``|p_map @ e| > force_n``, ``|e_j| > floor_j`` or ``|tau_j| > rated_j`` holds.
    Three consecutive violating ticks trip. For 0.3 s after ``start`` and after a
    commanded-velocity sign reversal on any joint (deadband 1e-3 rad/s) the force
    and floor thresholds are doubled; the rated ceiling is never relaxed.
    Without a force map only the joint floors and rated ceilings apply.
    With a recorded baseline the caller also passes the model baseline and model
    settings as ``ceiling``: the same rules then run on ``tau - model`` too, so a
    recorded baseline only ever tightens the guard (see ``update``).
    A tick with missing torque is skipped (neither counts toward nor clears the
    violation streak); three consecutive missing ticks trip "torque feedback missing".
    After a trip the guard is latched: further updates return None until ``start``.
    """

    def __init__(self, rated_nm=RATED_NM):
        self.rated = np.array(rated_nm, dtype=float)
        self._ewma = np.zeros(6)
        self._d = np.zeros(6)
        self._f = np.zeros(3)
        # Model-ceiling channel (recorded baselines only): same filter on tau - model.
        self._ewma_m = np.zeros(6)
        self._d_m = np.zeros(6)
        self._f_m = np.zeros(3)
        self._sign = np.zeros(6)
        self._last_sign = np.zeros(6)
        self.reset()

    def reset(self):
        """Disarm: no active move, readout empty, all debounce streaks cleared.

        The rated streak is cleared too, so a move's over-rated ticks never carry
        into the hold that follows a trip, halt or move end: a new phase needs its
        own three consecutive over-rated ticks (the ceiling itself is unchanged).
        """
        self.key = None
        self.active = False
        self.tripped = None
        self._seeded = self._seeded_m = False
        self._violations = self._missing = self._rated_count = 0
        self._grace_until = -np.inf
        self._last_sign[:] = 0.
        self._readout = None

    def start(self, now, key, grace=True):
        """Arm for a new move (any hashable/JSON key, e.g. the item id) at monotonic time now (s).

        grace=False arms without the start-of-move grace (short repeated moves such as
        nudges); velocity-reversal grace still applies.
        """
        self.reset()
        self.key = key
        self.active = True
        self._grace_until = float(now) + GRACE_S if grace else -np.inf

    def update(self, now, tau, baseline, p_map, v_cmd, settings, ceiling=None):
        """Process one tick; return None or a trip dict.

        tau: six measured model-frame torques (N·m) or None when any is missing.
        baseline: six expected torques (N·m); a non-finite baseline is handled like
        missing torque (reason "force baseline missing").
        p_map: (3, 6) force map or None; a wrong shape or non-finite result is
        treated as None (joint floors and rated ceilings only).
        v_cmd: six commanded joint velocities (rad/s) or None (treated as zero).
        settings: GuardSettings. Trip dict: {reason, force_n, force_vec_n[3],
        joint_nm[6] (filtered d), threshold_n, baseline}; force_n/force_vec_n are
        None without a force map and joint_nm is None if no torque was ever seen.
        ceiling: optional (model_baseline[6], model GuardSettings). With a recorded
        baseline the caller passes the model baseline and model thresholds here; the
        same filter, grace and debounce then also run on ``tau - model_baseline``
        against them, so a recorded baseline can only tighten the guard: a residual
        absorbed into a recorded pass (or an edited/imported one) can never let more
        TCP force or joint torque through than the model baseline would. Trip fields
        (force, joint_nm, threshold) describe the channel that tripped.
        """
        if not self.active or self.tripped is not None:
            return None
        if v_cmd is not None:
            v = np.asarray(v_cmd, dtype=float)[:6]
            np.sign(v, out=self._sign)
            self._sign[np.abs(v) <= VELOCITY_DEADBAND_RAD_S] = 0.
            if np.any(self._sign * self._last_sign < 0):
                self._grace_until = now + GRACE_S
            moving = self._sign != 0
            self._last_sign[moving] = self._sign[moving]
        grace = GRACE_FACTOR if now < self._grace_until else 1.
        # Saturate only derived values that overflow binary64. Keep the
        # operator's setting and debounce intact, including for JSON traces.
        force_threshold = min(settings.force_n * grace, float_info.max)
        tau = None if tau is None else np.asarray(tau, dtype=float)[:6]
        missing = None
        if tau is None or not np.isfinite(tau).all():
            missing = 'torque feedback missing'
        else:
            np.subtract(tau, baseline, out=self._d)
            if not np.isfinite(self._d).all():
                missing = 'force baseline missing'
            elif ceiling is not None:
                np.subtract(tau, ceiling[0], out=self._d_m)
                if not np.isfinite(self._d_m).all():
                    missing = 'force baseline missing'
        if missing is not None:
            self._missing += 1
            self._readout = {'force_n': None, 'threshold_n': force_threshold, 'ratio': None,
                             'baseline': settings.baseline, 'note': missing}
            if self._missing >= MISSING_TICKS:
                return self._trip(missing, None, force_threshold, settings,
                                  self._ewma if self._seeded else None)
            return None
        self._missing = 0
        if self._seeded:
            self._ewma *= 1. - EWMA_ALPHA
            self._ewma += EWMA_ALPHA * self._d
        else:
            self._ewma[:] = self._d
            self._seeded = True
        if p_map is not None:
            p_map = p_map if isinstance(p_map, np.ndarray) else np.asarray(p_map, dtype=float)
            if p_map.shape != (3, 6):
                p_map = None
        rated_ratio = np.abs(tau) / self.rated
        joint_ratio = np.abs(self._ewma) / (settings.floors_nm * grace)
        force = None
        if p_map is not None:
            np.dot(p_map, self._ewma, out=self._f)
            force = float(np.sqrt(self._f @ self._f))
            if not np.isfinite(force):
                force = None
        force_ratio = force / force_threshold if force is not None else 0.
        worst_rated = int(np.argmax(rated_ratio))
        worst_joint = int(np.argmax(joint_ratio))
        ratio = max(force_ratio, float(joint_ratio[worst_joint]), float(rated_ratio[worst_rated]))
        force_m = None
        force_ratio_m = joint_ratio_m = 0.
        if ceiling is not None:
            settings_m = ceiling[1]
            if self._seeded_m:
                self._ewma_m *= 1. - EWMA_ALPHA
                self._ewma_m += EWMA_ALPHA * self._d_m
            else:
                self._ewma_m[:] = self._d_m
                self._seeded_m = True
            ratios_m = np.abs(self._ewma_m) / (settings_m.floors_nm * grace)
            worst_joint_m = int(np.argmax(ratios_m))
            joint_ratio_m = float(ratios_m[worst_joint_m])
            if force is not None:
                np.dot(p_map, self._ewma_m, out=self._f_m)
                force_m = float(np.sqrt(self._f_m @ self._f_m))
                if np.isfinite(force_m):
                    force_ratio_m = force_m / (settings_m.force_n * grace)
                else:
                    force_m = None
            ratio = max(ratio, force_ratio_m, joint_ratio_m)
        self._readout = {'force_n': force, 'threshold_n': force_threshold, 'ratio': min(ratio, float_info.max),
                         'baseline': settings.baseline,
                         'note': None if force is not None else 'no force map: joint floors only'}
        if ratio <= 1.:
            self._violations = 0
            return None
        self._violations += 1
        if self._violations < TRIP_TICKS:
            return None
        if rated_ratio[worst_rated] > 1.:
            reason = (f'J{worst_rated + 1} torque {abs(tau[worst_rated]):.2f} N·m exceeds rated '
                      f'{self.rated[worst_rated]:g} N·m')
        elif force_ratio > 1.:
            reason = f'TCP force {force:.1f} N exceeds {force_threshold:g} N ({settings.baseline} baseline)'
        elif joint_ratio[worst_joint] > 1.:
            reason = (f'J{worst_joint + 1} external torque {abs(self._ewma[worst_joint]):.2f} N·m exceeds '
                      f'{settings.floors_nm[worst_joint] * grace:.2f} N·m ({settings.baseline} baseline)')
        else:  # Only the model ceiling is exceeded: report that channel.
            threshold_m = min(settings_m.force_n * grace, float_info.max)
            if force_ratio_m > 1.:
                reason = f'TCP force {force_m:.1f} N exceeds {threshold_m:g} N (model ceiling)'
            else:
                reason = (f'J{worst_joint_m + 1} external torque {abs(self._ewma_m[worst_joint_m]):.2f} N·m '
                          f'exceeds {settings_m.floors_nm[worst_joint_m] * grace:.2f} N·m (model ceiling)')
            return self._trip(reason, force_m, threshold_m, settings, self._ewma_m, self._f_m)
        return self._trip(reason, force, force_threshold, settings, self._ewma)

    def _trip(self, reason, force, threshold, settings, joint, vector=None):
        vector = self._f if vector is None else vector
        self.tripped = {'reason': reason, 'force_n': force,
                        'force_vec_n': vector.tolist() if force is not None else None,
                        'joint_nm': joint.tolist() if joint is not None else None,
                        'threshold_n': threshold, 'baseline': settings.baseline}
        return dict(self.tripped)

    def readout(self):
        """Latest tick: {force_n, threshold_n, ratio, baseline, note}.

        ratio is the largest value/threshold over all trip conditions of that tick
        (TCP force, joint floors, rated ceilings and, with a recorded baseline, the
        model-ceiling force and floors); > 1 means the tick violated. force_n and
        threshold_n describe the active baseline's own TCP-force check.
        note explains a missing force (no force map, or missing torque), else None.
        All values are None before the first tick of a move.
        """
        if self._readout is None:
            return {'force_n': None, 'threshold_n': None, 'ratio': None, 'baseline': None, 'note': None}
        return dict(self._readout)

    def rated_trip(self, tau):
        """Rated-ceiling check usable in any mode (hold, guide), independent of start().

        Returns a trip dict after three consecutive ticks with any |tau_j| > rated_j,
        else None. A missing torque (None/non-finite) leaves the streak unchanged.
        """
        if tau is None:
            return None
        tau = np.asarray(tau, dtype=float)[:6]
        if not np.isfinite(tau).all():
            return None
        ratio = np.abs(tau) / self.rated
        joint = int(np.argmax(ratio))
        if ratio[joint] <= 1.:
            self._rated_count = 0
            return None
        self._rated_count += 1
        if self._rated_count < TRIP_TICKS:
            return None
        self._rated_count = 0
        return {'reason': f'J{joint + 1} torque {abs(tau[joint]):.2f} N·m exceeds rated {self.rated[joint]:g} N·m',
                'force_n': None, 'force_vec_n': None, 'joint_nm': tau.tolist(),
                'threshold_n': None, 'baseline': None}


class PassRecorder:
    """Preallocated (progress, d) samples of one forward move for a recorded baseline.

    add() is CAN-thread safe in cost: it writes into fixed arrays and never grows.
    finalize() bins the samples (vectorised numpy) and belongs off the CAN thread.
    """

    def __init__(self, capacity=3000):
        self.capacity = int(capacity)
        self._s = np.zeros(self.capacity)
        self._d = np.zeros((self.capacity, 6))
        self.count = 0
        self.dropped = 0
        self.reason = ''

    def reset(self):
        self.count = self.dropped = 0
        self.reason = ''

    def add(self, s, d):
        """Store progress s (0..1) and six residual torques d (N·m, tau - model baseline).

        Returns False (and counts a dropped sample) when full or non-finite.
        """
        n = self.count
        if n >= self.capacity:
            self.dropped += 1
            return False
        self._s[n] = s
        self._d[n] = d
        if not (np.isfinite(self._s[n]) and np.isfinite(self._d[n]).all()):
            self.dropped += 1
            return False
        self.count = n + 1
        return True

    def finalize(self, key, bins=BINS, floors=MODEL_FLOORS_NM):
        """Bin the pass into a baseline dict, or None (reason in self.reason).

        Per bin over s in [0, 1]: residual = median d, spread = 90th percentile of
        |d - median|. Empty bins are linearly interpolated over bin centers (held
        constant beyond the first/last filled bin). Refused when the pass never
        reached s >= 0.98, any sample was dropped, any binned |residual_j| exceeds
        floors_j (default: model floors), or coverage is too sparse: fewer than 80%
        of bins have samples, unless the pass is a short move with at least 8
        samples, the first s <= 0.05 and no gap between consecutive s above 0.2.
        """
        n = self.count
        if self.dropped:
            self.reason = f'{self.dropped} samples were dropped'
            return None
        if n == 0:
            self.reason = 'no samples'
            return None
        s = np.clip(self._s[:n], 0., 1.)
        d = self._d[:n]
        if s.max() < MIN_FINAL_PROGRESS:
            self.reason = f'pass ended at progress {s.max():.3f}'
            return None
        index = np.minimum((s * bins).astype(int), bins - 1)
        order = np.argsort(index, kind='stable')
        index, d = index[order], d[order]
        filled, starts = np.unique(index, return_index=True)
        if len(filled) < MIN_BIN_COVERAGE * bins:
            ordered = np.sort(s)
            gap = float(np.diff(ordered).max()) if n > 1 else 1.
            if n < SHORT_PASS_MIN_SAMPLES or ordered[0] > SHORT_PASS_MAX_START or gap > SHORT_PASS_MAX_GAP:
                self.reason = (f'only {len(filled)} of {bins} progress bins have samples '
                               f'({n} samples, first s {ordered[0]:.3f}, largest gap {gap:.3f})')
                return None
        residual = np.empty((len(filled), 6))
        spread = np.empty((len(filled), 6))
        for k, rows in enumerate(np.split(d, starts[1:])):
            residual[k] = np.median(rows, axis=0)
            spread[k] = np.percentile(np.abs(rows - residual[k]), SPREAD_PERCENTILE, axis=0)
        centers = (np.arange(bins) + .5) / bins
        known = centers[filled]
        residual = np.column_stack([np.interp(centers, known, residual[:, j]) for j in range(6)])
        spread = np.column_stack([np.interp(centers, known, spread[:, j]) for j in range(6)])
        over = np.abs(residual) > np.asarray(floors, dtype=float)
        if over.any():
            joint = int(np.argmax(over.any(axis=0)))
            self.reason = f'J{joint + 1} recorded residual exceeds the model floor'
            return None
        self.reason = ''
        return {'version': 1, 'key': json.loads(json.dumps(key, allow_nan=False)), 'bins': bins,
                'residual_nm': residual.tolist(), 'spread_nm': spread.tolist(),
                'source': 'recorded pass ' + datetime.now(timezone.utc).isoformat(timespec='seconds')}


def _key_vector(key, name):
    value = np.asarray(key.get(name), dtype=float)
    if value.shape != (7,) or not np.isfinite(value).all():
        raise ValueError(f'Baseline key {name} needs seven finite joint values')
    return value


def validate_baseline(obj, key, floors=MODEL_FLOORS_NM):
    """Return the (64, 6) residual array of a recorded baseline that matches key.

    key is the planned move's key: {q0[7], q1[7], mode, speed, tool_identity,
    gravity_sha, hardware_sha, direction}. q0 must match within 1e-4 rad, q1 within 1e-6 rad
    (all seven entries: callers normalise J7, e.g. 0 for Wingman), the other fields
    exactly (speed within 1e-9). Every |residual_j| must be <= floors_j (pass the
    MODEL floors). Raises ValueError otherwise.

    This per-joint box bounds each joint but not the TCP force the residual implies
    (|P @ residual| can exceed the model force threshold inside it). That bound is
    enforced at run time instead: ``ForceGuard.update`` applies the model baseline
    and model thresholds as a ``ceiling`` whenever a recorded baseline is active.
    """
    if not isinstance(obj, dict) or obj.get('version') != 1:
        raise ValueError('Recorded baseline needs version 1')
    if obj.get('bins') != BINS:
        raise ValueError(f'Recorded baseline needs {BINS} bins')
    try:
        residual = np.asarray(obj.get('residual_nm'), dtype=float)
        spread = np.asarray(obj.get('spread_nm'), dtype=float)
    except (TypeError, ValueError):
        raise ValueError('Recorded baseline arrays are malformed') from None
    if residual.shape != (BINS, 6) or spread.shape != (BINS, 6):
        raise ValueError(f'Recorded baseline needs {BINS}x6 residual and spread arrays')
    if not np.isfinite(residual).all() or not np.isfinite(spread).all() or np.any(spread < 0):
        raise ValueError('Recorded baseline values must be finite (spread non-negative)')
    stored = obj.get('key')
    if not isinstance(stored, dict) or not isinstance(key, dict):
        raise ValueError('Recorded baseline key is missing')
    try:
        if np.any(np.abs(_key_vector(stored, 'q0') - _key_vector(key, 'q0')) > Q0_TOLERANCE_RAD):
            raise ValueError('Recorded baseline start pose differs from this move')
        if np.any(np.abs(_key_vector(stored, 'q1') - _key_vector(key, 'q1')) > Q1_TOLERANCE_RAD):
            raise ValueError('Recorded baseline end pose differs from this move')
    except TypeError:
        raise ValueError('Recorded baseline key poses are malformed') from None
    for name in KEY_FIELDS:
        a, b = stored.get(name), key.get(name)
        if name == 'speed':
            same = (type(a) in (int, float) and type(b) in (int, float)
                    and np.isfinite(a) and abs(a - b) <= 1e-9)
        else:
            same = a is not None and a == b
        if not same:
            raise ValueError(f'Recorded baseline {name} differs from this move')
    limit = np.asarray(floors, dtype=float)
    if np.any(np.abs(residual) > limit):
        joint = int(np.argmax(np.any(np.abs(residual) > limit, axis=0)))
        raise ValueError(f'Recorded baseline J{joint + 1} residual exceeds the model floor')
    return residual


def lookup(residual, s, out=None):
    """Residual (N·m, six joints) at progress s, linear between bin centers.

    Bin k's center is (k + 0.5) / bins; s before the first or after the last center
    returns that end bin. out: optional (6,) array to write into (no allocation).
    """
    bins = residual.shape[0]
    if bins == 1:
        if out is None:
            return residual[0].copy()
        out[:] = residual[0]
        return out
    x = min(max(float(s), 0.), 1.) * bins - .5
    i = min(max(int(np.floor(x)), 0), bins - 2)
    t = min(max(x - i, 0.), 1.)
    if out is None:
        return residual[i] * (1. - t) + residual[i + 1] * t
    np.multiply(residual[i], 1. - t, out=out)
    out += residual[i + 1] * t
    return out
