"""Explicitly enabled MotorBridge driver. Never opens CAN on import/startup.

All bus operations belong to one worker. STOP sets an event without waiting
for a UI request, planner lock, or CAN I/O lock. No network configuration.
"""

import fcntl
import hashlib
import importlib.metadata
from copy import deepcopy
from collections import OrderedDict, deque
import json
import math
import plistlib
import secrets
import socket
import subprocess
import sys
import threading
import time
from time import process_time, thread_time

import numpy as np

from .collision_monitor import CollisionMonitor, GravityPoseLag, pose_lag
from .jog_stream import JogStream, INPUT_TIMEOUT, LIVE_DEFAULT_FORCE_N
from .force_guard import (ForceGuard, PassRecorder, settings_for, lookup, validate_baseline, MODEL_FLOORS_NM,
                          MODEL_FORCE_REFERENCE_N)
from .control_timing import ControlTiming
from .command_limits import motor_position_window
from .model import LOWER, ROOT, UPPER, PROFILE, bounded, vector, validate_limits, tool_name, TOOLS
from .motion import MAX_VELOCITY
from . import docking
from .planning import (ForceMoveSchedule, ForceMoveStalled, plan_start_alignment, sample_plan_state,
                       DOCK_AXIS_TOLERANCE_M, CARTESIAN_ANGULAR_TOLERANCE_RAD)
from .trace import MotionTrace
from .joint_recording import JointRecording
from . import joint_recording
from .gravity import load_profile, identity as gravity_identity, EndpointAccuracy, TeachingTransition, gravity_bias
from .tool_loads import tool_scene, tool_context, validate_context, same_installed_tool, identity as load_identity, require_carried_load, DOCK_SETTLE_TIMEOUT_S


class SupportPause(RuntimeError):
    """Recoverable software stop: retain power; never attempt an automatic route."""


class ControlLoopOverrun(RuntimeError):
    """Timing interruption, distinct from a failed drive or invalid feedback."""

    def __init__(self, tick, observed, stage):
        super().__init__('Control loop overrun')
        self.tick, self.observed, self.stage = tick, observed, stage


ADAPTER_LOST = 'CAN adapter unplugged. Plug it in, then Connect.'
ADAPTER_CHECK_S = 2.

TORQUE_FEEDBACK_NOTE = "Reported motor output torque estimate in N·m. Jaw force is unmeasured."
TIMING_HOLD_REASON = 'Control timing interrupted; motion cancelled. Fixed powered hold requested.'


# Existing running-controller cutoff, also used when authorizing a continuation.
# Initial motor enable has a separate, tighter start-pose check below.
TRACKING_TOLERANCE = np.array([0.18] * 6 + [0.004])
HOLD_TARGET_TOLERANCE = np.array([0.015] * 6 + [0.0005])
# Feedback within this band past a recorded limit is the arm resting on its
# stop (e.g. J3 compressing the folded-Home bumper ~0.03°), not a pose beyond it.
LIMIT_FEEDBACK_TOLERANCE = np.array([0.002, 0.003, 0.002, 0.002, 0.002, 0.002, 0.00005])
# J2's released folded-Home rest varies: -0.009 to -0.011 rad on 2026-12-02..04,
# -0.019 to -0.028 on 2026-12-17..27 (saved traces and rejected starts in
# server.log), while its recorded lower limit is one hand sweep's -0.01896.
# The lowest rest is 0.0089 past that limit. Command limits are unchanged.
LIMIT_FEEDBACK_TOLERANCE_LOWER = np.array([0.002, 0.012, 0.002, 0.002, 0.002, 0.002, 0.00005])
HOLD_SLOPE_LIMIT = np.array([0.01] * 6 + [0.0005])
HOLD_RANGE_LIMIT = np.array([0.003] * 6 + [0.0003])
# Base-joint (J1) Coulomb friction feedforward, applied only while the
# trajectory commands J1 velocity. The 2026-12-01 ±30 mm Delta-Y trace showed
# J1 needs ~0.56 N·m (median) to keep sliding and ~0.8 N·m to break away; at
# kp 50 that stick-slip left J1 ~0.9° behind and bent straight TCP paths.
# 0.5 N·m stays below breakaway, so it cannot drive J1 on its own. It is
# smoothed by tanh(v / scale) and is exactly zero at rest, so holds, stops,
# teaching and cached powered-hold commands carry no friction torque.
# J2/J3 (2026-12-02 traces at kp 150): moving lag fits ~0.07 N·m Coulomb plus
# ~1.4–1.6 N·m·s/rad viscous on J2, and ~0.2–0.25 N·m total on J3 at typical
# speeds. Values are set slightly below those fits to avoid overcompensation.
# MOVING_FRICTION_NM applies while a joint moves in the positive model
# direction; MOVING_FRICTION_NEGATIVE_NM while it moves negative. J3 is
# asymmetric: a 2026-12-02 free-air ±30 mm Y trace (J1 ≈ -46°) tracked within
# ~0.01° moving positive at 0.2 N·m, but lagged 0.15–0.25° (≈0.4–0.6 N·m at
# kp 150) moving negative, ending each -Y stroke ~1 mm off the line. 0.55 N·m
# then led by ~0.05° on a free-air square, so 0.4 N·m is used.
MOVING_FRICTION_NM = np.array([0.5, 0.07, 0.2, 0., 0., 0., 0.])
MOVING_FRICTION_NEGATIVE_NM = np.array([0.5, 0.07, 0.4, 0., 0., 0., 0.])
MOVING_VISCOUS_NM_S_RAD = np.array([0., 1.2, 0., 0., 0., 0., 0.])
MOVING_FRICTION_VELOCITY_RAD_S = 0.01
# Never let friction feedforward dominate at high joint speeds.
MOVING_FRICTION_LIMIT_NM = 0.8


def moving_friction(velocity):
    """Model-coordinate friction feedforward for a commanded joint velocity."""
    velocity = np.asarray(velocity, dtype=float)
    coulomb = np.where(velocity < 0, MOVING_FRICTION_NEGATIVE_NM, MOVING_FRICTION_NM)
    effort = (coulomb * np.tanh(velocity / MOVING_FRICTION_VELOCITY_RAD_S)
              + MOVING_VISCOUS_NM_S_RAD * velocity)
    return np.clip(effort, -MOVING_FRICTION_LIMIT_NM, MOVING_FRICTION_LIMIT_NM)


# Drive torque ripple (2026-12-02): J1–J3 each showed a repeatable ~0.2 N·m torque
# ripple 126 times per output revolution (2.857°; consistent with the drives'
# electrical period through the gearbox), which made slow Cartesian moves wobble
# at 2–4 Hz. Not felt by hand with motors off, so it is not passive cogging.
# Optional `torque_ripple` in the local hardware profile holds Fourier
# coefficients fitted from slow powered sweeps. It is feedforward on the
# commanded angle only, faded with commanded velocity like friction, so holds,
# stops and teaching carry none of it. It is disabled if model_offset changed.
# Bounds against a bad fit. Raised from 0.4/0.3 on 2026-12-06: 200 Hz sweeps fitted
# with scripts/fit_torque_ripple.py (planned-acceleration inertia, filtered
# regressors) put the first-harmonic ripple at ~0.41 N·m on J1/J2 (0.29 on J3),
# about twice the 2026-12-02 values, whose method under-estimates (see the script).
RIPPLE_LIMIT_NM = 0.6
RIPPLE_COEFFICIENT_LIMIT_NM = 0.5


def torque_ripple_spec(config):
    """Validated ripple compensation from a hardware profile, or None if absent/stale."""
    spec = (config or {}).get('torque_ripple')
    if spec is None:
        return None
    cycles, harmonics, joints = spec.get('cycles_per_rev'), spec.get('harmonics'), spec.get('joints')
    if (not isinstance(cycles, int) or not 1 <= cycles <= 1000 or not isinstance(harmonics, int)
            or not 1 <= harmonics <= 5 or not isinstance(joints, list) or not 1 <= len(joints) <= 6):
        raise ValueError('torque_ripple needs cycles_per_rev, harmonics and per-joint coefficients')
    rows = []
    for joint in joints:
        row = [np.asarray(joint.get(key), dtype=float) for key in ('unsigned_nm', 'signed_nm')]
        if any(r.shape != (2 * harmonics,) or not np.all(np.isfinite(r))
               or np.any(np.abs(r) > RIPPLE_COEFFICIENT_LIMIT_NM) for r in row):
            raise ValueError(f'torque_ripple coefficients must be finite and within ±{RIPPLE_COEFFICIENT_LIMIT_NM} N·m')
        rows.append(row)
    offsets = spec.get('model_offset')
    if (not isinstance(offsets, list) or len(offsets) != len(rows)
            or any(abs(a - b) > 1e-9 for a, b in zip(offsets, config['model_offset']))):
        return None  # Encoder zero changed: the fitted phase no longer applies.
    return {'cycles': cycles, 'harmonics': harmonics, 'rows': rows}


def ripple_feedforward(spec, target, velocity, *, unsigned_at_rest=False):
    """Model-coordinate ripple cancellation at the commanded angle; zero at rest.

    unsigned_at_rest=True weights the unsigned term 1 instead of |tanh(v/scale)|:
    the ripple the drive reports in its torque even at rest (the live force guard's
    expected torque). Sent commands always use the default.
    """
    effort = np.zeros(7)
    if spec is None:
        return effort
    target, velocity = np.asarray(target, dtype=float), np.asarray(velocity, dtype=float)
    orders = np.arange(1, spec['harmonics'] + 1)
    for j, (unsigned, signed) in enumerate(spec['rows']):
        phase = orders * spec['cycles'] * target[j]
        basis = np.ravel(np.column_stack([np.cos(phase), np.sin(phase)]))
        direction = np.tanh(velocity[j] / MOVING_FRICTION_VELOCITY_RAD_S)
        effort[j] = (1. if unsigned_at_rest else abs(direction)) * (unsigned @ basis) + direction * (signed @ basis)
    return np.clip(effort, -RIPPLE_LIMIT_NM, RIPPLE_LIMIT_NM)


# RobStride drive per joint (J1-J3 RS06, J4-J6 and the J7 gripper RS00) and the MIT
# kp/kd range motorbridge encodes for it. motorbridge clamps out-of-range gains silently
# (robstride/src/motor.rs), so a profile above these limits would not run as written.
def motor_model(joint):
    return "rs-06" if joint <= 3 else "rs-00"


MIT_GAIN_MAX = {"rs-06": (5000.0, 100.0), "rs-00": (500.0, 5.0)}


REPORT_OFFSET_LIMIT_NM = 0.5


def reported_torque_offset(config):
    """Six model-frame N·m to subtract from drive-reported torque, or zeros if absent.

    Profile ``reported_torque_offset``: {"nm": [6], "source": str}. The gravity profile is
    fitted to the commanded (MIT) holding torque; a drive whose torque report reads high
    by a fixed amount (J3 +0.23 N·m, 2026-12-06) needs that offset removed wherever the
    report is compared with the model (the Live force guard).
    """
    spec = (config or {}).get('reported_torque_offset')
    if spec is None:
        return np.zeros(6)
    if not isinstance(spec, dict) or set(spec) != {'nm', 'source'} or not isinstance(spec['source'], str) or not spec['source']:
        raise ValueError('reported_torque_offset needs nm (six values) and source')
    nm = np.asarray(spec['nm'], dtype=float)
    if nm.shape != (6,) or not np.all(np.isfinite(nm)) or np.any(np.abs(nm) > REPORT_OFFSET_LIMIT_NM):
        raise ValueError(f'reported_torque_offset needs six finite values within ±{REPORT_OFFSET_LIMIT_NM} N·m')
    return nm


def check_mit_gains(kp, kd):
    for i, (p, d) in enumerate(zip(kp, kd), start=1):
        kp_max, kd_max = MIT_GAIN_MAX[motor_model(i)]
        if p > kp_max or d > kd_max:
            raise ValueError(f"J{i} kp {p}/kd {d} exceed the {motor_model(i).upper()} MIT range "
                             f"(kp <= {kp_max:g}, kd <= {kd_max:g}); the drive would clamp them")


def geometry_pose(measured, joint_limits):
    """Measured pose for collision geometry. Overruns inside the limit noise band
    are the arm resting on its recorded stop and are projected onto it; larger
    overruns stay as measured so collision checks still see them. Tracking,
    hold checks, gravity and traces keep the raw measured pose. A live session's
    unload-to-measured hold (force trip, guide end) also uses it: a reading inside
    the band past a stop cannot be commanded, so the hold commands the stop itself."""
    measured = np.asarray(measured, dtype=float)
    lower, upper = validate_limits(joint_limits or PROFILE)
    clipped = np.clip(measured, lower, upper)
    inside = (measured >= lower - LIMIT_FEEDBACK_TOLERANCE_LOWER) & (measured <= upper + LIMIT_FEEDBACK_TOLERANCE)
    return np.where(inside, clipped, measured).tolist()


class _HoldPositionWindow:
    """Confirm rest from unique encoder reports, independent of noisy firmware velocity."""

    HISTORY_S = .35

    def __init__(self, count=7):
        # At 400 Hz a 64-sample buffer could never prove the required 0.2 s
        # of rest, leaving even a stationary Dock line pushing until timeout.
        history_size = math.ceil(self.HISTORY_S * max(CONTROL_RATES_HZ)) + 1
        self.samples = [deque(maxlen=history_size) for _ in range(count)]
        self.sequences = [None] * count

    def update(self, sequences, ages, positions, sampled_at):
        slopes, ranges, spans, counts = [], [], [], []
        for joint, history in enumerate(self.samples):
            sequence = sequences[joint]
            captured = sampled_at - ages[joint]
            if type(sequence) is not int or sequence < 0:
                history.clear()
                self.sequences[joint] = None
                return {"settled": False, "reason": f"J{joint+1} lacks sequenced position feedback"}
            previous = self.sequences[joint]
            if previous is not None and sequence < previous:
                history.clear()
            if previous != sequence:
                if history and captured <= history[-1][0]:
                    history.clear()
                history.append((captured, positions[joint]))
                self.sequences[joint] = sequence
            while history and sampled_at - history[0][0] > self.HISTORY_S:
                history.popleft()
            if (len(history) < 6 or sampled_at - history[-1][0] > .1
                    or history[-1][0] - history[0][0] < .2):
                # Continue collecting every joint, even before a full window exists.
                slopes.append(None)
                ranges.append(None)
                spans.append(history[-1][0] - history[0][0] if history else 0)
                counts.append(len(history))
                continue
            timestamps, values = np.asarray(history).T
            times = timestamps - timestamps.mean()
            slopes.append(float(np.dot(times, values - values.mean()) / np.dot(times, times)))
            ranges.append(float(np.ptp(values)))
            spans.append(float(timestamps[-1] - timestamps[0]))
            counts.append(len(history))
        complete = all(value is not None for value in slopes)
        settled = bool(complete and np.all(np.abs(slopes) <= HOLD_SLOPE_LIMIT[:len(slopes)])
                       and np.all(np.asarray(ranges) <= HOLD_RANGE_LIMIT[:len(ranges)]))
        return {"settled": settled, "reason": ("stable encoder window" if settled else
                "encoder motion exceeds hold limit" if complete else "collecting fresh encoder window"),
                "slope_rad_m_s": slopes, "range_rad_m": ranges,
                "span_s": spans, "unique_reports": counts}


def next_control_tick(tick, finished, period):
    """Skip expired deadlines instead of sending catch-up command bursts."""
    if finished - tick > 0.15:
        raise ControlLoopOverrun(tick, finished, 'cycle_end')
    return tick + max(1, math.floor((finished - tick) / period) + 1) * period


def wait_control_deadline(abort, deadline, clock=None, sleep=None):
    """Wait against monotonic time with release checks at <=1 ms intervals.

    CPython 3.11 on macOS implements Event.wait(timeout) with an absolute
    gettimeofday/pthread_cond_timedwait deadline. A wall-clock discontinuity can
    turn even a short wait into a long control outage. The powered worker
    supplies its session's native monotonic sleeper on macOS; other callers
    use relative sleeps. No busy spin or catch-up sends. Event.set remains
    nonblocking, and release is checked before each short wait.
    """
    clock = clock or time.monotonic
    sleep = sleep or time.sleep
    while not abort.is_set():
        remaining = deadline - clock()
        if remaining <= 0:
            return
        sleep(min(.001, remaining))


# Command update rates. Everything the powered loop times is in seconds (trajectory
# sampling, overrun, gravity slew, holds), except the live force guard, which
# smooths and debounces per tick (EWMA alpha 0.3, three consecutive ticks) and was
# measured at 50 Hz. It therefore runs on its own GUARD_PERIOD_S cadence whatever
# the command rate (_LiveControl), so its behaviour per second is the measured one.
# Live sessions are refused above LIVE_MAX_CONTROL_HZ. 400 Hz is an evaluation rate.
# Measured 2026-12-06 on the arm: one tick takes ~2.3-2.5 ms (p99 2.8 ms), ~1.9 ms of
# it six blocking MIT sends through the USB adapter, so 400 Hz (2.5 ms) skips late
# ticks rather than bursting. Loop timing is in every trace (control_stages,
# deadline_lateness, skipped_ticks).
CONTROL_RATES_HZ = (50, 100, 200, 400)
LIVE_MAX_CONTROL_HZ = 200
GUARD_PERIOD_S = 0.02        # the 50 Hz tick the force guard's filter and debounce were measured at
GUARD_PERIOD_SLACK_S = 0.0025  # ticks of a 50 Hz loop that arrive this early still count

# Live sessions (operator decisions 2026-12-03): force guard and recorded passes.
LIVE_PASS_POOL = 8          # preallocated PassRecorders (about 1.3 MB), reused
LIVE_RECORDINGS = 16        # finalized recorded passes kept per session (by item id)
LIVE_BACKOFF_DEFAULT_MM = 5.
# Live sessions have no collision checking (operator decision 2026-12-03); their force
# guard is model-based, so they need the Wingman gravity model. Other tools use
# Sequence (collision-checked) or plain controller jog.
LIVE_SUPPORT_REQUIRED = ('Live sessions need Wingman gravity support: with no collision checking, '
                         'their force guard uses the gravity model')


class _LiveControl:
    """CAN-thread state of one live session: force guard and recorded passes.

    Per tick it uses only small fixed-size numpy arrays and the latest gravity
    worker result: no FK, planning, file I/O or large allocation. PassRecorders
    are preallocated before motor enable; binning (finalize) and baseline
    validation run on request/jog-worker threads, never here. Live sessions
    require Wingman gravity support (Hardware.execute), so the guard is always
    model-based; a missing gravity result trips instead of moving unguarded.
    """

    REST_RATED_NOTE = 'rated torque exceeded at rest: holding the commanded pose'

    def __init__(self, model_sign, ripple_spec=None, report_offset=None):
        self.guard = ForceGuard()
        self.sign = np.asarray(model_sign[:6], dtype=float)
        # Subtracted from the drive's torque report so it compares with the model in commanded units.
        self.report_offset = np.zeros(6) if report_offset is None else np.asarray(report_offset, dtype=float)
        self.ripple_spec = ripple_spec
        self.free = deque(PassRecorder() for _ in range(LIVE_PASS_POOL))
        self.done = deque()           # (move_id, recorder) handed to request threads
        self.tau = np.zeros(6)
        # Model baseline: unslewed gravity + moving friction + drive ripple (the
        # unsigned part also at rest: static torque includes it, see the 2026-12-03 refit).
        self.model = np.zeros(6)
        self.baseline = np.zeros(6)   # baseline used by the guard (model or recorded)
        self.residual = np.zeros(6)
        self.d = np.zeros(6)
        self.key = None
        self.settings = self.recorded = self.recorder = self.note = self.ceiling = None
        self.progress = None
        self.last_s = -1.
        # An at-rest rated exceedance trips once, then stays latched (no re-trip,
        # no step-wise yield) until the torque falls back under the ceiling or a move starts.
        self.rest_rated = False
        self.idle = {'force_n': None, 'threshold_n': None, 'baseline': None, 'ratio': None,
                     'note': None, 'baseline_note': None}
        self.readout = self.idle
        self.guard_at = -np.inf   # last guard evaluation (GUARD_PERIOD_S cadence)

    def _guard_due(self, now):
        """True on the guard's own 50 Hz cadence: the EWMA and the consecutive-tick
        debounce keep their measured time constants at any command rate."""
        if now - self.guard_at < GUARD_PERIOD_S - GUARD_PERIOD_SLACK_S:
            return False
        self.guard_at = now
        return True

    def torque(self, torque_nm):
        """Model-frame J1-J6 torque (N·m), or None when any report is missing."""
        values = torque_nm[:6]
        if len(values) < 6 or any(value is None for value in values):
            return None
        self.tau[:] = values
        self.tau *= self.sign
        self.tau -= self.report_offset
        return self.tau

    def update(self, now, context, moving, tau, gravity, force_map, velocity, target):
        """One tick while the stream runs. Returns a trip dict or None.

        context: jog_stream.live_context(now); moving: the stream is executing motion
        (a plain jog or retrace without live context is guarded as key 'jog' with the
        model baseline and the default force). gravity: unslewed modeled gravity (6,).
        velocity/target: the previous tick's command (what the drive was executing
        when tau was sampled). A trip dict carrying hold='commanded' (at-rest rated
        exceedance) must hold the commanded pose; every other trip unloads to measured.
        """
        key = context['move_id'] if context is not None else ('jog' if moving else None)
        if key != self.key:
            self._finish()
            self.key = key
            if key is not None:
                if gravity is None:
                    # Unreachable while execute() requires gravity support; never move unguarded.
                    return {'reason': 'force guard unavailable: no gravity model', 'force_n': None,
                            'force_vec_n': None, 'joint_nm': None, 'threshold_n': None, 'baseline': None,
                            'no_backoff': 'force guard unavailable'}
                self._start(now, context)
        trip = None
        self.progress = context['progress'] if context is not None else None
        if self.guard.active:
            self.rest_rated = False
            # The baseline follows every tick (trace and readout stay current); only the
            # guard's filter/debounce step and the pass recording keep the 50 Hz cadence.
            np.add(gravity, moving_friction(velocity)[:6], out=self.model)
            if self.ripple_spec is not None:
                self.model += ripple_feedforward(self.ripple_spec, target, velocity, unsigned_at_rest=True)[:6]
            if self.recorded is not None:
                np.add(self.model, lookup(self.recorded, self.progress, out=self.residual), out=self.baseline)
            else:
                self.baseline[:] = self.model
            if not self._guard_due(now):
                return None
            # update() also enforces the rated ceiling while armed.
            trip = self.guard.update(now, tau, self.baseline, force_map, velocity, self.settings,
                                     ceiling=self.ceiling)
            if self.recorder is not None and tau is not None and self.guard.tripped is None:
                np.subtract(tau, self.model, out=self.d)
                if self.recorder.add(self.progress, self.d):
                    self.last_s = self.progress
            readout = self.guard.readout()
            readout['baseline_note'] = self.note
            self.readout = readout
            return trip
        if not self._guard_due(now):
            return None
        return self._rest_rated(tau)

    def _rest_rated(self, tau):
        """Rated ceiling at rest: one trip holding the commanded pose, then latched."""
        over = None
        if tau is not None and np.isfinite(tau).all():
            ratio = float(np.max(np.abs(tau) / self.guard.rated))
            over = ratio > 1.
            if not over:
                self.rest_rated = False
        rated = self.guard.rated_trip(tau)
        if over:
            self.readout = {**self.idle, 'ratio': ratio, 'note': self.REST_RATED_NOTE}
        elif over is False and self.readout is not self.idle:
            self.readout = self.idle
        if rated is None or self.rest_rated:
            return None
        self.rest_rated = True
        return {**rated, 'no_backoff': 'rated torque exceeded at rest', 'hold': 'commanded'}

    def rated(self, tau, reason, now):
        """Rated-ceiling check only (hand guiding); never backs off."""
        if self.key is not None:
            self._finish()
            self.key = None
        if not self._guard_due(now):
            return None
        trip = self.guard.rated_trip(tau)
        if trip is not None:
            trip['no_backoff'] = reason
            # The guide ends in a hold at measured; following at-rest ticks do not re-trip.
            self.rest_rated = True
        return trip

    def _start(self, now, context):
        kind = context['kind'] if context is not None else 'jog'
        # Nudges are short low-acceleration moves repeated back to back from the
        # commanded pose (held arrow keys): no start-of-move grace, or a whole nudge
        # would run at doubled thresholds. Velocity-reversal grace is unchanged.
        self.guard.start(now, self.key, grace=kind != 'nudge')
        self.guard_at = -np.inf   # a new move is evaluated on its first tick
        forward = context is not None and kind in ('goto', 'move', 'nudge') and context['direction'] == 1
        residual = context.get('baseline') if context is not None else None
        recorded = forward and isinstance(residual, np.ndarray)
        force_n = context['force_n'] if context is not None else LIVE_DEFAULT_FORCE_N
        # Back-off and rewind use model thresholds with the tripped/source move's force.
        self.settings = settings_for(force_n, recorded)
        # A recorded baseline only tightens the guard: the model baseline (updated in
        # place each tick) with model thresholds at >= 15 N runs alongside as a ceiling.
        self.ceiling = ((self.model, settings_for(max(force_n, MODEL_FORCE_REFERENCE_N), False))
                        if recorded else None)
        self.recorded = residual if recorded else None
        self.note = context.get('baseline_note') if context is not None else None
        if forward and kind in ('goto', 'move'):
            # Only forward tape steps are recorded: recorded baselines apply to goto and
            # move steps (_live_baseline), so a nudge pass would only take a pool slot.
            try:
                self.recorder = self.free.popleft()
            except IndexError:
                self.recorder = None  # Pool exhausted: this pass is not recorded.
            else:
                self.recorder.reset()
                self.last_s = -1.

    def _finish(self):
        recorder, self.recorder = self.recorder, None
        if recorder is not None:
            if recorder.count and self.last_s < 1.:
                # The move ended at rest at its end pose; close the pass at s = 1.
                recorder.add(1., self.d)
            self.done.append((self.key, recorder))
        self.guard.reset()
        self.settings = self.recorded = self.note = self.progress = self.ceiling = None
        self.readout = self.idle


class Hardware:
    def __init__(
        self, config_path=None, allow_execution=False, controller_factory=None, *, gravity_profile_path=None
    ):
        self.config = json.loads(config_path.read_text()) if config_path else None
        self.tool = tool_name((self.config or {}).get("tool", "gripper"))
        self.tool_scene = None
        self._tool_context = tool_context(self.tool)
        self._tool_identity = load_identity(None)
        self.tool_generation = secrets.token_hex(16)
        self.control_hz = (self.config or {}).get("control_hz", 50)
        self.setup_fingerprint = joint_recording.fingerprint(self.config)
        self.config_path = config_path
        self.allow_execution = allow_execution
        self.factory = controller_factory
        self.controller = None
        self.motors = []
        self.abort = threading.Event()
        self.support_pause = threading.Event()
        self.support_reason = ''
        self.timing_hold_latched = False
        self.control_timing = None
        self.support_health = None
        self.hold_commands = None
        self.hold_blocked_joints = set()
        self.gravity_profile_path = gravity_profile_path
        self.gravity_profile, self.gravity_status = load_profile(gravity_profile_path, self.config)
        self.support_enabled = False
        self.teaching_session = False
        self.jog_session = False
        self.live_session = False
        self.live_guide = None            # None | 'guide_transition' | 'guide' (CAN-owned)
        self._live_guide_request = None   # 'on' | 'off' | 'halt', consumed by the CAN worker
        self.live_guide_until = None
        self.live_guide_error = ''
        self.live_backoff_mm = LIVE_BACKOFF_DEFAULT_MM
        self._live = None
        self._live_gravity = None
        self._live_force_map = None
        self._live_hardware_sha = None    # set at each live session start (recorded-baseline key)
        self._live_pass_lock = threading.Lock()
        self._live_events = {}
        self._live_recorders = {}
        self.live_recordings = OrderedDict()
        self.live_recording_issues = OrderedDict()
        self.jog_generation = 0
        self.jog_stream = None
        self.home_monitor = None
        self.returning_home = False
        self.home_input_at = 0.
        self.gravity_effort = np.zeros(6)
        self._support_target = None
        self.lock = threading.RLock()
        self.worker = None
        self.stop_lock = threading.RLock()
        self.disconnect_worker = None
        self.disconnect_requested = False
        self.last_heartbeat = 0.0
        self.lease = None
        self.phase = "disconnected"
        self.error = ""
        self.pose_warning = ""
        self.last_fault = None
        self.recording_draft = None
        self.setup_generation = 0
        self.actual = None
        self.raw = None
        self.measured = None
        self.ripple_spec = None
        self.temperatures = []
        self.elapsed = 0.0
        self.feedback_ages = []
        self.feedback_sample_at = None
        self.feedback_received_at = []
        self.feedback_timestamp_uncertainty = []
        self.torque_nm = []
        self.feedback_sequence = []
        self.motor_states = []
        self.parameters = []
        self.actual_velocity = None
        self.trace = None
        self.playback_accuracy = None
        self.survey = None
        self.record_stop = threading.Event()
        self.recording_active = False
        self.recording_warning = ""
        self.survey_directory = ROOT / ".runtime" / "joint-surveys"
        self.bus_lock = None
        self.transition_lock = threading.RLock()
        self.pending_plan = None
        self.pending_teaching_resume = None
        self.active_plan_id = None
        self.hold_generation = 0
        self.hold_target = None
        self.hold_position_check = {"settled": False, "reason": "no hold window"}
        self.run_deadline = None
        self.deadline_expired = False
        self.continuation_error = ""
        self.trace_archive = deque(maxlen=8)
        # File reads and hashes belong to construction, never to the motor loop.
        self.software = {
            "source_sha256": {name: hashlib.sha256((ROOT / "rebot_planner" / name).read_bytes()).hexdigest()
                              for name in ("hardware.py", "control_timing.py", "gravity.py", "server.py", "collision_monitor.py", "planning_worker.py", "joint_recording.py", "planning.py", "docking.py", "tool_loads.py", "motion.py", "cartesian_motion.py", "jog.py", "jog_stream.py", "trace.py", "command_limits.py", "model.py", "contact_managers.yaml", "force_guard.py", "request_pool.py")},
            "joint_profile_sha256": hashlib.sha256((ROOT / "public/robot/joint_profile.json").read_bytes()).hexdigest(),
            "tool_assets_sha256": {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                for p in sorted((ROOT / "public/robot/tools/wingman").iterdir()) if p.suffix in (".stl", ".urdf", ".json")},
            "motorbridge_version": importlib.metadata.version("motorbridge"),
            "hardware_config_sha256": hashlib.sha256(config_path.read_bytes()).hexdigest() if config_path else None,
        }
        if self.config:
            validate_limits(self.config.get("joint_limits", PROFILE))
            torque_ripple_spec(self.config)
            c = self.config
            for key in ("model_sign", "model_offset", "kp", "kd"):
                values = c.get(key)
                if (
                    not isinstance(values, list)
                    or len(values) != 7
                    or not all(
                        isinstance(n, (int, float)) and math.isfinite(n) for n in values
                    )
                ):
                    raise ValueError(f"Hardware {key} needs seven finite values")
            if any(x not in (-1, 1) for x in c["model_sign"]):
                raise ValueError("model_sign values must be -1 or 1")
            for x in c["kp"]:
                bounded(x, 0, 200, "KP")
            for x in c["kd"]:
                bounded(x, 0, 20, "KD")
            check_mit_gains(c["kp"], c["kd"])
            reported_torque_offset(c)
            bounded(c.get("gripper_m_per_rad"), 0.0001, 0.05, "Gripper meters/radian")
            bounded(self.control_hz, 20, max(CONTROL_RATES_HZ), "Control frequency")
            bounded(c.get("watchdog_ms"), 100, 500, "CAN watchdog")
            bounded(c.get("max_temperature_c"), 20, 80, "Temperature cutoff")

    @property
    def motor_count(self):
        return TOOLS[self.tool]["motor_count"]

    def set_tool(self, tool):
        tool = tool_name(tool)
        with self.lock:
            if self.phase != "disconnected" or self.controller or (self.worker and self.worker.is_alive()):
                raise ValueError("Disconnect the robot before changing its installed tool")
            if tool == self.tool:
                return self.status()
            if self.config is not None:
                if json.loads(self.config_path.read_text()) != self.config:
                    raise ValueError("Hardware configuration changed on disk; reload before changing tools")
                config = {**deepcopy(self.config), "tool": tool}
                joint_recording.atomic_json(self.config_path, config)
                self.config = config
                self.setup_fingerprint = joint_recording.fingerprint(config)
                self.software = {**self.software, "hardware_config_sha256": hashlib.sha256(self.config_path.read_bytes()).hexdigest()}
            self.tool = tool
            self.tool_scene = None
            self._tool_context = tool_context(tool)
            self._tool_identity = load_identity(None)
            self.tool_generation = secrets.token_hex(16)
            self.gravity_profile, self.gravity_status = load_profile(self.gravity_profile_path, self.config or {'tool': tool})
            self.recording_draft = None
            self.setup_generation += 1
            self.actual = self.measured = self.raw = self.actual_velocity = None
            self.feedback_ages = self.motor_states = self.parameters = []
            self.feedback_sample_at = None
            return self.status()

    def set_tool_scene(self, scene):
        with self.lock:
            if self.phase != 'disconnected' or self.controller or (self.worker and self.worker.is_alive()):
                raise ValueError('Disconnect the robot before changing its installed assembly')
            scene = tool_scene(scene, self.tool)
            require_carried_load(scene)
            self.tool_scene = deepcopy(scene)
            self._tool_context = tool_context(self.tool, scene)
            self._tool_identity = load_identity(scene)
            self.tool_generation = secrets.token_hex(16)
            self.setup_generation += 1
            return self.status()

    def check_tool_context(self, context):
        if not same_installed_tool(context, self._tool_context):
            raise ValueError('Project or saved pose differs from the active installed tool/load. End the active run before selecting a different load.')

    def bind_tool_plan(self, plan):
        if not plan.get('pose_tools'):
            self.check_tool_context(tool_context(plan.get('tool', 'gripper'), plan.get('tool_scene')))
        plan['tool_generation'] = self.tool_generation
        # Retain the checked workspace geometry, not the installation's old dock.
        plan['tool_context'] = tool_context(self.tool, plan.get('tool_scene'))
        return plan

    def _check_plan_tool(self, plan):
        if any('dock' in move for move in plan.get('force_moves', ())):
            if plan.get('dock_protocol') != 1 or self.tool != 'wingman' or not self.gravity_status['ready']:
                raise ValueError('Dock line requires a current Wingman plan and verified gravity support')
        if plan.get("tool", "gripper") != self.tool:
            raise ValueError("Plan tool differs from the installed tool; replan")
        if not plan.get('pose_tools'):
            self.check_tool_context(tool_context(plan.get('tool', 'gripper'), plan.get('tool_scene')))
        if self.tool_scene is not None or plan.get('tool_scene') is not None or plan.get('tool_changes'):
            if plan.get('tool_generation') != self.tool_generation:
                raise ValueError('Installed tool changed since planning; replan')
            if not self.gravity_status['ready']:
                raise ValueError('An installed assembly requires a ready gravity model')
            require_carried_load(plan.get('tool_scene'))
            for change in plan.get('tool_changes', []):
                require_carried_load(change['tool_scene'])
            if plan.get('jog') and plan.get('tool_changes'):
                raise ValueError('Controller jogging cannot transfer tools; use a planned dock sequence')
        elif plan.get('tool_generation', self.tool_generation) != self.tool_generation:
            raise ValueError('Installed tool changed since planning; replan')
        if 'tool_context' in plan and not plan.get('pose_tools'):
            self.check_tool_context(plan['tool_context'])

    def status(self):
        sample_elapsed = (time.monotonic() - self.feedback_sample_at
                          if self.feedback_sample_at is not None else None)
        current_ages = ([age + sample_elapsed for age in self.feedback_ages]
                        if sample_elapsed is not None else [])
        feedback_valid = bool(len(current_ages) == self.motor_count and max(current_ages) <= 0.3)
        teaching_capture_ready = bool(self.phase in ('teaching', 'support_hold')
            and self.teaching_session and self.support_enabled and feedback_valid
            and max(current_ages, default=1) <= .1 and self.motor_states == [2] * self.motor_count
            and not self.error and not self.abort.is_set() and not self.disconnect_requested
            and self.hold_position_check.get('settled'))
        jog_status = self.jog_stream.status() if self.jog_stream else None
        live = self._live_status(jog_status)
        fresh_powered = bool(feedback_valid and max(current_ages, default=1) <= .1
            and self.motor_states == [2] * self.motor_count and not self.error
            and not self.abort.is_set() and not self.disconnect_requested)
        live_capture_ready = bool(live is not None and fresh_powered and (
            (self.live_guide == 'guide' and self.phase == 'teaching' and self.hold_position_check.get('settled'))
            or (self.live_guide is None and self._live_guide_request is None and self.phase == 'holding'
                and self.hold_position_check.get('settled') and jog_status is not None
                and jog_status['stopped'] and not jog_status['replay'] and live['mode'] in ('hold', 'halted')
                and (live['trip'] is None or live['trip'].get('backoff_done')))))
        load_scene, support_identity = self._support_target or (self.tool_scene, self._tool_identity)
        return {
            "configured": bool(self.config),
            "tool": self.tool, "motor_count": self.motor_count,
            "tool_context": deepcopy(self._tool_context),
            "tool_generation": self.tool_generation,
            "tool_name": TOOLS[self.tool]["name"],
            "software": self.software,
            "control_hz": self.control_hz,
            "gravity": {**self.gravity_status, "active": self.support_enabled,
                        "tool_identity": self._tool_identity,
                        "support_identity": support_identity,
                        "load": deepcopy(load_scene["loads"].get(load_scene["configuration"])) if load_scene and load_scene["attachment"] == "attached" else None,
                        "effort_nm": self.gravity_effort.tolist()},
            "teaching": self.teaching_session,
            "jog": self.jog_session,
            "jog_protocol": 7,
            "home_protocol": 1,
            "returning_home": self.returning_home,
            "jog_generation": self.jog_generation,
            "jog_stream": jog_status,
            "live_protocol": 2,
            "dock_protocol": 1,
            "live": live,
            "live_capture_ready": live_capture_ready,
            "playback_accuracy": deepcopy(self.playback_accuracy),
            "support_reason": self.support_reason,
            "timing_hold_latched": self.timing_hold_latched,
            "control_timing": dict(self.control_timing.metadata) if self.control_timing else {'active': False},
            "teaching_capture_ready": teaching_capture_ready,
            "teaching_resume_ready": bool(teaching_capture_ready and self.phase == 'support_hold'
                and not self.timing_hold_latched
                and self.pending_teaching_resume is None
                and time.monotonic() - self.last_heartbeat <= 2.),
            "configured_control_hz": (self.config or {}).get("control_hz", 50),
            "loaded_profile": {key: deepcopy(self.config.get(key)) for key in
                ("tool", "kp", "kd", "model_sign", "model_offset", "gripper_m_per_rad",
                 "channel", "host_id", "adapter_usb", "watchdog_ms", "max_temperature_c")} if self.config else None,
            "allowed": self.allow_execution,
            "calibrated": bool(
                self.config
                and self.config.get("calibration_verified") is True
                and self.config.get("profile_verified") is True
            ),
            "recording_setup_supported": True,
            "joint_limits": deepcopy(self.config.get("joint_limits")) if self.config and self.config.get("joint_limits") else
                {"lower": list(PROFILE["lower"]), "upper": list(PROFILE["upper"])},
            "setup_revision": self.software["hardware_config_sha256"],
            "profile_verified": bool(self.config and self.config.get("profile_verified") is True),
            "phase": self.phase,
            "error": self.error,
            "pose_warning": self.pose_warning,
            "last_fault": self.last_fault,
            "actual": self.actual,
            "raw": self.raw,
            "measured": self.measured,
            "temperatures": self.temperatures,
            "elapsed": self.elapsed,
            "feedback_ages_ms": [round(x * 1000, 1) for x in current_ages],
            "feedback_valid": feedback_valid,
            "torque_nm": self.torque_nm if feedback_valid else [],
            "feedback_sequence": self.feedback_sequence if feedback_valid else [],
            "torque_feedback_note": TORQUE_FEEDBACK_NOTE,
            "motor_states": self.motor_states if feedback_valid else [],
            "parameters": self.parameters,
            "actual_velocity": self.actual_velocity,
            "trace_available": self.trace is not None,
            "survey": self.survey.summary() if self.survey else None,
            "recording_current": bool(self.survey and
                self.survey.metadata.get("setup_config_sha256") == self.setup_fingerprint),
            "recording_applied": bool(self.survey and self.config and self.config.get("calibration_verified")
                and self.config.get("recording_setup", {}).get("recording_id") == self.survey.id),
            "recording_warning": self.recording_warning,
            "adapter": self.config.get("adapter_label") if self.config else None,
            "profile": self.config.get("profile_name") if self.config else None,
            "plan_id": self.active_plan_id,
            "hold_generation": self.hold_generation,
            "hold_target": self.hold_target,
            "support_health": self.support_health,
            "hold_settled": bool(self.phase == "holding" and feedback_valid
                                 and self.hold_position_check.get("settled")),
            "hold_position_check": self.hold_position_check,
            "continuation_pending": self.pending_plan is not None,
            "deadline_expired": self.deadline_expired,
            "continuation_error": self.continuation_error,
            "run_seconds_remaining": (max(0, self.run_deadline - time.monotonic())
                                      if self.run_deadline is not None else None),
        }

    def _live_status(self, jog_status=None):
        """status()['live']: None unless this is a live session. Never blocks on CAN."""
        if not self.live_session:
            return None
        stream = self.jog_stream
        base = (stream.live_status() if stream is not None else
                {'queue': {'index': 0, 'length': 0, 'item_id': None, 'kind': None},
                 'mode': 'hold', 'trip': None, 'completed_ids': [], 'completions': [], 'undo_count': 0,
                 'error': ''})
        guide = self.live_guide
        live = self._live
        readout = dict(live.readout) if live is not None else {
            'force_n': None, 'threshold_n': None, 'baseline': None, 'ratio': None, 'note': None, 'baseline_note': None}
        until = self.live_guide_until
        return {'mode': guide or base['mode'],
                'queue': base['queue'],
                # Clean goto/nudge completions in order (the stream's, available at once).
                'completed_ids': base['completed_ids'],
                # Every clean goto/nudge completion, repeats included: [{serial, item_id, kind}]
                # with serial increasing, so a retry of the same item is visible.
                'completions': base['completions'],
                # The stream's undo count, read under the same lock as the completions.
                'undo_count': base['undo_count'],
                # Ids whose recorded-pass baseline /api/live/recording serves.
                'recorded_ids': list(self.live_recordings),
                # The session's recorded-baseline identity: a stored baseline whose key
                # differs in any of these is stale and falls back to the model baseline.
                'baseline_identity': {'tool_identity': self._tool_identity,
                                      'gravity_sha': self._live_gravity_sha(),
                                      'hardware_sha': self._live_hardware_sha},
                'trip': base['trip'],
                'guard': readout,
                'guide_remaining_s': (max(0., until - time.monotonic()) if guide and until is not None else None),
                'guide_pending': self._live_guide_request,
                'backoff_mm': self.live_backoff_mm,
                'recording_issues': dict(self.live_recording_issues),
                'error': self.live_guide_error or base['error']}

    def to_model(self, raw, check_limits=True, *, config=None):
        config = self.config if config is None else config
        raw = np.asarray(raw, dtype=float)
        count = TOOLS[tool_name(config.get("tool", "gripper"))]["motor_count"]
        if raw.shape != (count,) or not np.all(np.isfinite(raw)):
            raise ValueError("Motor feedback must contain " + ("six" if count == 6 else "seven") + " finite positions")
        q = np.zeros(7)
        q[:count] = raw * config["model_sign"][:count] + config["model_offset"][:count]
        if count == 7:
            q[6] *= config["gripper_m_per_rad"]
        if not check_limits:
            return q
        lower, upper = validate_limits(config.get("joint_limits", PROFILE))
        # Feedback noise allowance around the operator-confirmed recorded endpoints.
        # Command limits remain the exact measured profile bounds.
        outside = np.flatnonzero((q < lower - LIMIT_FEEDBACK_TOLERANCE_LOWER)
                                 | (q > upper + LIMIT_FEEDBACK_TOLERANCE))
        if len(outside):
            details = []
            for i in outside:
                if i == 6:
                    details.append(
                        f"Gripper J7 maps to {q[i] * 1000:.3f} mm finger travel "
                        f"(motor {raw[i]:.5f} rad); expected 0–50 mm. "
                        "Check the gripper closed-position reference"
                    )
                else:
                    details.append(
                        f"J{i + 1} is {q[i]:.5f} rad "
                        f"({math.degrees(q[i]):.2f}°); expected "
                        f"{lower[i]:.5f}–{upper[i]:.5f} rad"
                    )
            raise ValueError("Live pose outside model limits: " + "; ".join(details))
        return np.clip(q, lower, upper)

    def geometry_pose(self, measured=None):
        return geometry_pose(self.measured if measured is None else measured,
                             self.config.get("joint_limits", PROFILE))

    def to_motor(self, q):
        q = vector(q).copy()
        if self.motor_count == 6 and q[6] != 0:
            raise ValueError("Wingman targets must have zero in the unused J7 slot")
        q[6] /= self.config["gripper_m_per_rad"]
        return ((q - self.config["model_offset"]) * self.config["model_sign"])[:self.motor_count]

    def to_motor_velocity(self, velocity):
        velocity = np.asarray(velocity, dtype=float)
        if velocity.shape != (7,) or not np.all(np.isfinite(velocity)):
            raise ValueError("Command velocity must contain seven finite values")
        if np.any(np.abs(velocity) > MAX_VELOCITY + 1e-9):
            raise ValueError("Command velocity exceeds motion limits")
        if self.motor_count == 6 and velocity[6] != 0:
            raise ValueError("Wingman cannot command gripper velocity")
        raw = velocity.copy()
        raw[6] /= self.config["gripper_m_per_rad"]
        # Offsets calibrate position only; signs and units also apply to speed.
        return (raw * self.config["model_sign"])[:self.motor_count]

    def position_commands(self, target, velocity, ramp=1.0, *, gravity=None, damping=None, stiffness=None):
        """Convert a checked model target into commands for installed motors."""
        raw, speed = self.to_motor_command_position(target), self.to_motor_velocity(velocity)
        return [(float(raw[i]), float(speed[i]),
                 float(stiffness[i]) if stiffness is not None else self.config["kp"][i] * ramp,
                 float(damping[i]) if damping is not None else self.config["kd"][i],
                 float(gravity[i] * self.config['model_sign'][i]) if gravity is not None else 0.)
                for i in range(self.motor_count)]

    def with_moving_friction(self, commands, velocity, target=None):
        """Add friction (and drive-ripple) feedforward to sent commands only; never to cached holds."""
        friction = moving_friction(velocity)
        if target is not None:
            friction = friction + ripple_feedforward(self.ripple_spec, target, velocity)
        return [(*command[:4], command[4] + float(friction[i] * self.config['model_sign'][i]))
                for i, command in enumerate(commands)]

    def _force_moves(self, plan):
        """Build the force-move lookup outside the control tick and expose its record in the trace."""
        forces = ForceMoveSchedule(plan, kp=self.config["kp"], kd=self.config["kd"])
        if plan.get('force_moves'):
            self.trace.metadata['force_moves'] = {
                'planned': [{key: value for key, value in move.items()
                             if key not in ('times', 'torque_nm', 'unit', 'progress_m', 'jacobian', 'flange_map', 'support_nm')}
                            for move in plan['force_moves']],
                'dropped': forces.dropped,
                'strokes': forces.stats,
                'note': ('force_nm is the force-move assist added to sent commands only (model coordinates). '
                         'Plan time is gated by the tool: planned start/end are plan seconds, and '
                         'trajectory_time lags wall time while a stroke waits for measured progress. '
                         'kind "guard" is the forceless gated release step after a tool transfer.')}
        return forces

    def _modeled_gravity(self, monitor, measured):
        """Model gravity plus the measured bias (constant and surveyed-pose interpolation) from the gravity profile."""
        return monitor.gravity_effort(measured) + gravity_bias(self.gravity_profile, measured)

    def _gravity_update(self, monitor, measured, dt=None):
        try:
            if self.live_session:
                # Same worker result and checks; the force map rides along with it.
                rigid, self._live_force_map = monitor.gravity_and_force_map(measured)
                effort = rigid + gravity_bias(self.gravity_profile, measured)
            else:
                effort = self._modeled_gravity(monitor, measured)
        except GravityPoseLag as exc:
            raise SupportPause(str(exc) + '; powered hold requested') from exc
        if np.any(np.abs(effort) > self.gravity_profile['max_effort_nm']):
            raise SupportPause('Gravity effort exceeds the support envelope')
        if self.live_session:
            self._live_gravity = effort  # Unslewed: the force guard's model baseline.
        if dt is not None:
            change = np.asarray(self.gravity_profile['effort_slew_nm_s']) * dt
            effort = self.gravity_effort + np.clip(effort - self.gravity_effort, -change, change)
        self.gravity_effort = effort
        return effort

    def teach(self, obstacles, context=None):
        context = validate_context(context or tool_context(self.tool))
        if context['tool'] != self.tool:
            raise ValueError('Pose motor assembly differs from the connected robot')
        require_carried_load(context['tool_scene'])
        if not self.allow_execution:
            raise ValueError('Physical execution is disabled')
        if not self.gravity_status['ready'] or self.tool != 'wingman':
            raise ValueError(self.gravity_status['reason'] or 'Wingman load data is missing')
        state = self.read()
        if state['phase'] != 'ready' or state['motor_states'] != [0] * 6:
            raise ValueError('Start teaching only with supported, disabled motors')
        q = list(state['measured'])
        duration = self.gravity_profile['teaching_seconds']
        plan = {'id': secrets.token_hex(16), 'tool': self.tool, 'teaching': True,
                'start': q, 'duration': duration, 'speed': .05, 'ramp': .25,
                'interpolation': 'septic', 'obstacles': deepcopy(obstacles), 'segments': [],
                'pieces': [{'start': 0., 'end': duration, 'q0': q, 'q1': q}]}
        plan["tool_scene"] = deepcopy(context['tool_scene'])
        plan['pose_tools'] = True
        self.bind_tool_plan(plan)
        return self.execute(plan)

    def to_motor_command_position(self, target):
        raw = self.to_motor(target)
        lower, upper = validate_limits(self.config.get("joint_limits", PROFILE))
        low, high = motor_position_window(tuple(self.config['model_sign']),
            tuple(self.config['model_offset']), self.config['gripper_m_per_rad'], tuple(lower), tuple(upper))
        return np.clip(raw, low[:self.motor_count], high[:self.motor_count])

    def motion_trace(self):
        trace = self.trace
        previous = list(self.trace_archive)
        return ({**trace.snapshot(), "previous_traces": [item.snapshot() for item in previous]}
                if trace else {"samples": [], "summary": {"samples": 0}})

    def _adapter_devices(self):
        """USB devices matching the configured CAN adapter model (macOS, read-only)."""
        identity = self.config["adapter_usb"]
        tree = plistlib.loads(
            subprocess.check_output(["ioreg", "-a", "-p", "IOUSB", "-l"], timeout=5)
        )
        devices = []

        def walk(nodes):
            if isinstance(nodes, dict):
                nodes = [nodes]
            for node in nodes:
                if (
                    node.get("idVendor") == identity["vendor_id"]
                    and node.get("idProduct") == identity["product_id"]
                ):
                    devices.append(node)
                walk(node.get("IORegistryEntryChildren", []))

        walk(tree)
        return devices

    def _idle_feedback_lost(self):
        """No run, hold or recording owns the connection, and a motor is silent. Needs self.lock."""
        if not self.controller or self.disconnect_requested or (self.worker and self.worker.is_alive()):
            return False
        snapshots = [motor.get_state_snapshot() for motor in self.motors]
        return any(s is None or s.feedback_age_s > 0.3 for s in snapshots)

    def release_lost_adapter(self):
        """Close an idle connection whose USB adapter is gone. Sends no motor command.

        MotorBridge 0.6.0 reopens a missing adapter about seven times a second
        (pcan.rs reconnect_locked), and each failed PCBUSB 0.13 CAN_Initialize
        leaks one thread. At that rate the 8,192-thread process limit is about
        20 minutes away (docs/STATUS.md). A run, hold or recording keeps its
        connection and its own fault handling. Returns True when it closed.
        """
        if self.bus_lock is None or sys.platform != "darwin" or not self.lock.acquire(blocking=False):
            return False
        try:
            if not self._idle_feedback_lost():
                return False
            controller = self.controller
        finally:
            self.lock.release()
        # Unpowered motors are silent too; only a missing USB device counts.
        # No lock here: the lookup can take seconds, and Stop must not wait for it.
        if self._adapter_devices() or not self.stop_lock.acquire(blocking=False):
            return False
        try:
            if not self.lock.acquire(blocking=False):
                return False
            try:
                if self.controller is not controller or not self._idle_feedback_lost():
                    return False
                unconfirmed = self.error if self.error.startswith('Disable failed:') else ''
                self._close()
                self.motor_states = []
                self.error = f'{unconfirmed}. {ADAPTER_LOST}' if unconfirmed else ADAPTER_LOST
                return True
            finally:
                self.lock.release()
        finally:
            self.stop_lock.release()

    def _claim_adapter(self):
        identity = self.config.get("adapter_usb")
        if sys.platform == "darwin":
            if not identity or self.config["channel"] != "can0":
                raise ValueError(
                    "Configure the dedicated USB adapter identity for macOS can0"
                )
            devices = self._adapter_devices()
            if (
                len(devices) != 1
                or devices[0].get("locationID") != identity["location_id"]
            ):
                raise ValueError(
                    "The dedicated Rebot USB CAN adapter is missing, moved, or ambiguous"
                )
            if devices[0].get("UsbExclusiveOwner"):
                raise ValueError(
                    "Rebot adapter is owned by " + devices[0]["UsbExclusiveOwner"]
                )
        runtime = ROOT / ".runtime"
        runtime.mkdir(exist_ok=True)
        self.bus_lock = (runtime / "can.lock").open("w")
        try:
            fcntl.flock(self.bus_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            self.bus_lock.close()
            self.bus_lock = None
            raise ValueError(
                "Another Motion Studio process owns the CAN adapter"
            ) from None

    def set_control_rate(self, hz):
        """Apply to the next worker only; never write motor or profile settings."""
        if type(hz) not in (int, float) or hz not in CONTROL_RATES_HZ:
            raise ValueError("Command update rate must be 50, 100, 200 or 400 Hz")
        with self.lock:
            if (self.phase != "ready" or not self.controller or self.recording_active
                    or (self.worker and self.worker.is_alive())):
                raise ValueError("Connect with torque disabled and no active execution before changing command rate")
            self._feedback(check_limits=False)
            if any(self.motor_states) or not self.status()["feedback_valid"]:
                raise ValueError("Fresh feedback must confirm all installed motors disabled")
            self.control_hz = int(hz)
            return self.status()

    def connect(self):
        if self.disconnect_requested:
            raise ValueError("Disconnect is still finishing; wait before reconnecting")
        with self.lock:
            if self.phase not in ("disconnected", "ready", "fault"):
                raise ValueError("Controller is busy")
            if not self.config:
                raise ValueError(
                    "Start with --hardware config/hardware.local.json to connect the dedicated CAN adapter"
                )
            if self.controller:
                return self.read()
            # MotorBridge Studio and this driver must never command the same bus.
            if not self.factory:
                with socket.socket() as probe:
                    probe.settimeout(0.1)
                    if probe.connect_ex(("127.0.0.1", 9002)) == 0:
                        raise ValueError(
                            "MotorBridge gateway is running on port 9002. Stop it before giving this app exclusive CAN access."
                        )
            try:
                if self.factory:
                    self.controller = self.factory(self.config["channel"])
                else:
                    from motorbridge import Controller

                    self._claim_adapter()
                    self.controller = Controller(self.config["channel"])
                self.motors = [
                    self.controller.add_robstride_motor(
                        i, self.config["host_id"], motor_model(i)
                    )
                    for i in range(1, self.motor_count + 1)
                ]
                self.phase = "ready"
                self.error = ""
                return self.read()
            except Exception:
                self._close()
                raise

    def read(self):
        with self.lock:
            if self.disconnect_requested:
                raise ValueError("Disconnect is still finishing; wait before reconnecting")
            if self.worker and self.worker.is_alive():
                return self.status()
            if not self.controller:
                raise ValueError("Connect the CAN adapter first")
            raw = []
            parameters = []
            for i, motor in enumerate(self.motors):
                raw.append(float(motor.robstride_get_param_f32(0x7019, timeout_ms=500)))
                parameters.append(
                    {
                        "joint": i + 1,
                        "run_mode": motor.robstride_get_param_i8(
                            0x7005, timeout_ms=500
                        ),
                        "watchdog_ms": motor.robstride_get_param_u32(
                            0x7028, timeout_ms=500
                        )
                        / 20,
                    }
                )
            if not np.all(np.isfinite(raw)):
                raise ValueError("Non-finite motor feedback")
            # Active reporting defaults to off after a motor power cycle.
            # Type 24 enables telemetry only: no torque, mode, zero, or flash write.
            # Repeat on explicit reads so Connect also recovers a powered-cycled arm.
            for motor in self.motors:
                motor.robstride_set_active_report(True)
            self._wait_for_reports()
            self._feedback(check_limits=False)
            self.parameters = parameters
            self.phase = "ready"
            self.error = ""
            return self.status()

    def diagnostics(self):
        """Fixed, read-only type-17 survey through the existing CAN owner.

        Never probes undocumented addresses, changes a parameter, or enables
        reporting/motors. Unsupported firmware fields remain explicit errors.
        """
        with self.lock:
            if (self.phase != "ready" or not self.controller
                    or (self.worker and self.worker.is_alive())):
                raise ValueError("Diagnostics require connected, idle motors")
            self._feedback(check_limits=False)
            if any(s != 0 for s in self.motor_states):
                raise ValueError("Diagnostics require all motors disabled")
            fields = (
                (0x7005, "run_mode", "i8"), (0x700B, "limit_torque_nm", "f32"),
                (0x7010, "current_kp", "f32"), (0x7011, "current_ki", "f32"),
                (0x7014, "current_filter_gain", "f32"), (0x7018, "limit_current_a", "f32"),
                (0x701C, "bus_voltage_v", "f32"), (0x701E, "position_kp", "f32"),
                (0x701F, "speed_kp", "f32"), (0x7020, "speed_ki", "f32"),
                (0x7021, "speed_filter_gain", "f32"), (0x7026, "report_interval_code", "u16"),
                (0x7028, "watchdog_50us_ticks", "u32"), (0x7029, "zero_range_flag", "u8"),
                (0x702B, "position_offset_rad", "f32"),
                (0x702C, "cogging_compensation_enabled", "u8"),
                (0x702D, "precise_initialization_enabled", "u8"),
            )
            motors = []
            for i, motor in enumerate(self.motors):
                values = {}
                for address, name, kind in fields:
                    self._feedback(check_limits=False)
                    if any(s != 0 for s in self.motor_states):
                        raise ValueError("Motor state changed during diagnostics")
                    try:
                        value = getattr(motor, "robstride_get_param_" + kind)(address, timeout_ms=150)
                        if not math.isfinite(value):
                            raise ValueError("Non-finite parameter value")
                        values[name] = {"address": hex(address), "value": value}
                    except Exception as exc:
                        values[name] = {"address": hex(address), "unavailable": str(exc)}
                motors.append({"joint": i + 1, "model": motor_model(i + 1), "parameters": values})
            self._feedback(check_limits=False)
            return {"read_only": True, "motors": motors, "status": self.status(),
                    "firmware_version": None,
                    "firmware_note": "Type 26 version query is not exposed by installed MotorBridge 0.6.0; no alternative controller opened.",
                    "calibration_note": "zero_range_flag is a power-on angle-range setting, not encoder calibration quality or completion."}

    def _setup_idle(self, allow_pending=False):
        if not self.allow_execution or not self.config_path:
            raise ValueError("Saving setup requires the hardware launcher")
        if not self.config.get("profile_verified"):
            raise ValueError("The manufacturer control profile needs verification")
        if (not self.controller or self.phase != "ready"
                or (self.worker and self.worker.is_alive())):
            raise ValueError("Connect with motors off and finish the current recording first")
        if json.loads(self.config_path.read_text()) != self.config:
            raise ValueError("Hardware configuration changed on disk; reconnect using the updated configuration")
        if self.config.get("zero_pending") and not allow_pending:
            raise ValueError("A motor zero was interrupted. Inspect its receipt, then record full travel again before motion.")

    def _setup_feedback(self, generation):
        if self.abort.is_set() or generation != self.setup_generation:
            raise ValueError("Setup cancelled by Stop; review again")
        try:
            self._feedback(check_limits=False)
            if any(self.motor_states) or max(self.feedback_ages) > .1:
                raise RuntimeError("Support the arm with all motors off; fresh feedback is required")
            if any(type(n) is not int for n in self.feedback_sequence):
                raise RuntimeError("Setup needs sequenced encoder feedback")
        except Exception as exc:
            self.error = str(exc)
            self._disable_all()
            raise

    def _setup_samples(self, generation):
        samples, previous = [], None
        deadline = time.monotonic() + 2
        while len(samples) < 6 and time.monotonic() < deadline:
            self._setup_feedback(generation)
            sequences = list(self.feedback_sequence)
            if previous is None or all(a > b for a, b in zip(sequences, previous)):
                samples.append(list(self.raw))
                previous = sequences
            if len(samples) < 6:
                self.abort.wait(.05)
        if len(samples) < 6:
            self.error = "Not enough new encoder reports; check the connection"
            self._disable_all()
            raise RuntimeError(self.error)
        if np.any(np.ptp(samples, axis=0) > .001):
            raise ValueError("The arm moved. Support every joint and review again.")
        return np.median(samples, axis=0).tolist()

    def _setup_pose(self, config, raw, check_pose):
        measured = self.to_model(raw, check_limits=False, config=config).tolist()
        try:
            bounded_q = self.to_model(raw, config=config).tolist()
            check_pose(measured, bounded_q)
            warning = ""
        except ValueError as exc:
            warning = str(exc)
        return {"measured": measured, "warning": warning}

    def prepare_recorded_setup(self, check_pose, obstacles, joints=None):
        with self.lock:
            generation = self.setup_generation
            self._setup_idle(allow_pending=joints is None)
            self.recording_draft = None
            self.abort.clear()
            raw = self._setup_samples(generation)
            if joints is None:
                survey = self.survey_snapshot()
                proposed = joint_recording.propose_setup(self.config, survey)
                evidence = joint_recording.fingerprint(survey)
                kind = "limits"
            else:
                if (not isinstance(joints, list) or not joints or len(set(joints)) != len(joints)
                        or any(type(j) is not int or not 1 <= j <= self.motor_count for j in joints)):
                    raise ValueError("Choose installed joints to zero")
                if not self.status()["calibrated"]:
                    raise ValueError("Apply your recorded limits before zeroing motors")
                proposed, evidence, kind = deepcopy(self.config), None, "zero"
                # Check the complete rebased command range before any write.
                for joint in joints:
                    proposed["model_offset"][joint-1] += proposed["model_sign"][joint-1] * raw[joint-1]
                joint_recording.check_command_window(proposed)
                proposed = deepcopy(self.config)
            pose = self._setup_pose(proposed, raw, check_pose)
            self._setup_feedback(generation)
            if np.any(np.abs(np.array(self.raw) - raw) > .001):
                raise ValueError("The arm moved during review. Support it and review again.")
            public = {"id": secrets.token_urlsafe(24), "kind": kind, "joints": joints,
                      "raw_rad": raw, "limits": deepcopy(proposed.get("joint_limits", {
                          "lower": list(PROFILE["lower"]), "upper": list(PROFILE["upper"])})),
                      "pose": pose, "expires_in_seconds": 300}
            self.recording_draft = {"public": public, "config": proposed,
                "before": joint_recording.fingerprint(self.config),
                "disk": hashlib.sha256(self.config_path.read_bytes()).hexdigest(),
                "profile": hashlib.sha256((ROOT / "public/robot/joint_profile.json").read_bytes()).hexdigest(),
                "generation": generation, "expires": time.monotonic() + 300,
                "evidence": evidence, "obstacles": deepcopy(obstacles)}
            return deepcopy(public)

    def apply_recorded_setup(self, draft_id, kind, check_pose):
        with self.lock:
            self._setup_idle(allow_pending=kind == "limits")
            draft = self.recording_draft
            if not draft or draft["public"]["id"] != draft_id or draft["public"]["kind"] != kind:
                raise ValueError("Review expired; review again before applying")
            self.recording_draft = None
            if (time.monotonic() > draft["expires"] or self.abort.is_set()
                    or draft["generation"] != self.setup_generation):
                raise ValueError("Review expired or was stopped; review again")
            if (draft["before"] != joint_recording.fingerprint(self.config)
                    or draft["disk"] != hashlib.sha256(self.config_path.read_bytes()).hexdigest()
                    or draft["profile"] != hashlib.sha256((ROOT / "public/robot/joint_profile.json").read_bytes()).hexdigest()):
                raise ValueError("Configuration changed after review; review again")
            if kind == "limits" and draft["evidence"] != joint_recording.fingerprint(self.survey_snapshot()):
                raise ValueError("Recording changed after review; review again")
            raw = self._setup_samples(draft["generation"])
            if np.any(np.abs(np.array(raw) - draft["public"]["raw_rad"]) > .001):
                raise ValueError("The arm moved after review; review its new pose before applying")
            proposed = deepcopy(draft["config"])
            pose = self._setup_pose(proposed, raw,
                lambda measured, bounded_q: check_pose(measured, bounded_q, draft["obstacles"]))
            backup = self.survey_directory / ("setup-" + str(time.time_ns()))
            backup.mkdir(parents=True, exist_ok=False)
            receipt_path = backup / "receipt.json"
            receipt = {"kind": kind, "state": "prepared", "proposal": draft["public"],
                       "config_before": deepcopy(self.config), "config_after": proposed,
                       "recording": self.survey_snapshot() if kind == "limits" else None,
                       "profile_sha256": draft["profile"], "motion_commanded": False,
                       "motor_zero_written": False, "zero_attempts": [], "zero_results": [], "pose": pose}
            try:
                joint_recording.atomic_json(backup / "before.json", self.config)
                joint_recording.atomic_json(receipt_path, receipt)
            except OSError as exc:
                self.error = "Cannot save setup evidence: " + str(exc)
                self._disable_all()
                raise
            self._setup_feedback(draft["generation"])
            if np.any(np.abs(np.array(self.raw) - raw) > .001):
                raise ValueError("The arm moved during verification; review again")
            try:
                if kind == "zero":
                    self._zero_recorded_motors(draft, raw, proposed, receipt, receipt_path)
                else:
                    proposed["recording_setup"] = {"recording_id": self.survey.id,
                        "receipt": str(receipt_path), "full_travel_and_pose_confirmed": True}
                if self.abort.is_set() or draft["generation"] != self.setup_generation:
                    raise ValueError("Setup cancelled by Stop")
                joint_recording.atomic_json(self.config_path, proposed)
                self.config = proposed
                self.setup_fingerprint = joint_recording.fingerprint(proposed)
                self.active_plan_id = None
                self.software = {**self.software,
                    "hardware_config_sha256": hashlib.sha256(self.config_path.read_bytes()).hexdigest()}
                self._feedback(check_limits=False)
            except Exception as exc:
                self.error = "Setup did not finish: " + str(exc)
                self._disable_all()
                receipt.update(state="failed", error=self.error, config_after=deepcopy(self.config))
                try:
                    joint_recording.atomic_json(receipt_path, receipt)
                except OSError:
                    pass  # Prepared evidence and the persistent disarm remain.
                raise
            receipt.update(state="applied", config_after=deepcopy(self.config))
            warning = pose["warning"]
            try:
                joint_recording.atomic_json(receipt_path, receipt)
            except OSError:
                warning += " Setup saved; the receipt remains marked prepared."
            return {"status": self.status(), "receipt": receipt, "warning": warning,
                    "receipt_path": str(receipt_path)}

    def _zero_recorded_motors(self, draft, raw, proposed, receipt, receipt_path):
        """Zero disabled motors and preserve geometry through measured offsets.

        Disarm on disk BEFORE the first hardware write. Ambiguous/partial writes
        leave execution locked across restart; never automatically retry a zero.
        """
        joints = draft["public"]["joints"]
        for joint in joints:
            motor = self.motors[joint-1]
            if (motor.robstride_get_param_i8(0x7005, timeout_ms=150) != 0
                    or motor.robstride_get_param_u8(0x7029, timeout_ms=150) != 1):
                raise ValueError(f"J{joint} must be disabled in MIT mode with its existing zero range set to 1")
        disarmed = deepcopy(self.config)
        disarmed.update(calibration_verified=False, zero_pending=str(receipt_path))
        joint_recording.atomic_json(self.config_path, disarmed)
        self.config = disarmed
        self.setup_fingerprint = joint_recording.fingerprint(disarmed)
        self.software = {**self.software,
            "hardware_config_sha256": hashlib.sha256(self.config_path.read_bytes()).hexdigest()}
        expected = np.array(raw)
        for joint in joints:
            i, motor = joint-1, self.motors[joint-1]
            current = self._setup_samples(draft["generation"])
            if np.any(np.abs(np.array(current) - expected) > .001):
                raise ValueError("The arm moved before zeroing; inspect the saved receipt")
            before = float(motor.robstride_get_param_f32(0x7019, timeout_ms=150))
            if not math.isfinite(before) or abs(before - current[i]) > .001:
                raise ValueError(f"J{joint} zero reference changed")
            attempt = {"joint": joint, "before_raw_rad": before, "state": "unverified"}
            receipt["zero_attempts"].append(attempt)
            # A timeout may occur AFTER the hardware accepted the write.
            # Persist the ambiguous operation before sending, not just successes.
            receipt["motor_zero_written"] = None
            joint_recording.atomic_json(receipt_path, receipt)
            self._setup_feedback(draft["generation"])
            if np.any(np.abs(np.array(self.raw) - expected) > .001):
                raise ValueError("The arm moved before the motor zero command")
            motor.set_zero_position()
            # Wait for new broadcasts in the new coordinate system. Stop is
            # checked throughout; no motion, torque enable or gain changes.
            self.abort.wait(.15)
            after = self._setup_samples(draft["generation"])
            direct = float(motor.robstride_get_param_f32(0x7019, timeout_ms=150))
            if (not math.isfinite(direct) or abs(direct) > .002 or abs(after[i]) > .002
                    or abs(direct - after[i]) > .001):
                raise RuntimeError(f"J{joint} motor zero readback failed")
            other = [n for n in range(self.motor_count) if n != i]
            if np.any(np.abs(np.array(after)[other] - expected[other]) > .001):
                raise ValueError("Another joint moved during zeroing")
            shift = before - after[i]
            attempt["state"] = "verified"
            receipt["motor_zero_written"] = True
            proposed["model_offset"][i] += proposed["model_sign"][i] * shift
            expected[i] = after[i]
            receipt["zero_results"].append({"joint": joint, "before_raw_rad": before,
                                            "after_raw_rad": after[i], "coordinate_shift_rad": shift})
            receipt["config_after"] = deepcopy(proposed)
            joint_recording.atomic_json(receipt_path, receipt)
        joint_recording.check_command_window(proposed)
        proposed["motor_zero_receipt"] = str(receipt_path)
        final = self._setup_samples(draft["generation"])
        if np.any(np.abs(np.array(final) - expected) > .001):
            raise ValueError("The arm moved while saving motor zeros")

    def refresh(self):
        # Active-report CAN frames are received by MotorBridge's own RX thread.
        # Never block the control worker with UI telemetry requests.
        self._live_collect()
        if not self.lock.acquire(blocking=False):
            return self.status()
        try:
            if self.controller and not self.disconnect_requested and not (self.worker and self.worker.is_alive()):
                try:
                    self._feedback(check_limits=False)
                except Exception as exc:
                    self.actual = None
                    self.measured = None
                    self.actual_velocity = None
                    self.feedback_ages = []
                    self.feedback_sample_at = None
                    self.torque_nm = []
                    self.feedback_sequence = []
                    self.motor_states = []
                    self.temperatures = []
                    self.error = str(exc)
                    self.phase = "fault"
            return self.status()
        finally:
            self.lock.release()

    def heartbeat(self, lease=None):
        # A heartbeat already in flight can arrive just after Stop retires the
        # lease. Report the stopped state without renewing any deadline.
        if self.lease is None:
            return self.status()
        if not secrets.compare_digest(lease or "", self.lease):
            raise ValueError("Heartbeat belongs to a different execution session")
        self.last_heartbeat = time.monotonic()
        self._live_collect()
        return self.status()

    def _check_teaching_resume(self, lease, generation):
        if self.timing_hold_latched:
            raise ValueError('Timing interruption latched a powered hold; motion cannot resume in this session')
        if not self.lease or not secrets.compare_digest(lease or '', self.lease):
            raise ValueError('Resume belongs to a different teaching session')
        state = self.status()
        if (self.phase != 'support_hold' or not state['teaching_capture_ready']
                or not self.worker or not self.worker.is_alive()
                or time.monotonic() - self.last_heartbeat > 2.):
            raise ValueError('Wait for a stable teaching hold and a live browser connection before resuming')
        if type(generation) is not int or generation != self.hold_generation:
            raise ValueError('Teaching hold changed; retry from the current held pose')

    def resume_teaching(self, lease, generation):
        """Queue an explicit transition on the existing worker, without cycling torque."""
        if self.gravity_status.get('installation_sha256') != gravity_identity(self.config or {'tool': self.tool}):
            raise ValueError('Gravity model or hardware configuration changed; restart the controller to reload it')
        with self.transition_lock:
            self._check_teaching_resume(lease, generation)
            if self.pending_teaching_resume is not None:
                raise ValueError('Gravity mode is already resuming')
            self.pending_teaching_resume = (lease, generation)
            return self.status()

    def held_state(self, lease):
        """Read a healthy hold without competing with the worker for CAN I/O."""
        if self.support_enabled and not self.jog_session:
            raise ValueError('Release supported control before planning another run')
        with self.transition_lock:
            if not self.lease or not secrets.compare_digest(lease or "", self.lease):
                raise ValueError("Held planning belongs to a different execution session")
            state = self.status()
            if (self.abort.is_set() or self.support_pause.is_set() or not self.worker or not self.worker.is_alive()
                    or not state["hold_settled"] or state["motor_states"] != [2] * self.motor_count
                    or state["pose_warning"] or state["error"]
                    or state["hold_target"] is None):
                raise ValueError("Wait for a healthy settled hold before continuing")
            if self.deadline_expired or (self.run_deadline is not None
                                         and time.monotonic() >= self.run_deadline):
                raise ValueError("Run deadline reached; robot is holding until explicitly stopped")
            if np.any(np.abs(np.asarray(state["measured"])
                             - np.asarray(state["hold_target"])) > TRACKING_TOLERANCE):
                raise ValueError("Tracking error exceeded 0.18 rad / 4 mm")
            if self.pending_plan is not None:
                raise ValueError("A continuation is already pending")
            return deepcopy(state)

    def continue_plan(self, plan, lease):
        """Queue a checked plan; only the existing CAN worker may apply it."""
        self._check_plan_tool(plan)
        home = plan.get('return_home') is True
        if home:
            self.home_state(lease)
        if (self.jog_session and not home) or plan.get('jog'):
            raise ValueError('Controller jogging uses continuous input; reload Motion Studio')
        if self.support_enabled and not home:
            raise ValueError('Release supported control before starting another checked sequence')
        state = self.held_state(lease)
        if plan.get("simulation_only"):
            raise ValueError("Only ordinary physical plans can continue a hold")
        if (plan.get("start_source") != "held"
                or plan.get("hold_generation") != state["hold_generation"]):
            raise ValueError("Continuation was not planned from this held pose")
        if not np.array_equal(vector(plan["start"]), state["hold_target"]):
            raise ValueError("Continuation must preserve the held command at its start")
        queued_plan = deepcopy(plan)
        if home:
            queued_plan['gravity_compensation'] = self.support_enabled
            # Construct and warm geometry on the request thread, never CAN.
            monitor = CollisionMonitor([], self._check_abort, tool=self.tool,
                                       tool_scene=plan.get('tool_scene'))
            try:
                monitor.initial(self.geometry_pose(state['measured']), self._check_abort)
                with self.transition_lock:
                    current = self.home_state(lease)
                    if (plan.get('jog_generation') != self.jog_generation
                            or current['hold_generation'] != state['hold_generation']
                            or current['hold_target'] != state['hold_target']):
                        raise ValueError('Jogging changed before returning Home; replan')
                    self.home_monitor = monitor
                    self.pending_plan = (queued_plan, lease)
                    self.continuation_error = ''
                    self.home_input_at = time.monotonic()
                    monitor = None  # Ownership passes to the existing CAN worker.
                    return self.status()
            finally:
                if monitor is not None:
                    monitor.close()
        with self.transition_lock:
            # Recheck the session after validation, without renewing its lease.
            if (self.abort.is_set() or self.phase != "holding" or self.lease != lease
                    or self.pending_plan is not None
                    or self.hold_generation != state["hold_generation"]):
                raise ValueError("Held execution changed; capture the held pose again")
            self.pending_plan = (queued_plan, lease)
            self.continuation_error = ""
            return self.status()

    def jog_input(self, lease, direction, speed, sequence):
        with self.transition_lock:
            self._require_jog(lease)
            if self.home_monitor is not None:
                from .jog import jog_command
                jog_command(direction, speed, self.tool)
                if type(sequence) is not int or not 0 <= sequence <= 2**53-1:
                    raise ValueError('Invalid jog input sequence')
                if sequence <= self.jog_stream.sequence:
                    return self.status()
                if any(direction.values()):
                    self.cancel_jog(lease, sequence)
                    raise ValueError('Return Home interrupted by a jog direction')
                self.jog_stream.update({}, speed, sequence)
                self.home_input_at = time.monotonic()
                return self.status()
            if (any(direction.values()) if isinstance(direction, dict) else False) and (
                    self.live_guide is not None or self._live_guide_request is not None):
                raise ValueError('Jog directions are disabled while hand guiding; end guide mode first')
            if any(direction.values()):
                self.jog_generation += 1
            self.jog_stream.update(direction, speed, sequence)
            return self.status()

    def home_state(self, lease):
        with self.transition_lock:
            self._require_jog(lease)
            if self.live_session:
                raise ValueError('Return Home is not available in a live session; go to a Home step instead')
            if self.home_monitor is not None or self.returning_home:
                raise ValueError('Return Home already requested; release motors before starting another session')
            stream = self.jog_stream.status()
            if self.jog_stream.direction or stream['replay'] or not stream['stopped']:
                raise ValueError('Release directions and wait for a settled hold before returning Home')
            return self.held_state(lease)

    def _require_jog(self, lease):
        if not self.jog_session or not self.lease or not secrets.compare_digest(lease or '', self.lease):
            raise ValueError('Jogging belongs to a different execution session')
        if self.phase == 'support_hold' and self.timing_hold_latched:
            raise ValueError(self.support_reason or TIMING_HOLD_REASON)
        # A live session's guide mode runs in the teaching phases of the same session.
        phases = (('running', 'holding', 'teaching', 'teaching_transition') if self.live_guide is not None
                  else ('running', 'holding'))
        if (self.abort.is_set() or self.support_pause.is_set() or self.phase not in phases
                or self.jog_stream is None):
            raise ValueError('Wait for a healthy active jogging session')

    def jog_history(self, lease, action, speed, sequence):
        with self.transition_lock:
            self._require_jog(lease)
            if self.home_monitor is not None:
                raise ValueError('Return Home is active')
            if self.live_guide is not None or self._live_guide_request is not None:
                raise ValueError('End guide mode before rewinding or redoing')
            if not self.status()['hold_settled']:
                raise ValueError('Wait for a settled hold before rewinding or redoing')
            self.jog_stream.retrace(action, speed, sequence)
            return self.status()

    # ---- Live sessions ----------------------------------------------------

    def _require_live(self, lease):
        if not self.live_session:
            raise ValueError('Live control belongs to a live session; start one first')
        self._require_jog(lease)

    def _live_gravity_sha(self):
        # The gravity profile file, not the code identity, so code updates keep baselines.
        return self.gravity_status.get('profile_sha256') if self.support_enabled else None

    def _live_key(self, q0, q1, mode, speed):
        """Recorded-pass key of a forward goto or move (force_guard.validate_baseline)."""
        return {'q0': [float(v) for v in q0], 'q1': [float(v) for v in q1], 'mode': mode, 'speed': speed,
                'tool_identity': self._tool_identity, 'gravity_sha': self._live_gravity_sha(),
                'hardware_sha': self._live_hardware_sha, 'direction': 'forward'}

    def _live_hardware_identity(self):
        """Hash of the hardware values that shape measured torque against the model baseline.

        Values only (not file or code hashes), computed once per session start, never
        in the CAN tick: signs/zero (the ripple phase), gains, control rate, the active
        ripple fit (None after a re-zero disables it) and the friction feedforward.
        """
        cfg = self.config
        data = {'model_sign': list(cfg['model_sign'][:6]), 'model_offset': list(cfg['model_offset'][:6]),
                'kp': list(cfg['kp'][:6]), 'kd': list(cfg['kd'][:6]), 'control_hz': self.control_hz,
                'torque_ripple': cfg.get('torque_ripple') if self.ripple_spec is not None else None,
                'reported_torque_offset': reported_torque_offset(cfg).tolist(),
                'friction': {'coulomb': MOVING_FRICTION_NM[:6].tolist(),
                             'coulomb_negative': MOVING_FRICTION_NEGATIVE_NM[:6].tolist(),
                             'viscous': MOVING_VISCOUS_NM_S_RAD[:6].tolist(),
                             'scale': MOVING_FRICTION_VELOCITY_RAD_S, 'limit': MOVING_FRICTION_LIMIT_NM}}
        return hashlib.sha256(json.dumps(data, sort_keys=True, allow_nan=False).encode()).hexdigest()

    def _live_baseline(self, item, move):
        """JogStream.baseline_validator: runs in the jog worker thread after planning."""
        if item['kind'] not in ('goto', 'move'):
            return None, 'model baseline: recorded baselines apply to tape steps'
        # A move is relative, so its key (the exact planned start and end) matches its
        # recording only when it starts where that pass started; otherwise model baseline.
        key = self._live_key(move['start'], move['end'], item['mode'], item['speed'])
        try:
            # The key includes hardware_sha: a residual recorded under other
            # gains/zero/ripple/friction never applies.
            residual = np.array(validate_baseline(item['baseline'], key, MODEL_FLOORS_NM), dtype=float)
        except ValueError as exc:
            return None, f'model baseline: {exc}'
        residual.setflags(write=False)
        return residual, 'recorded baseline'

    def _live_collect(self):
        """Bin finished recorded passes on a request thread (never CAN, never blocking)."""
        live, stream = self._live, self.jog_stream
        if live is None or stream is None or not self._live_pass_lock.acquire(blocking=False):
            return
        try:
            for event in stream.pop_completed():
                if event['kind'] in ('goto', 'move') and event['key']['direction'] == 1:
                    self._live_events[event['move_id']] = event
            while True:
                try:
                    move_id, recorder = live.done.popleft()
                except IndexError:
                    break
                self._live_recorders[move_id] = recorder
            for move_id in [m for m in self._live_recorders if m in self._live_events]:
                recorder, event = self._live_recorders.pop(move_id), self._live_events.pop(move_id)
                identifier = event['item_id']
                if event['clean'] and identifier:
                    key = event['key']
                    result = recorder.finalize(self._live_key(key['q0'], key['q1'], key['mode'], key['speed']))
                    if result is not None:
                        self.live_recordings.pop(identifier, None)
                        self.live_recordings[identifier] = result
                        self.live_recording_issues.pop(identifier, None)
                        while len(self.live_recordings) > LIVE_RECORDINGS:
                            self.live_recordings.popitem(last=False)
                    else:
                        self.live_recording_issues.pop(identifier, None)
                        self.live_recording_issues[identifier] = 'Recorded pass refused: ' + recorder.reason
                        while len(self.live_recording_issues) > LIVE_RECORDINGS:
                            self.live_recording_issues.popitem(last=False)
                recorder.reset()
                live.free.append(recorder)
            while len(self._live_events) > 4 * LIVE_RECORDINGS:
                self._live_events.pop(next(iter(self._live_events)))
            while len(self._live_recorders) > LIVE_PASS_POOL:
                recorder = self._live_recorders.pop(next(iter(self._live_recorders)))
                recorder.reset()
                live.free.append(recorder)
        finally:
            self._live_pass_lock.release()

    def live_run(self, lease, sequence, items, speed, backoff_mm=None):
        """Replace the live queue (goto/move/nudge/rewind items); any run clears a trip latch."""
        if backoff_mm is not None and (type(backoff_mm) not in (int, float) or not math.isfinite(backoff_mm)
                                       or not 1 <= backoff_mm <= 20):
            raise ValueError('Back-off distance must be between 1 and 20 mm')
        self._live_collect()
        with self.transition_lock:
            self._require_live(lease)
            if self.live_guide is not None or self._live_guide_request is not None:
                raise ValueError('End guide mode before running live steps')
            if self.jog_stream.live_run(items, speed, sequence):
                self.jog_generation += 1
                self.live_guide_error = ''
                if backoff_mm is not None:
                    self.live_backoff_mm = float(backoff_mm)
            return self.status()

    def live_halt(self, lease, sequence):
        """Abrupt hold at the commanded pose; the session stays live. No planner lock."""
        with self.transition_lock:
            self._require_live(lease)
            self.jog_stream.halt(sequence)
            self.jog_generation += 1
            self.live_guide_error = ''
            if self.live_guide is not None:
                self._live_guide_request = 'halt'
            elif self._live_guide_request == 'on':
                self._live_guide_request = None
            return self.status()

    def live_guide_request(self, lease, sequence, on):
        """Switch the running live session into or out of gravity hand guiding (no torque cycle)."""
        if type(on) is not bool:
            raise ValueError('Guide mode needs on: true or false')
        with self.transition_lock:
            self._require_live(lease)
            stream = self.jog_stream
            if on:
                if self.live_guide is not None or self._live_guide_request is not None:
                    raise ValueError('Guide mode is already active')
                if self.tool != 'wingman' or not self.support_enabled or not self.gravity_status['ready']:
                    raise ValueError('Guide mode requires Wingman gravity support')
                jog = stream.status()
                if (self.phase != 'holding' or not jog['stopped'] or jog['replay'] or stream.direction
                        or stream._live_busy() or stream.live_mode == 'backoff'
                        or stream._pending_freeze() is not None):
                    raise ValueError('Stop the arm and let the live queue and any back-off finish before guiding')
                if not stream.acknowledge(sequence):
                    return self.status()
                self._live_guide_request = 'on'
            else:
                if self.live_guide is None and self._live_guide_request != 'on':
                    raise ValueError('Guide mode is not active')
                if not stream.acknowledge(sequence):
                    return self.status()
                self._live_guide_request = None if self._live_guide_request == 'on' else 'off'
            self.jog_generation += 1
            self.live_guide_error = ''
            return self.status()

    def live_recording(self, lease, identifier):
        """The recorded-pass baseline of a step that completed cleanly in this session."""
        if not isinstance(identifier, str) or not 1 <= len(identifier) <= 64:
            raise ValueError('Specify the step id')
        self._live_collect()
        with self.transition_lock:
            self._require_live(lease)
            result = self.live_recordings.get(identifier)
            if result is None:
                issue = self.live_recording_issues.get(identifier)
                raise ValueError(issue or 'No recorded pass for this step in this session')
            return deepcopy(result)

    def cancel_jog(self, lease, sequence):
        """Invalidate queued continuations and request a checked smooth stop."""
        with self.transition_lock:
            if self.lease is None and not self.jog_session:
                # Release can finish ahead of an already queued browser cancel.
                # There is no session left to cancel; do not report a new fault.
                return self.status()
            if not self.jog_session or not self.lease or not secrets.compare_digest(lease or '', self.lease):
                raise ValueError('Jogging belongs to a different execution session')
            self.jog_generation += 1
            self.pending_plan = None
            if self.timing_hold_latched:
                # Browser cleanup may arrive after the timing pause closed the
                # planner. Cancellation is already complete; retain the hold.
                return self.status()
            if self.home_monitor is not None:
                # Preserve the existing independent supported Stop/torque-off policy.
                if self.support_enabled:
                    self.support_pause.set()
                else:
                    self.abort.set()
            if self.jog_stream:
                self.jog_stream.update({}, .3, sequence, cancel=True)
            return self.status()

    def execute(self, plan, max_run_seconds=None):
        if plan.get("return_home"):
            raise ValueError("Return Home must continue its original jogging session")
        with self.lock:
            if self.disconnect_requested:
                raise ValueError("Disconnect is still finishing; wait before reconnecting")
            self._check_plan_tool(plan)
            if self.gravity_status['configured'] and not self.gravity_status['ready']:
                raise ValueError(self.gravity_status['reason'])
            if self.gravity_status['ready'] and self.tool != 'wingman':
                raise ValueError('Loaded gravity profile does not match installed tool')
            if self.gravity_status['ready'] and self.gravity_status['installation_sha256'] != gravity_identity(self.config or {'tool': self.tool}):
                raise ValueError('Gravity model or hardware configuration changed; restart the controller to reload it')
            if max_run_seconds is not None:
                if (type(max_run_seconds) not in (int, float)
                        or not math.isfinite(max_run_seconds) or not 1 <= max_run_seconds <= 1800):
                    raise ValueError("Run deadline must be between 1 and 1800 seconds")
            if plan.get("simulation_only"):
                raise ValueError("Simulation-only plans cannot execute on physical hardware")
            if plan.get('live') and self.control_hz > LIVE_MAX_CONTROL_HZ:
                raise ValueError(f'Live sessions run at up to {LIVE_MAX_CONTROL_HZ} Hz (the force guard runs at its '
                                 'measured 50 Hz cadence). Choose 50, 100 or 200 Hz before starting a live session.')
            if not self.allow_execution:
                raise ValueError(
                    "Physical execution is disabled; restart with --allow-physical-execution"
                )
            if not self.status()["calibrated"]:
                raise ValueError(
                    "Record and apply joint limits before executing; the manufacturer profile must also be verified"
                )
            if not self.controller:
                raise ValueError("Connect the CAN adapter first")
            if self.worker and self.worker.is_alive():
                raise ValueError("A physical run is already active")
            # Clear a previous stop before any setup/model/preflight work. A Stop
            # arriving during that work must remain set through motor enable.
            jog_setup = self.setup_generation
            if plan.get('live') and not plan.get('jog'):
                raise ValueError('Live sessions run as controller-jog sessions; prepare one again')
            if plan.get('live') and (self.tool != 'wingman' or not self.gravity_status['ready']):
                raise ValueError(LIVE_SUPPORT_REQUIRED)
            if plan.get('jog') and plan.get('jog_setup_generation') != jog_setup:
                raise ValueError('Jog preparation expired; start jogging again')
            self.abort.clear()
            if plan.get('jog') and self.setup_generation != jog_setup:
                self.abort.set()
                raise ValueError('Stopped during jog preparation')
            self.support_pause.clear()
            self.pending_teaching_resume = None
            self.support_reason = ''
            self.timing_hold_latched = False
            self.support_health = None
            self.hold_blocked_joints.clear()
            self.setup_generation += 1
            self.recording_draft = None
            self.read()
            # Communication is allowed at any measured pose; motion is not.
            self.to_model(self.raw)
            if self.abort.is_set():
                raise ValueError("Stopped during execution preflight")
            if any(state != 0 for state in self.motor_states):
                raise ValueError(
                    "Motors are already enabled outside this run. Stop them before executing."
                )
            tolerance = np.array([0.035] * 6 + [0.001])
            if np.any(np.abs(np.array(self.actual) - plan["start"]) > tolerance):
                raise ValueError(
                    "Live pose differs from plan start. Capture the live pose and replan."
                )
            if plan.get('pose_tools'):
                # The explicit Execute/Teach request uses the selected pose's load.
                # Planning and editor changes alone never change powered support.
                self.tool_scene = deepcopy(plan.get('tool_scene'))
                self._tool_context = tool_context(self.tool, self.tool_scene)
                self._tool_identity = load_identity(self.tool_scene)
            self._support_target = (self.tool_scene, self._tool_identity) if plan.get('dock_protocol') else None
            self.lease = secrets.token_urlsafe(24)
            self.last_heartbeat = time.monotonic()
            self.error = ""
            self.last_fault = None
            self.elapsed = 0.0
            self.playback_accuracy = None
            self.pending_plan = None
            self.active_plan_id = plan.get("id")
            self.hold_generation += 1
            self.hold_target = None
            self.hold_position_check = {"settled": False, "reason": "new execution"}
            self.run_deadline = (time.monotonic() + max_run_seconds
                                 if max_run_seconds is not None else None)
            self.deadline_expired = False
            self.continuation_error = ""
            self.trace_archive.clear()
            plan = {**plan, 'gravity_compensation': bool(self.gravity_status['ready'])}
            self.trace = MotionTrace(plan, self.control_hz)
            self.trace.metadata["software"] = self.software
            self.ripple_spec = torque_ripple_spec(self.config)
            self._live_hardware_sha = self._live_hardware_identity() if plan.get('live') else None
            self.trace.metadata["torque_ripple"] = {
                "active": self.ripple_spec is not None,
                "configured": bool(self.config.get("torque_ripple")),
                "limit_nm": RIPPLE_LIMIT_NM,
                "note": "Commanded-angle Fourier feedforward for drive torque ripple, faded by "
                        "tanh(v/scale) like friction; inactive if model_offset changed since the fit."}
            self.trace.metadata["friction_feedforward"] = {
                "coulomb_nm": MOVING_FRICTION_NM[:self.motor_count].tolist(),
                "coulomb_negative_nm": MOVING_FRICTION_NEGATIVE_NM[:self.motor_count].tolist(),
                "viscous_nm_s_rad": MOVING_VISCOUS_NM_S_RAD[:self.motor_count].tolist(),
                "limit_nm": MOVING_FRICTION_LIMIT_NM,
                "velocity_scale_rad_s": MOVING_FRICTION_VELOCITY_RAD_S,
                "note": "Added to sent motion commands as coulomb*tanh(v/scale) + viscous*v (coulomb_negative_nm when v < 0), clipped to limit; "
                        "zero at rest, during teaching and in cached powered-hold commands."}
            self.trace.metadata['gravity'] = deepcopy(self.gravity_status)
            self.trace.metadata["torque_feedback_note"] = TORQUE_FEEDBACK_NOTE
            self.trace.metadata["hardware"] = {
                key: self.config.get(key) for key in
                ("tool", "profile_name", "kp", "kd", "model_sign", "model_offset", "gripper_m_per_rad",
                 "channel", "host_id", "adapter_usb", "watchdog_ms", "max_temperature_c", "reported_torque_offset")
            }
            self.phase = "preparing"
            self.support_enabled = bool(self.gravity_status['ready'])
            self.teaching_session = bool(plan.get('teaching'))
            self.jog_session = bool(plan.get('jog'))
            self.live_session = bool(plan.get('live'))
            self.live_guide = self._live_guide_request = self.live_guide_until = None
            self.live_guide_error = ''
            self.live_backoff_mm = LIVE_BACKOFF_DEFAULT_MM
            self._live = self._live_gravity = self._live_force_map = None
            self._live_events, self._live_recorders = {}, {}
            self.live_recordings.clear()
            self.live_recording_issues.clear()
            self.jog_generation += 1
            self._teaching_previous = None
            self.worker = threading.Thread(
                target=self._run, args=(plan,), daemon=True, name="rebot-execution"
            )
            try:
                self.worker.start()
            except RuntimeError:  # Thread limit, before any motor was enabled.
                self.worker = None
                self._disable_all()
                raise
            return {**self.status(), "lease": self.lease}

    def _check_abort(self):
        if self.abort.is_set():
            raise InterruptedError("Stopped by operator")
        if self.support_enabled and self.support_pause.is_set():
            raise SupportPause('Stopped by operator; powered hold requested')
        if time.monotonic() - self.last_heartbeat > 2.0:
            if self.support_enabled:
                raise SupportPause('Browser heartbeat lost; powered hold requested')
            raise InterruptedError("Browser heartbeat lost")

    def start_recording(self):
        with self.lock:
            if self.disconnect_requested:
                raise ValueError("Disconnect is still finishing; wait before reconnecting")
            if not self.controller:
                raise ValueError("Connect the CAN adapter first")
            if self.worker and self.worker.is_alive():
                raise ValueError("Stop the current run or recording first")
            self.setup_generation += 1
            self.recording_draft = None
            # No execution permission/calibration/pose checks: this is a logger.
            # Do not call read(), enable(), disable(), ensure_mode(), or send_mit().
            self.survey = JointRecording(self.config, self.survey_directory)
            self.record_stop.clear()
            self.recording_active = True
            self.recording_warning = ""
            self.error = ""
            self.phase = "recording"
            self.worker = threading.Thread(target=self._record_positions, daemon=True,
                                           name="rebot-passive-recording")
            try:
                self.worker.start()
            except RuntimeError:  # Thread limit. Stop must not find a recording that never began.
                self.worker, self.recording_active, self.phase = None, False, "ready"
                self.survey.finish("Recording could not start")
                raise
            return self.status()

    def stop_recording(self):
        self.record_stop.set()
        if self.recording_active and self.worker:
            self.worker.join(timeout=5)
            if self.worker.is_alive():
                raise ValueError("Recording is still finishing its disk write")
        return self.status()

    def survey_snapshot(self):
        if not self.survey:
            raise ValueError("No joint recording available in this session")
        return self.survey.summary()

    def _record_positions(self):
        began = time.monotonic()
        checkpoint = began
        try:
            while not self.record_stop.is_set():
                tick = time.monotonic()
                raw, measured, ages, fresh, states, faults, temperatures, errors, sequences = ([] for _ in range(9))
                for i, motor in enumerate(self.motors):
                    position = age = state = fault = temperature = None
                    error = ""
                    sequence = None
                    try:
                        snap = motor.get_state_snapshot()
                        feedback = motor.get_state()
                        if snap is not None and math.isfinite(snap.feedback_age_s):
                            age = float(snap.feedback_age_s)
                            sequence = getattr(snap, "feedback_sequence", None)
                        if feedback is not None:
                            if math.isfinite(feedback.pos):
                                position = float(snap.state.pos if sequence is not None else feedback.pos)
                            state, fault = int(feedback.status_code), int(feedback.fault_code)
                            if math.isfinite(feedback.t_mos) and math.isfinite(feedback.t_rotor):
                                temperature = max(float(feedback.t_mos), float(feedback.t_rotor))
                    except Exception as exc:
                        error = str(exc)
                    raw.append(position)
                    q = None if position is None else position * self.config['model_sign'][i] + self.config['model_offset'][i]
                    measured.append(q * self.config['gripper_m_per_rad'] if i == 6 and q is not None else q)
                    ages.append(age)
                    fresh.append(position is not None and age is not None and 0 <= age <= .3 and not error)
                    states.append(state)
                    faults.append(fault)
                    temperatures.append(temperature)
                    errors.append(error)
                    sequences.append(sequence)
                self.survey.append({'raw_rad': raw, 'measured': measured, 'feedback_age_s': ages,
                                    'fresh': fresh, 'motor_states': states, 'motor_faults': faults,
                                    'temperatures_c': temperatures, 'read_errors': errors,
                                    'feedback_sequence': sequences, 'temperature_limit_c': self.config['max_temperature_c']})
                self.recording_warning = "" if all(fresh) else "Telemetry gap recorded; waiting for fresh readings. Recording continues."
                # Partial samples remain in the file; don't feed nulls to the UI's 3D renderer.
                if all(fresh):
                    self.raw = raw
                    self.measured = self.actual = measured + ([0.] if self.motor_count == 6 else [])
                self.motor_states = states
                self.elapsed = tick - began
                if tick - checkpoint >= 1:
                    self.survey.checkpoint()
                    checkpoint = tick
                self.record_stop.wait(max(0, .02 - (time.monotonic() - tick)))
        except Exception as exc:
            self.error = f"Recording storage error: {exc}"
        finally:
            try:
                self.survey.finish(self.error or "Recording stopped")
            except Exception as exc:
                self.error = f"Recording save error: {exc}; captured JSONL rows remain on disk"
            self.recording_active = False
            self.phase = "fault" if self.error else "ready"
            # Deliberately NO motor enable/disable, torque, mode or watchdog writes.

    def _feedback(self, target=None, check_limits=True):
        raw = []
        raw_velocity = []
        temperatures = []
        torques = []
        sequences = []
        states = []
        received, uncertainty = [], []
        # MotorBridge already owns a background RX thread. Manual polling takes
        # its receive mutex and drains an unbounded queue; cached reads only here.
        for i, motor in enumerate(self.motors):
            lookup_start = time.monotonic()
            snap = motor.get_state_snapshot()
            lookup_end = time.monotonic()
            if (
                snap is None
                or not math.isfinite(snap.feedback_age_s)
                or snap.feedback_age_s > 0.3
            ):
                raise RuntimeError(f"J{i + 1} feedback stale or missing")
            received.append((lookup_start + lookup_end) / 2 - snap.feedback_age_s)
            uncertainty.append((lookup_end - lookup_start) / 2)
            # motorbridge 0.6.0 get_state_snapshot() drops fault_code when
            # constructing Python MotorState. get_state() preserves the field.
            s = motor.get_state()
            if s is None:
                raise RuntimeError(f"J{i + 1} missing motor state")
            if not all(math.isfinite(v) for v in (s.pos, s.vel, s.t_mos, s.t_rotor)):
                raise RuntimeError(f"J{i + 1} non-finite telemetry")
            if s.fault_code:
                raise RuntimeError(f"J{i + 1} motor fault {s.fault_code}")
            if max(s.t_mos, s.t_rotor) >= self.config["max_temperature_c"]:
                raise RuntimeError(f"J{i + 1} temperature cutoff")
            # Pair torque with the same cached sample as its age and sequence.
            torque = getattr(getattr(snap, "state", None), "torq", getattr(s, "torq", None))
            sequence = getattr(snap, "feedback_sequence", None)
            if torque is not None and not math.isfinite(torque):
                raise RuntimeError(f"J{i + 1} non-finite motor torque telemetry")
            if sequence is not None and (type(sequence) is not int or sequence < 0):
                raise RuntimeError(f"J{i + 1} invalid feedback sequence")
            position = s.pos
            if sequence is not None:
                position = snap.state.pos
                if not math.isfinite(position):
                    raise RuntimeError(f"J{i + 1} non-finite snapshot position")
            raw.append(position)
            # Position, velocity, torque and sequence must describe one snapshot.
            sample_velocity = snap.state.vel if sequence is not None else s.vel
            if not math.isfinite(sample_velocity):
                raise RuntimeError(f"J{i + 1} non-finite snapshot velocity")
            raw_velocity.append(sample_velocity)
            temperatures.append(max(s.t_mos, s.t_rotor))
            torques.append(float(torque) if torque is not None else None)
            sequences.append(sequence)
            states.append(s.status_code)
        q = None
        self.pose_warning = ""
        if self.config.get("calibration_verified"):
            try:
                q = self.to_model(raw)
            except ValueError as exc:
                if check_limits:
                    raise
                q = self.to_model(raw, check_limits=False)
                self.pose_warning = str(exc)
        measured = self.to_model(raw, check_limits=False) if q is not None else None
        if target is not None and np.any(np.abs(measured - np.asarray(target))
                                         > TRACKING_TOLERANCE):
            raise RuntimeError("Tracking error exceeded 0.18 rad / 4 mm")
        self.raw = raw
        self.measured = measured.tolist() if measured is not None else None
        self.actual = q.tolist() if q is not None else None
        velocity = np.zeros(7)
        velocity[:self.motor_count] = np.array(raw_velocity) * self.config["model_sign"][:self.motor_count]
        if self.motor_count == 7:
            velocity[6] *= self.config["gripper_m_per_rad"]
        self.actual_velocity = velocity.tolist() if q is not None else None
        self.temperatures = temperatures
        self.feedback_sample_at = time.monotonic()
        self.feedback_received_at = received
        self.feedback_timestamp_uncertainty = uncertainty
        # Conservative age at ONE common instant for existing safety consumers.
        self.feedback_ages = [self.feedback_sample_at - at + error
                              for at, error in zip(received, uncertainty)]
        self.torque_nm = torques
        self.feedback_sequence = sequences
        self.motor_states = states
        return q

    def _wait_for_reports(self):
        # A just-registered motor may not have its first 10–25 ms broadcast yet.
        deadline = time.monotonic() + 0.2
        while time.monotonic() < deadline:
            snapshots = [m.get_state_snapshot() for m in self.motors]
            if all(
                s is not None and math.isfinite(s.feedback_age_s)
                and s.feedback_age_s <= 0.3 for s in snapshots
            ):
                return
            time.sleep(0.005)
        if all(m.get_state_snapshot() is not None for m in self.motors):
            return  # _feedback supplies the specific stale joint error.
        raise RuntimeError("Missing RobStride active-report telemetry")

    def _run(self, plan):
        from motorbridge import Mode

        monitor = None
        last_target = None
        enabled = False
        accuracy = None
        teaching_transition = None
        jog_stream = None
        live = None
        jog_stopped = True
        last_sends = [None] * self.motor_count
        hold_window = _HoldPositionWindow(self.motor_count)
        tolerance = np.array([0.035] * 6 + [0.001])
        plan_start = np.asarray(plan["start"])
        timing = self.control_timing = ControlTiming()
        tool_changes = plan.get('tool_changes', [])
        tool_index = 0
        transfer_pending = None
        transfer_settled = True
        transfer_began = 0.
        load_switched = None  # When a load change made in passing (W3) was requested.
        dock_wait = None
        # Prevalidated immutable contexts; no hashing or serialization in CAN.
        tool_contexts = [tool_context(self.tool, c['tool_scene']) for c in tool_changes]
        tool_identities = [load_identity(c['tool_scene']) for c in tool_changes]
        tool_scenes = [plan.get('tool_scene')]
        scene_indices = []
        for change in tool_changes:
            if change['tool_scene'] not in tool_scenes:
                tool_scenes.append(change['tool_scene'])
            scene_indices.append(tool_scenes.index(change['tool_scene']))
        events = docking.events(plan, scene_indices)
        event_index = support_index = 0
        forces = self._force_moves(plan)
        gate_at = None
        seat = None  # docking.SeatShift after a seat push
        try:
            if self.support_enabled and not self.teaching_session and not self.jog_session:
                accuracy = EndpointAccuracy(plan, self.gravity_profile)
            options = {'gravity_profile': self.gravity_profile} if self.support_enabled else {}
            if plan.get('tool_scene') is not None:
                options['tool_scene'] = plan['tool_scene']
            if plan.get('dock_protocol'):
                options['dock'] = True
            if tool_changes:
                options['tool_scenes'] = tool_scenes
            if self.jog_session:
                options['check_collisions'] = False
            monitor = CollisionMonitor(plan.get("obstacles", []), self._check_abort, tool=self.tool, **options)
            # RobStride request_feedback() is a no-op. Explicit mechPos reads
            # prove all IDs respond; active-report timestamps prove live status.
            for motor in self.motors:
                self._check_abort()
                motor.robstride_get_param_f32(0x7019, timeout_ms=150)
            q = self._feedback()
            if np.any(np.abs(q - plan_start) > tolerance):
                raise RuntimeError(
                    "Arm moved during preflight; replan from the current pose"
                )
            self.parameters = []
            for i, motor in enumerate(self.motors):
                self._check_abort()
                motor.ensure_mode(Mode.MIT, 500)
                if motor.robstride_get_param_i8(0x7005, timeout_ms=150) != 0:
                    raise RuntimeError(f"J{i + 1} MIT mode verification failed")
                # RobStride 0x7028 uses 50 us ticks (20000 = 1 s).
                # motorbridge 0.6.0 set_can_timeout_ms writes ms unconverted
                # for RobStride. Use the typed parameter API and read back.
                ticks = int(self.config["watchdog_ms"] * 20)
                motor.robstride_write_param_u32(0x7028, ticks)
                value = motor.robstride_get_param_u32(0x7028, timeout_ms=150)
                if value != ticks:
                    raise RuntimeError(f"J{i + 1} CAN watchdog verification failed")
                self.parameters.append(
                    {"joint": i + 1, "run_mode": 0, "watchdog_ms": value / 20}
                )
            self._check_abort()
            # Mode setup can take time. Re-read before enabling any motor.
            for motor in self.motors:
                self._check_abort()
                motor.robstride_get_param_f32(0x7019, timeout_ms=150)
            q = self._feedback()
            if np.any(np.abs(q - plan_start) > tolerance):
                raise RuntimeError(
                    "Arm moved during mode setup; capture the live pose and replan"
                )
            monitor.initial(self.geometry_pose(), self._check_abort)
            alignment = plan_start_alignment(q, plan)
            if self.jog_session:
                # Start from fresh measured angles; never move back to a cached
                # preparation pose before accepting controller input.
                plan_start = q.copy()
                alignment = {**alignment, 'duration': 0., 'pieces': []}
            if self.teaching_session:
                # Teaching starts at the checked live pose; no playback alignment
                # or fixed-Home settling gate precedes Seeed's gain transition.
                alignment = {**alignment, 'duration': 0., 'pieces': []}
                teaching_transition = TeachingTransition(q, self.config, self.gravity_profile)
            # Native geometry stays in the existing isolated worker. Check the
            # full short alignment before any motor is enabled, including both
            # bounded endpoints. Do not blend unchecked targets in the loop.
            if alignment["duration"] > 0:
                for u in np.linspace(0, 1, 17):
                    monitor.initial(q + (plan_start - q) * u, self._check_abort)
            self._feedback()
            if np.any(np.abs(np.array(self.actual) - q) > np.array([.001] * 6 + [.00005])):
                raise RuntimeError("Arm moved during startup checks; replan from the current pose")
            monitor.initial(self.geometry_pose(), self._check_abort)
            self.trace.metadata["startup_alignment"] = alignment
            # Preload a hold at the checked live pose with the already verified
            # profile gains. A zero-Kp enable lets a gravity-loaded joint sag
            # before the old one-second gain ramp can support it.
            if self.support_enabled:
                self._gravity_update(monitor, self.measured)
                if any(type(s) is not int for s in self.feedback_sequence):
                    raise RuntimeError('Gravity support requires sequenced encoder feedback')
                if self.teaching_session:
                    self._check_teaching_feedback()
            if self.jog_session:
                jog_stream = JogStream(plan_start, self.tool, plan.get('obstacles', []), self._check_abort,
                                       tool_scene=plan.get('tool_scene'))
                self.jog_stream = jog_stream
                if self.live_session:
                    # Preallocate the guard and recorded-pass buffers before enable.
                    live = self._live = _LiveControl(self.config['model_sign'], self.ripple_spec,
                                                     reported_torque_offset(self.config))
                    jog_stream.baseline_validator = self._live_baseline
                    self.trace.metadata['live'] = {
                        'collision_checking': False, 'gravity_model': self.support_enabled,
                        'hardware_sha': self._live_hardware_sha,
                        'note': 'Live session: no collision checking. Force guard d = model_sign*torque_nm - '
                                'baseline (unslewed modeled gravity + moving friction and drive ripple of the '
                                'previous command, the unsigned ripple also at rest, plus a recorded residual '
                                'when a validated baseline applies; the model baseline then still runs as a '
                                'ceiling). Trips unload to the measured pose projected onto recorded stops '
                                'within the feedback noise band (trip measured_q keeps the raw reading); an '
                                'at-rest rated exceedance holds the commanded pose once, latched. guard_* '
                                'columns are its EWMA TCP force (N), worst ratio to a threshold, and baseline (N·m). '
                                'live_progress is the active live move progress (0-1).'}
                self._check_abort()
                self._feedback()
                if np.any(np.abs(np.asarray(self.actual) - q) > np.array([.001] * 6 + [.00005])):
                    raise RuntimeError('Arm moved during jog setup; start jogging again')
                monitor.initial(self.geometry_pose(), self._check_abort)
                if self.support_enabled:
                    self._gravity_update(monitor, self.measured)
            # Start scheduling protection after isolated workers are warm, so
            # their compute threads/processes do not inherit CAN's QoS. Native
            # activity setup and all allocation happen before motor enable.
            self.trace.metadata['control_timing'] = dict(timing.start())
            self._check_abort()
            self._feedback()
            if np.any(np.abs(np.asarray(self.actual) - q) > np.array([.001] * 6 + [.00005])):
                raise RuntimeError('Arm moved during control timing setup; replan')
            # Native activity initialization can take time on its first use.
            # Refresh geometry/feedforward before enabling rather than starting
            # with an aged result and immediately faulting in the powered loop.
            monitor.initial(self.geometry_pose(), self._check_abort)
            if self.support_enabled:
                self._gravity_update(monitor, self.measured)
            initial_commands = self.position_commands(q, np.zeros(7),
                gravity=self.gravity_effort if self.support_enabled else None)
            self.hold_commands = initial_commands
            for i, motor in enumerate(self.motors):
                self._check_abort()
                send_started = time.monotonic()
                motor.send_mit(*initial_commands[i])
                last_sends[i] = send_started
                self._check_abort()
                motor.enable()
            enabled = True
            period = 1 / self.control_hz
            began = time.monotonic()
            trajectory_began = began + alignment["duration"]
            trace_began = began
            tick = began
            self.phase = "running"
            last_target = q
            last_command_at = None
            last_velocity = np.zeros(7)
            # Keep only the existing feedback freshness horizon for Dock lines.
            sent_history = None
            if plan.get('dock_protocol'):
                sent_history = deque([(tuple(last_sends), q, last_velocity)],
                                     maxlen=math.ceil(.3 / period) + 1)
            guide = None
            while True:
                try:
                    self._check_abort()
                    now = time.monotonic()
                    stages = [("loop_start", now - trace_began, thread_time())]
                    if now - tick > 0.15:
                        raise ControlLoopOverrun(tick, now, 'loop_start')
                    self._feedback(None if self.teaching_session or guide is not None else last_target)
                    stages.append(("feedback_done", time.monotonic() - trace_began, thread_time()))
                    if now - began > 0.15 and any(s != 2 for s in self.motor_states):
                        raise RuntimeError("A motor left run mode unexpectedly")
                    measured = np.array(self.measured)
                    monitor.pose_lag = pose_lag(last_velocity, period)
                    dock_target = dock_velocity = None
                    if sent_history:
                        dock_target, dock_velocity = docking.sent_reference(sent_history, self.feedback_received_at)
                    if self.teaching_session or guide is not None:
                        self._check_teaching_feedback()
                    hold_check = hold_window.update(self.feedback_sequence, self.feedback_ages,
                                                    measured, self.feedback_sample_at)
                    elapsed_tool = max(0., now - trajectory_began)
                    if event_index < len(events) and now >= trajectory_began and transfer_settled:
                        change = events[event_index]
                        if change.get('passing') and elapsed_tool >= change['start']:
                            # Both slides run through W3 at speed. Switch the carried load here;
                            # the line's own corridor and stall checks cover the position.
                            event_index += 1
                            support_index = change['number']
                            self._support_target = (tool_scenes[change['scene']], tool_identities[support_index-1])
                            monitor.gravity.select_scene(change['scene'])
                            transfer_pending = load_switched = now
                            self.trace.metadata.setdefault('dock_waits', []).append({
                                'tool_index': support_index, 'action': 'support', 'planned_time_s': change['start'],
                                'wall_start_s': now - trace_began, 'wait_seconds': 0., 'status': 'passed'})
                        elif elapsed_tool >= change['start']:
                            if dock_wait is None:
                                dock_wait = {'tool_index': change.get('number', tool_index),
                                    'action': change['action'],
                                    'planned_time_s': change['start'],
                                    'wall_start_s': trajectory_began + change['start'] - trace_began,
                                    'wait_seconds': 0., 'status': 'waiting'}
                                self.trace.metadata.setdefault('dock_waits', []).append(dock_wait)
                            dock_wait['wait_seconds'] = now - trace_began - dock_wait['wall_start_s']
                            # Keep commanding the checked dock pose against latch
                            # resistance. Freeze only trajectory time, never CAN,
                            # watchdog, lease, run deadline or feedback checks.
                            # The full model/load interval starts AFTER arrival.
                            trajectory_began += elapsed_tool - change['start']
                            elapsed_tool = change['start']
                            forces.watch_seat(change, measured, self.torque_nm)
                            pushing = forces.pushing(change)
                            if pushing:
                                dock_wait['push_seconds'] = dock_wait['wait_seconds']
                            settling = dock_wait['wait_seconds'] - dock_wait.get('push_seconds', 0.)
                            if 'seat_direction' in change:
                                if seat is None or not seat.back:  # Follow the arm until it starts back.
                                    seat = (forces.seat_shift(change, measured, plan['duration'])
                                            or (seat if seat is not None and seat.released else None))
                                if seat is not None:
                                    seat.level = forces.release_level(change)
                                    seat.back = min(1., settling / docking.SeatShift.RETURN_S)
                            expected_q = change['q'] if seat is None else change['q'] + seat.at(change['start'])[0]
                            # After a seat push the arm only has to be back and at rest, no
                            # further out than W2: friction may leave it off the entry pose.
                            near = (seat.returned if seat is not None and 'seat_direction' in change else
                                    np.all(np.abs(measured - expected_q) <= HOLD_TARGET_TOLERANCE))
                            # Dock lines check only the position here. A tool change still proves
                            # 0.2 s of rest before departure, inside its own hold.
                            arrived = not pushing and near and ('coupling' in change or hold_check['settled'])
                            # A shifted lift ends beside W1 by the same offset; joints cover it.
                            if 'coupling' in change and arrived and (seat is None or 'seat_direction' in change):
                                actual = monitor.coupling(measured, trajectory_began + change['start'] - settling)
                                arrived = actual is not None and docking.aligned(
                                    change['coupling'], actual, dock_wait,
                                    DOCK_AXIS_TOLERANCE_M, CARTESIAN_ANGULAR_TOLERANCE_RAD, change.get('seat_direction'))
                            if change.get('axis_unit') is not None:
                                # After a force move, also require the TCP at the
                                # dock along that stroke's axis (joint tolerance
                                # alone accepted a tool 4 mm short of seated).
                                unit, axis_tolerance = change['axis_unit'], change['axis_tolerance_m']
                                axis_error = float(unit @ (measured[:6] - np.asarray(change['q'][:6])))
                                dock_wait['axis_error_m'] = axis_error
                                if 'seat_direction' in change:
                                    axis_error = min(0., axis_error)  # Past W2 is seated.
                                arrived = arrived and abs(axis_error) <= axis_tolerance
                            if settling > DOCK_SETTLE_TIMEOUT_S:
                                dock_wait['status'] = 'timed_out'
                                if 'axis_error_m' in dock_wait and abs(dock_wait['axis_error_m']) > change['axis_tolerance_m']:
                                    raise SupportPause(
                                        f"Tool is {dock_wait['axis_error_m'] * 1000:.1f} mm from the dock along the "
                                        "slot after 5 seconds, so the transfer was not made; powered hold requested" + forces.push_report())
                                raise SupportPause('Dock latching did not settle within 5 seconds; powered hold requested'
                                                   + forces.push_report())
                            if arrived:
                                dock_wait['status'] = 'settled'
                                dock_wait = None
                                event_index += 1
                                action = change['action']
                                if action != 'arrival':
                                    if action == 'both':
                                        monitor.select_scene(change['scene'])
                                    elif action == 'geometry':
                                        monitor.collision.select_scene(change['scene'])
                                    else:
                                        monitor.gravity.select_scene(change['scene'])
                                    transfer_pending = transfer_began = now
                                    transfer_settled = False
                                    if action != 'geometry':
                                        support_index = change['number']
                                        if plan.get('dock_protocol'):
                                            self._support_target = (tool_scenes[change['scene']], tool_identities[support_index-1])
                                    if action != 'support':
                                        tool_index = change['number']
                                        self.tool_scene = change['tool_scene']
                                        self._tool_context = tool_contexts[tool_index - 1]
                                        self._tool_identity = tool_identities[tool_index - 1]
                    monitor.check(self.geometry_pose(measured))
                    if transfer_pending is not None:
                        if monitor.latest is not None:
                            transfer_pending = None
                        elif now - transfer_pending > .25:
                            raise SupportPause('Tool transfer model feedback missing; powered hold requested')
                    if self.home_monitor is not None:
                        self.home_monitor.check(self.geometry_pose(measured))
                        if time.monotonic() - self.home_input_at > .35:
                            if self.support_enabled:
                                raise SupportPause('Controller input lost during Return Home; powered hold requested')
                            raise InterruptedError('Controller input lost during Return Home')
                    if self.support_enabled and transfer_pending is None:
                        self._gravity_update(monitor, measured, period)
                    if load_switched is not None:
                        if transfer_pending is None and (not self.support_enabled or
                                np.max(np.abs(self._modeled_gravity(monitor, measured) - self.gravity_effort)) <= .01):
                            load_switched = None
                        elif now - load_switched >= docking.HANDOFF_READY_S:
                            raise SupportPause('Tool load did not settle after W3; powered hold requested')
                    if not transfer_settled and elapsed_tool >= events[event_index - 1]['end']:
                        completed = events[event_index - 1]
                        unready = None
                        if (transfer_pending is not None or (self.support_enabled and
                                np.max(np.abs(self._modeled_gravity(monitor, measured) - self.gravity_effort)) > .01)):
                            unready = 'Tool load did not settle before departure; powered hold requested'
                        elif 'coupling' in completed:
                            record = self.trace.metadata['dock_waits'][-1]
                            actual = monitor.coupling(measured, trajectory_began + completed['start'])
                            after = record['after'] = {}
                            if (not hold_check['settled'] or actual is None or
                                    (seat is None and
                                     np.any(np.abs(measured - completed['q']) > HOLD_TARGET_TOLERANCE)) or
                                    not docking.aligned(completed['coupling'], actual, after,
                                                        DOCK_AXIS_TOLERANCE_M, CARTESIAN_ANGULAR_TOLERANCE_RAD,
                                                        completed.get('seat_direction'))):
                                unready = 'Coupling moved during transfer; powered hold requested'
                        if unready is None:
                            transfer_settled = True
                        elif now - transfer_began < (docking.HANDOFF_READY_S if hold_check['settled']
                                                     else DOCK_SETTLE_TIMEOUT_S):
                            # Not ready yet: keep holding just short of the end, so the
                            # next stroke cannot start, and check again on the next tick.
                            trajectory_began += elapsed_tool - (completed['end'] - 1e-6)
                            elapsed_tool = completed['end'] - 1e-6
                        else:
                            raise SupportPause(unready)
                    stages.append(("collision_done", time.monotonic() - trace_began, thread_time()))
                    with self.transition_lock:
                        pending, self.pending_plan = self.pending_plan, None
                        if pending is not None:
                            candidate, owner = pending
                            if (self.abort.is_set() or self.support_pause.is_set() or owner != self.lease or self.phase != "holding"
                                    or (self.jog_session and candidate.get('jog_generation') != self.jog_generation)
                                    or not self.status()["hold_settled"]
                                    or not hold_check["settled"]
                                    or candidate.get("hold_generation") != self.hold_generation
                                    or not np.array_equal(candidate["start"], last_target)
                                    or np.any(np.abs(measured - last_target)
                                              > TRACKING_TOLERANCE)
                                    or self.deadline_expired or (self.run_deadline is not None
                                                                and now >= self.run_deadline)):
                                self.continuation_error = "Held pose or run changed before continuation; replan"
                            else:
                                previous = self.trace
                                self.trace_archive.append(previous)
                                self.trace = MotionTrace(candidate, self.control_hz)
                                for key in ("hardware", "torque_feedback_note", "software", "gravity", "control_timing"):
                                    self.trace.metadata[key] = previous.metadata[key]
                                plan = candidate
                                forces = self._force_moves(plan)
                                gate_at = None
                                seat = None
                                self.returning_home = bool(candidate.get('return_home'))
                                if self.returning_home and self.support_enabled:
                                    accuracy = EndpointAccuracy(plan, self.gravity_profile)
                                trajectory_began = trace_began = now
                                self.active_plan_id = plan.get("id")
                                self.hold_generation += 1
                                self.hold_target = None
                                hold_window = _HoldPositionWindow(self.motor_count)
                                hold_check = {"settled": False, "reason": "new trajectory"}
                                self.phase = "running"
                        guide_request, self._live_guide_request = self._live_guide_request, None
                    guide_end = None
                    if guide_request == 'on' and guide is None and live is not None:
                        if (jog_stopped and jog_stream._pending_freeze() is None and not jog_stream._live_busy()
                                and not jog_stream.replay and not jog_stream.history_request
                                and not jog_stream.direction and jog_stream.live_mode != 'backoff'):
                            # Same session, no torque cycle: blend from the held command to hand guiding.
                            guide = {'transition': TeachingTransition(last_target, self.config, self.gravity_profile),
                                     'began': now}
                            self.live_guide = 'guide_transition'
                            self.live_guide_until = now + self.gravity_profile['teaching_seconds']
                            self._teaching_previous = None
                            hold_window = _HoldPositionWindow(self.motor_count)
                            hold_check = {"settled": False, "reason": "guide transition"}
                            if self.trace is not None:
                                self.trace.metadata['live_guides'] = self.trace.metadata.get('live_guides', 0) + 1
                        else:
                            self.live_guide_error = 'Guide mode was not started: the arm was not at rest'
                    elif guide_request in ('off', 'halt') and guide is not None:
                        guide_end = guide_request
                    # Only the initial run aligns the target. Holding gains stay at
                    # the commissioned values throughout startup and continuations.
                    elapsed = max(0.0, now - trajectory_began)
                    # Plan time is pinned at arrival, then advances through
                    # the stationary handoff. Track the same coupling target
                    # with the incoming line until both checks have passed.
                    dock_event = (change if dock_wait is not None else
                                  events[event_index - 1] if not transfer_settled else None)
                    gain = 1.
                    stiffness = damping = None
                    if accuracy is not None and now >= trajectory_began:
                        self.playback_accuracy = accuracy.update(elapsed, measured, hold_check['settled'])
                        self.trace.metadata['endpoint_accuracy'] = self.playback_accuracy
                    stages.append(("state_done", time.monotonic() - trace_began, thread_time()))
                    if self.run_deadline is not None and now >= self.run_deadline:
                        if self.support_enabled:
                            raise SupportPause('Run deadline reached; powered hold requested')
                        self.deadline_expired = True
                        target, velocity = last_target.copy(), np.zeros(7)
                    elif now < trajectory_began:
                        target, velocity = sample_plan_state(alignment, now - began)
                    elif dock_event is not None:
                        target, velocity = dock_event['q'], np.zeros(7)
                        if seat is not None:
                            target = target + seat.at(dock_event['start'])[0]
                        gate_at = now
                    elif self.teaching_session:
                        if elapsed >= plan['duration']:
                            raise SupportPause('Teaching time ended; powered hold requested')
                        moved = teaching_transition.excursion(measured, now)
                        if moved is not None:
                            raise SupportPause(
                                f'Gravity mode stopped: J{moved[0]} moved {moved[1]:.0f}° without a pause '
                                f'(limit {np.degrees(teaching_transition.excursion_limit):.0f}°). Holding; '
                                'resume gravity mode to continue from here.')
                        target, stiffness, damping, guidance_ready = teaching_transition.update(elapsed, measured)
                        velocity = np.zeros(7)
                        self.phase = 'teaching' if guidance_ready else 'teaching_transition'
                    elif guide is not None:
                        if guide_end is None and now >= self.live_guide_until:
                            guide_end = 'timeout'
                        elif guide_end is None and now - jog_stream.input_at > INPUT_TIMEOUT:
                            guide_end = 'input'
                        elif guide_end is None:
                            guide['moved'] = guide['transition'].excursion(measured, now)
                            if guide['moved'] is not None:
                                guide_end = 'excursion'
                        if guide_end is None:
                            # Readings within the noise band past a recorded stop (e.g. the
                            # folded-Home bumper) are the arm on that stop: command the stop.
                            target, stiffness, damping, guidance_ready = guide['transition'].update(
                                now - guide['began'], np.asarray(self.geometry_pose(measured), dtype=float))
                            velocity = np.zeros(7)
                            self.phase = 'teaching' if guidance_ready else 'teaching_transition'
                            self.live_guide = 'guide' if guidance_ready else 'guide_transition'
                        else:
                            # Stiff hold at the MEASURED pose with commissioned gains (never the
                            # terminal support hold). The lock-free freeze re-anchors the jog
                            # timeline there and clears history: hand motion is not retraceable.
                            # Measured, projected onto a recorded stop within the noise band
                            # (_feedback refuses larger overruns), so the hold is commandable.
                            target = np.asarray(self.geometry_pose(measured), dtype=float)
                            target[6] = last_target[6]
                            velocity = np.zeros(7)
                            jog_stream.freeze(now, target, None, kind='halt' if guide_end == 'halt' else 'guide')
                            moved_by, limit = guide.get('moved'), guide['transition'].excursion_limit
                            guide = None
                            self.live_guide = self.live_guide_until = None
                            if guide_end == 'timeout':
                                self.live_guide_error = 'Guide time ended; holding at the measured pose.'
                            elif guide_end == 'excursion':
                                self.live_guide_error = (
                                    f'Guide stopped: J{moved_by[0]} moved {moved_by[1]:.0f}° without a pause '
                                    f'(limit {np.degrees(limit):.0f}°). Holding; turn Guide on again to continue.')
                            elif guide_end == 'input':
                                self.live_guide_error = 'Controller input stopped arriving; guide ended in a hold.'
                            hold_window = _HoldPositionWindow(self.motor_count)
                            hold_check = {"settled": False, "reason": "guide ended"}
                            jog_stopped = True
                            self.phase = 'holding'
                    elif jog_stream is not None and not self.returning_home:
                        (target, velocity, _, _), jog_stopped = jog_stream.sample(now, measured)
                        self.phase = 'holding' if jog_stopped else 'running'
                    else:
                        target, velocity = sample_plan_state(plan, min(elapsed, plan["duration"]))
                        # Force-move progress gate: slow/stop plan time while the
                        # tool lags the stroke; advance it to a tool that ran ahead.
                        # Feedback tracks the last sent command. Comparing it to
                        # the next command mistakes a tick of travel for resistance.
                        try:
                            correction, rate = forces.gate(elapsed, now - gate_at if gate_at is not None else 0.,
                                                           measured, last_target, dock_target=dock_target)
                        except ForceMoveStalled as exc:
                            raise SupportPause(str(exc) + forces.push_report()) from exc
                        gate_at = now
                        if correction:
                            trajectory_began += correction
                            elapsed = max(0.0, now - trajectory_began)
                            target, velocity = sample_plan_state(plan, min(elapsed, plan["duration"]))
                        if seat is not None:
                            shift, shift_rate = seat.at(elapsed)
                            target, velocity = target + shift, velocity + shift_rate
                        if rate != 1.:
                            velocity = np.asarray(velocity) * rate
                    live_context = None
                    if live is not None:
                        tau = live.torque(self.torque_nm)
                        if guide is not None:
                            trip = live.rated(tau, 'rated torque exceeded while hand guiding', now)
                        else:
                            live_context = jog_stream.live_context(now)
                            trip = live.update(now, live_context, not jog_stopped, tau,
                                               self._live_gravity if self.support_enabled else None,
                                               self._live_force_map if self.support_enabled else None,
                                               last_velocity, last_target)
                        commanded = trip is not None and trip.pop('hold', None) == 'commanded'
                        if commanded and (jog_stream._pending_freeze() is not None
                                          or jog_stream.backoff_job is not None
                                          or jog_stream.live_mode == 'backoff' or jog_stream.trip is not None):
                            # An at-rest rated exceedance never replaces a latched trip or its
                            # pending back-off (and the queue is already gone): readout/trace only.
                            if self.trace is not None:
                                trips = self.trace.metadata.setdefault('live_trips', [])
                                if len(trips) < 64:
                                    trips.append({**trip, 'time': now - trace_began,
                                                  'suppressed': 'a trip is already latched'})
                            trip = None
                        if trip is not None:
                            if commanded:
                                # At rest: keep the fixed commanded pose with zero velocity (as
                                # _powered_hold does), latched; never yield toward measured.
                                hold = target.copy()
                            else:
                                # Unload at once: hold the MEASURED pose (commanded J7) with zero
                                # velocity this tick; the jog worker then backs off along the
                                # executed path. Never SupportPause: the session stays live.
                                # Readings within the noise band past a recorded stop are the arm
                                # on that stop: project onto it so the hold stays commandable.
                                hold = np.asarray(self.geometry_pose(measured), dtype=float)
                                hold[6] = target[6]
                            trip['measured_q'] = measured.tolist()  # The raw reading, for traces.
                            trip['item_id'] = live_context['item_id'] if live_context is not None else None
                            trip['backoff_mm'] = self.live_backoff_mm
                            jog_stream.freeze(now, hold, trip)
                            target, velocity = hold, np.zeros(7)
                            stiffness = damping = None
                            jog_stopped = True
                            if guide is not None:
                                guide = None
                                self.live_guide = self.live_guide_until = None
                                hold_window = _HoldPositionWindow(self.motor_count)
                                hold_check = {"settled": False, "reason": "guide ended by torque trip"}
                            self.phase = 'holding'
                            if self.trace is not None:
                                trips = self.trace.metadata.setdefault('live_trips', [])
                                if len(trips) < 64:
                                    trips.append({**trip, 'time': now - trace_began})
                    stages.append(("sample_done", time.monotonic() - trace_began, thread_time()))
                    # Smoothly release position stiffness only after gravity support
                    # is established. Damping and gravity remain throughout teaching.
                    base_commands = self.position_commands(target, velocity, ramp=gain,
                        gravity=self.gravity_effort if self.support_enabled else None,
                        damping=damping, stiffness=stiffness)
                    # Teaching releases stiffness and is guided by hand: no friction push.
                    commands = (base_commands if self.teaching_session or guide is not None
                                else self.with_moving_friction(base_commands, velocity, target))
                    # Planned force-move effort: sent commands only, never the
                    # cached hold, so any stop or hold drops it immediately.
                    force_nm = None
                    if (forces.moves and not self.teaching_session and (jog_stream is None or self.returning_home)
                            and now >= trajectory_began and not self.deadline_expired):
                        # Use the full signed feedforward already going to the
                        # drives (gravity, friction and ripple), in model axes.
                        feedforward = [c[4] * self.config['model_sign'][i] for i, c in enumerate(commands[:6])]
                        drive = {}
                        if plan.get('dock_protocol'):
                            # PD is generated inside each drive on the NEW command.
                            # The measured lag for the coupling spring uses the last sent one.
                            dv = np.asarray(velocity[:6]) - self.actual_velocity[:6]
                            dq = np.asarray(target[:6]) - measured[:6]
                            pd = np.array([c[2]*dq[i] + c[3]*dv[i] for i, c in enumerate(commands[:6])])
                            drive = dict(pd=pd, gravity=self.gravity_effort, dock_target=dock_target,
                                         velocity_error=dock_velocity - self.actual_velocity[:6],
                                         age=max(self.feedback_ages[:6]))
                        try:
                            force_nm = forces.effort(elapsed, measured, last_target, feedforward,
                                                     dt=period, dock_event=dock_event,
                                                     arrived=not transfer_settled, **drive)
                        except ForceMoveStalled as exc:
                            raise SupportPause(str(exc)) from exc
                    if force_nm is not None:
                        # J1-J6 only; a gripper's J7 never receives arm force.
                        commands = [(*c[:4], c[4] + (float(force_nm[i] * self.config['model_sign'][i]) if i < 6 else 0.))
                                    for i, c in enumerate(commands)]
                    command_at = time.monotonic()
                    if command_at - tick > .15:
                        raise ControlLoopOverrun(tick, command_at, 'before_send')
                    stages.append(("commands_ready", command_at - trace_began, thread_time()))
                    motor_sends = []
                    for i, motor in enumerate(self.motors):
                        self._check_abort()
                        send_start = time.monotonic()
                        try:
                            motor.send_mit(*commands[i])
                            last_sends[i] = send_start
                        except Exception:
                            self.trace.metadata["failed_send"] = {
                                "joint": i + 1, "command": commands[i],
                                "start": send_start - trace_began, "end": time.monotonic() - trace_began,
                                "completed_sends": motor_sends, "commands": commands,
                            }
                            raise
                        motor_sends.append((send_start - trace_began, time.monotonic() - trace_began))
                    sent_at = time.monotonic()
                    stages.append(("sends_done", sent_at - trace_began, thread_time()))
                    row = {
                        "process_cpu_s": process_time(),
                        'tool_index': tool_index,
                        "control_stages": stages,
                        "wall_time": now - trace_began, "trajectory_time": elapsed if jog_stream and not self.returning_home else min(elapsed, plan["duration"]),
                        "phase": ("alignment" if now < trajectory_began else (self.phase if guide is not None else 'settling' if jog_stopped else 'motion') if jog_stream and not self.returning_home else self.phase if self.teaching_session else "motion"
                                  if elapsed < plan["duration"] and not self.deadline_expired else "settling"),
                        "desired_position": target.tolist(), "desired_velocity": velocity.tolist(),
                        "actual_position": measured.tolist(), "actual_velocity": list(self.actual_velocity),
                        "raw_position": list(self.raw),
                        "temperatures_c": list(self.temperatures),
                        "motor_states": list(self.motor_states),
                        # _feedback rejects any nonzero fault before commanding.
                        "fault_codes": [0] * self.motor_count,
                        "tracking_error": (measured - last_target).tolist(),
                        "feedback_age": list(self.feedback_ages),
                        "torque_nm": list(self.torque_nm),
                        "feedback_sequence": list(self.feedback_sequence),
                        "feedback_received_time": [at - trace_began for at in self.feedback_received_at],
                        "feedback_timestamp_uncertainty": list(self.feedback_timestamp_uncertainty),
                        "sample_time": now - trace_began,
                        "command_time": command_at - trace_began,
                        "motor_commands": commands,
                        "gravity_nm": self.gravity_effort.tolist() if self.support_enabled else [0.] * self.motor_count,
                        "force_nm": ([*force_nm.tolist(), *[0.] * (self.motor_count - 6)] if force_nm is not None
                                     else [0.] * self.motor_count),
                        "motor_send_times": motor_sends,
                        "command_interval": command_at - last_command_at if last_command_at is not None else None,
                        "command_latency": command_at - now,
                        "send_duration": sent_at - command_at,
                        "deadline_lateness": max(0, now - tick),
                    }
                    if live is not None:
                        readout = live.readout
                        row.update(guard_force_n=readout['force_n'], guard_ratio=readout['ratio'],
                                   live_progress=live.progress,
                                   guard_baseline_nm=([*live.baseline.tolist(), *[0.] * (self.motor_count - 6)]
                                                      if live.guard.active else None))
                    if sent_history is not None:
                        row['support_index'] = support_index
                        if force_nm is not None:
                            row.update(forces.dock_sample)
                    last_command_at = command_at
                    last_target = target
                    last_velocity = velocity
                    if sent_history is not None:
                        sent_history.append((tuple(last_sends), target, velocity))
                    # Cache the exact transmitted position/feedforward with
                    # zero velocity and commissioned hold gains. Recovery must
                    # not depend on a command builder or geometry succeeding.
                    self.hold_commands = [(cmd[0], 0., self.config['kp'][i], self.config['kd'][i], cmd[4])
                                          for i, cmd in enumerate(base_commands)]
                    self.elapsed = elapsed if jog_stream and not self.returning_home else min(elapsed, plan["duration"])
                    with self.transition_lock:
                        if (self.teaching_session or guide is not None) and self.phase == 'teaching':
                            self.hold_position_check = hold_check
                            if guide is not None:
                                self.hold_target = None
                        elif guide is not None:
                            self.hold_target = None
                            self.hold_position_check = {"settled": False, "reason": "guide transition"}
                        elif (jog_stream is not None and not self.returning_home and now >= trajectory_began and jog_stopped) or ((jog_stream is None or self.returning_home) and elapsed >= plan["duration"] and dock_wait is None) or self.deadline_expired:
                            self.phase = "holding"
                            self.hold_target = target.tolist()
                            if np.any(np.abs(measured - target) > TRACKING_TOLERANCE):
                                hold_check = {**hold_check, "settled": False, "reason": "tracking error exceeds existing motion limit"}
                            hold_check = {**hold_check, "target_error_rad_m": (measured-target).tolist(),
                                          "target_reached": bool(np.all(np.abs(measured-target) <= HOLD_TARGET_TOLERANCE))}
                            self.hold_position_check = hold_check
                        else:
                            if jog_stream:
                                self.hold_target = None
                            self.hold_position_check = {"settled": False, "reason": "trajectory active"}
                    finished_at = time.monotonic()
                    stages.append(("cycle_done", finished_at - trace_began, thread_time()))
                    try:
                        next_tick = next_control_tick(tick, finished_at, period)
                    except ControlLoopOverrun:
                        row.update(control_overrun=True, cycle_elapsed_s=finished_at - tick, skipped_ticks=0)
                        # Also keep the fault sample when the normal trace window
                        # has ended during a long final hold.
                        self.trace.metadata["overrun_sample"] = row
                        self.trace.append(row)
                        raise
                    row["skipped_ticks"] = max(0, round((next_tick - tick) / period) - 1)
                    self.trace.append(row, timing_origin=trace_began, clock=time.monotonic)
                    tick = next_tick
                    self._wait_control_tick(tick)
                except ControlLoopOverrun as exc:
                    self._record_control_overrun(exc, trace_began, last_sends)
                    if not self.support_enabled or not enabled or last_target is None:
                        raise
                    if self.abort.is_set():
                        break
                    # Cancel this run permanently. Never sample a later point,
                    # resume hand guidance, or enable a motor after the gap.
                    self.timing_hold_latched = True
                    self.support_reason = TIMING_HOLD_REASON
                    if jog_stream:
                        jog_stream.close(wait=False, reason=TIMING_HOLD_REASON)
                    self._powered_hold(last_target, self.support_reason, monitor, trace_began, last_sends)
                    break
                except SupportPause as exc:
                    self.support_reason = str(exc)
                    if jog_stream:
                        # A jog/live session never resumes from this hold (resume needs a
                        # teaching session): stop the stream's virtual timeline so it cannot
                        # report a back-off or live move the arm did not finish.
                        jog_stream.close(wait=False, reason=str(exc))
                    resumed = self._powered_hold(last_target, str(exc), monitor, trace_began, last_sends)
                    if resumed is None:
                        break
                    # Resume from fresh held feedback, never from the original Home.
                    last_target = resumed
                    teaching_transition = TeachingTransition(resumed, self.config, self.gravity_profile)
                    hold_window = _HoldPositionWindow(self.motor_count)
                    trajectory_began = tick = time.monotonic() + period
                    self.elapsed = 0.
                    last_command_at = gate_at = None
                    self._wait_control_tick(tick)
        except SupportPause as exc:
            self.support_reason = str(exc)
            if jog_stream:
                jog_stream.close(wait=False, reason=str(exc))
            if enabled and last_target is not None and not self.abort.is_set():
                # No recovery route. Geometry still runs in the isolated worker.
                self._powered_hold(last_target, str(exc), monitor, trace_began, last_sends)
        except InterruptedError as exc:
            self.error = str(exc) if str(exc) != "Stopped by operator" else ""
        except Exception as exc:
            self.error = str(exc)
            # Preserve the fault before recovery/idle telemetry changes it,
            # including the asynchronous monitor's exact checked pose.
            self.last_fault = {
                "error": self.error,
                "plan_id": plan.get("id"),
                "elapsed": self.elapsed,
                "checked_q": getattr(exc, "pose", None),
                "latest_feedback_q": list(self.actual) if self.actual is not None else None,
                "last_commanded_q": last_target.tolist() if last_target is not None else None,
                "torque_nm": list(self.torque_nm),
                "feedback_age": list(self.feedback_ages),
                "feedback_sequence": list(self.feedback_sequence),
                "motor_states": list(self.motor_states),
            }
            if self.trace is not None:
                self.trace.metadata["fault"] = deepcopy(self.last_fault)
        finally:
            # A supported, enabled arm must not lose torque because Python left
            # the motion loop. Faults latch the last target; only an explicit
            # release/disconnect/shutdown sets abort and permits global disable.
            try:
                while enabled and self.support_enabled and not self.abort.is_set():
                    self.timing_hold_latched = True
                    if jog_stream:
                        jog_stream.close(wait=False, reason=self.error or self.support_reason or None)
                    self._powered_hold(last_target, self.error or self.support_reason or
                                       'Motion ended unexpectedly; fixed hold requested',
                                       monitor, trace_began, last_sends)
                self._disable_all()
            finally:
                timing.close()
                if self.trace is not None and 'control_timing' in self.trace.metadata:
                    self.trace.metadata['control_timing']['ended'] = True
            if jog_stream:
                if self.trace is not None:
                    self.trace.metadata['jog_status'] = jog_stream.status()
                jog_stream.close()
            self.jog_stream = None
            with self.transition_lock:
                home_monitor, self.home_monitor = self.home_monitor, None
                self.returning_home = False
            if home_monitor:
                home_monitor.close()
            if monitor:
                monitor.close()

    def _check_teaching_feedback(self):
        current = list(self.feedback_sequence)
        previous = getattr(self, '_teaching_previous', None)
        self._teaching_previous = current
        if any(type(s) is not int for s in current) or max(self.feedback_ages) > .1:
            raise RuntimeError('Hand guidance requires fresh sequenced encoder feedback')
        if previous is None:
            return
        for i in range(6):
            if current[i] < previous[i]:
                raise RuntimeError('Encoder sequence restarted during hand guidance')

    def _wait_control_tick(self, deadline):
        timing = self.control_timing
        if timing is not None:
            timing.begin_wait(deadline, time.monotonic)
        try:
            wait_control_deadline(self.abort, deadline, sleep=timing.sleep if timing else None)
        finally:
            if timing is not None:
                timing.end_wait(time.monotonic)

    def _record_control_overrun(self, exc, trace_began, last_sends):
        # Retain the missing wake-up interval even when no feedback/sample was
        # taken. Bounded metadata also survives the normal trace time window.
        event = {'stage': exc.stage, 'scheduled_time': exc.tick - trace_began,
                 'observed_time': exc.observed - trace_began,
                 'control_thread_cpu_s': thread_time(),
                 'lateness_s': exc.observed - exc.tick,
                 'command_age_s': [None if at is None else exc.observed - at for at in last_sends]}
        if self.control_timing is not None:
            event.update(self.control_timing.pause_evidence(trace_began))
        if self.trace is not None:
            previous = self.trace.metadata.get('control_overruns')
            self.trace.metadata['control_overruns'] = {
                'count': previous['count'] + 1 if previous else 1,
                'max_command_age_s': max(previous.get('max_command_age_s', 0.) if previous else 0.,
                                         max((age for age in event['command_age_s'] if age is not None), default=0.)),
                'first': previous['first'] if previous else event, 'last': event}

    def _hold_issue(self, message, trace_began, *, joint=None):
        """Bounded fault evidence. A diagnostic failure must not release support."""
        self.timing_hold_latched = True
        self.error = self.error or str(message)
        event = {'error': str(message), 'joint': joint,
                 'observed_time': time.monotonic() - trace_began,
                 'feedback_age': list(self.feedback_ages),
                 'feedback_sequence': list(self.feedback_sequence),
                 'motor_states': list(self.motor_states)}
        if self.last_fault is None:
            self.last_fault = event
        if self.trace is not None:
            previous = self.trace.metadata.get('hold_issues')
            self.trace.metadata['hold_issues'] = {
                'count': previous['count'] + 1 if previous else 1,
                'first': previous['first'] if previous else event, 'last': event}
            self.trace.metadata.setdefault('fault', deepcopy(self.last_fault))

    def _hold_protections(self, trace_began):
        """Check every drive, even if another joint has unusable feedback.

        Confirmed drive faults/overtemperature isolate only that joint. An off
        joint stays off. Never enable or clear a fault in this path. Missing
        feedback prevents verification, but does not switch off healthy joints.
        """
        issues = []
        for i, motor in enumerate(self.motors):
            if i in self.hold_blocked_joints:
                issues.append(f'J{i + 1} support unavailable; motor will not be re-enabled')
                continue
            try:
                snap = motor.get_state_snapshot()
                state = motor.get_state()
                if (snap is None or state is None or not math.isfinite(snap.feedback_age_s)
                        or snap.feedback_age_s > .3):
                    issues.append(f'J{i + 1} feedback stale or missing; support unverified')
                    continue
                cutoff = bool(state.fault_code) or max(state.t_mos, state.t_rotor) >= self.config['max_temperature_c']
                if cutoff or state.status_code != 2:
                    self.hold_blocked_joints.add(i)
                    reason = (f'J{i + 1} motor fault {state.fault_code}' if state.fault_code else
                              f'J{i + 1} temperature cutoff' if cutoff else
                              f'J{i + 1} motor is no longer running')
                    issues.append(reason)
                    self._hold_issue(reason, trace_began, joint=i + 1)
                    if cutoff:
                        # A faulty/hot drive must not be driven indefinitely;
                        # do not cascade its protection to the supporting joints.
                        # disable() waits up to 240 ms per host-ID ACK attempt
                        # in MotorBridge 0.6.0. Never block all supporting joints
                        # on it. Send zero effort once, then stop refreshing this
                        # joint; its existing drive protection/watchdog remains.
                        motor.send_mit(self.hold_commands[i][0], 0., 0., 0., 0.)
            except Exception as exc:
                issues.append(f'J{i + 1} hold telemetry/protection: {exc}')
        return issues

    def _powered_hold(self, target, reason, monitor, trace_began, last_sends):
        """Fixed hold until explicit release, despite software/feedback delays.

        No trajectory sampling, new targets, motor enable, fault clear, watchdog
        changes or automatic restart. Native drive protections remain independent.
        """
        # Commands were validated/cached before the interruption. Do not call a
        # command builder, recompute gravity, or chase stale encoder poses here.
        commands = self.hold_commands
        self.gravity_effort = np.asarray([command[4] * self.config['model_sign'][i]
                                         for i, command in enumerate(commands)])
        with self.transition_lock:
            self.phase = 'support_hold'
            self.live_guide = self._live_guide_request = None  # A live guide never resumes from here.
            self.hold_generation += 1
            self.hold_target = np.asarray(target).tolist()
            self.pending_plan = None
            self.pending_teaching_resume = None
            self.support_reason = reason
            self.hold_position_check = {'settled': False, 'reason': reason}
        if self.trace is not None:
            self.trace.metadata['support_pause'] = {'reason': reason, 'elapsed': self.elapsed,
                'target': self.hold_target, 'gravity_nm': self.gravity_effort.tolist(),
                'measured': list(self.measured), 'motor_states': list(self.motor_states),
                'feedback_age': list(self.feedback_ages), 'feedback_sequence': list(self.feedback_sequence),
                'timing_hold_latched': self.timing_hold_latched}
        period = 1 / self.control_hz
        tick = time.monotonic()
        window = _HoldPositionWindow(self.motor_count)
        while not self.abort.is_set():
            issues = []
            try:
                now = time.monotonic()
                if now - tick > .15:
                    self._record_control_overrun(ControlLoopOverrun(tick, now, 'support_hold_start'),
                                                 trace_began, last_sends)
                    self.timing_hold_latched = True
                    tick = now
                ages = [None if at is None else now - at for at in last_sends]
                if any(age is None or age >= self.config['watchdog_ms'] / 1000 for age in ages):
                    issues.append('Command gap reached motor watchdog; support may already be lost')
                issues.extend(self._hold_protections(trace_began))
                try:
                    previous = list(self.feedback_sequence)
                    self._feedback(target)
                    if self.timing_hold_latched and (len(previous) != len(self.feedback_sequence) or
                            any(type(new) is not int or type(old) is not int or new <= old
                                for old, new in zip(previous, self.feedback_sequence))):
                        issues.append('Hold encoder reports have not advanced; support unverified')
                    # Feedback age/sequence are evidence, never an instruction to
                    # release a gravity-loaded arm. No fresh report => no resume.
                    if max(self.feedback_ages) > .1:
                        issues.append('Hold feedback older than 100 ms; support unverified')
                    self.hold_position_check = window.update(self.feedback_sequence, self.feedback_ages,
                        self.measured, self.feedback_sample_at)
                except Exception as exc:
                    issues.append(str(exc))
                # Refresh fixed hold even when cached feedback is delayed.
                # One failed send must not prevent attempts to support the rest.
                for i, (motor, command) in enumerate(zip(self.motors, commands)):
                    if self.abort.is_set():
                        return
                    if i in self.hold_blocked_joints:
                        continue
                    try:
                        send_started = time.monotonic()
                        motor.send_mit(*command)
                        last_sends[i] = send_started
                    except Exception as exc:
                        issues.append(f'J{i + 1} hold send failed: {exc}')
                try:
                    for checker in (monitor, self.home_monitor):
                        if checker is not None:
                            checker.check(self.geometry_pose())
                except Exception as exc:
                    issues.append(str(exc))
                if issues:
                    self.hold_position_check = {'settled': False, 'reason': '; '.join(issues)}
                    self._hold_issue('; '.join(issues), trace_began)
                self.support_health = {'verified': not issues and not self.hold_blocked_joints,
                    'issues': issues, 'unavailable_joints': [i + 1 for i in sorted(self.hold_blocked_joints)]}
                if self.trace is not None:
                    self.trace.append({'phase': 'support_hold', 'wall_time': time.monotonic() - trace_began,
                        'process_cpu_s': process_time(),
                        'trajectory_time': self.elapsed, 'desired_position': list(target),
                        'desired_velocity': [0.] * 7,
                        'actual_position': list(self.measured), 'motor_states': list(self.motor_states),
                        **({'motor_commands': commands} if not self.hold_blocked_joints else {}),
                        'gravity_nm': self.gravity_effort.tolist(),
                        'feedback_age': list(self.feedback_ages), 'feedback_sequence': list(self.feedback_sequence)})
                with self.transition_lock:
                    pending, self.pending_teaching_resume = self.pending_teaching_resume, None
                    if pending is not None and not self.timing_hold_latched:
                        try:
                            self._check_teaching_resume(*pending)
                        except ValueError as exc:
                            self.support_reason = str(exc)
                        else:
                            self.support_pause.clear()
                            self.support_reason = ''
                            self.hold_target = None
                            self.hold_position_check = {'settled': False, 'reason': 'resuming hand guidance'}
                            self.phase = 'teaching_transition'
                            if self.trace is not None:
                                self.trace.metadata['teaching_resumes'] = self.trace.metadata.get('teaching_resumes', 0) + 1
                            return np.asarray(self.measured).copy()
                finished = time.monotonic()
                if finished - tick > .15:
                    self._record_control_overrun(ControlLoopOverrun(tick, finished, 'support_hold_end'),
                                                 trace_began, last_sends)
                    self.timing_hold_latched = True
                tick += max(1, math.floor((finished - tick) / period) + 1) * period
                self._wait_control_tick(tick)
            except Exception as exc:
                # Neither monitor, trace, timing nor other software exceptions
                # may unwind into all-motor shutdown. Keep the fixed hold latched.
                self._hold_issue(str(exc), trace_began)
                self.support_health = {'verified': False, 'issues': [str(exc)],
                    'unavailable_joints': [i + 1 for i in sorted(self.hold_blocked_joints)]}
                wait_control_deadline(self.abort, time.monotonic() + period)

    def _disable_all(self):
        with self.lock:
            self.lease = None
            self.pending_plan = None
            self.pending_teaching_resume = None
            self.support_enabled = False
            self._support_target = None
            self.teaching_session = False
            self.jog_session = False
            self.live_session = False
            self.live_guide = self._live_guide_request = self.live_guide_until = None
            self._live = None
            self._teaching_previous = None
            self.hold_position_check = {"settled": False, "reason": "motors disabled"}
            errors = []
            for motor in self.motors:
                try:
                    motor.disable()
                except Exception as exc:
                    errors.append(str(exc))
            if errors:
                self.error = "Disable failed: " + "; ".join(errors)
            self.phase = "stopping" if self.disconnect_requested else ("fault" if self.error else "ready")

    def stop(self):
        self.setup_generation += 1
        self.recording_draft = None
        if self.recording_active:
            return self.stop_recording()
        if (self.support_enabled and self.worker and self.worker.is_alive()
                and not self.disconnect_requested and not self.abort.is_set()):
            with self.transition_lock:
                self.pending_teaching_resume = None
                if self.phase == 'support_hold':
                    self.hold_generation += 1
                self.support_pause.set()
            return self.status()
        self.abort.set()
        # Serialize worker creation without waiting on the motor/planner lock.
        with self.stop_lock:
            if self.disconnect_worker and self.disconnect_worker.is_alive():
                return self.status()
            if self.controller and not (self.worker and self.worker.is_alive()):
                self.phase = "stopping"
                self.worker = threading.Thread(target=self._disable_all, daemon=True)
                try:
                    self.worker.start()
                except RuntimeError:  # Thread limit: disable on this request's thread.
                    self.worker = None
                    self._disable_all()
        return self.status()

    def release(self):
        """Explicit torque release, separate from supported Stop."""
        self.abort.set()
        self.support_pause.clear()
        return self.stop()

    def disconnect(self):
        # Keep the request alive past the HTTP wait. A retry must join the same
        # shutdown, not start another expensive round of CAN reconnect attempts.
        with self.stop_lock:
            if not (self.disconnect_worker and self.disconnect_worker.is_alive()):
                if not self.controller:
                    return self.status()
                self.disconnect_requested = True
                self.stop()
                worker = self.worker

                def finish():
                    if worker:
                        worker.join()
                    with self.lock:
                        self._close()

                self.disconnect_worker = threading.Thread(
                    target=finish, daemon=True, name="rebot-disconnect")
                try:
                    self.disconnect_worker.start()
                except RuntimeError:  # Thread limit: finish on this request's thread.
                    self.disconnect_worker = None
                    finish()
                    return self.status()
            pending = self.disconnect_worker
        pending.join(timeout=5)
        return self.status()

    def _close(self):
        for motor in self.motors:
            try:
                motor.close()
            except Exception:
                pass
        self.motors = []
        if self.controller:
            self.controller.close()
        self.controller = None
        if self.bus_lock:
            self.bus_lock.close()
            self.bus_lock = None
        self.actual = None
        self.raw = None
        self.measured = None
        self.feedback_ages = []
        self.feedback_sample_at = None
        self.torque_nm = []
        self.feedback_sequence = []
        self.pose_warning = ""
        self.phase = "disconnected"
        self.disconnect_requested = False

    def shutdown(self):
        self.record_stop.set()
        self.abort.set()
        if self.worker:
            self.worker.join(timeout=5)
        if not self.worker or not self.worker.is_alive():
            self._close()
