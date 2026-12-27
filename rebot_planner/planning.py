"""Joint-space and Cartesian planning with collision checks and jerk-bounded timing."""

import math
import time
import uuid
from bisect import bisect_left
import numpy as np
from scipy.spatial.transform import Rotation
from .model import (
    LOWER, UPPER, RobotModel, base_displacement, bounded, cartesian_target, tool_offset_vector, vector,
    tool_name, tool_pose, active_limits,
)
from . import docking
from .force_guard import RATED_NM as FORCE_MOVE_JOINT_LIMIT_NM
from .motion import (MAX_SPEED, PEAKS, motion_limits, septic, derivatives, edge_timing, motion_time_scale,
                     blended_septic, blend_junction_velocity)
from .cartesian_motion import (CannotPass, build_cartesian_motion, path_progress, sample_cartesian_path,
                               sample_cartesian_piece)

UNCHECKED = object()  # Sample not collision-checked (deadline reached).
RESOLUTION = np.array([0.025] * 6 + [0.0005])
CARTESIAN_POSITION_TOLERANCE_M = 0.001
CARTESIAN_ANGULAR_TOLERANCE_RAD = 0.01
CARTESIAN_MAX_WAYPOINTS = 200
CARTESIAN_VALIDATION_SPACING_M = 0.00025  # Pose-tolerance samples (cheap FK).
# Self-collision samples, evenly in path progress.
CARTESIAN_COLLISION_SPACING_M = 0.001
CARTESIAN_COLLISION_ANGLE_RAD = 0.005
# Share bounded active computation time across Cartesian steps. Collision
# queries are optimized in RobotModel; every collision sample is still checked.
SEQUENCE_TIMEOUT_S = 120
CARTESIAN_TIMEOUT_S = SEQUENCE_TIMEOUT_S
# Force moves: a Delta XYZ stroke plus a planned force along it, e.g. pulling
# the Wingman out of its holder, where the holder drives the latch levers.
# TripleA's 100 N tool-part lever rating applies only to automatic changes.
# https://triplea-robotics.com/wp-content/uploads/TripleA-robotics_WINGMAN_User-Guide.pdf p.4
WINGMAN_CHANGE_MAX_FORCE_N = docking.CHANGE_MAX_N
FORCE_MOVE_DEFAULT_FORCE_N = 35.
# Stroke speed cap: TripleA's default W1-W4 tool-change speed is 20 mm/s
# (WINGMAN user guide v1.14, 8.5.6). Applies to the peak speed of every stroke.
WINGMAN_CHANGE_SPEED_M_S = 0.020
# The W1-W2 and W3-W4 lines hold that speed between ramps of this length (Neil,
# 2026-12-26: the septic profile averaged 9 mm/s and these lines took half the cycle).
# The 12 mm W2-W3 lines, where the tool latches and releases, keep the septic profile.
DOCK_CRUISE_RAMP_S = 0.3
# Progress gate (2026-12-03). At the dock the servo-only stiffness along the
# slot is ~1.9 N/mm and each newton tilts the tool ~0.15 deg (kp 150/150/150/
# 100 on J1/J3/J4), so 30-40 N of latch resistance meant 15-20 mm of lag and
# 4-6 deg of cocking. The stroke command waits for the tool: plan time slows
# from FORCE_MOVE_LAG_SLOW_M and stops at FORCE_MOVE_LAG_HOLD_M of lag. A tool
# that runs ahead pulls the command forward to it, at most
# FORCE_MOVE_CATCH_UP_RATE x stroke speed, instead of being yanked back.
# Evidence: .runtime/analysis/undock-2026-12-03.
FORCE_MOVE_LAG_SLOW_M = 0.0015
FORCE_MOVE_LAG_HOLD_M = 0.003
FORCE_MOVE_CATCH_UP_M = 0.001
FORCE_MOVE_CATCH_UP_RATE = 2.
# The set force is an assist against measured resistance: during the stroke
# it targets 0 at FORCE_MOVE_ASSIST_ON_M of lag and full force at
# FORCE_MOVE_ASSIST_FULL_M, rising over FORCE_MOVE_ASSIST_RISE_S and falling
# over FORCE_MOVE_ASSIST_FALL_S (full scale). The 18:50 run's instant drop
# switched ~26 N on and off and never reached the set force.
FORCE_MOVE_ASSIST_ON_M = 0.0005
FORCE_MOVE_ASSIST_FULL_M = 0.002
FORCE_MOVE_ASSIST_RISE_S = 0.4
FORCE_MOVE_ASSIST_FALL_S = 0.15
# No measurable progress for this long while held back: powered hold.
FORCE_MOVE_STALL_S = 4.0
FORCE_MOVE_STALL_PROGRESS_M = 0.0005
# Guarded release: the first Cartesian step after a tool return is gated
# with no force; held back this long, the tool is probably still latched.
FORCE_MOVE_GUARD_STALL_S = 1.5
# A tool transfer after a force move requires the TCP within this distance of
# the dock pose along that force move's axis (joint checks alone accepted a
# tool 4 mm short of seated, 2026-12-03 18:50).
DOCK_AXIS_TOLERANCE_M = 0.001
FORCE_MOVE_KNOTS = 24


def describe_tool(context):
    if context['tool'] == 'gripper':
        return 'the gripper'
    scene = context.get('tool_scene')
    if not scene or scene.get('attachment') != 'attached':
        return 'no tool on the Wingman'
    return 'the ' + {'adapter': 'bare adapter', 'pipette': 'pipette'}.get(scene['configuration'], scene['configuration'])


def tcp_force_torque(model, q, offset, force_xyz):
    """Joint torques (model coordinates) that apply a pure force at the TCP."""
    q = np.asarray(q, dtype=float)
    origin = np.asarray(model.tcp_pose(q, offset)["xyz"])
    jacobian = np.zeros((3, 6))
    for joint in range(6):
        moved = q.copy()
        moved[joint] += 1e-6
        jacobian[:, joint] = (np.asarray(model.tcp_pose(moved, offset)["xyz"]) - origin) / 1e-6
    return jacobian.T @ np.asarray(force_xyz, dtype=float)


def force_move_schedule(model, piece, offset, direction, force_n, *, torque_nm=None,
                        stall_s=FORCE_MOVE_STALL_S, kind="force"):
    """Knots for a gated stroke, evaluated by the planner (FK) so the controller
    only interpolates. Knot `unit` is J^T d: unit . dq is the TCP displacement
    along the stroke. `progress_m` is the planned TCP travel along it. A guard
    (force_n 0) gates the stroke without pushing."""
    direction = np.asarray(direction, dtype=float)
    direction /= np.linalg.norm(direction)
    origin = np.asarray(model.tcp_pose(piece["q0"], offset)["xyz"])
    times, units, progress = [], [], []
    for k in range(FORCE_MOVE_KNOTS + 1):
        u = k / FORCE_MOVE_KNOTS
        q = sample_cartesian_piece(piece, u)[0]
        times.append(piece["start"] + u * (piece["end"] - piece["start"]))
        units.append(tcp_force_torque(model, q, offset, direction))
        progress.append(float(direction @ (np.asarray(model.tcp_pose(q, offset)["xyz"]) - origin)))
    units = np.asarray(units)
    # Each knot is J^T times one newton along the actual stroke direction.
    # Linear interpolation cannot exceed the largest absolute knot on each
    # joint. A torque request specifies the largest assist on *any* joint.
    # Gravity and the servos are separate from this feedforward estimate.
    peak_unit = np.max(np.abs(units), axis=0)
    leverage = float(np.max(peak_unit))
    if not math.isfinite(leverage) or leverage == 0:
        raise ValueError("No finite joint torque mapping for this stroke direction")
    joint = int(np.argmax(peak_unit / FORCE_MOVE_JOINT_LIMIT_NM))
    # Use the same division as the torque conversion. A reciprocal of
    # utilization can round down and reject a request exactly at rating.
    max_force_n = float(FORCE_MOVE_JOINT_LIMIT_NM[joint] / peak_unit[joint])
    if torque_nm is not None:
        force_n = torque_nm / leverage
    if force_n > max_force_n:
        raise ValueError(f"Force move needs {force_n * peak_unit[joint]:.3f} N·m on J{joint + 1} "
                         f"(rated {FORCE_MOVE_JOINT_LIMIT_NM[joint]:g} N·m). "
                         f"Peak assist for this path is {max_force_n:.3f} N "
                         f"({max_force_n * leverage:.3f} N·m) before gravity.")
    torques = units * force_n
    return {"kind": kind, "start": piece["start"], "end": piece["end"], "force_n": float(force_n),
            "direction": direction.tolist(),
            "lag_slow_m": FORCE_MOVE_LAG_SLOW_M, "lag_hold_m": FORCE_MOVE_LAG_HOLD_M,
            "catch_up_m": FORCE_MOVE_CATCH_UP_M, "catch_up_rate": FORCE_MOVE_CATCH_UP_RATE,
            "assist_on_m": FORCE_MOVE_ASSIST_ON_M, "assist_full_m": FORCE_MOVE_ASSIST_FULL_M,
            "assist_rise_s": FORCE_MOVE_ASSIST_RISE_S, "assist_fall_s": FORCE_MOVE_ASSIST_FALL_S,
            "stall_s": float(stall_s),
            "times": times, "torque_nm": torques.tolist(), "unit": units.tolist(),
            "progress_m": progress, "peak_assist_nm": (force_n * peak_unit).tolist(),
            "max_force_n": max_force_n, "limiting_joint": joint + 1}


def edge_valid(model, a, b):
    n = max(1, int(np.ceil(np.max(np.abs(b - a) / RESOLUTION))))
    return all(
        model.collision(a + (b - a) * u) is None for u in np.linspace(0, 1, n + 1)
    )


def check_samples(model, samples, deadline=None, pool=None):
    """Collision result per sample, stopping at the first hit when serial."""
    # Helpers can only rebuild an unmodified RobotModel; anything else stays serial.
    replicable = type(model) is RobotModel and "collision" not in vars(model)
    if pool is not None and pool.size and replicable and len(samples) >= 2 * pool.CHUNK:
        return pool.check(model, samples, deadline)
    hits = [UNCHECKED] * len(samples)
    for i, q in enumerate(samples):
        if deadline is not None and time.monotonic() >= deadline:
            break
        hits[i] = model.collision(q)
        if hits[i]:
            break
    return hits


def plan_start_alignment(start, plan):
    """Small, bounded startup alignment; caller checks its line before enable.

    Keep the commissioned holding gains and ease the target from the freshly
    measured pose instead of releasing position support with a zero-gain ramp.
    """
    start, target = vector(start), vector(plan["start"])
    if np.any(np.abs(target - start) > np.array([.035] * 6 + [.001])):
        raise ValueError("Startup pose differs from the plan; replan from live feedback")
    limits = motion_limits(min(plan.get("speed", 1), .6), min(plan.get("ramp", 1), .25))
    # An exact start has no path to interpolate. For any measured drift use
    # the actual septic derivative bounds, with no extra stationary minimum.
    if np.array_equal(start, target):
        return {"start": start.tolist(), "duration": 0., "interpolation": "septic",
                "pieces": [], "frames": [{"t": 0., "q": start.tolist()}]}
    duration, _, _ = edge_timing(target - start, limits, minimum_duration=0.)
    return {"start": start.tolist(), "duration": duration, "interpolation": "septic",
            "pieces": [{"start": 0., "end": duration, "q0": start.tolist(), "q1": target.tolist()}],
            "limits": dict(zip(("velocity", "acceleration", "jerk"), [x.tolist() for x in limits]))}


def route(model, start, goal, seed=7, timeout=5.0):
    for name, q in [("Start", start), ("Target", goal)]:
        hit = model.collision(q)
        if hit:
            raise ValueError(f"{name} collides: {hit}")
    if edge_valid(model, start, goal):
        return [start, goal], "Direct"
    rng = np.random.default_rng(seed)
    scale = np.array([1] * 6 + [30])
    trees = [([start], [-1]), ([goal], [-1])]
    deadline = time.monotonic() + timeout

    def extend(tree, sample):
        nodes, parents = tree
        index = int(
            np.argmin(np.linalg.norm((np.array(nodes) - sample) * scale, axis=1))
        )
        delta = sample - nodes[index]
        distance = np.linalg.norm(delta * scale)
        if distance < 1e-10:
            return index, True
        candidate = nodes[index] + delta * min(1, 0.3 / distance)
        if not edge_valid(model, nodes[index], candidate):
            return None, False
        nodes.append(candidate)
        parents.append(index)
        return len(nodes) - 1, distance <= 0.3

    def trace(tree, index):
        path = []
        while index >= 0:
            path.append(tree[0][index])
            index = tree[1][index]
        return list(reversed(path))

    turn = 0
    while sum(len(t[0]) for t in trees) < 3500 and time.monotonic() < deadline:
        a_index, b_index = turn % 2, 1 - turn % 2
        ta, tb = trees[a_index], trees[b_index]
        # Include both small detours and wider changes of arm configuration.
        if rng.random() < 0.6:
            center = start + (goal - start) * rng.random()
            sample = np.clip(center + rng.normal(0, 0.5, 7) / scale, LOWER, UPPER)
        else:
            sample = rng.uniform(LOWER, UPPER)
        # Finger travel changes only in the requested gripper action.
        sample[6] = start[6]
        ia, _ = extend(ta, sample)
        if ia is not None:
            target = ta[0][ia]
            while time.monotonic() < deadline:
                ib, reached = extend(tb, target)
                if ib is None:
                    break
                if reached:
                    left, right = trace(ta, ia), trace(tb, ib)
                    path = left + list(reversed(right))[1:]
                    if a_index == 1:
                        path.reverse()
                    short = [path[0]]
                    i = 0
                    while i < len(path) - 1:
                        j = len(path) - 1
                        while j > i + 1 and not edge_valid(model, path[i], path[j]):
                            j -= 1
                        short.append(path[j])
                        i = j
                    return short, "RRT detour"
        turn += 1
    raise ValueError(
        "No route free of self-collision found. Add an intermediate pose."
    )


def quintic(u):
    return u * u * u * (10 + u * (-15 + 6 * u))


def sample_plan(plan, seconds):
    return sample_plan_state(plan, seconds)[0]


class ForceMoveStalled(RuntimeError):
    """A force move made no progress: the controller requests a powered hold."""


class ForceMoveSchedule:
    """Controller-side gate and assist for force moves and guarded strokes
    (lookups and 6-vector dot products only: no geometry or FK in the loop).

    `gate` returns the plan-time correction (s) and velocity scale for this
    tick. Plan time slows and stops while the tool lags the stroke, runs at up
    to catch_up_rate x while the tool is ahead. Only an explicit Dock line
    event keeps its endpoint controller active during arrival and transfer.
    `effort` returns model-coordinate joint torques for sent commands only,
    never for cached holds. Problems raise ForceMoveStalled (powered hold).
    """

    def __init__(self, plan, max_effort=FORCE_MOVE_JOINT_LIMIT_NM, *, kp=None, kd=None):
        self.moves = []
        self.dock_sample = {}
        for p in plan.get("force_moves", ()):
            times = np.asarray(p["times"], dtype=float)
            progress = np.asarray(p.get("progress_m", np.zeros(len(times))), dtype=float)
            # Strictly increasing copy for the inverse lookup (septic ends are flat).
            monotonic = np.maximum.accumulate(progress) + np.arange(len(progress)) * 1e-9
            get = lambda key, default: float(p.get(key, default))
            self.moves.append({
                "kind": p.get("kind", "force"),
                "start": float(p["start"]), "end": float(p["end"]), "force_n": float(p.get("force_n", 0.)),
                "times": times, "torque": np.asarray(p.get("torque_nm", []), dtype=float),
                "dock": docking.DockControl(p, kp, kd, FORCE_MOVE_LAG_SLOW_M, DOCK_AXIS_TOLERANCE_M,
                                            CARTESIAN_ANGULAR_TOLERANCE_RAD, FORCE_MOVE_ASSIST_RISE_S) if "dock" in p else None,
                "unit": np.asarray(p["unit"], dtype=float), "progress": monotonic,
                "lag_slow": get("lag_slow_m", FORCE_MOVE_LAG_SLOW_M),
                "lag_hold": get("lag_hold_m", FORCE_MOVE_LAG_HOLD_M),
                "catch_up": get("catch_up_m", FORCE_MOVE_CATCH_UP_M),
                "catch_up_rate": get("catch_up_rate", FORCE_MOVE_CATCH_UP_RATE),
                "assist_on": get("assist_on_m", FORCE_MOVE_ASSIST_ON_M),
                "assist_full": get("assist_full_m", FORCE_MOVE_ASSIST_FULL_M),
                "assist_rise": get("assist_rise_s", FORCE_MOVE_ASSIST_RISE_S),
                "assist_fall": get("assist_fall_s", FORCE_MOVE_ASSIST_FALL_S),
                "stall_s": get("stall_s", FORCE_MOVE_STALL_S)})
        self.max_effort = None if max_effort is None else np.asarray(max_effort, dtype=float)
        self.dropped = {}
        self.state = [{"assist": 0., "best": None, "held": 0.} for _ in self.moves]
        self.stats = [{"kind": m["kind"], "result": "pending", "max_lag_m": 0., "max_lead_m": 0.,
                       "held_s": 0., "caught_up_m": 0., "peak_assist": 0.} for m in self.moves]
        self.index = 0

    def _active(self, seconds):
        # Plan time advances monotonically. At a shared endpoint only the
        # following stroke can apply effort, never the preceding stroke.
        while self.index < len(self.moves):
            move = self.moves[self.index]
            if seconds < move["start"]:
                break
            if seconds < move["end"]:
                return self.index, move
            self.stats[self.index]["result"] = "completed"
            self.index += 1
            following = self.moves[self.index] if self.index < len(self.moves) else None
            if following and move["dock"] and following["dock"] and following["start"] == move["end"]:
                following["dock"].take_over(move["dock"])
        return None, None

    @staticmethod
    def _knot(move, seconds):
        times = move["times"]
        seconds = min(seconds, move["end"])
        k = int(np.clip(np.searchsorted(times, seconds) - 1, 0, len(times) - 2))
        w = float(np.clip((seconds - times[k]) / max(times[k + 1] - times[k], 1e-9), 0, 1))
        return k, w

    def _lag(self, move, seconds, measured, target):
        k, w = self._knot(move, seconds)
        unit = move["unit"][k] + (move["unit"][k + 1] - move["unit"][k]) * w
        return float(unit @ (np.asarray(target[:6], dtype=float) - np.asarray(measured[:6], dtype=float)))

    def _what(self, move):
        return "Lift after the tool transfer" if move["kind"] == "guard" else "Force move"

    def gate(self, seconds, dt, measured, target, *, dock_target=None):
        """Return (plan-time correction s, velocity scale). The caller adds the
        correction to its trajectory start: positive holds the stroke back,
        negative advances it. Raises ForceMoveStalled."""
        index, move = self._active(seconds)
        if move is None or dt <= 0:
            return 0., 1.
        state, stats = self.state[index], self.stats[index]
        if move['dock'] and dock_target is not None:
            target = dock_target
        lag = self._lag(move, seconds, measured, target)
        stats["max_lag_m"] = max(stats["max_lag_m"], lag)
        stats["max_lead_m"] = max(stats["max_lead_m"], -lag)
        if move['dock'] and move['dock'].seat_force:
            # The stroke keeps its planned timing. The seat push at W2 closes any lag.
            return 0., 1.
        k, w = self._knot(move, seconds)
        planned = float(move["progress"][k] + (move["progress"][k + 1] - move["progress"][k]) * w)
        tool = planned - lag
        if state["best"] is None or tool > state["best"] + FORCE_MOVE_STALL_PROGRESS_M:
            state["best"], state["held"] = tool, 0.
        elif lag > move["lag_slow"] or (move["dock"] and move["dock"].advance == 0.):
            state["held"] += dt
            if state["held"] > move["stall_s"]:
                stats["result"] = "stalled"
                hint = " the tool may still be latched in the holder;" if move["kind"] == "guard" else ""
                raise ForceMoveStalled(
                    f"{self._what(move)} stalled {tool * 1000:.1f} mm into its stroke "
                    f"({lag * 1000:.1f} mm behind for {state['held']:.1f} s);{hint} powered hold requested")
        else:
            state["held"] = 0.
        if not move["dock"] and lag < -move["catch_up"]:
            matched = float(np.interp(tool, move["progress"], move["times"]))
            correction = min(0., max(seconds - min(matched, move["end"]), -dt * (move["catch_up_rate"] - 1)))
            stats["caught_up_m"] += -lag * dt
            return correction, 1. - correction / dt
        rate = float(np.clip((move["lag_hold"] - lag) / (move["lag_hold"] - move["lag_slow"]), 0, 1))
        if move["dock"]:
            rate *= move["dock"].advance
        # The first tick may straddle a step boundary. Hold only this stroke.
        held = min(seconds - move["start"], dt * (1 - rate))
        stats["held_s"] += held
        return held, rate

    def pushing(self, event):
        """The operator-set seat push of the line ending at this event is still running."""
        index = event.get('dock_move')
        dock = self.moves[index]['dock'] if index is not None else None
        return bool(dock and dock.pushing)

    def watch_seat(self, event, measured, torque_nm):
        """Let a seat push end early when the tool seats."""
        index = event.get('dock_move')
        dock = self.moves[index]['dock'] if index is not None else None
        if dock and dock.seat_force and dock.push_s > 0. and dock.pushing and len(torque_nm) > 5 and torque_nm[5] is not None:
            past = float(dock.j[-1, 0] @ (np.asarray(measured, dtype=float) - event['q'])[:6])
            dock.watch_seat(past, float(torque_nm[5]), self.stats[index])

    def seat_shift(self, event, measured, plan_end):
        """Offsets from W2 for the seat push: to the arm's depth and most of its side offset, held square,
        while pushing, then to the arm and to the entry pose. None when the push is released with
        the tool still short of W2."""
        index = event.get('dock_move')
        dock = self.moves[index]['dock'] if index is not None else None
        if not dock or not dock.seat_force:
            return None
        released = dock.push_s >= docking.SEAT_RISE_S + docking.SEAT_HOLD_S
        offset = np.asarray(measured, dtype=float) - event['q']
        offset[6] = 0.
        past = float(dock.j[-1, 0] @ offset[:6])
        if released and past < -dock.position_tol:
            return None
        line = np.r_[dock.push_target(offset[:6]), 0.]
        lift = self.moves[index + 1]['end'] if index + 1 < len(self.moves) else event['end']
        entry = event['entry_q'] - event['q']
        entry[6] = 0.
        return docking.SeatShift(offset, entry, lift, plan_end, line, released)

    def release_level(self, event):
        dock = self.moves[event['dock_move']]['dock']
        return min(1., max(0., (dock.push_s - docking.SEAT_RISE_S - docking.SEAT_HOLD_S) / docking.SEAT_FALL_S))

    def push_report(self):
        for s in self.stats:
            if 'seated_push_n' in s:
                return (f"; tool seated {s['seated_past_w2_m'] * 1000:.1f} mm past W2 at "
                        f"{s['seated_push_n']:.0f} N")
            if 'push_set_n' in s:
                return (f"; seat push set {s['push_set_n']:.0f} N, held {s.get('push_held_n', 0.):.0f} N"
                        + (f", limited by {', '.join(s['limited_s'])}" if s.get('limited_s') else ''))
        return ''

    def effort(self, seconds, measured, target, feedforward=None, dt=0.02, *,
               pd=None, gravity=None, velocity_error=None, age=0., dock_target=None,
               dock_event=None, arrived=False):
        self.dock_sample = {}
        if dock_event is None:
            index, move = self._active(seconds)
        else:
            index = dock_event.get('dock_move')
            if index is None:
                return None
            move = self.moves[index]
            seconds = move['end']
        if move is not None and move["dock"]:
            if any(v is None for v in (feedforward, pd, gravity, velocity_error)):
                raise ForceMoveStalled('Dock line requires fresh gravity and drive feedback')
            dock = move['dock']
            if dock_target is not None:
                target = dock_target
            try:
                tau = dock.correction(*self._knot(move, seconds), np.asarray(target[:6]) - measured[:6],
                                      np.asarray(feedforward[:6]), pd, gravity, velocity_error, dt,
                                      self.stats[index], age, arrived, at_end=dock_event is not None)
            except ValueError as exc:
                raise ForceMoveStalled(str(exc) + '; powered hold requested') from exc
            self.dock_sample = dock.sample
            return tau
        if move is None or move["force_n"] <= 0:
            return None
        state = self.state[index]
        if index in self.dropped:
            return None
        lag = self._lag(move, seconds, measured, target)
        level = state["assist"]
        k, w = self._knot(move, seconds)
        goal = float(np.clip((lag - move["assist_on"]) / (move["assist_full"] - move["assist_on"]), 0, 1))
        if goal > level:
            level = min(goal, level + dt / move["assist_rise"])
        else:
            level = max(goal, level - dt / move["assist_fall"])
        # Fade inside the stroke so assistance ends smoothly without
        # extending the planned path or persisting into the next step.
        level = min(level, (move["end"] - seconds) / move["assist_fall"])
        state["assist"] = level
        tau = (move["torque"][k] + (move["torque"][k + 1] - move["torque"][k]) * w) * level
        total = np.abs((np.asarray(feedforward[:6]) if feedforward is not None else 0.) + tau)
        if self.max_effort is not None and np.any(total > self.max_effort[:6]):
            joint = int(np.argmax(total / self.max_effort[:6]))
            self.dropped[index] = {"time_s": seconds, "joint": joint + 1, "total_nm": float(total[joint]),
                                   "reason": "combined feedforward exceeds rated motor torque"}
            return None
        self.stats[index]["peak_assist"] = max(self.stats[index]["peak_assist"], level)
        return tau


def sample_plan_state(plan, seconds):
    return sample_plan_derivatives(plan, seconds)[:2]


def sample_plan_derivatives(plan, seconds):
    """Position, velocity, acceleration, and jerk on the checked path.

    Pieces are joint-space edges, constant dwells, or whole Cartesian strokes.
    Evaluating its polynomial directly avoids the velocity steps introduced by
    linear interpolation between preview frames. Lookup is logarithmic and
    never rebuilds a full trajectory-sized time array in the control loop.
    """
    pieces = plan.get("pieces")
    if plan.get("interpolation") in ("quintic", "septic", "septic-spline") and pieces:
        i = min(
            len(pieces) - 1, bisect_left(pieces, seconds, key=lambda p: p["end"])
        )
        piece = pieces[i]
        duration = piece["end"] - piece["start"]
        u = float(np.clip((seconds - piece["start"]) / duration, 0, 1))
        if "cartesian_spline" in piece:
            return sample_cartesian_piece(piece, u)
        if "v0" in piece and plan["interpolation"] != "quintic":
            if seconds < 0 or seconds > plan.get("duration", pieces[-1]["end"]):
                still = np.array(piece["q0" if seconds < 0 else "q1"])
                return still, np.zeros_like(still), np.zeros_like(still), np.zeros_like(still)
            return blended_septic(piece["q0"], piece["q1"], piece["v0"], piece["v1"], duration, u)
        a, b = np.array(piece["q0"]), np.array(piece["q1"])
        delta = b - a
        if plan["interpolation"] != "quintic":
            blend = float(septic(u))
            v, acceleration, jerk = derivatives(u)
        else:
            blend = quintic(u)
            v = 30 * u**2 * (1 - u)**2
            acceleration = 60 * u * (1 - u) * (1 - 2 * u)
            jerk = 60 * (1 - 6 * u + 6 * u**2)
        q = a + delta * blend
        if seconds < 0 or seconds > plan.get("duration", pieces[-1]["end"]):
            v = acceleration = jerk = 0.0
        return (q, delta * v / duration, delta * acceleration / duration**2,
                delta * jerk / duration**3)

    # Legacy frame-only plans retain position-only behavior. Do not infer a
    # velocity target from sampled positions with discontinuous slopes.
    frames = plan["frames"]
    if len(frames) == 1:
        q = np.array(frames[0]["q"])
        return q, np.zeros_like(q), np.zeros_like(q), np.zeros_like(q)
    i = max(0, min(
        len(frames) - 2, bisect_left(frames, seconds, key=lambda f: f["t"]) - 1
    ))
    a, b = frames[i], frames[i + 1]
    u = np.clip((seconds - a["t"]) / max(1e-9, b["t"] - a["t"]), 0, 1)
    q = np.array(a["q"]) + (np.array(b["q"]) - a["q"]) * u
    return q, np.zeros_like(q), np.zeros_like(q), np.zeros_like(q)


def cartesian_route(model, start, target, offset, remaining_waypoints, deadline):
    start_xyz, start_rotation = cartesian_target(model.tcp_pose(start, offset))
    end_xyz, end_rotation = cartesian_target(target)
    displacement = end_xyz - start_xyz
    rotation_delta = (start_rotation.inv() * end_rotation).as_rotvec()
    count = max(1, int(np.ceil(max(
        np.linalg.norm(displacement) / 0.005,
        np.linalg.norm(rotation_delta) / 0.04,
    ))))
    if count > remaining_waypoints:
        raise ValueError("Cartesian sequence exceeds the 200 waypoint budget")

    def desired(progress):
        return (
            start_xyz + displacement * progress,
            start_rotation * Rotation.from_rotvec(rotation_delta * progress),
        )

    path = [start]
    for i in range(1, count + 1):
        if time.monotonic() > deadline:
            raise ValueError("Cartesian planning exceeded its time budget")
        xyz, rotation = desired(i / count)
        try:
            q = model.ik_pose(
                {"xyz": xyz, "quaternion": rotation.as_quat()}, path[-1], offset,
                position_tolerance=CARTESIAN_POSITION_TOLERANCE_M / 5,
                angular_tolerance=CARTESIAN_ANGULAR_TOLERANCE_RAD / 5,
                max_joint_delta=0.15, deadline=deadline,
            )
        except ValueError as exc:
            raise ValueError(f"Cartesian waypoint {i}/{count}: {exc}") from exc
        path.append(np.asarray(q))
    return path, desired


def validate_cartesian_sample(model, q, offset, expected, metrics):
    pose = model.tcp_pose(q, offset)
    expected_xyz, expected_rotation = expected
    position_error = float(np.linalg.norm(np.asarray(pose["xyz"]) - expected_xyz))
    actual_rotation = Rotation.from_quat(pose["quaternion"])
    angular_error = float((expected_rotation.inv() * actual_rotation).magnitude())
    if (
        position_error > CARTESIAN_POSITION_TOLERANCE_M
        or angular_error > CARTESIAN_ANGULAR_TOLERANCE_RAD
    ):
        raise ValueError(
            "Timed Cartesian path exceeds pose tolerances "
            f"({position_error * 1000:.2f} mm, {angular_error:.4f} rad)"
        )
    metrics["max_position_error_m"] = max(metrics["max_position_error_m"], position_error)
    metrics["max_angular_error_rad"] = max(metrics["max_angular_error_rad"], angular_error)
    return pose["xyz"]


def translation_target(model, start, offset, raw_delta, frame="base"):
    """Translate from this step's starting TCP, preserving rotation."""
    if (not isinstance(raw_delta, (list, tuple)) or len(raw_delta) != 3
            or any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in raw_delta)):
        raise ValueError("Delta XYZ needs 3 finite displacements in meters, within ±1 m")
    delta = np.asarray(raw_delta, dtype=float)
    if not np.all(np.isfinite(delta)) or np.any(np.abs(delta) > 1):
        raise ValueError("Delta XYZ needs 3 finite displacements in meters, within ±1 m")
    if np.linalg.norm(delta) < 1e-6:
        raise ValueError("Delta XYZ needs a nonzero displacement")
    pose = model.tcp_pose(start, offset)
    xyz, rotation = cartesian_target(pose)
    return {"xyz": (xyz + base_displacement(delta, rotation, frame)).tolist(),
            "quaternion": list(pose["quaternion"])}


def expand_sequence(steps):
    """Resolve bounded repeat blocks before geometry, timing or tool checks.

    Controllers receive only the usual fully checked finite trajectory. Every
    return edge between repetitions is planned from the preceding endpoint.
    """
    if not isinstance(steps, list) or not 1 <= len(steps) <= 60:
        raise ValueError("A sequence needs 1–60 steps")
    expanded = []
    authored = len(steps)
    for index, step in enumerate(steps):
        if not isinstance(step, dict):
            raise ValueError("Invalid sequence step")
        if step.get('kind') != 'loop':
            expanded.append((step, {'source_path': [index]}))
        else:
            count, children = step.get('count'), step.get('steps')
            if type(count) is not int or not 2 <= count <= 20:
                raise ValueError("Repeat count must be an integer from 2 to 20")
            if 'speed' in step:
                raise ValueError("Set step speed on movements inside the repeat block")
            if not isinstance(children, list) or not children:
                raise ValueError("Repeat blocks need at least one step")
            authored += len(children)
            if authored > 60 or len(children) * count + len(expanded) > 60:
                raise ValueError("Sequence exceeds 60 steps after repeats")
            if any(not isinstance(child, dict) or child.get('kind') == 'loop' for child in children):
                raise ValueError("Repeat blocks contain ordinary steps, not nested repeats")
            for iteration in range(1, count + 1):
                for child_index, child in enumerate(children):
                    expanded.append((child, {'source_path': [index, child_index],
                        'loop_iteration': iteration, 'loop_count': count}))
        if len(expanded) > 60:
            raise ValueError("Sequence exceeds 60 steps after repeats")
    return expanded


BLEND_CHECK_SAMPLES = 256  # per blended piece: monotonicity and limit verification


def blend_joint_moves(pieces, frames, segments, candidates, *, offset, collision_pool,
                      deadline, check_deadline):
    """Pass through consecutive joint-space moves instead of stopping at each one.

    ``candidates`` maps a piece index to (model, limits, step index) for pieces
    eligible to blend: arm-only joint edges of Go-to-pose steps. A junction
    blends only where two candidates meet end to start with no dwell, transfer,
    Cartesian, force or finger piece between them. Durations, start/end times
    and endpoints are unchanged, so tool transfers, force schedules, segments
    and the plan duration keep their times; only the speed profile inside each
    blended piece changes (motion.blended_septic). Each blended piece is
    verified to stay monotone between its endpoints and within its own timing
    limits, then collision-checked again on its new curve at the same joint
    resolution as an unblended edge. Returns the junction times passed through.
    """
    velocity = {}  # piece index -> [start velocity, end velocity]
    junctions = []
    for i in range(len(pieces) - 1):
        a, b = pieces[i], pieces[i + 1]
        if (i not in candidates or i + 1 not in candidates
                or abs(a["end"] - b["start"]) > 1e-9 or not np.array_equal(a["q1"], b["q0"])):
            continue
        through = blend_junction_velocity(a, b)
        if not np.any(through):
            continue
        velocity.setdefault(i, [np.zeros(7), np.zeros(7)])[1] = through
        velocity.setdefault(i + 1, [np.zeros(7), np.zeros(7)])[0] = through
        junctions.append(a["end"])
    replaced = []
    for i, (v0, v1) in sorted(velocity.items()):
        check_deadline(f"blending piece {i + 1}")
        piece = pieces[i]
        model, limits, step = candidates[i]
        duration = piece["end"] - piece["start"]
        q0, q1 = np.array(piece["q0"]), np.array(piece["q1"])
        dense = np.array([blended_septic(q0, q1, v0, v1, duration, u)
                          for u in np.linspace(0, 1, BLEND_CHECK_SAMPLES + 1)])
        low, high = np.minimum(q0, q1), np.maximum(q0, q1)
        span = np.maximum(high - low, 1.)
        if (np.any(dense[:, 0] < low - 1e-9 * span) or np.any(dense[:, 0] > high + 1e-9 * span)
                or any(np.any(np.max(np.abs(dense[:, order]), axis=0) > limit * (1 + 1e-6) + 1e-12)
                       for order, limit in enumerate(limits, 1))):
            # motion.py proves this cannot happen for junction velocities from
            # blend_junction_velocity; never accept a curve that was not verified.
            raise ValueError(f"Blending step {step + 1} left its checked envelope; plan without blending")
        piece.update(v0=v0.tolist(), v1=v1.tolist(), blended=True, peaks=dict(zip(
            ("velocity", "acceleration", "jerk"), [np.max(np.abs(dense[:, order]), axis=0).tolist()
                                                     for order in (1, 2, 3)])))
        count = max(int(np.ceil(duration * 50)), int(np.ceil(np.max(np.abs(q1 - q0) / RESOLUTION) * PEAKS[0])))
        samples = [blended_septic(q0, q1, v0, v1, duration, n / count)[0] for n in range(1, count + 1)]
        hits = check_samples(model, samples, deadline, collision_pool)
        for n, hit in enumerate(hits, 1):
            if hit is UNCHECKED:
                check_deadline(f"blended step {step + 1}, collision sample {n}/{count}")
                raise ValueError(f"Collision validation stopped at blended step {step + 1}, sample {n}/{count}. "
                                 "No unchecked trajectory was accepted.")
            if hit:
                raise ValueError(f"Blended trajectory collision at step {step + 1}: {hit}. "
                                 "Turn blending off or add an intermediate pose.")
        tcp = (lambda q: model.tcp_pose(q, offset)["xyz"]) if offset.any() else model.tcp
        replaced.append((piece["start"], piece["end"], [
            {"t": piece["start"] + duration * n / count, "q": q.tolist(), "tcp": tcp(q), "step": step}
            for n, q in enumerate(samples, 1)]))
    if replaced:
        inside = lambda t: any(start < t <= end + 1e-12 for start, end, _ in replaced)
        kept = [f for f in frames if not inside(f["t"])]
        frames[:] = sorted(kept + [f for _, _, new in replaced for f in new], key=lambda f: f["t"])
    for segment in segments:
        if any(abs(segment["end"] - t) <= 1e-9 for t in junctions):
            segment["blend_through"] = True
    return junctions


def plan_sequence(payload, model=None, **options):
    """`geometry(tool, tool_scene)` may return a cached RobotModel."""
    try:
        return _plan_sequence(payload, model, **options)
    except CannotPass:  # Too slow a program for the slides to run through W3: stop there.
        return _plan_sequence(payload, model, pass_w3=False, **options)


def _plan_sequence(payload, model=None, *, cartesian_budget_seconds=CARTESIAN_TIMEOUT_S, deadline=None,
                   collision_pool=None, geometry=None, gravity_profile=None, pass_w3=True):
    from .tool_loads import (tool_scene, identity, carried_load, tool_context, same_installed_tool,
                            validate_context, transfer_scene, at_tool_dock)
    geometry = geometry or (lambda tool, scene: RobotModel(tool=tool, tool_scene=scene))

    def check_deadline(stage):
        if deadline is not None and time.monotonic() >= deadline:
            raise ValueError(f"Sequence planning deadline reached during {stage}; split the sequence into shorter plans. No unchecked trajectory was accepted.")

    check_deadline('initialization')
    tool = tool_name(payload.get("tool", getattr(model, "tool", "gripper")))
    if model is not None and getattr(model, "tool", "gripper") != tool:
        raise ValueError("Plan and collision model must use the same tool")
    start = tool_pose(payload.get("start"), tool)
    expanded = expand_sequence(payload.get("steps", []))
    steps = [step for step, _ in expanded]
    roles = docking.dock_roles(steps, tool)
    has_dock = any(step.get('dock_line') for step in steps)
    if has_dock:
        from .gravity import GravityModel, load_profile
        if gravity_profile is None:
            gravity_profile, status = load_profile('auto', {'tool': tool})
            if not status['ready']:
                raise ValueError(status['reason'])
    slot = None
    handoffs = {}
    # Dock lines that meet at W3 with nothing between them run through it at speed.
    w3_passes = {}
    for i, role in roles.items():
        after = roles.get(i + 1)
        if (pass_w3 and after and after[2] == role[2]
                and (role[:2], after[:2]) in ((('inner', 1), ('outer', 1)), (('outer', -1), ('inner', -1)))):
            w3_passes.update({i: 'end', i + 1: 'start'})
    speed = bounded(payload.get("speed", 0.5), 0.05, MAX_SPEED, "Speed")
    ramp = bounded(payload.get("ramp", 1), 0.1, 1, "Ramp")
    blend = payload.get("blend", False)
    if not isinstance(blend, bool):
        raise ValueError("Blend must be true or false")
    blend_candidates = {}  # piece index -> (model, limits, step index); see blend_joint_moves
    limits = motion_limits(speed, ramp)
    plan_limits = list(limits)
    scene = tool_scene(payload.get('tool_scene'), tool)
    if scene is None and tool == 'wingman':
        reference = next((s.get('tool_context', {}).get('tool_scene') for s in steps
                          if s.get('tool_context') and s['tool_context'].get('tool_scene')), None)
        if reference:
            scene = tool_scene({**reference, 'attachment': 'docked'}, tool)
            model = None  # Rebuild with the matching tool identity.
    context = tool_context(tool, scene)
    model = model or geometry(tool, scene)
    if identity(getattr(model, 'tool_scene', None)) != identity(scene):
        raise ValueError('Plan and geometry attachment models differ')
    program_offset = offset = tool_offset_vector(payload.get("tool_offset"))

    def frame_tcp(q):
        return model.tcp_pose(q, offset)["xyz"] if offset.any() else model.tcp(q)

    hit = model.collision(start)
    if hit:
        raise ValueError(f"Start collides: {hit}")
    frames = [{"t": 0.0, "q": start.tolist(), "tcp": frame_tcp(start), "step": 0}]
    segments = []
    pieces = []
    current = start
    clock = 0.0
    initial_scene = scene
    tool_changes = []

    arrival_axis = None
    departing = False

    def arrives_for_transfer(index, goal):
        """Is the next operation at this endpoint a pickup or return?"""
        if tool != "wingman":
            return False
        for following in steps[index + 1:]:
            kind = following.get("kind", "move")
            if kind == "wait":
                continue
            if kind == "tool_change":
                return True  # The transfer itself verifies the dock pose.
            if kind != "move":
                return False
            # Legacy projects may transfer before or after a pose. A transfer
            # after a nonzero pose move does not involve the earlier push.
            saved = following.get("tool_context")
            if payload.get("inherit_tools") is not True and saved and not same_installed_tool(context, saved):
                return at_tool_dock(goal, transfer_scene(context, saved))
            if not np.allclose(goal, tool_pose(following.get("q"), tool), rtol=0, atol=1e-9):
                return False
        return False

    def transfer(next_scene, index):
        nonlocal model, scene, context, clock, departing, arrival_axis
        next_model = geometry(tool, next_scene)
        # Recheck self-contact on both sides of the change in carried geometry.
        for checked in (model, next_model):
            hit = checked.collision(current)
            if hit:
                raise ValueError(f'Tool transfer at step {index + 1} collides: {hit}')
        began = clock
        clock += docking.HANDOFF_S if index in roles else docking.HANDOFF_READY_S
        change = {'start': began, 'end': clock, 'q': current.tolist(),
                  'tool_scene': next_scene, 'source_path': expanded[index][1]['source_path']}
        if index in roles:
            change['coupling'] = docking.waypoint(current)
            if index in handoffs:
                change['load_transfer'] = handoffs.pop(index)
        if arrival_axis is not None:
            axis_offset = docking.coupling_offset(scene) if index in roles else offset
            change.update(axis=arrival_axis.tolist(), axis_tolerance_m=DOCK_AXIS_TOLERANCE_M,
                          axis_unit=tcp_force_torque(model, current, axis_offset, arrival_axis).tolist())
            arrival_axis = None
        tool_changes.append(change)
        departing = True
        pieces.append({'start': began, 'end': clock, 'q0': current.tolist(), 'q1': current.tolist()})
        model, scene = next_model, next_scene
        context = tool_context(tool, scene)
        tcp = change['coupling']['xyz'] if 'coupling' in change else frame_tcp(current)
        frames.append({'t': clock, 'q': current.tolist(), 'tcp': tcp, 'step': index})
        segments.append({'name': 'Pick up tool' if scene['attachment'] == 'attached' else 'Return tool',
                         'start': began, 'end': clock, 'method': 'Tool transfer', **expanded[index][1]})
    cartesian_waypoints = 0
    cartesian_remaining = None
    force_moves = []
    for index, step in enumerate(steps):
        stage = f"step {index + 1} ({step.get('name', step.get('kind', 'move'))})"
        check_deadline(stage)
        if not isinstance(step, dict):
            raise ValueError("Invalid sequence step")
        kind = step.get("kind", "move")
        dock = step.get('dock_line', False)
        role = roles.get(index)
        offset = docking.coupling_offset(scene) if dock else program_offset
        transfer_after = None
        if kind == 'tool_change':
            # An explicit transfer is stationary. Its target is never a pose
            # and cannot generate an unrequested approach to the holder.
            next_scene = transfer_scene(context, step.get('tool_context'))
            if not (docking.at_seat(current, next_scene, roles[index]) if index in roles
                    else at_tool_dock(current, next_scene)):
                raise ValueError(f"Step {index + 1}: go to the saved docking pose before changing tools")
            transfer(next_scene, index)
            if clock > 300:
                raise ValueError('Sequence exceeds the five-minute limit')
            continue
        # Current projects carry the preceding load through every iteration.
        # Older API clients may still declare a transfer on a joint pose.
        saved = step.get('tool_context')
        if payload.get('inherit_tools') is True:
            if saved is not None and validate_context(saved)['tool'] != tool:
                raise ValueError(f"Step {index + 1} uses a different motor assembly")
            saved = context
        if saved is None and scene is not None and kind in ('move', 'cartesian', 'delta_xyz', 'force_xyz'):
            raise ValueError(f"Pose {step.get('name', '')!r} has no saved tool. Select its tool on the sequence step.")
        if saved is not None and not same_installed_tool(validate_context(saved), context):
            if kind != 'move':
                raise ValueError(
                    f"Step {index + 1} ({step.get('name', kind)}) is saved with {describe_tool(saved)}, "
                    f"but the arm carries {describe_tool(context)} at that point. A straight-line move "
                    "cannot pick up or drop a tool: set this step's tool to match, or change tools "
                    "with a saved joint pose at the dock")
            next_scene = transfer_scene(context, saved)
            if at_tool_dock(current, next_scene):
                transfer(next_scene, index)
            elif at_tool_dock(tool_pose(step.get('q'), tool), next_scene):
                transfer_after = next_scene
            else:
                raise ValueError(f"Pose {step.get('name', '')!r}: tool changes require a move to or from the saved docking pose")
        if kind == "gripper" and tool != "gripper":
            raise ValueError(f"Step {index + 1} requires the removed gripper; remove the action or switch tools")
        if kind not in ("move", "wait", "gripper", "cartesian", "delta_xyz", "force_xyz"):
            raise ValueError("Unknown step type")
        if "speed" in step and kind in ("wait", "gripper"):
            raise ValueError("Step speed applies to arm movements only")
        if "speed" in step and type(step["speed"]) not in (int, float):
            raise ValueError("Step speed must be numeric")
        step_speed = bounded(step.get("speed", speed), 0.05, MAX_SPEED, "Step speed")
        step_limits = motion_limits(step_speed, ramp)
        is_cartesian = kind in ("cartesian", "delta_xyz", "force_xyz")
        # The first movement after a tool return is a guarded release when it
        # is a straight-line step: gated with no force (pauses do not count).
        guarded = departing and scene["attachment"] == "docked" and kind in ("cartesian", "delta_xyz")
        step_start = np.array(current, dtype=float)
        if kind == "force_xyz" and not dock:
            if "force_n" in step and "torque_nm" in step:
                raise ValueError("Choose either force_n or torque_nm for a push")
            field = "torque_nm" if "torque_nm" in step else "force_n"
            value = step.get(field, FORCE_MOVE_DEFAULT_FORCE_N)
            if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{field} must be a positive finite number")
        began = clock
        cartesian_metrics = {}
        if kind == "wait":
            wait = bounded(step.get("seconds", 1), 0, 30, "Wait")
            if clock + wait <= clock:
                raise ValueError("Wait must have positive duration")
            clock += wait
            pieces.append({
                "start": began, "end": clock,
                "q0": current.tolist(), "q1": current.tolist(),
            })
            frames.append(
                {
                    "t": clock,
                    "q": current.tolist(),
                    "tcp": frame_tcp(current),
                    "step": index,
                }
            )
            method = "Dwell"
        else:
            goal = tool_pose(step.get("q"), tool) if kind == "move" else current.copy()
            if is_cartesian:
                if cartesian_remaining is None:
                    cartesian_budget = bounded(cartesian_budget_seconds, 1, SEQUENCE_TIMEOUT_S, "Cartesian time budget")
                    cartesian_remaining = cartesian_budget
                cartesian_started = time.monotonic()
                cartesian_deadline = cartesian_started + cartesian_remaining
                if deadline is not None:
                    cartesian_deadline = min(cartesian_deadline, deadline)
                try:
                    target = (translation_target(model, current, offset, step.get("delta_xyz"), step.get("frame", "base"))
                              if kind in ("delta_xyz", "force_xyz") else step.get("target"))
                    if dock and role:
                        # Transfer legs translate in the W2 (holder) frame, keeping any explicit seat tilt.
                        target = docking.leg_target(role, scene, current, model.tcp_pose(current, offset),
                                                    step["delta_xyz"], step.get("frame", "base"))
                    path, desired = cartesian_route(
                        model, current, target, offset,
                        CARTESIAN_MAX_WAYPOINTS - cartesian_waypoints, cartesian_deadline,
                    )
                except ValueError as exc:
                    raise ValueError(f"Step {index + 1} ({step.get('name', kind)}): {exc}") from exc
                goal, method = path[-1], {"delta_xyz": "Delta XYZ", "force_xyz": "Force move"}.get(kind, "Cartesian")
                if dock:
                    method = 'Dock line'
                    if role:
                        try:
                            slot = docking.check_leg(role, scene, current, goal, slot)
                        except ValueError as exc:
                            raise ValueError(f'Step {index+1}: {exc}') from exc
                cartesian_waypoints += len(path) - 1
                cartesian_metrics = {
                    "waypoints": len(path) - 1,
                    "max_position_error_m": 0.0,
                    "max_angular_error_rad": 0.0,
                }
                if kind in ("delta_xyz", "force_xyz"):
                    cartesian_metrics.update(start_pose=model.tcp_pose(current, offset), target_pose=target,
                                             delta_xyz=list(step["delta_xyz"]), frame=step.get("frame", "base"))
            elif kind == "gripper":
                goal[6] = bounded(step.get("opening"), 0, 0.05, "Finger travel")
                if not edge_valid(model, current, goal):
                    raise ValueError(
                        "Gripper action collides. The planner will not move the arm to complete a gripper action."
                    )
                path, method = [current, goal], "Gripper"
            else:
                arm_goal = goal.copy()
                arm_goal[6] = current[6]
                path, method = route(model, current, arm_goal, seed=index + 7)
                if abs(goal[6] - current[6]) > 1e-9:
                    if not edge_valid(model, arm_goal, goal):
                        raise ValueError(
                            "Target gripper travel collides. Add a separate gripper action at a clear pose."
                        )
                    path.append(goal)
                    method += " + gripper"
            timed_pieces = []
            minimum_duration = 0.25 / motion_time_scale(step_speed)
            cruise_law = None
            if is_cartesian:
                if kind == "force_xyz":
                    arriving = arrives_for_transfer(index, goal)
                    if dock and not role and (arriving or departing):
                        raise ValueError('Pair Dock lines with an explicit Tool change and all three legs')
                    if arriving or departing or role:
                        stroke = float(np.linalg.norm(step["delta_xyz"]))
                        minimum_duration = max(minimum_duration, stroke * PEAKS[0] / WINGMAN_CHANGE_SPEED_M_S)
                    moving = w3_passes.get(index)
                    if role and (moving or role[0] in ('normal', 'outer')):
                        cruise_law = stroke / WINGMAN_CHANGE_SPEED_M_S, DOCK_CRUISE_RAMP_S, moving
                piece, duration, path_derivative = build_cartesian_motion(path, step_limits, minimum_duration, cruise_law)
                start_xyz, start_rotation = desired(0)
                end_xyz, end_rotation = desired(1)
                # Pose-tolerance frames: >=50 Hz and <=0.25 mm of requested
                # Cartesian progress. Collision samples are spaced separately.
                count = max(
                    int(np.ceil(duration * 50)),
                    int(np.ceil(np.max(path_derivative / RESOLUTION) * PEAKS[0])),
                    int(np.ceil(PEAKS[0] * max(
                        np.linalg.norm(end_xyz - start_xyz) / CARTESIAN_VALIDATION_SPACING_M,
                        (start_rotation.inv() * end_rotation).magnitude() / .002,
                        12 * (len(path) - 1),
                    ))),
                )
                timed_pieces.append((piece, duration, count))
            else:
                for a, b in zip(path, path[1:]):
                    delta = np.abs(b - a)
                    # Finger actions retain global timing, including a finger
                    # change appended to an arm pose. Never blend the two paths.
                    finger_only = bool(delta[6] and not np.any(delta[:6]))
                    edge_limits = limits if finger_only else step_limits
                    edge_minimum = 0.25 / motion_time_scale(speed) if finger_only else minimum_duration
                    duration, limiting, peaks = edge_timing(delta, edge_limits, minimum_duration=edge_minimum)
                    count = max(int(np.ceil(duration * 50)),
                                int(np.ceil(np.max(delta / RESOLUTION) * PEAKS[0])))
                    timed_pieces.append(({
                        "q0": a.tolist(), "q1": b.tolist(), "limiting": limiting,
                        "peaks": dict(zip(("velocity", "acceleration", "jerk"), [p.tolist() for p in peaks])),
                    }, duration, count))
            for piece, duration, count in timed_pieces:
                if clock + duration > 300:
                    raise ValueError(
                        "Sequence exceeds the five-minute limit; split it into smaller sequences"
                    )
                piece.update(start=clock, end=clock + duration)
                if (blend and kind == "move" and "limiting" in piece
                        and piece["q0"][6] == piece["q1"][6] and piece["q0"] != piece["q1"]):
                    # Arm-only joint edge of a Go-to-pose step (finger moves keep their stop).
                    blend_candidates[len(pieces)] = (model, step_limits, index)
                pieces.append(piece)
                if kind == "force_xyz":
                    try:
                        if dock:
                            guard = bool(role and role[:2] == ('normal', -1))
                            support = model
                            if role and role[0] == 'inner':
                                # The rack bears the removable load. Self-contact still uses the carried model.
                                support = RobotModel(tool=tool, kinematics_only=True)
                            push = docking.dock_schedule(piece, end_xyz - start_xyz,
                                GravityModel(support, gravity_profile), scene, role, guard, FORCE_MOVE_KNOTS,
                                FORCE_MOVE_GUARD_STALL_S if guard else FORCE_MOVE_STALL_S,
                                peak=step.get('peak_effort') is True,
                                overtravel_m=docking.overtravel(step) if role and role[:2] == ('inner', -1) else 0.,
                                seat_force_n=docking.seat_force(step) if role and role[:2] == ('inner', -1) else 0.)
                        else:
                            push = force_move_schedule(model, piece, offset, end_xyz - start_xyz,
                                                       step.get("force_n", FORCE_MOVE_DEFAULT_FORCE_N),
                                                       torque_nm=step.get("torque_nm"))
                        if not dock and (arriving or departing) and push["force_n"] > WINGMAN_CHANGE_MAX_FORCE_N:
                            raise ValueError(f"Stroke requires {push['force_n']:.3f} N. Wingman automatic tool "
                                             f"changes are rated for {WINGMAN_CHANGE_MAX_FORCE_N:g} N.")
                        force_moves.append(push)
                    except ValueError as exc:
                        raise ValueError(f"Step {index + 1} ({step.get('name', kind)}): {exc}") from exc
                    if arriving:
                        arrival_axis = np.asarray(push["direction"])
                elif guarded:
                    travel = (np.asarray(model.tcp_pose(piece["q1"], offset)["xyz"])
                              - np.asarray(model.tcp_pose(piece["q0"], offset)["xyz"]))
                    if np.linalg.norm(travel) > 1e-3:
                        force_moves.append(force_move_schedule(
                            model, piece, offset, travel, 0.,
                            stall_s=FORCE_MOVE_GUARD_STALL_S, kind="guard"))
                a, b = np.array(piece["q0"]), np.array(piece["q1"])
                samples = []
                for n in range(1, count + 1):
                    u = n / count
                    progress = path_progress(piece, u)[0]
                    samples.append((u, progress, sample_cartesian_piece(piece, u)[0] if is_cartesian
                                    else a + (b - a) * progress))
                checks = [q for _, _, q in samples]
                if is_cartesian:
                    # Collision is geometric: check evenly in path progress at
                    # <=1 mm TCP travel and the joint-move RESOLUTION. Dense
                    # time samples above remain for the cheap pose tolerance.
                    sections = piece["cartesian_spline"]
                    spacing = max(
                        int(np.ceil(np.max(path_derivative / RESOLUTION))),
                        int(np.ceil(np.linalg.norm(end_xyz - start_xyz) / CARTESIAN_COLLISION_SPACING_M)),
                        int(np.ceil((start_rotation.inv() * end_rotation).magnitude()
                                    / CARTESIAN_COLLISION_ANGLE_RAD)),
                        4 * (len(path) - 1),
                    )
                    checks = [sample_cartesian_path(sections, k / spacing)[0] for k in range(1, spacing)]
                    checks.append(np.array(piece["q1"]))
                # Validate timed samples too, not just RRT path edges. Every
                # sample is checked; a pool only spreads the same checks
                # across processes, and the first hit in path order is reported.
                stops = [d for d in (deadline, cartesian_deadline if is_cartesian else None) if d is not None]
                hits = check_samples(model, checks, min(stops, default=None), collision_pool)
                for n, hit in enumerate(hits, 1):
                    check_deadline(f"{stage}, collision sample {n}/{len(checks)}")
                    if hit is UNCHECKED:
                        # Only a deadline leaves samples unchecked.
                        if is_cartesian and time.monotonic() > cartesian_deadline:
                            raise ValueError(
                                f"Step {index + 1} ({step.get('name', kind)}): Cartesian collision validation "
                                f"exceeded the {cartesian_budget:g} s planning budget "
                                f"at smooth-stroke sample {n}/{len(checks)}. "
                                "Split the sequence into shorter plans; no unchecked trajectory was accepted."
                            )
                        check_deadline(f"{stage}, collision sample {n}/{len(checks)}")
                        raise ValueError(f"Collision validation stopped at {stage}, sample {n}/{len(checks)}. "
                                         "No unchecked trajectory was accepted.")
                    if hit:
                        raise ValueError(f"Trajectory collision: {hit}")
                for n, (u, progress, q) in enumerate(samples, 1):
                    check_deadline(f"{stage}, pose sample {n}/{count}")
                    if is_cartesian:
                        if time.monotonic() > cartesian_deadline:
                            raise ValueError(
                                f"Step {index + 1} ({step.get('name', kind)}): Cartesian collision validation "
                                f"exceeded the {cartesian_budget:g} s planning budget "
                                f"at smooth-stroke sample {n}/{count}. "
                                "Split the sequence into shorter plans; no unchecked trajectory was accepted."
                            )
                        tcp = validate_cartesian_sample(
                            model, q, offset, desired(progress),
                            cartesian_metrics,
                        )
                    else:
                        tcp = frame_tcp(q)
                    frames.append(
                        {
                            "t": clock + duration * u,
                            "q": q.tolist(),
                            "tcp": tcp,
                            "step": index,
                        }
                    )
                clock += duration
            current = goal
            if role and role[:2] in (('inner', 1), ('outer', -1)):
                # W3 follows the outward inner leg or the inward outer leg. The
                # support worker changes scenes during a fixed, zero-velocity hold.
                # When both slides run on through W3, the scene changes in passing instead.
                hold = 0. if index in w3_passes else docking.HANDOFF_S
                event = dict(start=clock, end=clock+hold, **push['endpoint'])
                if not hold:
                    event['passing'] = True
                if role[1] == 1:
                    tool_changes[-1]['load_transfer'] = event
                else:
                    handoffs[role[2]] = event
                if hold:
                    pieces.append(dict(start=clock, end=clock+hold, q0=current.tolist(), q1=current.tolist()))
                    clock += hold
                    frames.append(dict(t=clock, q=current.tolist(), tcp=frame_tcp(current), step=index))
            if is_cartesian:
                # Joint/gripper planning between constrained moves must not
                # consume the Cartesian allowance. It is shared across all
                # Cartesian steps, not reset independently for each step.
                cartesian_remaining -= time.monotonic() - cartesian_started
        if clock > 300:
            raise ValueError("Sequence exceeds the five-minute limit")
        segment = {
            "name": str(step.get("name", f"Step {index + 1}"))[:80],
            "start": began,
            "end": clock,
            "method": method,
            **expanded[index][1],
        }
        if cartesian_metrics:
            segment["cartesian"] = cartesian_metrics
        if dock:
            segment["dock"] = push["dock"]
        elif kind == "force_xyz":
            segment.update({key: push[key] for key in ("force_n", "peak_assist_nm", "max_force_n", "limiting_joint")})
            if "torque_nm" in step:
                segment["torque_nm"] = step["torque_nm"]
        if "speed" in step:
            segment["speed"] = step_speed
            segment["limits"] = dict(zip(("velocity", "acceleration", "jerk"),
                                        [limit.tolist() for limit in step_limits]))
            plan_limits = [np.maximum(a, b) for a, b in zip(plan_limits, step_limits)]
        segments.append(segment)
        # Only a step that moves the arm counts as departure (the transfer's own
        # zero-length move to the docked pose and pauses do not).
        if kind != "wait" and not np.allclose(current, step_start, rtol=0, atol=1e-9):
            departing = False
        if transfer_after is not None:
            transfer(transfer_after, index)
        if clock > 300:
            raise ValueError('Sequence exceeds the five-minute limit')
    offset = program_offset
    blended = []
    if blend:
        blended = blend_joint_moves(pieces, frames, segments, blend_candidates,
                                    offset=offset,
                                    collision_pool=collision_pool, deadline=deadline,
                                    check_deadline=check_deadline)
    plan = {
        "tool": tool,
        "id": uuid.uuid4().hex,
        "frames": frames,
        "interpolation": "septic-spline" if cartesian_waypoints else "septic",
        "pieces": pieces,
        "duration": clock,
        "segments": segments,
        "speed": speed,
        "ramp": ramp,
        "limits": dict(zip(("velocity", "acceleration", "jerk"),
                           [limit.tolist() for limit in plan_limits])),
        "peaks": {name: np.max([p.get("peaks", {}).get(name, [0] * 7)
                                for p in pieces], axis=0).tolist()
                  for name in ("velocity", "acceleration", "jerk")},
        "start": start.tolist(),
        "obstacles": payload.get("obstacles", []),
        "tool_offset": offset.tolist(),
        "validation": "Tesseract CAD self-collision only · discrete samples",
    }
    if blend:
        plan["blending"] = {
            "passes_through": len(blended), "times": blended,
            "note": "Consecutive Go-to-pose moves pass through their shared pose without stopping where every "
                    "moving joint keeps its direction. Durations, limits and stops at dwells, tool transfers, "
                    "gripper, Cartesian and force steps are unchanged; blended curves are collision-checked."}
    if has_dock:
        plan['dock_protocol'] = 1
    if force_moves:
        plan["force_moves"] = force_moves
    if cartesian_waypoints:
        plan["cartesian"] = {
            "position_tolerance_m": CARTESIAN_POSITION_TOLERANCE_M,
            "angular_tolerance_rad": CARTESIAN_ANGULAR_TOLERANCE_RAD,
        }
    scene = initial_scene
    plan['pose_tools'] = True
    plan['tool_changes'] = tool_changes
    plan["tool_context"] = tool_context(tool, scene)
    plan['end_tool_context'] = context
    if scene or has_dock:
        plan.update(tool_scene=scene, tool_identity=identity(scene), simulation_only=True,
                    joint_limits=active_limits())
        plan['load_analysis'] = {'ready': False, 'reason': 'Attached mass, COM and inertia are unknown.'}
        if not scene or scene['attachment'] == 'docked' or carried_load(scene):
            # A bounded, one-shot offline calculation; optional MuJoCo never
            # enters the controller interpreter or CAN loop.
            import subprocess
            import json
            from .model import ROOT
            python = ROOT / '.runtime/physics-venv/bin/python'
            if python.is_file():
                try:
                    check_deadline('tool dynamics analysis')
                    result = subprocess.run([str(python), str(ROOT / 'scripts/calculate_physics.py'),
                        '--stdin-trajectory', '--interval', '.05'], input=json.dumps(plan),
                        capture_output=True, text=True,
                        timeout=min(30, max(.001, deadline - time.monotonic())) if deadline is not None else 30,
                        cwd=ROOT)
                    if result.returncode:
                        raise ValueError(result.stderr[-2000:])
                    report = json.loads(result.stdout)
                    for number, predicted in report.get('dock_availability', {}).items():
                        info = force_moves[int(number)]['dock']
                        info['static_n'] = info['available_n']
                        if predicted['available_n'] < info['available_n']:
                            info.update(predicted)
                        info['description'] = (f"Motion estimate · {predicted['available_n']:.1f} N · "
                            f"{predicted['limiter']} at {1000*predicted['position_m']:.1f} mm. "
                            f"Static · {info['static_n']:.1f} N. " + info['description'])
                    plan['load_analysis'] = {'ready': True, 'report': report,
                        'reason': ('Sampled effort is within the declared envelope; this is not physical qualification.' if (scene or {}).get('effort_envelope') else
                                   'Estimated rigid-body effort; no qualified dynamic effort envelope is available. Live playback requires a ready gravity profile.')}
                except (OSError, subprocess.TimeoutExpired, ValueError) as exc:
                    raise ValueError('Tool dynamics analysis failed: ' + str(exc)) from exc
            else:
                plan['load_analysis']['reason'] = 'Install the isolated physics environment to evaluate this load.'
    check_deadline('final validation')
    return plan
