"""Joint-space and Cartesian planning with collision checks and jerk-bounded timing."""

import time
import uuid
from bisect import bisect_left
import numpy as np
from scipy.spatial.transform import Rotation
from .model import (
    LOWER, UPPER, RobotModel, bounded, cartesian_target, tool_offset_vector, vector, tool_name, tool_pose, active_limits,
)
from .motion import (MAX_SPEED, PEAKS, motion_limits, septic, derivatives, edge_timing, motion_time_scale,
                     blended_septic, blend_junction_velocity)
from .cartesian_motion import build_cartesian_motion, sample_cartesian_path, sample_cartesian_piece

UNCHECKED = object()  # Sample not collision-checked (deadline reached).
RESOLUTION = np.array([0.025] * 6 + [0.0005])
CARTESIAN_POSITION_TOLERANCE_M = 0.001
CARTESIAN_ANGULAR_TOLERANCE_RAD = 0.01
CARTESIAN_MAX_WAYPOINTS = 200
CARTESIAN_VALIDATION_SPACING_M = 0.00025  # Pose-tolerance samples (cheap FK).
# Collision samples, evenly in path progress; below the 2 mm workcell margin.
CARTESIAN_COLLISION_SPACING_M = 0.001
CARTESIAN_COLLISION_ANGLE_RAD = 0.005
# Share bounded active computation time across Cartesian steps. Collision
# queries are optimized in RobotModel; every collision sample is still checked.
SEQUENCE_TIMEOUT_S = 120
CARTESIAN_TIMEOUT_S = SEQUENCE_TIMEOUT_S
# Force moves: a Delta XYZ stroke plus a planned force along it, e.g. pulling
# the Wingman out of its holder, where the holder drives the latch levers.
# TripleA Wingman: robot force must stay <= 100 N to protect the tool-part
# levers; automatic change resistance is about 30-40 N (datasheet/user guide).
FORCE_MOVE_MAX_FORCE_N = 100.
FORCE_MOVE_DEFAULT_FORCE_N = 35.
FORCE_MOVE_MAX_STROKE_M = 0.1
# Per-joint ceiling: rated motor torque, RobStride RS06 on J1-J3 (11 N·m rated,
# 36 peak) and RS00 on J4-J6 (5 rated, 14 peak), per a reseller summary of the
# RobStride spec (operator direction 2026-12-03). The planner checks the force
# alone; the controller checks gravity + force against it every tick.
FORCE_MOVE_JOINT_LIMIT_NM = np.array([11., 11., 11., 5., 5., 5.])
# Stroke speed cap: TripleA's default W1-W4 tool-change speed is 20 mm/s
# (WINGMAN user guide v1.14, 8.5.6). Applies to the peak of the septic profile.
FORCE_MOVE_MAX_SPEED_M_S = 0.020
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
# Seat completion: a force move ends only at its end point. Plan time stays at
# the end until the tool is within FORCE_MOVE_SEAT_TOLERANCE_M for
# FORCE_MOVE_SEAT_CONFIRM_S (the assist keeps building while it lags), then the
# assist fades over FORCE_MOVE_RELEASE_S, and the tool must stay within
# FORCE_MOVE_REBOUND_M through FORCE_MOVE_RELEASE_SETTLE_S more. The 18:50
# push-in reached 49.1 of 50 mm and sprang back 2.3 mm when the push ended.
FORCE_MOVE_SEAT_TOLERANCE_M = 0.0007
FORCE_MOVE_SEAT_CONFIRM_S = 0.3
FORCE_MOVE_RELEASE_S = 0.5
FORCE_MOVE_RELEASE_SETTLE_S = 0.2
FORCE_MOVE_REBOUND_M = 0.001
# Guarded release: the first Cartesian step after a tool return is gated
# with no force; held back this long, the tool is probably still latched.
FORCE_MOVE_GUARD_STALL_S = 1.5
# A tool transfer after a force move requires the TCP within this distance of
# the dock pose along that force move's axis (joint checks alone accepted a
# tool 4 mm short of seated, 2026-12-03 18:50).
DOCK_AXIS_TOLERANCE_M = 0.001
# Press to seat (operator request 2026-12-03 20:xx). Seating against the holder
# ends on force and contact, not on a taught position: the 20:05 push-in reached
# the dock pose (+0.5 mm) at ~26 N, so the assist stopped growing, and it sprang
# back 1.0 mm, short of the +0.5..0.8 mm the latched tool measured at pick-up.
# A press move applies the full set force along the stroke plus PRESS_DOWN_N
# down at its end, holds it at least PRESS_HOLD_S, and is seated when the tool
# has stopped (< PRESS_STOP_M of new depth in PRESS_CONFIRM_S) at least as deep
# as the tool measured at this run's pick-up at the same dock, less
# PRESS_REFERENCE_MARGIN_M (or within FORCE_MOVE_SEAT_TOLERANCE_M of the end
# without a pick-up reference). Spring-back is measured from the pressed depth.
# Running PRESS_MAX_DEPTH_M past the end means no holder stop: powered hold.
PRESS_DOWN_N = 10.
PRESS_HOLD_S = 0.7
PRESS_CONFIRM_S = 0.3
PRESS_STOP_M = 0.0001
PRESS_REFERENCE_MARGIN_M = 0.0003
PRESS_MAX_DEPTH_M = 0.0025
PRESS_REFERENCE_JOINT_RAD = 0.02
# Press peak envelope (operator approval 2026-12-03 ~21:40): during the final
# press only, J4 may exceed its 5 N·m rating up to 8 N·m (RS00 peak 14 N·m;
# drive limitTorque 14 in docs/hardware/parameter-backup.json). J1-J3 and
# J5-J6 keep their ratings. Gravity + press above the ratings is allowed for at
# most PRESS_PEAK_MAX_S per press; then the press ends in a powered hold.
PRESS_PEAK_JOINT_LIMIT_NM = np.array([11., 11., 11., 8., 5., 5.])
PRESS_PEAK_MAX_S = 1.5
# Automatic press: the force move's end lies within this of the return
# transfer pose (each joint), e.g. after small overtravel/back-off steps.
PRESS_AUTO_JOINT_RAD = 0.02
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


def force_move_minimum_duration(delta_xyz):
    """Shortest septic stroke whose peak tool speed stays at FORCE_MOVE_MAX_SPEED_M_S."""
    return float(np.linalg.norm(delta_xyz)) * float(derivatives(.5)[0]) / FORCE_MOVE_MAX_SPEED_M_S


def force_move_schedule(model, piece, offset, direction, force_n, *, seat=True,
                        stall_s=FORCE_MOVE_STALL_S, kind="force", press=False, reference_change=None,
                        press_force_n=None):
    """Knots for a gated stroke, evaluated by the planner (FK) so the controller
    only interpolates. Knot `unit` is J^T d: unit . dq is the TCP displacement
    along the stroke. `progress_m` is the planned TCP travel along it. A guard
    (force_n 0, seat False) gates the stroke without pushing."""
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
    torques = units * force_n
    worst = np.max(np.abs(torques), axis=0)
    if np.any(worst > FORCE_MOVE_JOINT_LIMIT_NM):
        joint = int(np.argmax(worst / FORCE_MOVE_JOINT_LIMIT_NM))
        raise ValueError(f"Force move needs {worst[joint]:.1f} N·m on J{joint + 1} "
                         f"(limit {FORCE_MOVE_JOINT_LIMIT_NM[joint]:g}); reduce the force")
    press_torque = None
    press_force = float(force_n if press_force_n is None else press_force_n)
    if press:
        # Press force along the stroke plus a downward component, at the end pose,
        # within the press peak envelope.
        press_torque = tcp_force_torque(model, piece["q1"], offset,
                                        direction * press_force + np.array([0., 0., -PRESS_DOWN_N]))
        worst = np.abs(press_torque)
        if np.any(worst > PRESS_PEAK_JOINT_LIMIT_NM):
            joint = int(np.argmax(worst / PRESS_PEAK_JOINT_LIMIT_NM))
            raise ValueError(f"Press to seat needs {worst[joint]:.1f} N·m on J{joint + 1} "
                             f"(press limit {PRESS_PEAK_JOINT_LIMIT_NM[joint]:g}); reduce the press force")
    return {"kind": kind, "start": piece["start"], "end": piece["end"], "force_n": float(force_n),
            "direction": direction.tolist(), "seat": bool(seat),
            "lag_slow_m": FORCE_MOVE_LAG_SLOW_M, "lag_hold_m": FORCE_MOVE_LAG_HOLD_M,
            "catch_up_m": FORCE_MOVE_CATCH_UP_M, "catch_up_rate": FORCE_MOVE_CATCH_UP_RATE,
            "assist_on_m": FORCE_MOVE_ASSIST_ON_M, "assist_full_m": FORCE_MOVE_ASSIST_FULL_M,
            "assist_rise_s": FORCE_MOVE_ASSIST_RISE_S, "assist_fall_s": FORCE_MOVE_ASSIST_FALL_S,
            "stall_s": float(stall_s), "seat_tolerance_m": FORCE_MOVE_SEAT_TOLERANCE_M,
            "seat_confirm_s": FORCE_MOVE_SEAT_CONFIRM_S, "release_s": FORCE_MOVE_RELEASE_S,
            "release_settle_s": FORCE_MOVE_RELEASE_SETTLE_S, "rebound_m": FORCE_MOVE_REBOUND_M,
            "times": times, "torque_nm": torques.tolist(), "unit": units.tolist(),
            "progress_m": progress,
            **({"press": True, "press_torque_nm": press_torque.tolist(), "press_down_n": PRESS_DOWN_N,
                "press_force_n": press_force, "press_limit_nm": PRESS_PEAK_JOINT_LIMIT_NM.tolist(),
                "rated_limit_nm": FORCE_MOVE_JOINT_LIMIT_NM.tolist(), "press_peak_max_s": PRESS_PEAK_MAX_S,
                "press_hold_s": PRESS_HOLD_S, "press_confirm_s": PRESS_CONFIRM_S, "press_stop_m": PRESS_STOP_M,
                "press_max_depth_m": PRESS_MAX_DEPTH_M, "reference_margin_m": PRESS_REFERENCE_MARGIN_M,
                "reference_change": reference_change} if press else {})}


def edge_valid(model, a, b):
    n = max(1, int(np.ceil(np.max(np.abs(b - a) / RESOLUTION))))
    return all(
        model.collision(a + (b - a) * u) is None for u in np.linspace(0, 1, n + 1)
    )


def check_samples(model, obstacles, samples, deadline=None, pool=None):
    """Collision result per sample, stopping at the first hit when serial."""
    # Helpers can only rebuild an unmodified RobotModel; anything else stays serial.
    replicable = type(model) is RobotModel and "collision" not in vars(model)
    if pool is not None and pool.size and replicable and len(samples) >= 2 * pool.CHUNK:
        return pool.check(model, obstacles, samples, deadline)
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
    duration, _, _ = edge_timing(target - start, limits, minimum_duration=1.)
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
        # Local samples preserve irrelevant joints; global samples escape larger obstacles.
        if rng.random() < 0.6:
            center = start + (goal - start) * rng.random()
            sample = np.clip(center + rng.normal(0, 0.5, 7) / scale, LOWER, UPPER)
        else:
            sample = rng.uniform(LOWER, UPPER)
        # The gripper is an action, not a redundant axis for avoiding obstacles.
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
        "No collision-free route found in the planning budget. Add an intermediate pose or move the obstacle."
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
    to catch_up_rate x while the tool is ahead, and, for seat moves, stays at
    the end until the tool is seated, the assist has faded and the seat held.
    `effort` returns model-coordinate joint torques for sent commands only,
    never for cached holds. Problems raise ForceMoveStalled (powered hold).
    """

    def __init__(self, plan, max_effort=FORCE_MOVE_JOINT_LIMIT_NM):
        self.moves = []
        for p in plan.get("force_moves", ()):
            times = np.asarray(p["times"], dtype=float)
            progress = np.asarray(p.get("progress_m", np.zeros(len(times))), dtype=float)
            # Strictly increasing copy for the inverse lookup (septic ends are flat).
            monotonic = np.maximum.accumulate(progress) + np.arange(len(progress)) * 1e-9
            get = lambda key, default: float(p.get(key, default))
            self.moves.append({
                "kind": p.get("kind", "force"), "seat": bool(p.get("seat", True)),
                "start": float(p["start"]), "end": float(p["end"]), "force_n": float(p.get("force_n", 0.)),
                "times": times, "torque": np.asarray(p["torque_nm"], dtype=float),
                "unit": np.asarray(p["unit"], dtype=float), "progress": monotonic,
                "lag_slow": get("lag_slow_m", FORCE_MOVE_LAG_SLOW_M),
                "lag_hold": get("lag_hold_m", FORCE_MOVE_LAG_HOLD_M),
                "catch_up": get("catch_up_m", FORCE_MOVE_CATCH_UP_M),
                "catch_up_rate": get("catch_up_rate", FORCE_MOVE_CATCH_UP_RATE),
                "assist_on": get("assist_on_m", FORCE_MOVE_ASSIST_ON_M),
                "assist_full": get("assist_full_m", FORCE_MOVE_ASSIST_FULL_M),
                "assist_rise": get("assist_rise_s", FORCE_MOVE_ASSIST_RISE_S),
                "assist_fall": get("assist_fall_s", FORCE_MOVE_ASSIST_FALL_S),
                "stall_s": get("stall_s", FORCE_MOVE_STALL_S),
                "seat_tolerance": get("seat_tolerance_m", FORCE_MOVE_SEAT_TOLERANCE_M),
                "seat_confirm": get("seat_confirm_s", FORCE_MOVE_SEAT_CONFIRM_S),
                "release": get("release_s", FORCE_MOVE_RELEASE_S),
                "release_settle": get("release_settle_s", FORCE_MOVE_RELEASE_SETTLE_S),
                "rebound": get("rebound_m", FORCE_MOVE_REBOUND_M),
                "press": bool(p.get("press", False)),
                "press_torque": np.asarray(p["press_torque_nm"], dtype=float) if p.get("press") else None,
                "press_hold": get("press_hold_s", PRESS_HOLD_S),
                "press_confirm": get("press_confirm_s", PRESS_CONFIRM_S),
                "press_stop": get("press_stop_m", PRESS_STOP_M),
                "press_max_depth": get("press_max_depth_m", PRESS_MAX_DEPTH_M),
                "reference_margin": get("reference_margin_m", PRESS_REFERENCE_MARGIN_M),
                "reference_change": p.get("reference_change"),
                "press_limit": np.asarray(p["press_limit_nm"], dtype=float) if p.get("press_limit_nm") else None,
                "rated": np.asarray(p.get("rated_limit_nm", FORCE_MOVE_JOINT_LIMIT_NM), dtype=float),
                "press_peak_max": get("press_peak_max_s", PRESS_PEAK_MAX_S)})
        self.max_effort = None if max_effort is None else np.asarray(max_effort, dtype=float)
        self.dropped = {}
        self.state = [{"phase": "stroke", "assist": 0., "best": None, "held": 0., "seat_wait": 0.,
                       "seated": 0., "release": 0., "release_from": 0., "full": 0., "still": 0.,
                       "deepest": None, "pressed_depth": None, "down": 0., "down_from": 0., "over": 0.} for _ in self.moves]
        self.stats = [{"kind": m["kind"], "result": "pending", "max_lag_m": 0., "max_lead_m": 0.,
                       "held_s": 0., "caught_up_m": 0., "peak_assist": 0., "seat_s": 0.,
                       "max_rebound_m": 0., **({"press": True, "depth_m": None, "required_depth_m": None,
                                                "reference_depth_m": None, "over_rated_s": 0.,
                                                "peak_press_nm": None} if m["press"] else {})}
                      for m in self.moves]
        # Measured joint positions at tool pickups, by tool-change index.
        self.references = {}

    def record_reference(self, change_index, measured):
        """Record where a pickup's latched tool settled (the press reference)."""
        self.references[change_index] = np.asarray(measured[:6], dtype=float).copy()

    def _active(self, seconds):
        for index, move in enumerate(self.moves):
            phase = self.state[index]["phase"]
            if phase == "done" or seconds < move["start"]:
                continue
            if not move["seat"] and seconds > move["end"]:
                self.state[index]["phase"] = "done"
                if self.stats[index]["result"] == "pending":
                    self.stats[index]["result"] = "completed"
                continue
            # A seat move stays active past its end until seated and released.
            if seconds <= move["end"] or move["seat"]:
                return index, move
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

    def lag(self, seconds, measured, target):
        """Tool lag behind the commanded stroke (m, negative when ahead), or None outside strokes."""
        index, move = self._active(seconds)
        return None if move is None else self._lag(move, seconds, measured, target)

    def _what(self, move):
        return "Lift after the tool transfer" if move["kind"] == "guard" else "Force move"

    def gate(self, seconds, dt, measured, target):
        """Return (plan-time correction s, velocity scale). The caller adds the
        correction to its trajectory start: positive holds the stroke back,
        negative advances it. Raises ForceMoveStalled."""
        index, move = self._active(seconds)
        if move is None or dt <= 0:
            return 0., 1.
        state, stats = self.state[index], self.stats[index]
        lag = self._lag(move, seconds, measured, target)
        stats["max_lag_m"] = max(stats["max_lag_m"], lag)
        stats["max_lead_m"] = max(stats["max_lead_m"], -lag)
        if state["phase"] == "stroke" and seconds >= move["end"]:
            if not move["seat"]:
                state["phase"], stats["result"] = "done", "completed"
                return 0., 1.
            state["phase"] = "seat"
        pin = max(0., seconds - move["end"])  # hold plan time at the stroke end
        if move["press"] and state["phase"] in ("seat", "release"):
            self._press(index, move, state, stats, lag, dt, measured, target)
            return pin, 0.
        if state["phase"] == "seat":
            stats["seat_s"] += dt
            if lag <= move["seat_tolerance"]:
                state["seated"] += dt
                if state["seated"] >= move["seat_confirm"]:
                    state["phase"], state["release_from"] = "release", state["assist"]
            else:
                state["seated"] = 0.
                state["seat_wait"] += dt
                if state["seat_wait"] > move["stall_s"]:
                    stats["result"] = "not seated"
                    raise ForceMoveStalled(
                        f"{self._what(move)} did not reach the end of its stroke: tool "
                        f"{lag * 1000:.1f} mm short after {state['seat_wait']:.1f} s; powered hold requested")
            return pin, 0.
        if state["phase"] == "release":
            stats["seat_s"] += dt
            stats["max_rebound_m"] = max(stats["max_rebound_m"], lag)
            if lag > move["rebound"]:
                stats["result"] = "seat did not hold"
                raise ForceMoveStalled(
                    f"{self._what(move)}: the tool sprang back {lag * 1000:.1f} mm as the push was "
                    "released, so it is not seated (latch not actuated); powered hold requested")
            state["release"] += dt
            if state["release"] >= move["release"] + move["release_settle"]:
                state["phase"], stats["result"] = "done", "seated"
            return pin, 0.
        # Stroke: progress gate.
        k, w = self._knot(move, seconds)
        planned = float(move["progress"][k] + (move["progress"][k + 1] - move["progress"][k]) * w)
        tool = planned - lag
        if state["best"] is None or tool > state["best"] + FORCE_MOVE_STALL_PROGRESS_M:
            state["best"], state["held"] = tool, 0.
        elif lag > move["lag_slow"]:
            state["held"] += dt
            if state["held"] > move["stall_s"]:
                stats["result"] = "stalled"
                hint = " the tool may still be latched in the holder;" if move["kind"] == "guard" else ""
                raise ForceMoveStalled(
                    f"{self._what(move)} stalled {tool * 1000:.1f} mm into its stroke "
                    f"({lag * 1000:.1f} mm behind for {state['held']:.1f} s);{hint} powered hold requested")
        else:
            state["held"] = 0.
        if lag < -move["catch_up"]:
            matched = float(np.interp(tool, move["progress"], move["times"]))
            correction = min(0., max(seconds - min(matched, move["end"]), -dt * (move["catch_up_rate"] - 1)))
            stats["caught_up_m"] += -lag * dt
            return correction, 1. - correction / dt
        rate = float(np.clip((move["lag_hold"] - lag) / (move["lag_hold"] - move["lag_slow"]), 0, 1))
        stats["held_s"] += dt * (1 - rate)
        return dt * (1 - rate), rate

    def _press(self, index, move, state, stats, lag, dt, measured, target):
        """Press-to-seat phases at the stroke end (plan time is pinned by the caller)."""
        depth = -lag  # past the stroke end, deeper is positive
        stats["seat_s"] += dt
        stats["depth_m"] = depth if stats["depth_m"] is None else max(stats["depth_m"], depth)
        required = -move["seat_tolerance"]
        reference = self.references.get(move["reference_change"])
        if reference is not None:
            k, w = self._knot(move, move["end"])
            unit = move["unit"][k] + (move["unit"][k + 1] - move["unit"][k]) * w
            stats["reference_depth_m"] = float(unit @ (reference - np.asarray(target[:6], dtype=float)))
            required = stats["reference_depth_m"] - move["reference_margin"]
        stats["required_depth_m"] = required
        if state["phase"] == "release":
            spring = state["pressed_depth"] - depth
            stats["max_rebound_m"] = max(stats["max_rebound_m"], spring)
            if spring > move["rebound"]:
                stats["result"] = "seat did not hold"
                raise ForceMoveStalled(
                    f"Press to seat: the tool sprang back {spring * 1000:.1f} mm from "
                    f"{state['pressed_depth'] * 1000:+.1f} mm as the press was released, so the latch did "
                    "not release the tool; powered hold requested")
            state["release"] += dt
            if state["release"] >= move["release"] + move["release_settle"]:
                state["phase"], stats["result"] = "done", "seated"
            return
        if state["over"] > move["press_peak_max"]:
            stats["result"] = "not seated"
            raise ForceMoveStalled(
                f"Press to seat held a joint above its rated torque for {state['over']:.1f} s without the "
                f"tool seating (reached {depth * 1000:+.1f} mm, needs {required * 1000:+.1f} mm); powered hold requested")
        if depth > move["press_max_depth"]:
            stats["result"] = "no stop"
            raise ForceMoveStalled(
                f"Press to seat ran {depth * 1000:.1f} mm past the stroke end without meeting the "
                "holder stop; powered hold requested")
        state["seat_wait"] += dt
        if state["assist"] >= 1. - 1e-9 and state["down"] >= 1. - 1e-9:
            state["full"] += dt
            if state["deepest"] is None or depth > state["deepest"] + move["press_stop"]:
                state["deepest"], state["still"] = depth, 0.
            else:
                state["still"] += dt
            if (state["full"] >= move["press_hold"] and state["still"] >= move["press_confirm"]
                    and depth >= required):
                state["phase"], state["release_from"], state["pressed_depth"] = "release", 1., depth
                state["down_from"] = state["down"]
                state["release"] = 0.
                return
        # Out of time while short of the required depth. (A tool still moving
        # deeper past it is either seated next or caught by press_max_depth.)
        if state["seat_wait"] > move["stall_s"] + move["press_hold"] and depth < required:
            stats["result"] = "not seated"
            source = "the latched tool's depth at pickup" if reference is not None else "the stroke end"
            raise ForceMoveStalled(
                f"Press to seat stopped at {depth * 1000:+.1f} mm under the full "
                f"{move['force_n']:g} N; it needs {required * 1000:+.1f} mm ({source}); powered hold requested")

    def effort(self, seconds, measured, target, gravity=None, dt=0.02):
        index, move = self._active(seconds)
        if move is None or move["force_n"] <= 0:
            return None
        state = self.state[index]
        pressing = move["press"] and state["phase"] in ("seat", "release") and move["press_limit"] is not None
        # A stroke-phase drop does not cancel the final press (it has its own envelope).
        if index in self.dropped and self.dropped[index]["press"] == pressing:
            return None
        lag = self._lag(move, seconds, measured, target)
        level = state["assist"]
        k, w = self._knot(move, seconds)
        if move["press"] and state["phase"] in ("seat", "release"):
            # Full press at the stroke end, whatever the lag; then a linear fade.
            # The downward part ramps in on its own from zero (no step).
            if state["phase"] == "seat":
                level = min(1., level + dt / move["assist_rise"])
                down = state["down"] = min(1., state["down"] + dt / move["assist_rise"])
            else:
                fade = max(0., 1. - state["release"] / move["release"])
                level, down = state["release_from"] * fade, state["down_from"] * fade
            state["assist"] = level
            axial = move["torque"][-1]
            tau = axial * level + (move["press_torque"] - axial) * down
        else:
            if state["phase"] == "release":
                level = state["release_from"] * max(0., 1. - state["release"] / move["release"])
            else:
                if state["phase"] == "seat":  # keep pressing toward the seat; hold level once there
                    goal = 1. if lag > move["assist_on"] else 0. if lag < -move["assist_on"] else level
                else:
                    goal = float(np.clip((lag - move["assist_on"]) / (move["assist_full"] - move["assist_on"]), 0, 1))
                if goal > level:
                    level = min(goal, level + dt / move["assist_rise"])
                else:
                    level = max(goal, level - dt / move["assist_fall"])
            state["assist"] = level
            tau = (move["torque"][k] + (move["torque"][k + 1] - move["torque"][k]) * w) * level
        limit = move["press_limit"] if pressing else self.max_effort
        total = np.abs((np.asarray(gravity[:6]) if gravity is not None else 0.) + tau)
        if limit is not None and np.any(total > limit[:6]):
            self.dropped[index] = {"time_s": seconds, "press": pressing, "reason": "gravity + force-move effort exceeds "
                                   + ("the press peak envelope" if pressing else "rated motor torque")}
            return None
        if pressing:
            stats = self.stats[index]
            stats["peak_press_nm"] = (total.tolist() if stats["peak_press_nm"] is None
                                      else np.maximum(stats["peak_press_nm"], total).tolist())
            if state["phase"] == "seat" and np.any(total > move["rated"][:6]):
                state["over"] += dt
                stats["over_rated_s"] = state["over"]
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


def translation_target(model, start, offset, raw_delta):
    """Translate from this step's starting TCP in base axes, preserving rotation."""
    if (not isinstance(raw_delta, (list, tuple)) or len(raw_delta) != 3
            or any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in raw_delta)):
        raise ValueError("Delta XYZ needs 3 finite displacements in meters, within ±1 m")
    delta = np.asarray(raw_delta, dtype=float)
    if not np.all(np.isfinite(delta)) or np.any(np.abs(delta) > 1):
        raise ValueError("Delta XYZ needs 3 finite displacements in meters, within ±1 m")
    if np.linalg.norm(delta) < 1e-6:
        raise ValueError("Delta XYZ needs a nonzero displacement")
    pose = model.tcp_pose(start, offset)
    target = {"xyz": list(pose["xyz"]), "quaternion": list(pose["quaternion"])}
    for axis, displacement in enumerate(delta):
        target["xyz"][axis] += float(displacement)
    return target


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
# Soft free-space wrist (plan_sequence ``soft_wrist``): J4-J6 gains blend from the
# commissioned (stiff) values to the profile's free_space_wrist values over this time
# after a run of Go-to-pose moves starts, and back to stiff over the same time before
# it ends, so every other step (Cartesian, force, transfer, gripper, wait) and every
# hold starts and stays stiff.
SOFT_WRIST_RAMP_S = 0.3


# Stiff steps (a step's ``stiff`` flag on Go-to-pose, Move and Force steps): every joint
# blends from the commissioned gains to the profile's stiff_gains over this time before
# the step starts (never before plan time 0) and back over the same time after it ends,
# so the whole stroke runs fully stiff. A tool transfer between two stiff steps stays
# stiff. Holds and all other steps keep the commissioned gains.
STIFF_RAMP_S = 0.3


def stiff_weight(plan, seconds):
    """0 (commissioned gains) .. 1 (profile stiff_gains) at plan time ``seconds``."""
    stiff = plan.get("stiff")
    if not stiff:
        return 0.
    intervals, ramp = stiff["intervals"], stiff["ramp_s"]
    i = bisect_left(intervals, seconds - ramp, key=lambda interval: interval[1])
    weight = 0.
    for start, end in intervals[i:i + 2]:  # two intervals closer than 2 ramps can overlap here
        rise = (seconds - max(0., start - ramp)) / ramp
        fall = (end + ramp - seconds) / ramp
        weight = max(weight, min(1., max(0., min(rise, fall))))
    return float(weight)


def soft_wrist_weight(plan, seconds):
    """0 (stiff) .. 1 (fully soft) for J4-J6 at plan time ``seconds``."""
    soft = plan.get("soft_wrist")
    if not soft:
        return 0.
    intervals, ramp = soft["intervals"], soft["ramp_s"]
    i = bisect_left(intervals, seconds, key=lambda interval: interval[1])
    if i >= len(intervals):
        return 0.
    start, end = intervals[i]
    return float(min(1., max(0., min(seconds - start, end - seconds) / ramp)))


def blend_joint_moves(pieces, frames, segments, candidates, *, obstacles, offset, collision_pool,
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
        hits = check_samples(model, obstacles, samples, deadline, collision_pool)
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


def plan_sequence(payload, model=None, *, cartesian_budget_seconds=CARTESIAN_TIMEOUT_S, deadline=None,
                  collision_pool=None, geometry=None):
    """`geometry(obstacles, tool, tool_scene)` may return a cached RobotModel."""
    from .tool_loads import (tool_scene, identity, carried_load, tool_context, same_installed_tool,
                            validate_context, transfer_scene, at_tool_dock)
    geometry = geometry or (lambda obstacles, tool, scene: RobotModel(obstacles, tool=tool, tool_scene=scene))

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
    speed = bounded(payload.get("speed", 0.5), 0.05, MAX_SPEED, "Speed")
    ramp = bounded(payload.get("ramp", 1), 0.1, 1, "Ramp")
    blend = payload.get("blend", False)
    if not isinstance(blend, bool):
        raise ValueError("Blend must be true or false")
    soft_wrist = payload.get("soft_wrist", False)
    if not isinstance(soft_wrist, bool):
        raise ValueError("Soft wrist must be true or false")
    free_space = []  # (start, end) of Go-to-pose arm edges: the soft-wrist candidates
    stiff_spans = []  # (start, end) of arm pieces of steps marked stiff
    blend_candidates = {}  # piece index -> (model, limits, step index); see blend_joint_moves
    limits = motion_limits(speed, ramp)
    plan_limits = list(limits)
    scene = tool_scene(payload.get('tool_scene'), tool)
    if scene is None and tool == 'wingman':
        reference = next((s.get('tool_context', {}).get('tool_scene') for s in steps
                          if s.get('tool_context') and s['tool_context'].get('tool_scene')), None)
        if reference:
            scene = tool_scene({**reference, 'attachment': 'docked'}, tool)
            model = None  # Rebuild with the stationary holder present from the start.
    context = tool_context(tool, scene)
    model = model or geometry(payload.get("obstacles", []), tool, scene)
    if identity(getattr(model, 'tool_scene', None)) != identity(scene):
        raise ValueError('Plan and geometry attachment models differ')
    offset = tool_offset_vector(payload.get("tool_offset"))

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

    seat_axis = None
    guard_next = False
    last_pickup = None
    press_candidates = []

    def transfer(next_scene, index):
        nonlocal model, scene, context, clock, guard_next, last_pickup
        next_model = geometry(payload.get('obstacles', []), tool, next_scene)
        # Check both sides of the transfer, including the stationary holder.
        for checked in (model, next_model):
            hit = checked.collision(current)
            if hit:
                raise ValueError(f'Tool transfer at step {index + 1} collides: {hit}')
        began = clock
        clock += 1.0
        change = {'start': began, 'end': clock, 'q': current.tolist(),
                  'tool_scene': next_scene, 'source_path': expanded[index][1]['source_path']}
        if seat_axis is not None:
            # Arrival along the last force move's axis, checked by the controller.
            change.update(axis=seat_axis.tolist(), axis_tolerance_m=DOCK_AXIS_TOLERANCE_M,
                          axis_unit=tcp_force_torque(model, current, offset, seat_axis).tolist())
        tool_changes.append(change)
        # Guard the release after a return; a pickup's pull-out is the user's stroke.
        guard_next = next_scene['attachment'] == 'docked'
        if next_scene['attachment'] == 'attached':
            # The latched tool's measured depth here is the press reference.
            last_pickup = (len(tool_changes) - 1, current.copy())
        pieces.append({'start': began, 'end': clock, 'q0': current.tolist(), 'q1': current.tolist()})
        model, scene = next_model, next_scene
        context = tool_context(tool, scene)
        frames.append({'t': clock, 'q': current.tolist(), 'tcp': frame_tcp(current), 'step': index})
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
        transfer_after = None
        saved = step.get('tool_context')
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
        stiff = step.get("stiff", False)
        if not isinstance(stiff, bool):
            raise ValueError("Step stiffness must be true or false")
        if stiff and kind not in ("move", "delta_xyz", "force_xyz"):
            raise ValueError("Stiff gains apply to Go-to-pose, Move and Force steps only")
        if "speed" in step and type(step["speed"]) not in (int, float):
            raise ValueError("Step speed must be numeric")
        step_speed = bounded(step.get("speed", speed), 0.05, MAX_SPEED, "Step speed")
        step_limits = motion_limits(step_speed, ramp)
        is_cartesian = kind in ("cartesian", "delta_xyz", "force_xyz")
        # The first movement after a tool return is a guarded release when it
        # is a straight-line step: gated with no force (pauses do not count).
        guarded = guard_next and kind in ("cartesian", "delta_xyz")
        step_start = np.array(current, dtype=float)
        force_n = None
        if kind == "force_xyz":
            if "force_n" in step and (isinstance(step["force_n"], bool) or not isinstance(step["force_n"], (int, float))):
                raise ValueError("Force must be numeric")
            force_n = bounded(step.get("force_n", FORCE_MOVE_DEFAULT_FORCE_N), 1, FORCE_MOVE_MAX_FORCE_N, "Force")
            if "press" in step and not isinstance(step["press"], bool):
                raise ValueError("Press to seat must be true or false")
            press_force_n = None
            if "press_force_n" in step:
                if isinstance(step["press_force_n"], bool) or not isinstance(step["press_force_n"], (int, float)):
                    raise ValueError("Press force must be numeric")
                press_force_n = bounded(step["press_force_n"], 1, FORCE_MOVE_MAX_FORCE_N, "Press force")
            stroke = step.get("delta_xyz")
            if (isinstance(stroke, (list, tuple)) and len(stroke) == 3
                    and all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in stroke)
                    and np.linalg.norm(stroke) > FORCE_MOVE_MAX_STROKE_M):
                raise ValueError(f"Force moves are limited to {FORCE_MOVE_MAX_STROKE_M * 1000:g} mm strokes")
        began = clock
        cartesian_metrics = {}
        if kind == "wait":
            clock += bounded(step.get("seconds", 1), 0.05, 30, "Wait")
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
                target = (translation_target(model, current, offset, step.get("delta_xyz"))
                          if kind in ("delta_xyz", "force_xyz") else step.get("target"))
                try:
                    path, desired = cartesian_route(
                        model, current, target, offset,
                        CARTESIAN_MAX_WAYPOINTS - cartesian_waypoints, cartesian_deadline,
                    )
                except ValueError as exc:
                    raise ValueError(f"Step {index + 1} ({step.get('name', kind)}): {exc}") from exc
                goal, method = path[-1], {"delta_xyz": "Delta XYZ", "force_xyz": "Force move"}.get(kind, "Cartesian")
                cartesian_waypoints += len(path) - 1
                cartesian_metrics = {
                    "waypoints": len(path) - 1,
                    "max_position_error_m": 0.0,
                    "max_angular_error_rad": 0.0,
                }
                if kind in ("delta_xyz", "force_xyz"):
                    cartesian_metrics.update(start_pose=model.tcp_pose(current, offset), target_pose=target,
                                             delta_xyz=list(step["delta_xyz"]))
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
            if is_cartesian:
                piece, duration, path_derivative = build_cartesian_motion(
                    path, step_limits, max(minimum_duration, force_move_minimum_duration(step["delta_xyz"]))
                    if kind == "force_xyz" else minimum_duration)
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
                if stiff and piece["q0"] != piece["q1"]:
                    stiff_spans.append([piece["start"], piece["end"]])
                elif (kind == "move" and "limiting" in piece
                        and piece["q0"][6] == piece["q1"][6] and piece["q0"] != piece["q1"]):
                    # Arm-only joint edge of a Go-to-pose step (finger moves keep their stop).
                    if blend:
                        blend_candidates[len(pieces)] = (model, step_limits, index)
                    free_space.append((piece["start"], piece["end"]))
                pieces.append(piece)
                if kind == "force_xyz":
                    try:
                        press = step.get("press")  # True / False explicit; absent = automatic
                        reference = (last_pickup[0] if last_pickup is not None and np.max(np.abs(
                            np.asarray(piece["q1"][:6]) - last_pickup[1][:6])) <= PRESS_REFERENCE_JOINT_RAD else None)
                        force_moves.append(force_move_schedule(model, piece, offset, step["delta_xyz"], force_n,
                                                               press=press is True,
                                                               reference_change=reference if press else None,
                                                               press_force_n=press_force_n))
                        if press is None:
                            press_candidates.append({"index": len(force_moves) - 1, "piece": piece, "model": model,
                                                     "direction": step["delta_xyz"], "force_n": force_n,
                                                     "reference": reference, "name": step.get("name", kind),
                                                     "press_force_n": press_force_n,
                                                     "step": index})
                    except ValueError as exc:
                        raise ValueError(f"Step {index + 1} ({step.get('name', kind)}): {exc}") from exc
                    seat_axis = np.asarray(force_moves[-1]["direction"])
                elif guarded:
                    travel = (np.asarray(model.tcp_pose(piece["q1"], offset)["xyz"])
                              - np.asarray(model.tcp_pose(piece["q0"], offset)["xyz"]))
                    if np.linalg.norm(travel) > 1e-3:
                        force_moves.append(force_move_schedule(
                            model, piece, offset, travel, 0., seat=False,
                            stall_s=FORCE_MOVE_GUARD_STALL_S, kind="guard"))
                a, b = np.array(piece["q0"]), np.array(piece["q1"])
                samples = []
                for n in range(1, count + 1):
                    u = n / count
                    progress = float(septic(u))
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
                hits = check_samples(model, payload.get("obstacles", []), checks,
                                     min(stops, default=None), collision_pool)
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
        if force_n is not None:
            segment["force_n"] = force_n
            if step.get("press") is True:
                segment["press"] = True
            elif step.get("press") is None and press_candidates and press_candidates[-1]["step"] == index:
                press_candidates[-1]["segment"] = segment
        if "speed" in step:
            segment["speed"] = step_speed
            segment["limits"] = dict(zip(("velocity", "acceleration", "jerk"),
                                        [limit.tolist() for limit in step_limits]))
            plan_limits = [np.maximum(a, b) for a, b in zip(plan_limits, step_limits)]
        segments.append(segment)
        # Only a step that moves the arm uses up the guard (the transfer's own
        # zero-length move to the docked pose and pauses do not).
        if kind != "wait" and not np.allclose(current, step_start, atol=1e-9):
            guard_next = False
        if transfer_after is not None:
            transfer(transfer_after, index)
        if clock > 300:
            raise ValueError('Sequence exceeds the five-minute limit')
    blended = []
    if blend:
        blended = blend_joint_moves(pieces, frames, segments, blend_candidates,
                                    obstacles=payload.get("obstacles", []), offset=offset,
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
        "validation": "Tesseract CAD collision checks · 2 mm default margin · discrete samples",
    }
    # Automatic press to seat: a force move (press not set) whose end is where
    # the tool is next returned to its holder, with no other force move or
    # transfer in between (operator request 2026-12-03: it was missed once).
    for candidate in press_candidates:
        end = candidate["piece"]["end"]
        change = next((c for c in tool_changes if c["start"] >= end - 1e-9), None)
        if (change is None or change["tool_scene"]["attachment"] != "docked"
                or any(m is not force_moves[candidate["index"]] and m["kind"] == "force"
                       and end <= m["start"] < change["start"] for m in force_moves)
                or np.max(np.abs(np.asarray(candidate["piece"]["q1"][:6]) - np.asarray(change["q"][:6])))
                > PRESS_AUTO_JOINT_RAD):
            continue
        try:
            move = force_move_schedule(candidate["model"], candidate["piece"], offset, candidate["direction"],
                                       candidate["force_n"], press=True, reference_change=candidate["reference"],
                                       press_force_n=candidate["press_force_n"])
        except ValueError as exc:
            raise ValueError(f"Step {candidate['step'] + 1} ({candidate['name']}) presses the tool into its "
                             f"holder automatically: {exc}") from exc
        move["press_auto"] = True
        force_moves[candidate["index"]] = move
        if "segment" in candidate:
            candidate["segment"]["press"] = "auto"
    if stiff_spans:
        intervals = []
        for start, end in sorted(stiff_spans):
            # Join touching stiff pieces, and two stiff steps around a tool transfer
            # (the latch settles at the dock between them) into one stiff interval.
            if intervals and (start - intervals[-1][1] <= 1e-9 or any(
                    change["start"] >= intervals[-1][1] - 1e-9 and change["end"] <= start + 1e-9
                    and start - intervals[-1][1] <= change["end"] - change["start"] + 1e-9
                    for change in tool_changes)):
                intervals[-1][1] = max(intervals[-1][1], end)
            else:
                intervals.append([start, end])
        plan["stiff"] = {
            "intervals": intervals, "ramp_s": STIFF_RAMP_S,
            "note": "All joints use the hardware profile's stiff_gains inside these intervals (steps marked "
                    f"stiff), blended over {STIFF_RAMP_S:g} s before and after; holds and other steps keep "
                    "the commissioned gains."}
    if soft_wrist:
        intervals = []
        for start, end in free_space:
            if intervals and abs(intervals[-1][1] - start) <= 1e-9:
                intervals[-1][1] = end
            else:
                intervals.append([start, end])
        plan["soft_wrist"] = {
            "intervals": intervals, "ramp_s": SOFT_WRIST_RAMP_S,
            "note": "J4-J6 use the hardware profile's free_space_wrist gains inside these Go-to-pose runs, "
                    f"blended over {SOFT_WRIST_RAMP_S:g} s at each end; every other step and every hold is stiff."}
    if blend:
        plan["blending"] = {
            "passes_through": len(blended), "times": blended,
            "note": "Consecutive Go-to-pose moves pass through their shared pose without stopping where every "
                    "moving joint keeps its direction. Durations, limits and stops at dwells, tool transfers, "
                    "gripper, Cartesian and force steps are unchanged; blended curves are collision-checked."}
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
    if scene:
        plan.update(tool_scene=scene, tool_identity=identity(scene), simulation_only=True,
                    joint_limits=active_limits())
        plan['load_analysis'] = {'ready': False, 'reason': 'Attached mass, COM and inertia are unknown.'}
        if scene['attachment'] == 'docked' or carried_load(scene):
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
                    plan['load_analysis'] = {'ready': True, 'report': report,
                        'reason': ('Sampled effort is within the declared envelope; this is not physical qualification.' if scene.get('effort_envelope') else
                                   'Estimated rigid-body effort; no qualified dynamic effort envelope is available. Live playback requires a ready gravity profile.')}
                except (OSError, subprocess.TimeoutExpired, ValueError) as exc:
                    raise ValueError('Tool dynamics analysis failed: ' + str(exc)) from exc
            else:
                plan['load_analysis']['reason'] = 'Install the isolated physics environment to evaluate this load.'
    check_deadline('final validation')
    return plan
