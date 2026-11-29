"""Joint-space and Cartesian planning with collision checks and jerk-bounded timing."""

import time
import uuid
from bisect import bisect_left
import numpy as np
from scipy.spatial.transform import Rotation
from .model import (
    LOWER, UPPER, RobotModel, bounded, cartesian_target, tool_offset_vector, vector, tool_name, tool_pose,
)
from .motion import MAX_SPEED, PEAKS, motion_limits, septic, derivatives, edge_timing, motion_time_scale
from .cartesian_motion import build_cartesian_motion, sample_cartesian_piece

RESOLUTION = np.array([0.025] * 6 + [0.0005])
CARTESIAN_POSITION_TOLERANCE_M = 0.001
CARTESIAN_ANGULAR_TOLERANCE_RAD = 0.01
CARTESIAN_MAX_WAYPOINTS = 200
CARTESIAN_VALIDATION_SPACING_M = 0.00025
# Share bounded active computation time across Cartesian steps. Collision
# queries are optimized in RobotModel; every timed sample is still checked.
CARTESIAN_TIMEOUT_S = 45


def edge_valid(model, a, b):
    n = max(1, int(np.ceil(np.max(np.abs(b - a) / RESOLUTION))))
    return all(
        model.collision(a + (b - a) * u) is None for u in np.linspace(0, 1, n + 1)
    )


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


def linear_xy_target(model, start, offset, raw_delta):
    """Translate in robot-base XY, holding this step's starting Z and rotation."""
    if (not isinstance(raw_delta, (list, tuple)) or len(raw_delta) != 2
            or any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in raw_delta)):
        raise ValueError("Linear XY needs two finite displacements in meters, within ±1 m")
    delta = np.asarray(raw_delta, dtype=float)
    if not np.all(np.isfinite(delta)) or np.any(np.abs(delta) > 1):
        raise ValueError("Linear XY needs two finite displacements in meters, within ±1 m")
    if np.linalg.norm(delta) < 1e-6:
        raise ValueError("Linear XY needs a nonzero X or Y displacement")
    pose = model.tcp_pose(start, offset)
    target = {"xyz": list(pose["xyz"]), "quaternion": list(pose["quaternion"])}
    target["xyz"][0] += float(delta[0])
    target["xyz"][1] += float(delta[1])
    return target


def plan_sequence(payload, model=None, *, cartesian_budget_seconds=CARTESIAN_TIMEOUT_S):
    tool = tool_name(payload.get("tool", getattr(model, "tool", "gripper")))
    if model is not None and getattr(model, "tool", "gripper") != tool:
        raise ValueError("Plan and collision model must use the same tool")
    start = tool_pose(payload.get("start"), tool)
    steps = payload.get("steps", [])
    if not isinstance(steps, list) or not 1 <= len(steps) <= 60:
        raise ValueError("A sequence needs 1–60 steps")
    speed = bounded(payload.get("speed", 0.5), 0.05, MAX_SPEED, "Speed")
    ramp = bounded(payload.get("ramp", 1), 0.1, 1, "Ramp")
    limits = motion_limits(speed, ramp)
    plan_limits = list(limits)
    model = model or RobotModel(payload.get("obstacles", []), tool=tool)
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
    cartesian_waypoints = 0
    cartesian_remaining = None
    for index, step in enumerate(steps):
        if not isinstance(step, dict):
            raise ValueError("Invalid sequence step")
        kind = step.get("kind", "move")
        if kind == "gripper" and tool != "gripper":
            raise ValueError(f"Step {index + 1} requires the removed gripper; remove the action or switch tools")
        if kind not in ("move", "wait", "gripper", "cartesian", "linear_xy"):
            raise ValueError("Unknown step type")
        if "speed" in step and kind in ("wait", "gripper"):
            raise ValueError("Step speed applies to arm movements only")
        if "speed" in step and type(step["speed"]) not in (int, float):
            raise ValueError("Step speed must be numeric")
        step_speed = bounded(step.get("speed", speed), 0.05, MAX_SPEED, "Step speed")
        step_limits = motion_limits(step_speed, ramp)
        is_cartesian = kind in ("cartesian", "linear_xy")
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
                    cartesian_budget = bounded(cartesian_budget_seconds, 1, 60, "Cartesian time budget")
                    cartesian_remaining = cartesian_budget
                cartesian_started = time.monotonic()
                cartesian_deadline = cartesian_started + cartesian_remaining
                target = (linear_xy_target(model, current, offset, step.get("delta_xy"))
                          if kind == "linear_xy" else step.get("target"))
                try:
                    path, desired = cartesian_route(
                        model, current, target, offset,
                        CARTESIAN_MAX_WAYPOINTS - cartesian_waypoints, cartesian_deadline,
                    )
                except ValueError as exc:
                    raise ValueError(f"Step {index + 1} ({step.get('name', kind)}): {exc}") from exc
                goal, method = path[-1], "Linear XY" if kind == "linear_xy" else "Cartesian"
                cartesian_waypoints += len(path) - 1
                cartesian_metrics = {
                    "waypoints": len(path) - 1,
                    "max_position_error_m": 0.0,
                    "max_angular_error_rad": 0.0,
                }
                if kind == "linear_xy":
                    cartesian_metrics.update(
                        start_pose=model.tcp_pose(current, offset), target_pose=target,
                        delta_xy=list(step["delta_xy"]),
                    )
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
                piece, duration, path_derivative = build_cartesian_motion(path, step_limits, minimum_duration)
                start_xyz, start_rotation = desired(0)
                end_xyz, end_rotation = desired(1)
                # Bound progress between timed samples as well as joint travel.
                # All new curves are checked at >=50 Hz and <=0.25 mm of
                # requested Cartesian progress; no old edge checks are reused.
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
                pieces.append(piece)
                a, b = np.array(piece["q0"]), np.array(piece["q1"])
                for n in range(1, count + 1):
                    u = n / count
                    progress = float(septic(u))
                    q = (sample_cartesian_piece(piece, u)[0] if is_cartesian
                         else a + (b - a) * progress)
                    # Validate timed samples too, not just RRT path edges.
                    hit = model.collision(q)
                    if hit:
                        raise ValueError(f"Trajectory collision: {hit}")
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
        }
        if cartesian_metrics:
            segment["cartesian"] = cartesian_metrics
        if "speed" in step:
            segment["speed"] = step_speed
            segment["limits"] = dict(zip(("velocity", "acceleration", "jerk"),
                                        [limit.tolist() for limit in step_limits]))
            plan_limits = [np.maximum(a, b) for a, b in zip(plan_limits, step_limits)]
        segments.append(segment)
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
    if cartesian_waypoints:
        plan["cartesian"] = {
            "position_tolerance_m": CARTESIAN_POSITION_TOLERANCE_M,
            "angular_tolerance_rad": CARTESIAN_ANGULAR_TOLERANCE_RAD,
        }
    return plan
