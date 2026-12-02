"""Joint-space and Cartesian planning with collision checks and jerk-bounded timing."""

import time
import uuid
from bisect import bisect_left
import numpy as np
from scipy.spatial.transform import Rotation
from .model import (
    LOWER, UPPER, RobotModel, bounded, cartesian_target, tool_offset_vector, vector, tool_name, tool_pose, active_limits,
)
from .motion import MAX_SPEED, PEAKS, motion_limits, septic, derivatives, edge_timing, motion_time_scale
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

    def transfer(next_scene, index):
        nonlocal model, scene, context, clock
        next_model = geometry(payload.get('obstacles', []), tool, next_scene)
        # Check both sides of the transfer, including the stationary holder.
        for checked in (model, next_model):
            hit = checked.collision(current)
            if hit:
                raise ValueError(f'Tool transfer at step {index + 1} collides: {hit}')
        began = clock
        clock += 1.0
        tool_changes.append({'start': began, 'end': clock, 'q': current.tolist(),
                             'tool_scene': next_scene, 'source_path': expanded[index][1]['source_path']})
        pieces.append({'start': began, 'end': clock, 'q0': current.tolist(), 'q1': current.tolist()})
        model, scene = next_model, next_scene
        context = tool_context(tool, scene)
        frames.append({'t': clock, 'q': current.tolist(), 'tcp': frame_tcp(current), 'step': index})
        segments.append({'name': 'Pick up tool' if scene['attachment'] == 'attached' else 'Return tool',
                         'start': began, 'end': clock, 'method': 'Tool transfer', **expanded[index][1]})
    cartesian_waypoints = 0
    cartesian_remaining = None
    for index, step in enumerate(steps):
        stage = f"step {index + 1} ({step.get('name', step.get('kind', 'move'))})"
        check_deadline(stage)
        if not isinstance(step, dict):
            raise ValueError("Invalid sequence step")
        kind = step.get("kind", "move")
        transfer_after = None
        saved = step.get('tool_context')
        if saved is None and scene is not None and kind in ('move', 'cartesian', 'delta_xyz'):
            raise ValueError(f"Pose {step.get('name', '')!r} has no saved tool. Select its tool on the sequence step.")
        if saved is not None and not same_installed_tool(validate_context(saved), context):
            if kind != 'move':
                raise ValueError('Change tools using a saved joint pose at the dock')
            next_scene = transfer_scene(context, saved)
            if at_tool_dock(current, next_scene):
                transfer(next_scene, index)
            elif at_tool_dock(tool_pose(step.get('q'), tool), next_scene):
                transfer_after = next_scene
            else:
                raise ValueError(f"Pose {step.get('name', '')!r}: tool changes require a move to or from the saved docking pose")
        if kind == "gripper" and tool != "gripper":
            raise ValueError(f"Step {index + 1} requires the removed gripper; remove the action or switch tools")
        if kind not in ("move", "wait", "gripper", "cartesian", "delta_xyz"):
            raise ValueError("Unknown step type")
        if "speed" in step and kind in ("wait", "gripper"):
            raise ValueError("Step speed applies to arm movements only")
        if "speed" in step and type(step["speed"]) not in (int, float):
            raise ValueError("Step speed must be numeric")
        step_speed = bounded(step.get("speed", speed), 0.05, MAX_SPEED, "Step speed")
        step_limits = motion_limits(step_speed, ramp)
        is_cartesian = kind in ("cartesian", "delta_xyz")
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
                          if kind == "delta_xyz" else step.get("target"))
                try:
                    path, desired = cartesian_route(
                        model, current, target, offset,
                        CARTESIAN_MAX_WAYPOINTS - cartesian_waypoints, cartesian_deadline,
                    )
                except ValueError as exc:
                    raise ValueError(f"Step {index + 1} ({step.get('name', kind)}): {exc}") from exc
                goal, method = path[-1], "Delta XYZ" if kind == "delta_xyz" else "Cartesian"
                cartesian_waypoints += len(path) - 1
                cartesian_metrics = {
                    "waypoints": len(path) - 1,
                    "max_position_error_m": 0.0,
                    "max_angular_error_rad": 0.0,
                }
                if kind == "delta_xyz":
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
                piece, duration, path_derivative = build_cartesian_motion(path, step_limits, minimum_duration)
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
                pieces.append(piece)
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
        if "speed" in step:
            segment["speed"] = step_speed
            segment["limits"] = dict(zip(("velocity", "acceleration", "jerk"),
                                        [limit.tolist() for limit in step_limits]))
            plan_limits = [np.maximum(a, b) for a, b in zip(plan_limits, step_limits)]
        segments.append(segment)
        if transfer_after is not None:
            transfer(transfer_after, index)
        if clock > 300:
            raise ValueError('Sequence exceeds the five-minute limit')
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
