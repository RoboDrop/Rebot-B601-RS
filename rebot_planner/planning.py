"""Joint-space RRT with Tesseract collision checks and jerk-bounded timing."""

import time
import uuid
from bisect import bisect_left
import numpy as np
from .model import RobotModel, vector, bounded, LOWER, UPPER
from .motion import MAX_SPEED, PEAKS, motion_limits, septic, derivatives, edge_timing

RESOLUTION = np.array([0.025] * 6 + [0.0005])


def edge_valid(model, a, b):
    n = max(1, int(np.ceil(np.max(np.abs(b - a) / RESOLUTION))))
    return all(
        model.collision(a + (b - a) * u) is None for u in np.linspace(0, 1, n + 1)
    )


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

    Each piece is one straight joint-space edge, including constant dwells.
    Evaluating its polynomial directly avoids the velocity steps introduced by
    linear interpolation between preview frames. Lookup is logarithmic and
    never rebuilds a full trajectory-sized time array in the control loop.
    """
    pieces = plan.get("pieces")
    if plan.get("interpolation") in ("quintic", "septic") and pieces:
        i = min(
            len(pieces) - 1, bisect_left(pieces, seconds, key=lambda p: p["end"])
        )
        piece = pieces[i]
        duration = piece["end"] - piece["start"]
        u = float(np.clip((seconds - piece["start"]) / duration, 0, 1))
        a, b = np.array(piece["q0"]), np.array(piece["q1"])
        delta = b - a
        if plan["interpolation"] == "septic":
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


def plan_sequence(payload, model=None):
    start = vector(payload.get("start"))
    steps = payload.get("steps", [])
    if not isinstance(steps, list) or not 1 <= len(steps) <= 60:
        raise ValueError("A sequence needs 1–60 steps")
    speed = bounded(payload.get("speed", 0.5), 0.05, MAX_SPEED, "Speed")
    ramp = bounded(payload.get("ramp", 1), 0.1, 1, "Ramp")
    limits = motion_limits(speed, ramp)
    model = model or RobotModel(payload.get("obstacles", []))
    hit = model.collision(start)
    if hit:
        raise ValueError(f"Start collides: {hit}")
    frames = [{"t": 0.0, "q": start.tolist(), "tcp": model.tcp(start), "step": 0}]
    segments = []
    pieces = []
    current = start
    clock = 0.0
    for index, step in enumerate(steps):
        if not isinstance(step, dict):
            raise ValueError("Invalid sequence step")
        kind = step.get("kind", "move")
        if kind not in ("move", "wait", "gripper"):
            raise ValueError("Unknown step type")
        began = clock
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
                    "tcp": model.tcp(current),
                    "step": index,
                }
            )
            method = "Dwell"
        else:
            goal = vector(step.get("q")) if kind == "move" else current.copy()
            if kind == "gripper":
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
            for a, b in zip(path, path[1:]):
                delta = np.abs(b - a)
                duration, limiting, peaks = edge_timing(delta, limits)
                if clock + duration > 300:
                    raise ValueError(
                        "Sequence exceeds the five-minute limit; split it into smaller sequences"
                    )
                count = max(
                    int(np.ceil(duration * 50)),
                    int(np.ceil(np.max(delta / RESOLUTION) * PEAKS[0])),
                )
                pieces.append({
                    "start": clock, "end": clock + duration,
                    "q0": a.tolist(), "q1": b.tolist(),
                    "limiting": limiting,
                    "peaks": dict(zip(("velocity", "acceleration", "jerk"),
                                      [p.tolist() for p in peaks])),
                })
                for n in range(1, count + 1):
                    u = n / count
                    q = a + (b - a) * float(septic(u))
                    # Validate timed samples too, not just RRT path edges.
                    hit = model.collision(q)
                    if hit:
                        raise ValueError(f"Trajectory collision: {hit}")
                    frames.append(
                        {
                            "t": clock + duration * u,
                            "q": q.tolist(),
                            "tcp": model.tcp(q),
                            "step": index,
                        }
                    )
                clock += duration
            current = goal
        if clock > 300:
            raise ValueError("Sequence exceeds the five-minute limit")
        segments.append(
            {
                "name": str(step.get("name", f"Step {index + 1}"))[:80],
                "start": began,
                "end": clock,
                "method": method,
            }
        )
    return {
        "id": uuid.uuid4().hex,
        "frames": frames,
        "interpolation": "septic",
        "pieces": pieces,
        "duration": clock,
        "segments": segments,
        "speed": speed,
        "ramp": ramp,
        "limits": dict(zip(("velocity", "acceleration", "jerk"),
                           [limit.tolist() for limit in limits])),
        "peaks": {name: np.max([p.get("peaks", {}).get(name, [0] * 7)
                                for p in pieces], axis=0).tolist()
                  for name in ("velocity", "acceleration", "jerk")},
        "start": start.tolist(),
        "obstacles": payload.get("obstacles", []),
        "validation": "Tesseract CAD collision checks · 2 mm default margin · discrete samples",
    }
