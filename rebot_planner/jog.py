"""Joint-limit-only velocity jogging with matched derivatives and bounded stopping.

All kinematics and joint extrema checks run in PlanningWorker's child.
The CAN thread only evaluates already approved polynomials.
"""
import math
import uuid
import numpy as np
from .model import LOWER, UPPER, base_displacement, tool_pose
from .motion import motion_limits, edge_timing, PEAKS

BASE_XYZ = ('x', 'y', 'z')
TOOL_XYZ = ('tool_x', 'tool_y', 'tool_z')
JOG_AXES = BASE_XYZ + TOOL_XYZ + ('j1', 'j2', 'j3', 'j4', 'j5', 'j6', 'gripper')
CARTESIAN_RATE = .100  # m/s at full deflection, 100%
JOINT_RATE = math.radians(45)
FINGER_RATE = .010
# Stay inside the existing Motion Studio speed/ramp envelope. These are jog
# caps, not changes to recorded travel, calibration or manufacturer ratings.
_envelope = motion_limits(20, 1)
JOG_LIMITS = tuple(np.minimum(bound, cap) for bound, cap in zip(_envelope, (
    np.array([JOINT_RATE] * 6 + [FINGER_RATE]),
    np.array([1.5] * 6 + [.04]), np.array([16.] * 6 + [.4]))))
PREFIX_SECONDS = .08
TRANSITION_SECONDS = (.02, .03, .04, .05, .07, .1, .14, .18, .25, .35, .5, .7, 1., 1.2, 1.4, 1.7, 2., 2.4, 2.8)


class JogTransitionUnavailable(ValueError):
    """Keep the approved curve until the requested blend fits its limits."""


class JogDirectionBlocked(ValueError):
    """This requested direction has no permitted path from the current pose."""


class LiveMoveRejected(ValueError):
    """A live goto/nudge/back-off cannot be planned; the arm keeps its hold."""


def jog_command(direction, speed, tool):
    if (not isinstance(direction, dict) or set(direction) - set(JOG_AXES)
            or any(type(v) not in (int, float) or not math.isfinite(v) or abs(v) > 1
                   for v in direction.values())):
        raise ValueError('Invalid jog direction')
    if type(speed) not in (int, float) or not math.isfinite(speed) or not .01 <= speed <= 1:
        raise ValueError('Jog speed must be 1–100%')
    # Axis names encode the frame so all stream values remain signed analog
    # inputs. Neutral is still {}, including after releasing a tool-axis jog.
    local = direction.keys() & TOOL_XYZ
    if local and direction.keys() & BASE_XYZ:
        raise ValueError('Jog in either tool axes or base axes')
    xyz = np.array([direction.get(k, 0) for k in (TOOL_XYZ if local else BASE_XYZ)], dtype=float)
    joints = np.array([direction.get(f'j{i}', 0) for i in range(1, 7)] + [direction.get('gripper', 0)], dtype=float)
    if xyz.any() and joints.any():
        raise ValueError('Jog translation or joints separately')
    if joints[6] and (tool != 'gripper' or joints[:6].any()):
        raise ValueError('Finger travel requires the gripper and a separate jog')
    return xyz / max(1., np.linalg.norm(xyz)), joints / max(1., np.linalg.norm(joints))


def desired_velocity(model, q, direction, speed, tool):
    xyz, joints = jog_command(direction, speed, tool)
    if not xyz.any():
        return joints * np.array([JOINT_RATE] * 6 + [FINGER_RATE]) * speed
    from scipy.spatial.transform import Rotation
    pose = model.tcp_pose(q)
    origin = np.asarray(pose['xyz'])
    rotation = Rotation.from_quat(pose['quaternion'])
    xyz = base_displacement(xyz, rotation, 'tool' if direction.keys() & TOOL_XYZ else 'base')
    jacobian = np.zeros((6, 6))
    for i in range(6):
        offset = np.array(q); offset[i] += 1e-5
        shifted = model.tcp_pose(offset)
        jacobian[:3, i] = (np.asarray(shifted['xyz']) - origin) / 1e-5
        jacobian[3:, i] = (Rotation.from_quat(shifted['quaternion']) * rotation.inv()).as_rotvec() / 1e-5
    requested = np.r_[xyz * CARTESIAN_RATE * speed, np.zeros(3)]
    velocity = np.linalg.lstsq(jacobian, requested, rcond=.002)[0]
    if np.linalg.norm(jacobian @ velocity - requested) > max(1e-5, np.linalg.norm(requested) * .05):
        raise JogDirectionBlocked('The tool cannot move in that XYZ direction from this pose. Try a joint control to reposition it.')
    # Preserve Cartesian direction/orientation when a joint speed cap is reached.
    velocity /= max(1., np.max(np.abs(velocity) / JOG_LIMITS[0][:6]))
    return np.r_[velocity, 0.]


def sample_piece(piece, seconds):
    duration = piece['duration']
    u = float(np.clip(seconds / duration, 0, 1))
    coefficients = np.asarray(piece['coefficients'])
    q, v, a, j = (np.zeros(7) for _ in range(4))
    for c in coefficients[::-1]:
        j = j * u + 3 * a
        a = a * u + 2 * v
        v = v * u + q
        q = q * u + c
    return q, v / duration, a / duration**2, j / duration**3


def sample_jog(plan, seconds):
    if seconds >= plan['duration']:
        return np.array(plan['end']), np.zeros(7), np.zeros(7), np.zeros(7)
    for piece in plan['pieces']:
        if seconds < piece['start'] + piece['span']:
            return sample_piece(piece, max(0., seconds - piece['start']))
    raise ValueError('Jog trajectory has a time gap')


def velocity_curve(state, goal_velocity, duration):
    q, v, a, j = np.asarray(state)
    # Quintic velocity interpolation with continuous acceleration and jerk.
    # Integrating it gives a sextic position curve, including its exact q0.
    c = np.zeros((6, 7))
    c[0], c[1], c[2] = v, a * duration, j * duration**2 / 2
    rhs = np.array([goal_velocity - c[:3].sum(axis=0), -c[1] - 2*c[2], -2*c[2]])
    c[3:] = np.linalg.solve(np.array([[1.,1.,1.],[3.,4.,5.],[6.,12.,20.]]), rhs)
    position = np.vstack((q, c * duration / np.arange(1, 7)[:, None]))
    return {'start': 0., 'span': duration, 'duration': duration, 'coefficients': position.tolist()}


def extrema(piece, order, span=None):
    duration = piece['duration']
    coefficients = np.polynomial.polynomial.polyder(np.asarray(piece['coefficients']), order, axis=0) / duration**order
    values = []
    end = (piece['span'] if span is None else span) / duration
    for axis in range(7):
        original = coefficients[:, axis]
        negligible = np.abs(original) < 1e-12
        error = np.abs(original[negligible]).sum()
        terms = np.where(negligible, 0., original)
        if not np.any(terms[1:]):
            values.append((terms[0] - error, terms[0] + error))
            continue
        # Vanishing coefficients otherwise produce ill-conditioned companion
        # matrices during long cruises. Retain a conservative error bound over
        # u in [0,1]; the commanded curve itself is unchanged.
        polynomial = np.polynomial.Polynomial(terms)
        roots = polynomial.deriv().roots()
        points = [0., end, *[r.real for r in roots if abs(r.imag) < 1e-8 and 0 < r.real < end]]
        value = polynomial(points)
        values.append((min(value) - error, max(value) + error))
    return np.asarray(values).T


def bounded_curves(state, velocity):
    # Retiming never changes a nonzero initial derivative. Validate the entire
    # polynomial, not just a sampled approximation of its peaks.
    for duration in TRANSITION_SECONDS:
        piece = velocity_curve(state, velocity, duration)
        if all(np.all(np.abs(extrema(piece, order)) <= limit + 1e-8)
               for order, limit in enumerate(JOG_LIMITS, 1)):
            yield piece


def bounded_curve(state, velocity):
    for piece in bounded_curves(state, velocity):
        return piece
    raise ValueError('No bounded velocity transition; following the joint-limit-bounded braking path')


def plan_jog(payload, model):
    if 'live' in payload:
        return plan_live(payload, model)
    tool = payload['tool']
    state = np.asarray(payload['state'], dtype=float)
    if state.shape != (4, 7) or not np.isfinite(state).all():
        raise ValueError('Jog needs finite position, velocity, acceleration and jerk')
    state[0] = tool_pose(state[0], tool)
    if tool == 'wingman' and np.any(state[1:, 6]):
        raise ValueError('Wingman has no J7 motion')
    if 'replay' in payload:
        return plan_replay(payload, state)
    velocity = desired_velocity(model, state[0], payload['direction'], payload['jog_speed'], tool)
    pieces = None
    for steering in bounded_curves(state, velocity):
        candidate = [steering]
        if not np.any(velocity):
            pieces = candidate
            break
        # Execute only a short prefix. Every continuation already carries a
        # complete stop from that prefix's endpoint, bounded with it.
        steering['span'] = min(PREFIX_SECONDS, steering['duration'])
        at = sample_piece(steering, steering['span'])
        if steering['span'] < PREFIX_SECONDS:
            cruise = velocity_curve(at, velocity, PREFIX_SECONDS - steering['span'])
            cruise['start'] = steering['span']
            candidate.append(cruise)
            at = sample_piece(cruise, cruise['span'])
        try:
            braking = bounded_curve(at, np.zeros(7))
        except ValueError:
            # An aggressive acceleration can consume the margin needed to
            # reverse acceleration while staying below the speed cap. Try a
            # gentler transition, with the SAME limits and boundary state.
            continue
        braking['start'] = PREFIX_SECONDS
        candidate.append(braking)
        pieces = candidate
        break
    if pieces is None:
        raise JogTransitionUnavailable('No bounded velocity transition; following the joint-limit-bounded braking path')
    return finish_jog(pieces, tool, velocity)


def finish_jog(pieces, tool, velocity):
    duration = sum(p['span'] for p in pieces)
    for piece in pieces:
        low, high = extrema(piece, 0)
        outside = np.flatnonzero((low < LOWER - 1e-9) | (high > UPPER + 1e-9))
        if len(outside):
            axis = outside[0]
            side = 'lower' if low[axis] < LOWER[axis] - 1e-9 else 'upper'
            raise JogDirectionBlocked(f'J{axis + 1} would cross its {side} joint limit while stopping. Try the opposite direction or another joint control.')
    return {'pieces': pieces, 'duration': duration, 'end': sample_piece(pieces[-1], pieces[-1]['span'])[0].tolist(),
            'velocity': velocity.tolist(), 'jog': True, 'tool': tool}


def plan_replay(payload, state):
    """Retrace retained polynomial spans exactly, with a bounded stop in reserve."""
    pieces, elapsed = [], 0.
    for segment in payload['replay']:
        source = segment['piece']
        span, rate, offset = segment['span'], segment['rate'], segment['offset']
        if not 0 < span <= PREFIX_SECONDS + 1e-6 or not 0 < abs(rate) <= 1:
            raise ValueError('Invalid retained replay span')
        c = np.asarray(source['coefficients'])
        u0, du = offset / source['duration'], span * rate / source['duration']
        transformed = np.zeros_like(c)
        for degree in range(len(c)):
            for power in range(degree+1):
                transformed[power] += c[degree] * math.comb(degree, power) * u0**(degree-power) * du**power
        piece = {'start': elapsed, 'span': span, 'duration': span, 'coefficients': transformed.tolist()}
        if not np.allclose(sample_piece(piece, 0), state, rtol=0, atol=2e-7):
            raise JogTransitionUnavailable('Retrace boundary has changed; stopping at the current position')
        for order, cap in enumerate(JOG_LIMITS, 1):
            if np.any(np.abs(extrema(piece, order)) > cap + 1e-6):
                raise ValueError('Retained motion exceeds jog rates')
        pieces.append(piece)
        elapsed += span
        state = sample_piece(piece, span)
    if not pieces:
        raise ValueError('No retained movement to retrace')
    if not payload['replay_complete']:
        try:
            brake = bounded_curve(state, np.zeros(7))
        except ValueError as exc:
            raise JogTransitionUnavailable(str(exc)) from exc
        brake['start'] = elapsed
        pieces.append(brake)
    elif np.max(np.abs(state[1:])) > 2e-7:
        raise ValueError('Retained movement must finish at rest')
    return finish_jog(pieces, payload['tool'], np.zeros(7))


def prepare_jog(start, tool, obstacles):
    """Retained motor-enable request; jogging deliberately does not query geometry."""
    q = tool_pose(start, tool).tolist()
    return {'id': uuid.uuid4().hex, 'tool': tool, 'start': q, 'jog': True,
            'collision_checking': False, 'obstacles': obstacles, 'duration': .05,
            'speed': 1., 'ramp': 1., 'interpolation': 'septic',
            'pieces': [{'start': 0., 'end': .05, 'q0': q, 'q1': q}],
            'frames': [{'t': 0., 'q': q}, {'t': .05, 'q': q}],
            'segments': [{'name': 'Direct controller jog', 'start': 0., 'end': .05, 'method': 'Hold'}],
            'limits': dict(zip(('velocity', 'acceleration', 'jerk'), [x.tolist() for x in JOG_LIMITS])),
            'validation': 'Recorded joint limits only; collision checking disabled for controller jogging'}


# Live sessions (operator decision 2026-12-03): goto/nudge/back-off moves are
# planned at rest in the PlanningWorker child WITHOUT collision checks. Joint
# limits, jog rates and the stream's chunked execution still apply.
LIVE_MIN_SECONDS = .25
LIVE_TCP_RATE = .1          # m/s at speed 1 (line and nudge moves)
LIVE_IK_STEP_M = .002
LIVE_IK_STEP_RAD = .02
LIVE_JUMP_RAD = .1          # largest joint change between consecutive IK points
LIVE_END_RAD = .02          # line IK end must reach the requested configuration
LIVE_DEVIATION_M = .0005    # straight-line FK deviation
LIVE_ANGLE_RAD = .01        # orientation deviation from the slerp
LIVE_GRID_SECONDS = .04
NUDGE_LIMIT_M = .02
MOVE_LIMIT_M = 1.     # per axis, as Sequence moves (document.js)
BACKOFF_SPEED = .1          # nominal label in move metadata; timing uses the two lines below
BACKOFF_TCP_RATE = .02      # m/s of tool travel (see BACKOFF_BODY_M)
BACKOFF_LIMITS = tuple(.5 * limit for limit in JOG_LIMITS)  # joint velocity/acceleration/jerk caps
BACKOFF_BODY_M = .05        # rotation counts as the travel of a tool point 50 mm from the TCP
BACKOFF_REACH_M = .04       # refuse a back-off target this far (tool travel) from the hold
BACKOFF_MIN_M = 1e-5        # less executed travel behind the hold than this: nothing to back off along
_RETIME = (1., 1.1, 1.25, 1.5, 2., 3.)
_HERMITE = np.linalg.inv(np.array([[1., 1, 1, 1], [4, 5, 6, 7], [12, 20, 30, 42], [24, 60, 120, 210]]))


def live_limits(speed):
    """JOG_LIMITS scaled linearly by speed s: velocity, acceleration and jerk each times s.

    Linear (not s, s^2, s^3 time scaling) keeps slow moves from crawling through very long
    ramps; every value stays at or below JOG_LIMITS. LIVE_MIN_SECONDS still applies."""
    return tuple(limit * speed for limit in JOG_LIMITS)


def septic_piece(q0, q1, duration, start=0.):
    q0, delta = np.asarray(q0, dtype=float), np.asarray(q1, dtype=float) - np.asarray(q0, dtype=float)
    coefficients = np.zeros((8, 7))
    coefficients[0] = q0
    coefficients[4:] = np.outer([35., -84., 70., -20.], delta)
    return {'start': start, 'span': duration, 'duration': duration, 'coefficients': coefficients.tolist()}


def hermite_piece(start, span, a, b):
    """Degree-7 piece matching q, v, a, j at both ends (C3 joins)."""
    c = np.zeros((8, 7))
    c[0], c[1], c[2], c[3] = a[0], a[1] * span, a[2] * span**2 / 2, a[3] * span**3 / 6
    rhs = np.array([b[0] - c[:4].sum(axis=0),
                    b[1] * span - (c[1] + 2 * c[2] + 3 * c[3]),
                    b[2] * span**2 - (2 * c[2] + 6 * c[3]),
                    b[3] * span**3 - 6 * c[3]])
    c[4:] = _HERMITE @ rhs
    return {'start': start, 'span': span, 'duration': span, 'coefficients': c.tolist()}


def _within_limits(pieces, limits):
    return all(np.all(np.abs(extrema(piece, order)) <= limit * (1 + 1e-9) + 1e-12)
               for piece in pieces for order, limit in enumerate(limits, 1))


def _joint_range(pieces):
    for piece in pieces:
        low, high = extrema(piece, 0)
        outside = np.flatnonzero((low < LOWER - 1e-9) | (high > UPPER + 1e-9))
        if len(outside):
            axis = outside[0]
            side = 'lower' if low[axis] < LOWER[axis] - 1e-9 else 'upper'
            raise LiveMoveRejected(f'J{axis + 1} would cross its {side} joint limit on this move.')


def _pose(model, q):
    from scipy.spatial.transform import Rotation
    pose = model.tcp_pose(q)
    return np.asarray(pose['xyz'], dtype=float), Rotation.from_quat(pose['quaternion'])


def live_move(pieces, speed, q0, q1, planner):
    """Shape a planned move like a retained history move for the replay chunker."""
    starts = np.r_[0., np.cumsum([p['span'] for p in pieces])].tolist()
    segments = [{'start': start, 'span': p['span'], 'offset': 0., 'piece': p} for start, p in zip(starts, pieces)]
    return {'segments': segments, 'starts': starts[:-1], 'duration': starts[-1], 'speed': speed,
            'start': np.asarray(q0, dtype=float).tolist(), 'end': np.asarray(q1, dtype=float).tolist(),
            'live': planner}


def _joint_move(q0, q1, limits, minimum=LIVE_MIN_SECONDS):
    duration = edge_timing(np.asarray(q1) - np.asarray(q0), limits, minimum)[0] * (1 + 1e-9)
    piece = septic_piece(q0, q1, duration)
    if not _within_limits([piece], limits):
        raise LiveMoveRejected('Joint move exceeds its rate limits')
    _joint_range([piece])
    return [piece]


def _line_path(model, q0, p1, r1, tool):
    """IK every <= 2 mm (and <= 0.02 rad) along a straight, slerped TCP path."""
    from scipy.spatial.transform import Rotation, Slerp
    p0, r0 = _pose(model, q0)
    length = float(np.linalg.norm(p1 - p0))
    angle = float((r0.inv() * r1).magnitude())
    count = max(1, math.ceil(length / LIVE_IK_STEP_M - 1e-9), math.ceil(angle / LIVE_IK_STEP_RAD - 1e-9))
    slerp = Slerp([0., 1.], Rotation.concatenate([r0, r1]))
    path, seed = [np.asarray(q0, dtype=float)], np.asarray(q0, dtype=float)
    for i in range(1, count + 1):
        s = i / count
        target = {'xyz': (p0 + s * (p1 - p0)).tolist(), 'quaternion': slerp([s])[0].as_quat().tolist()}
        try:
            q = np.asarray(model.ik_pose(target, seed, position_tolerance=2e-5, angular_tolerance=2e-4,
                                         max_joint_delta=.2, check_collision=False), dtype=float)
        except ValueError as exc:
            raise LiveMoveRejected(f'Straight path is unreachable {s * length * 1000:.1f} mm along it '
                                   f'({exc}). Use a joint move.') from None
        q[6] = q0[6]
        jump = float(np.max(np.abs(q[:6] - seed[:6])))
        if jump > LIVE_JUMP_RAD:
            raise LiveMoveRejected(f'Straight path needs a {jump:.3f} rad joint jump {s * length * 1000:.1f} mm '
                                   'along it. Use a joint move.')
        path.append(q)
        seed = q
    return path, (p0, r0, p1, r1, length, angle, slerp)


def _timed_line(model, path, geometry, speed):
    from .cartesian_motion import build_cartesian_motion, sample_cartesian_piece
    p0, r0, p1, r1, length, angle, slerp = geometry
    limits = live_limits(speed)
    cap = LIVE_TCP_RATE * speed
    motion, duration, _ = build_cartesian_motion(path, limits, max(LIVE_MIN_SECONDS, length * PEAKS[0] / cap))
    axis = (p1 - p0) / length if length > 1e-9 else None
    for factor in _RETIME:
        total = duration * factor
        timed = {**motion, 'start': 0., 'end': total}
        count = max(1, math.ceil(total / LIVE_GRID_SECONDS))
        span = total / count
        knots = [sample_cartesian_piece(timed, k / count) for k in range(count + 1)]
        pieces = [hermite_piece(k * span, span, knots[k], knots[k + 1]) for k in range(count)]
        if not _within_limits(pieces, limits):
            continue
        _joint_range(pieces)
        # Dense FK validation: <= 0.25 mm of nominal travel, >= 6 per piece.
        samples = max(6 * count, math.ceil(length / .00025), 24)
        times = np.linspace(0., total, samples + 1)
        previous, too_fast = None, False
        for t in times:
            index = min(count - 1, int(t / span))
            q = sample_piece(pieces[index], t - index * span)[0]
            xyz, rotation = _pose(model, q)
            if axis is None:
                deviation, s = float(np.linalg.norm(xyz - p0)), 0.
            else:
                along = float(np.dot(xyz - p0, axis))
                s = min(1., max(0., along / length))
                deviation = float(np.linalg.norm(xyz - (p0 + s * (p1 - p0))))
            if deviation > LIVE_DEVIATION_M:
                raise LiveMoveRejected(f'Straight path deviates {deviation * 1000:.2f} mm from the line. Use a joint move.')
            # A pure reorientation has no along-path parameter; its fixed TCP is checked above.
            if (axis is not None or angle <= 1e-9) and (slerp([s])[0].inv() * rotation).magnitude() > LIVE_ANGLE_RAD:
                raise LiveMoveRejected('Straight path cannot hold the tool orientation. Use a joint move.')
            if previous is not None and np.linalg.norm(xyz - previous[1]) > cap * 1.05 * (t - previous[0]) + 1e-7:
                too_fast = True
                break
            previous = (t, xyz)
        if too_fast:
            continue
        return pieces
    raise LiveMoveRejected('Straight path cannot be timed within the live rate limits. Use a joint move.')


def _speed(value):
    if type(value) not in (int, float) or not math.isfinite(value) or not .05 <= value <= 1:
        raise LiveMoveRejected('Live move speed must be 5–100%')
    return float(value)


def _rest_state(payload):
    state = np.asarray(payload['state'], dtype=float)
    if state.shape != (4, 7) or not np.isfinite(state).all():
        raise LiveMoveRejected('Live moves need a finite start state')
    if np.any(state[1:]):
        raise LiveMoveRejected('Live moves start only from rest')
    return state[0]


def plan_live(payload, model):
    """Plan one live goto (to a pose), move or nudge (relative) or back-off from rest. Never checks collisions."""
    try:
        return _plan_live(payload, model)
    except LiveMoveRejected:
        raise
    except ValueError as exc:
        raise LiveMoveRejected(str(exc)) from None


def _plan_live(payload, model):
    tool, spec = payload['tool'], payload['live']
    q0 = tool_pose(_rest_state(payload), tool)
    kind = spec.get('kind')
    if kind == 'goto':
        speed = _speed(spec.get('speed'))
        q1 = tool_pose(spec.get('q'), tool)
        q1[6] = q0[6]  # Gripper fingers keep their commanded travel; Wingman J7 stays 0.
        mode = spec.get('mode')
        if mode == 'joint':
            pieces = _joint_move(q0, q1, live_limits(speed))
        elif mode == 'line':
            p1, r1 = _pose(model, q1)
            path, geometry = _line_path(model, q0, p1, r1, tool)
            miss = float(np.max(np.abs(path[-1][:6] - q1[:6])))
            if miss > LIVE_END_RAD:
                raise LiveMoveRejected(f'The straight path reaches this pose in a different arm configuration '
                                       f'({miss:.3f} rad away). Use a joint move.')
            path[-1] = q1
            pieces = _timed_line(model, path, geometry, speed)
        else:
            raise LiveMoveRejected('Live goto mode must be joint or line')
        return live_move(pieces, speed, q0, q1, {'kind': 'goto', 'mode': mode})
    if kind in ('nudge', 'move'):
        # Resolve each item at rest, including later items in the same queue.
        speed = _speed(spec.get('speed'))
        delta = np.asarray(spec.get('delta_m'), dtype=float)
        limit = NUDGE_LIMIT_M if kind == 'nudge' else MOVE_LIMIT_M
        if (delta.shape != (3,) or not np.isfinite(delta).all() or np.any(np.abs(delta) > limit)
                or not np.any(delta)):
            raise LiveMoveRejected(f'{"Nudges" if kind == "nudge" else "Moves"} need three finite '
                                   f'offsets of at most {limit * 1000:g} mm, not all zero')
        p0, r0 = _pose(model, q0)
        frame = spec.get('frame', 'base')
        path, geometry = _line_path(model, q0, p0 + base_displacement(delta, r0, frame), r0, tool)
        pieces = _timed_line(model, path, geometry, speed)
        return live_move(pieces, speed, q0, path[-1],
                         {'kind': kind, 'mode': 'line', 'delta_m': delta.tolist(), 'frame': frame})
    if kind == 'backoff':
        return _plan_backoff(model, q0, spec, tool)
    raise LiveMoveRejected('Unknown live move')


def _tool_travel(a, b):
    """Tool-body travel between two (xyz, Rotation) poses: TCP travel + BACKOFF_BODY_M x rotation
    angle, an upper bound on how far any tool point within 50 mm of the TCP moves."""
    return float(np.linalg.norm(b[0] - a[0])) + BACKOFF_BODY_M * float((a[1].inv() * b[1]).magnitude())


def _twist(a, b):
    """6-vector step from pose a to b: [TCP travel, BACKOFF_BODY_M x base-frame rotation vector]."""
    return np.r_[b[0] - a[0], BACKOFF_BODY_M * (b[1] * a[1].inv()).as_rotvec()]


def _path_at(path, arc, steps, s):
    index = min(len(steps) - 1, int(np.searchsorted(arc, s, side='right')) - 1)
    fraction = 0. if steps[index] <= 1e-12 else float(np.clip((s - arc[index]) / steps[index], 0, 1))
    return path[index] + fraction * (path[index + 1] - path[index])


def backoff_target(model, path, measured, distance):
    """Back-off pose: the hold moved back by the executed path's own joint step over `distance`.

    Distance is tool travel (_tool_travel), so a wrist rotation backs off too and a small
    TCP lever arm cannot reach back over the whole window. The path is first cut at its
    newest direction reversal (a step whose tool twist turns >= 90 degrees from the final
    motion), so the nearest point cannot land on an older leg and the walk back stops at
    the turnaround. The result is measured + (path(nearest - distance) - path(nearest)):
    servo deflection at the contact is kept rather than undone back into the obstacle,
    and every point of the arm retreats along its own approach."""
    path = np.asarray(path, dtype=float)
    if path.ndim != 2 or path.shape[1] != 7 or len(path) < 2 or not np.isfinite(path).all():
        raise LiveMoveRejected('No executed path to back off along')
    measured = np.asarray(measured, dtype=float)
    poses = [_pose(model, q) for q in path]
    deltas = np.array([_twist(a, b) for a, b in zip(poses, poses[1:])])
    norms = np.linalg.norm(deltas, axis=1)
    moving = np.flatnonzero(norms > 1e-9)
    if not len(moving):
        raise LiveMoveRejected('The executed path did not move the tool; holding')
    final = deltas[moving[-1]]
    turned = np.flatnonzero((norms > 1e-9) & (deltas @ final <= 0))
    first = int(turned[-1]) + 1 if len(turned) else 0  # always <= moving[-1]: >= 2 points remain
    path, poses = path[first:], poses[first:]
    steps = np.array([_tool_travel(a, b) for a, b in zip(poses, poses[1:])])
    arc = np.r_[0., np.cumsum(steps)]
    if arc[-1] < 1e-6:
        raise LiveMoveRejected('The executed path did not move the tool; holding')
    where = _pose(model, measured)
    best, nearest = np.inf, 0.
    for i, step in enumerate(steps):
        # Local 6-D projection (TCP + 50 mm x rotation) onto the segment's twist.
        offset, segment = _twist(poses[i], where), _twist(poses[i], poses[i + 1])
        size = float(segment @ segment)
        t = float(np.clip(offset @ segment / size, 0, 1)) if size > 1e-24 else 0.
        gap = float(np.linalg.norm(offset - t * segment))
        if gap <= best + 1e-12:  # Ties: prefer the newest portion of the path.
            best, nearest = gap, arc[i] + t * step
    goal = max(0., nearest - distance)
    if nearest - goal < BACKOFF_MIN_M:
        raise LiveMoveRejected('No executed path behind the hold to back off along; holding')
    shift = _path_at(path, arc, steps, goal) - _path_at(path, arc, steps, nearest)
    return measured + shift, {
        'nearest_m': float(nearest), 'target_arc_m': float(goal), 'path_m': float(arc[-1]),
        'distance_to_path_m': best, 'path_first_index': first}


def _plan_backoff(model, q0, spec, tool):
    distance = spec.get('backoff_m')
    if type(distance) not in (int, float) or not .001 - 1e-12 <= distance <= .02 + 1e-12:
        raise LiveMoveRejected('Back-off distance must be 1–20 mm')
    measured = np.asarray(spec.get('measured', q0), dtype=float)
    target, info = backoff_target(model, spec.get('path'), measured, float(distance))
    target = np.asarray(target, dtype=float)
    target[6] = q0[6]
    tool_pose(target, tool)
    start = _pose(model, q0)
    reach = _tool_travel(start, _pose(model, target))
    if reach > BACKOFF_REACH_M:
        raise LiveMoveRejected(f'Back-off target is {reach * 1000:.1f} mm from the hold; not moving.')
    # Septic joint move: tool speed <= max|dx/dsigma| * 35/16 / T (same tool-travel measure).
    sigma = np.linspace(0., 1., 21)
    poses = [_pose(model, q0 + s * (target - q0)) for s in sigma]
    gradient = max(_tool_travel(a, b) for a, b in zip(poses, poses[1:])) / (sigma[1] - sigma[0]) * 1.1
    minimum = max(LIVE_MIN_SECONDS, gradient * PEAKS[0] / BACKOFF_TCP_RATE)
    pieces = _joint_move(q0, target, BACKOFF_LIMITS, minimum)
    return live_move(pieces, BACKOFF_SPEED, q0, target, {'kind': 'backoff', 'mode': 'joint', **info,
                                                         'reach_m': reach})
