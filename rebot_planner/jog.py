"""Joint-limit-only velocity jogging with matched derivatives and bounded stopping.

All kinematics and joint extrema checks run in PlanningWorker's child.
The CAN thread only evaluates already approved polynomials.
"""
import math
import uuid
import numpy as np
from .model import LOWER, UPPER, tool_pose
from .motion import motion_limits

JOG_AXES = ('x', 'y', 'z', 'j1', 'j2', 'j3', 'j4', 'j5', 'j6', 'gripper')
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


def jog_command(direction, speed, tool):
    if (not isinstance(direction, dict) or set(direction) - set(JOG_AXES)
            or any(type(v) not in (int, float) or not math.isfinite(v) or abs(v) > 1
                   for v in direction.values())):
        raise ValueError('Invalid jog direction')
    if type(speed) not in (int, float) or not math.isfinite(speed) or not .01 <= speed <= 1:
        raise ValueError('Jog speed must be 1–100%')
    xyz = np.array([direction.get(k, 0) for k in ('x', 'y', 'z')], dtype=float)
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
