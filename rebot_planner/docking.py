"""Wingman coupling paths and signed effort allocation. No FK on the motor tick."""
import math

import numpy as np

from .command_limits import POSITION_BIN_RAD
from .force_guard import PEAK_NM, RATED_NM
from .model import coupling_transform

# TripleA WINGMAN guide §§8.1, 8.6, 9.7. Only a paired automatic change uses
# these dimensions, speed and flange constraint. See docs/wingman-docking-plan.md.
NORMAL_M, PRELOCK_M, CLEAR_M = .025, .012, .070
CHANGE_MAX_N = 100.
# Seat push at W2: ramp to the operator's force, hold it, release. The arrival check
# starts afterwards. Nothing but motor peak torque and CHANGE_MAX_N reduces it.
SEAT_RISE_S, SEAT_HOLD_S, SEAT_FALL_S = .5, 3., .5
SEAT_PUSH_S = SEAT_RISE_S + SEAT_HOLD_S + SEAT_FALL_S
# The tool seats in two snaps past W2: the wrist (J6) twists one way at the first and relaxes
# at the second. Seated runs of 2026-12-26 and 27 twist to 1.1-1.5 N.m. With the target fixed at
# W2 J6 then sprang back to about -0.5; with the straight push it only fell to about 0.1
# (2026-12-27 midday run, where waiting for a reversal held the full push on a seated tool).
# The unseated run of 2026-12-19 stays within 0.08-0.3. Seen, it only ends the push.
SEAT_TWIST_NM, SEAT_RELAXED_NM, SEAT_TICKS, SEAT_PAST_M = .5, .3, 3, .001
# Share of the tool's offset across the slot that the push target follows, so the holder
# guides the tool and the arm keeps a quarter of its side stiffness. On 2026-12-27 the tool
# rode 2.3 mm above and 0.9 mm beside the target, pressed about 9 N down and 3.5 N sideways.
SEAT_SIDE_FOLLOW = .75
# Stationary hold for each load or geometry switch on a Dock line change. The arm leaves
# after HANDOFF_S if the departure checks pass, and otherwise keeps holding until they do,
# up to the HANDOFF_READY_S they always had. Recorded weight changes finish in 0.05 s.
HANDOFF_S, HANDOFF_READY_S = .25, 1.
DATUM_ATOL = 1e-7  # same numerical equality as at_tool_dock, not a tracking limit


def seat_offset(step):
    """Explicit seat tilt (rad) and push into the face (m) for one transfer, set on its
    W2–W3 line. Operator direction 2026-12-19 (arm flex in the slot), not a manufacturer value."""
    tilt, push = step.get('slot_tilt_rad', 0.), step.get('seat_push_m', 0.)
    for value in (tilt, push):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError('Slot tilt and seat push must be finite')
    if push < 0:
        raise ValueError('Seat push moves into the face (tool +Z) only')
    return float(tilt), float(push)


def overtravel(step):
    """Explicit virtual travel (m) past W2 along the slot for the return insertion's force law.
    The path still ends at W2. Operator direction 2026-12-19."""
    value = step.get('seat_overtravel_m', 0.)
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
        raise ValueError('Overtravel must be a finite distance into the slot')
    return float(value)


def seat_force(step):
    """Operator-set push (N) that finishes the return insertion at W2, or 0."""
    value = step.get('seat_force_n', 0.)
    if (isinstance(value, bool) or not isinstance(value, (int, float)) or not 0 <= value <= CHANGE_MAX_N
            or ('seat_force_n' in step and value == 0)):
        raise ValueError(f'Push force must be above 0 and at most {CHANGE_MAX_N:g} N, the Wingman lever rating')
    return float(value)


def dock_roles(steps, tool):
    """Bind explicit transfer occurrences *after* repeat expansion. Never create a transfer."""
    roles = {}
    order = [i for i, step in enumerate(steps) if step.get('kind') != 'wait']
    marked = set()
    for i, step in enumerate(steps):
        if 'dock_line' not in step and step.get('kind') != 'dock_line':
            continue
        if (tool != 'wingman' or step.get('kind') not in ('force_xyz', 'dock_line')
                or step.get('dock_line') is not True or 'torque_nm' in step or 'force_n' in step):
            raise ValueError(f'Step {i+1}: Dock line requires Wingman and automatic effort')
        seat_offset(step)
        overtravel(step)
        seat_force(step)
        if step.get('peak_effort', False) is not True and step.get('peak_effort', False) is not False:
            raise ValueError(f'Step {i+1}: peak effort is on or off')
        marked.add(i)
        steps[i] = {**step, 'kind': 'force_xyz'}
    for n, i in enumerate(order):
        if steps[i].get('kind') != 'tool_change' or not marked.intersection(order[max(0, n-1):n+2]):
            continue
        after = (steps[i].get('tool_context') or {}).get('tool_scene') or {}
        sign = 1 if after.get('attachment') == 'attached' else -1
        legs = {}
        for distance, name in ((-1, 'normal'), (1, 'inner'), (2, 'outer')):
            j = n + sign * distance
            if not 0 <= j < len(order) or order[j] not in marked or order[j] in roles:
                raise ValueError(f'Step {i+1}: use three distinct Dock lines and a Tool change at W2 '
                                 '(W1–W2, W2–W3, W3–W4 or reverse)')
            legs[name] = order[j]
        # One seat per transfer: every leg and the transfer keep its orientation.
        inner = steps[legs['inner']]
        tilt, push = seat_offset(inner)
        seat = dict(tilt=tilt, push=push, sign=sign, delta=list(inner.get('delta_xyz') or (0., 0., 0.)),
                    frame=inner.get('frame', 'base'))
        for name, j in legs.items():
            if name != 'inner' and any(seat_offset(steps[j])):
                raise ValueError(f'Step {j+1}: slot tilt and seat push belong on the W2–W3 Dock line')
            if overtravel(steps[j]) and (name != 'inner' or sign > 0):
                raise ValueError(f'Step {j+1}: overtravel belongs on the W3–W2 return insertion')
            if seat_force(steps[j]) and (name != 'inner' or sign > 0):
                raise ValueError(f'Step {j+1}: push force belongs on the W3–W2 return insertion')
            roles[j] = (name, sign, i, seat)
        roles[i] = ('transfer', sign, i, seat)
    return roles


def seat_transform(scene, seat):
    """W2 datum, or the transfer's explicit seat: tilted about the in-plane axis across
    the slot (positive moves the holder-side face edge along tool +Z) and pushed along
    the datum's tool +Z. Legs still translate in the datum (holder) frame."""
    from scipy.spatial.transform import Rotation
    datum = coupling_transform(scene['dock']['q'])
    if not seat or not (seat['tilt'] or seat['push']):
        return datum
    rotation = datum[:3, :3]
    delta = np.asarray(seat['delta'], dtype=float)
    local = delta if seat['frame'] == 'tool' else rotation.T @ delta
    if np.linalg.norm(local[:2]) <= DATUM_ATOL:
        raise ValueError('The W2–W3 Dock line needs an in-plane slot direction')
    inward = np.r_[local[:2], 0.] / np.linalg.norm(local[:2]) * (-seat['sign'])
    axis = rotation @ np.cross(inward, [0., 0., 1.])
    result = datum.copy()
    result[:3, :3] = Rotation.from_rotvec(axis * seat['tilt']).as_matrix() @ rotation
    result[:3, 3] = datum[:3, 3] + rotation[:, 2] * seat['push']
    return result


def at_seat(q, scene, role):
    return np.allclose(coupling_transform(q), seat_transform(scene, role[3]), rtol=0, atol=DATUM_ATOL)


def leg_target(role, scene, start, tcp_start, delta, frame):
    """Translate a transfer leg in the W2 (holder) frame, keeping its orientation, so an
    explicit seat tilt cannot skew it. Without a seat offset this is the ordinary tool-frame move."""
    datum = coupling_transform(scene['dock']['q'])
    delta = np.asarray(delta, dtype=float)
    shift = datum[:3, :3] @ delta if frame == 'tool' else delta
    return {'xyz': (np.asarray(tcp_start['xyz']) + shift).tolist(), 'quaternion': list(tcp_start['quaternion'])}


def coupling_offset(scene):
    return -np.asarray(scene['tcp_m']) if scene and scene['attachment'] == 'attached' else np.zeros(3)


def check_leg(role, scene, start, end, slot):
    """Compare the requested coupling line against W2 (or its explicit seat). Do not move the datum or snap XYZ."""
    leg, sign, _, seat = role
    datum = coupling_transform(scene['dock']['q'])
    target = seat_transform(scene, seat)
    rotation, origin = datum[:3, :3], datum[:3, 3]
    # The seat push applies at W2 only; W3, W4 and W1 stay on the holder geometry.
    seat_point = rotation.T @ (target[:3, 3] - origin)
    a, b = (coupling_transform(q) for q in (start, end))
    if any(not np.allclose(p[:3, :3], target[:3, :3], atol=DATUM_ATOL, rtol=0) for p in (a, b)):
        raise ValueError('Dock line must retain the taught W2 orientation, with any seat tilt from its W2–W3 line')
    x, y = (rotation.T @ (p[:3, 3] - origin) for p in (a, b))
    if sign < 0:
        x, y = y, x
    if leg == 'normal':
        if (np.linalg.norm(y - seat_point) > DATUM_ATOL or np.linalg.norm(x[:2]) > DATUM_ATOL
                or -x[2] < NORMAL_M - DATUM_ATOL):
            raise ValueError('W1 must be at least 25 mm from W2 along the outward mating normal (tool −Z)')
        return slot
    w3 = y if leg == 'inner' else x
    if abs(w3[2]) > DATUM_ATOL or abs(np.linalg.norm(w3) - PRELOCK_M) > DATUM_ATOL:
        raise ValueError('W3 must be 12 mm from W2 along the in-plane slot')
    if leg == 'inner' and np.linalg.norm(x - seat_point) > DATUM_ATOL:
        raise ValueError('The inner Dock line must meet the taught W2')
    # One holder, one slot. An explicitly taught incline is permitted only on the outer leg.
    axis = w3[:2] / np.linalg.norm(w3[:2])
    if slot is not None and np.linalg.norm((axis - slot) * PRELOCK_M) > DATUM_ATOL:
        raise ValueError('Pickup and return must use the same W3 slot direction')
    if leg == 'outer' and (axis @ y[:2] < CLEAR_M - DATUM_ATOL or
                           abs(axis[0]*y[1] - axis[1]*y[0]) > DATUM_ATOL):
        raise ValueError('W4 must clear W2 by at least 70 mm along the same slot')
    return axis


def capacity(limit, base, unit):
    """Upper endpoint of the nonnegative feasible interval. Zero leverage is unconstrained."""
    if np.any(np.abs(base) > limit):
        return 0., int(np.argmax(np.abs(base) / limit))
    room = np.divide(limit - np.sign(unit) * base, np.abs(unit),
                     out=np.full(6, np.inf), where=unit != 0)
    i = int(np.argmin(room))
    return float(room[i]), i


def headroom(limit, ff, total, unit, flange=None, direction=None):
    """Signed effort available along one wrench after feedforward and drive PD."""
    available, joint = min(capacity(limit, ff, unit), capacity(limit, total, unit))
    if flange is not None:
        # Positive ray/sphere intersection for the estimated resultant, including drive PD.
        c = float(flange @ flange) - CHANGE_MAX_N**2
        a = float(direction @ direction)
        b = float(flange @ direction)
        if c > 0:
            return 0., 'flange'
        if a > 0:
            allowed = (math.sqrt(b*b - a*c) - b) / a
            if allowed < available:
                available, joint = allowed, None
    return available, ('flange' if joint is None else f'J{joint+1}')


def allocate(limit, ff, total, unit, request, flange=None, direction=None):
    available, bound = headroom(limit, ff, total, unit, flange, direction)
    return (request, None) if request <= available else (available, bound)


def waypoint(q):
    pose = coupling_transform(q)
    return {'xyz': pose[:3, 3].tolist(), 'rotation': pose[:3, :3].tolist()}


def dock_schedule(piece, direction, gravity, scene, role, guarded, knots, stall_s, peak=False,
                  overtravel_m=0., seat_force_n=0.):
    """Precompute J at the coupling, regardless of the active working TCP."""
    from .gravity import gravity_bias
    from .cartesian_motion import sample_cartesian_piece
    direction = direction / np.linalg.norm(direction)
    qs = [sample_cartesian_piece(piece, k / knots)[0] for k in range(knots + 1)]
    poses = [gravity.model.state(q).link_transforms['wingman_tcp'].translation().copy() for q in qs]
    schedule = dict(kind='guard' if guarded else 'dock', start=piece['start'], end=piece['end'],
                    direction=direction.tolist(), stall_s=stall_s,
                    times=np.linspace(piece['start'], piece['end'], knots+1).tolist(),
                    progress_m=((np.asarray(poses) - poses[0]) @ direction).tolist(),
                    endpoint=dict(q=piece['q1'], coupling=waypoint(qs[-1])))
    peak = peak or seat_force_n > 0
    reference = PEAK_NM if peak and not guarded else RATED_NM
    limits = np.minimum(reference, (scene or {}).get('effort_envelope', {}).get('limit_nm', reference))
    matrices, support, maps = [], [], []
    weakest = (math.inf, '', 0.)
    for q, progress in zip(qs, schedule['progress_m']):
        rigid, _, j = gravity.evaluate_coupling(q)
        g = rigid + gravity_bias(gravity.profile, q)
        matrices.append(j)
        support.append(g)
        available, joint = capacity(limits, g, direction @ j[:3])
        limiter = f'J{joint+1}'
        if role:
            if np.linalg.matrix_rank(j) < 6:
                raise ValueError('Cannot resolve the coupling wrench at a singular pose')
            maps.append(np.linalg.inv(j.T)[:3])
            if available > CHANGE_MAX_N:
                available, limiter = CHANGE_MAX_N, 'flange'
        weakest = min(weakest, (available, limiter, progress))
    available, limiter, position = weakest
    load = gravity.model.tool_scene
    load_name = load['configuration'] if load and load['attachment'] == 'attached' else 'bare wrist'
    leg = role[0] if role else 'line'
    description = (f'{leg.capitalize()} · {position*1000:.1f} mm · base direction '
                   f'{", ".join(f"{v:.3f}" for v in direction)} · {load_name} support. '
                   'Static coupling estimate after gravity. Motion and alignment consume torque. '
                   'Verify physical force protection independently.')
    if leg == 'inner':
        description += ' Weight transfers at W3.'
    if reference is PEAK_NM:
        description += ' Peak (transient) motor torque, bounded by the stall and arrival timeouts.'
    if seat_force_n:
        overtravel_m = 0.
        description += (f' At W2 pushes with {seat_force_n:g} N for {SEAT_HOLD_S:g} s, then checks arrival.')
        if available < seat_force_n:
            description += f' Estimated motor capacity on this line is only {available:.0f} N.'
    if overtravel_m:
        description += f' Pushes as if {overtravel_m*1000:.1f} mm past W2 along the slot; the path ends at W2.'
    result = dict(available_n=available, limiter=limiter, position_m=position, support=load_name,
                  leg=leg, guard=guarded, description=description, peak=reference is PEAK_NM,
                  overtravel_m=float(overtravel_m), seat_force_n=float(seat_force_n))
    schedule.update(dock=result, jacobian=np.asarray(matrices).tolist(), limits_nm=limits.tolist(),
                    support_nm=np.asarray(support).tolist(), flange_map=np.asarray(maps).tolist(),
                    unit=(np.asarray(matrices)[:, :3].transpose(0, 2, 1) @ direction).tolist(),
                    normal=np.asarray(waypoint(qs[0])['rotation'])[:, 2].tolist(), catch_up_rate=1.)
    return schedule


class DockControl:
    """Coupling springs and stroke-local, allocation-tracked translational PI."""

    def __init__(self, plan, kp, kd, lag_slow, position_tol, angle_tol, rise):
        self.j = np.array(plan['jacobian'], dtype=float, copy=True)
        self.d = np.asarray(plan['direction'])
        self.normal = np.asarray(plan['normal'])
        self.limit = np.minimum(PEAK_NM if plan['dock'].get('peak') else RATED_NM, plan['limits_nm'])
        self.maps = np.asarray(plan['flange_map'])
        self.guard = plan['dock']['guard']
        self.position_tol, self.angle_tol = position_tol, angle_tol
        self.advance = 1.
        self.sample = {}
        if any(v is None or np.any(np.asarray(v)[:6] <= 0) for v in (kp, kd)):
            raise ValueError('Dock line requires commissioned position and damping gains')
        kp, kd = np.asarray(kp)[:6], np.asarray(kd)[:6]
        self.fast, self.slow = float(min(kd/kp)), float(max(kd/kp))
        self.integral_n = 0.
        self.previous_lag = 0.
        self.transverse_n = np.zeros(2)
        self.rise = rise
        # Virtual axial travel past W2 (force law only), ramped in over its own
        # distance before W2. The commanded path and arrival check stay at W2.
        self.overtravel = float(plan['dock'].get('overtravel_m', 0.))
        self.length = float(plan['progress_m'][-1])
        # Operator-set seat push. push_s runs only while plan time is pinned at W2.
        self.seat_force = float(plan['dock'].get('seat_force_n', 0.))
        self.push_s = self.push_from = self.held_sum = 0.
        self.held_ticks = 0
        self.goal = 0.
        self.release_from = None  # Push force when the tool was seen to seat.
        self.twist = self.relaxed = 0
        # Basis with d first. Choose the least parallel Cartesian axis to build its complement.
        side = np.cross(self.d, np.eye(3)[np.argmin(abs(self.d))])
        side /= np.linalg.norm(side)
        self.basis = np.array([self.d, side, np.cross(self.d, side)])
        self.kp = kp
        self.j[:, :3] = self.basis @ self.j[:, :3]
        # Joint motion per metre along and across the slot at W2, with W2's orientation.
        self.slide = np.linalg.inv(self.j[-1])[:, :3] if self.seat_force else None
        # One command bin plus one report bin projected onto each line axis.
        self.resolution = np.abs(self.j[:, :3]).sum(axis=2) * (2 * POSITION_BIN_RAD)
        compliance = (self.j**2 / kp).sum(axis=2)
        if np.any(compliance <= 0) or not np.all(np.isfinite(compliance)):
            raise ValueError('No finite coupling compliance for this line')
        # Add one local servo-equivalent spring per transverse/rotation axis.
        # Along the line size the *increment* for available static effort at
        # slowdown onset. The actual authority is recomputed on every send.
        self.stiffness = 1. / compliance
        self.axial_gain = np.empty(len(self.j))
        for k, g in enumerate(plan['support_nm']):
            f, _ = capacity(self.limit, np.asarray(g), self.j[k, 0])
            self.axial_gain[k] = f / lag_slow
            self.stiffness[k, 0] = max(0., self.axial_gain[k] - self.stiffness[k, 0])
        # Largest added joint spring / local damping ratio (1/s), outside CAN.
        weighted = self.j / np.sqrt(kd)
        rates = weighted.transpose(0, 2, 1) @ (self.stiffness[:, :, None] * weighted)
        self.rate = np.linalg.eigvalsh(rates)[:, -1]

    def push_target(self, offset):
        """Joint offsets from W2 for the push target, given the arm's own: its depth along the
        slot, and across the slot a share that builds up with the push. W2's orientation."""
        along, *across = self.j[-1, :3] @ offset
        share = SEAT_SIDE_FOLLOW * min(1., self.push_s / SEAT_RISE_S)
        return self.slide @ np.array([max(0., along), share * across[0], share * across[1]])

    @property
    def pushing(self):
        return self.seat_force > 0. and self.push_s < SEAT_PUSH_S

    def take_over(self, previous):
        """Carry the preceding line's force through a waypoint both lines pass at speed."""
        self.integral_n = previous.integral_n
        self.previous_lag = previous.previous_lag
        self.transverse_n = self.basis[1:] @ (previous.basis[1:].T @ previous.transverse_n)

    def watch_seat(self, past_m, wrist_nm, stats):
        """End the push once the wrist has twisted and relaxed, as when the tool seats.
        Never seen: full push."""
        if self.release_from is not None or past_m < SEAT_PAST_M or not math.isfinite(wrist_nm):
            return
        if abs(wrist_nm) >= max(SEAT_TWIST_NM, abs(self.twist)) and self.twist * wrist_nm >= 0.:
            self.twist = wrist_nm
        self.relaxed = self.relaxed + 1 if (
            self.twist and wrist_nm * math.copysign(1., self.twist) <= SEAT_RELAXED_NM) else 0
        if self.relaxed >= SEAT_TICKS and self.push_s < SEAT_RISE_S + SEAT_HOLD_S:
            self.release_from = self.goal
            self.push_s = SEAT_RISE_S + SEAT_HOLD_S
            stats.update(seated_past_w2_m=past_m, seated_push_n=self.goal)

    def _seat_push(self, k, w, j, e, ff, total, flange, held, dt, stats):
        """Total axial push follows the set force, wherever the tool is. The target
        follows it along and mostly across the slot (push_target). Position, tilt and
        side error never reduce the force. The drives' position spring counts toward the force and
        its pull-back is cancelled, while their damping is kept. The push fades to no axial
        force, not to that pull-back. Alignment gets what is left."""
        t = self.push_s
        self.push_s += dt
        goal = (self.release_from if self.release_from is not None else
                self.push_from + (self.seat_force - self.push_from) * min(1., t / SEAT_RISE_S))
        self.goal = goal
        fade = min(1., max(0., (SEAT_PUSH_S - t) / SEAT_FALL_S))
        request = max(0., goal * fade - held)
        available, bound = headroom(self.limit, ff, total, j[0], flange, self.d)
        force = min(request, available)
        tau = force * j[0]
        flange = flange + force * self.d
        self.push_total = float(flange @ self.d)
        spring = self.at(self.stiffness, k, w)[1:] * e[1:]
        side = self.basis[1:].T @ spring[:2]
        align = j[1:].T @ spring
        fraction, _ = allocate(self.limit, ff + tau, total + tau, align, 1., flange, side)
        if request > available:
            durations = stats.setdefault('limited_s', {})
            durations[bound] = durations.get(bound, 0.) + dt
        if SEAT_RISE_S <= t < SEAT_RISE_S + SEAT_HOLD_S and self.release_from is None:
            self.held_sum += self.push_total
            self.held_ticks += 1
            stats['push_held_n'] = self.held_sum / self.held_ticks
        stats['push_set_n'] = self.seat_force
        stats['push_peak_n'] = max(stats.get('push_peak_n', 0.), self.push_total)
        self.integral_n = 0.
        self.transverse_n.fill(0.)
        self.sample = dict(dock_cross_m=math.hypot(e[1], e[2]), dock_requested_n=request,
                           dock_delivered_n=force, dock_available_n=available, dock_push_n=self.push_total,
                           dock_alignment=fraction, dock_advance=1.,
                           dock_limiter=0 if request <= available else -1 if bound == 'flange' else int(bound[1:]))
        return tau + fraction * align

    @staticmethod
    def at(knots, k, w):
        return knots[k] + w * (knots[k+1] - knots[k])

    def _translation(self, j, ff, total, flange, transverse, pressure, request):
        """Reserve forward pressure, then fit lateral and remaining axial PI."""
        axis = j[0]
        if not transverse.any():
            available, bound = headroom(self.limit, ff, total, axis, flange, self.d)
            return min(request, available), available, bound, 1., None

        force, _ = allocate(self.limit, ff, total, axis, pressure, flange, self.d)
        extra = j[1:3].T @ transverse
        side = self.basis[1:].T @ transverse
        scale = 0.
        # Stay on the feasible intersection. Opposing joint torques can
        # cancel, so removing the preload to calculate room is incorrect.
        # If adding thrust unloads the lateral limiter, spend that room in
        # the same tick. At most one extra pass, no solver on the CAN thread.
        for _ in range(2):
            tau = force * axis + scale * extra
            resultant = None if flange is None else flange + force * self.d + scale * side
            increase, lateral_limit = allocate(self.limit, ff + tau, total + tau, extra,
                                               1.-scale, resultant, side)
            scale += increase
            tau += increase * extra
            if resultant is not None:
                resultant += increase * side
            room, bound = headroom(self.limit, ff + tau, total + tau, axis, resultant, self.d)
            available = force + room
            previous, force = force, min(request, available)
            if not lateral_limit or force == previous:
                break
        return force, available, bound, scale, lateral_limit

    def correction(self, k, w, error, ff, pd, gravity, velocity_error, dt, stats, age, arrived,
                   at_end=False):
        j = self.at(self.j, k, w)
        e = j @ error
        cross = math.hypot(e[1], e[2])
        spin = float(self.normal @ e[3:])
        tilt = math.sqrt(max(0., float(e[3:] @ e[3:]) - spin*spin))
        total = ff + pd
        flange = None
        if self.maps.size:
            # A static estimate of the non-gravity wrench, not a force sensor.
            flange = self.at(self.maps, k, w) @ (total - gravity)
            if np.linalg.norm(flange) > CHANGE_MAX_N:
                raise ValueError('Estimated coupling force exceeds the Wingman automatic change rating')
        if not np.isfinite(np.r_[e, total, gravity, velocity_error]).all():
            raise ValueError('Invalid Dock line feedback')
        stats['max_cross_m'] = max(stats.get('max_cross_m', 0.), cross)
        stats['max_tilt_rad'] = max(stats.get('max_tilt_rad', 0.), tilt)
        stats['max_spin_rad'] = max(stats.get('max_spin_rad', 0.), abs(spin))
        if self.guard:
            return None
        if self.seat_force:
            # Axial force the drives' position springs already apply.
            held = float(self.at(self.maps, k, w) @ (self.kp * error) @ self.d)
            if at_end and not arrived and self.pushing:
                return self._seat_push(k, w, j, e, ff, total, flange, held, dt, stats)
        spring = self.at(self.stiffness, k, w)
        # A delayed spring can inject energy. Keep the fast response scaled
        # by measured delay plus half a sample (zero-order hold).
        delay = max(age, dt) + dt/2
        ratio = max(1., delay * self.at(self.rate, k, w))
        resolution = self.at(self.resolution, k, w)
        rise = max(self.rise, 2 * ratio * self.slow)
        alignment = spring[1:] * e[1:] * min(1., self.fast / (2*delay + dt))
        align_nm = j[1:].T @ alignment
        side = self.basis[1:].T @ alignment[:2]
        fraction, constrained = allocate(self.limit, ff, total, align_nm, 1., flange, side)
        align_nm *= fraction
        if flange is not None:
            flange += fraction * side
        # Near zero, even a single encoder step can reverse the reported lag.
        # Keep existing pressure until a resolvable lead, never grow it on noise.
        lag = max(0., min(e[0], e[0] + dt * float(j[0] @ velocity_error)))
        # A resolved forward step through zero indicates breakaway, even
        # before the lead itself grows beyond the quantization band.
        released = e[0] <= 0. and max(-e[0], self.previous_lag - e[0]) > resolution[0]
        self.previous_lag = e[0]
        if released or constrained:
            self.integral_n = 0.
        parallel = 0. if constrained else 1. / math.sqrt(1. + (tilt/self.angle_tol)**2)
        elastic = float(spring[0] * lag * parallel / ratio)
        off_line = cross > self.position_tol
        # The fast springs come first. Reserve existing forward pressure and
        # give persistent lateral error priority over additional axial effort.
        lateral = e[1:3]
        active = np.abs(lateral) > resolution[1:]
        self.transverse_n[self.transverse_n * lateral <= 0.] = 0.
        if constrained:
            self.transverse_n.fill(0.)
        transverse = self.transverse_n
        # After arrival stop integral growth while aligned. If the
        # coupling drifts out of position during the stationary transfer,
        # only the lateral correction may grow. The final FK check still owns
        # acceptance and the transfer deadline never moves.
        if not constrained and (not arrived or math.hypot(cross, e[0]) > self.position_tol):
            # These springs use the much softer servo compliance, independent
            # of the high axial stiffness that sets the axial delay penalty.
            side_rise = max(self.rise, 2*delay + dt)
            transverse = transverse + spring[1:3] * lateral * active * dt / side_rise
        # Pause progression outside the alignment corridor. Backdrive can
        # itself cause tilt, so still oppose growing lag at this fixed target.
        # When side error dominates, build lateral effort first.
        recovering = off_line or e[3:] @ e[3:] > self.angle_tol**2 or constrained is not None
        self.advance = 0. if recovering else parallel / math.sqrt(1. + (cross/self.position_tol)**2)
        integral = self.integral_n
        if lag > resolution[0] and (not off_line or lag > cross) and not arrived:
            # Integrate only unresolved forward error. Reuse the delay-aware
            # rise time, so the integral can reach the signed rating even for
            # sustained errors smaller than the progress slowdown distance.
            # Once measured arrival is confirmed, don't build further pressure
            # during the stationary load change.
            integral += self.at(self.axial_gain, k, w) * lag * parallel * dt / rise
        beyond = 0.
        if self.overtravel and not constrained:
            ramp = min(self.overtravel, self.length)
            along = (k + w) / (len(self.j) - 1) * self.length
            beyond = (self.at(self.axial_gain, k, w) * parallel *
                      self.overtravel * min(1., max(0., (along - (self.length - ramp)) / ramp)))
        request = elastic + integral + beyond
        if self.seat_force:
            self.advance = 1.  # The plan always reaches W2, where the push starts.
            request = min(request, max(0., self.seat_force - held))
        # Off line, only protect stored pressure. Once centered, also
        # protect the axial spring so correction cannot push us back out.
        pressure = self.integral_n if off_line else self.integral_n + elastic + beyond
        force, available, bound, scale, lateral_limit = self._translation(
            j, ff + align_nm, total + align_nm, flange, transverse, pressure, request)
        transverse = transverse * scale
        # Freeze resisted components on saturation, including during the
        # stationary transfer. One noisy PD sample must not erase previously
        # delivered correction. At encoder resolution track only what fits.
        if lateral_limit:
            self.transverse_n = np.where(active, self.transverse_n, transverse)
        else:
            self.transverse_n = transverse
        limited = bound if request > available else None
        # Freeze integration on saturation and discard any stored effort
        # that no longer fits. Instantaneous PD noise need not erase pressure.
        self.integral_n = min(force, self.integral_n if limited else integral)
        limiter = constrained or lateral_limit or limited
        if limiter:
            durations = stats.setdefault('limited_s', {})
            durations[limiter] = durations.get(limiter, 0.) + dt
        if self.seat_force:
            self.push_from = min(self.seat_force, max(0., held + force))
        stats['peak_requested_n'] = max(stats.get('peak_requested_n', 0.), request)
        stats['peak_delivered_n'] = max(stats.get('peak_delivered_n', 0.), force)
        self.sample = dict(dock_cross_m=cross, dock_tilt_rad=tilt, dock_spin_rad=spin,
                           dock_transverse_n=math.hypot(*(fraction * alignment[:2] + transverse)),
                           dock_transverse_integral_n=math.hypot(*transverse),
                           dock_advance=self.advance,
                           dock_requested_n=request, dock_delivered_n=force, dock_alignment=fraction,
                           dock_available_n=available, dock_integral_n=self.integral_n,
                           dock_limiter=0 if not limiter else -1 if limiter == 'flange' else int(limiter[1:]))
        return align_nm + j[1:3].T @ transverse + force * j[0]


def events(plan, scene_indices):
    """One ordered runtime stream. Only W2 advances the attachment index."""
    result = []
    for n, (change, scene) in enumerate(zip(plan.get('tool_changes', ()), scene_indices), 1):
        handoff = change.get('load_transfer')
        result.append(dict(change, action='geometry' if handoff else 'both', number=n, scene=scene))
        if handoff:
            result.append(dict(handoff, action='support', number=n, scene=scene))
    scheduled = {event['start']: event for event in result}
    for index, move in enumerate(plan.get('force_moves', ())):
        if 'dock' not in move:
            continue
        event = scheduled.get(move['end'])
        if event is None:
            # Includes a wait separating a marked leg from a transfer. Check the
            # leg before starting the wait, then verify W2 again at transfer.
            event = dict(move['endpoint'], start=move['end'], end=move['end'], action='arrival')
            result.append(event)
        # Only the line ending at this event owns its arrival and handoff.
        # Never activate the following stroke just because it shares this time.
        event['dock_move'] = index
        if move['dock'].get('seat_force_n'):
            event['seat_direction'] = np.asarray(move['direction'])
            # The pose the arm entered the holder with, before it undocked this tool.
            entry = [c['q'] for c in plan.get('tool_changes', ()) if c['start'] < move['start']]
            event['entry_q'] = np.asarray(entry[-1] if entry else event['q'], dtype=float)
    for event in result:
        if event.get('axis_unit') is not None:
            event['axis_unit'] = np.asarray(event['axis_unit'])
        event['q'] = np.asarray(event['q'])
    return sorted(result, key=lambda event: event['start'])


class SeatShift:
    """After the seat push, bring the arm back to where it entered the holder at pickup
    (the W2 it was at before undocking; the return's own W2 when the program has no pickup),
    then lift along that entry path and blend back onto the plan in the next move.
    Lifting from the pushed pose jams: on 2026-12-26 a 50 N push left the tool 12 mm past
    W2, tilted 2 degrees against the holder's side, and the lift could not move.
    The target follows the arm as the push fades, so the return starts from rest with no
    force. Holding the fully pushed pose instead shoved the tool back in with 38 N (2026-12-26 16:12).

    During the push the target is `line` (DockControl.push_target): W2 moved along the slot to
    the arm's own depth and most of the way to it across the slot, so the drives hold the tool
    square and let the holder guide it instead of pulling it back toward W2. With the
    target left at W2 the arm turned about 1.6 degrees in pitch and 1.1 in yaw while it went
    11 mm past W2 (five runs, 2026-12-26 and 27)."""

    RETURN_S = .6
    BLEND_S = 1.5

    def __init__(self, seated, entry, lift_end, plan_end, line=None, released=True):
        self.seated, self.entry, self.lift_end = seated, entry, lift_end
        self.line = np.zeros(7) if line is None else line
        self.released = released
        self.span = min(self.BLEND_S, plan_end - lift_end)
        self.level = 0.  # Rises to 1 while the push is released.
        self.back = 0.   # Then rises to 1 as the arm returns to the entry pose.

    @property
    def returned(self):
        return self.back >= 1.

    def at(self, seconds):
        if seconds <= self.lift_end or self.span <= 0.:
            s = self.back*self.back*(3. - 2.*self.back)
            pushed = self.line * (1. - self.level) + self.seated * self.level
            return pushed * (1. - s) + self.entry * s, np.zeros(7)
        u = min(1., (seconds - self.lift_end) / self.span)
        return (self.entry * (1. - u*u*(3. - 2.*u)), -self.entry * 6.*u*(1. - u) / self.span)


def aligned(expected, actual, record, position_tol, angle_tol, inward=None):
    """Exact measured worker FK at a stopped waypoint, in base coordinates. After a seat
    push (`inward`) only a tool still short of W2 fails. The working return on 2026-12-26
    ended 5.4 mm past the taught W2 and tilted 0.9 degrees."""
    dp = np.asarray(actual['xyz']) - expected['xyz']
    if inward is not None:
        past = max(0., float(dp @ inward))
        record['past_w2_m'] = past
    dr = np.asarray(actual['rotation']) @ np.asarray(expected['rotation']).T
    if not np.isfinite(dp).all() or not np.isfinite(dr).all():
        raise ValueError('Invalid coupling feedback')
    distance = float(np.linalg.norm(dp))
    angle = math.acos(max(-1., min(1., float(np.trace(dr) - 1.) / 2)))
    record.update(coupling_error_m=distance, rotation_error_rad=angle)
    if inward is not None:
        return float(dp @ inward) >= -position_tol
    return distance <= position_tol and angle <= angle_tol


def sent_reference(history, received):
    """Match asynchronous reports to the last command sent by host receipt time.

    Receipt is only a proxy for encoder sample time. Never extrapolate a
    command that was still in the future when feedback arrived.
    """
    q, v = np.empty(6), np.empty(6)
    for i in range(6):
        for sent, target, velocity in reversed(history):
            if sent[i] <= received[i]:
                break
        q[i], v[i] = target[i], velocity[i]
    return q, v
