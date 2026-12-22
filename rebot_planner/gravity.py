"""Gravity model for the existing isolated geometry worker; never imports CAN.

Only static mass/COM data are needed. This does not use gripper inertials for
Wingman, infer material density from STL, or treat nominal CAD as calibration.
"""
from copy import deepcopy
import hashlib
import json

import numpy as np

from .force_guard import RATED_NM
from .model import ROOT, URDF, NAMES, robot_root


def identity(config):
    """Identify the loaded geometry, mapping and controller for trace/restart checks."""
    config = {**config, 'control_hz': config.get('control_hz', 50)}
    files = [URDF, ROOT / 'public/robot/joint_profile.json',
             ROOT / 'public/robot/tools/wingman/assembly.urdf',
             ROOT / 'public/robot/tools/wingman/manifest.json',
             ROOT / 'public/robot/tools/wingman/attachments/manifest.json']
    files += [ROOT / 'rebot_planner' / name for name in
              ('gravity.py', 'hardware.py', 'model.py', 'collision_monitor.py', 'command_limits.py', 'tool_loads.py',
               'docking.py', 'planning.py')]
    data = {'files': {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
            'hardware': {k: config.get(k) for k in
                         ('tool', 'model_sign', 'model_offset', 'joint_limits', 'kp', 'kd', 'control_hz')}}
    return hashlib.sha256(json.dumps(data, sort_keys=True, allow_nan=False).encode()).hexdigest()


def load_profile(path, config):
    if path == 'auto':
        path = ROOT / 'config/gravity.wingman.json' if (config or {}).get('tool') == 'wingman' else None
    if path is None:
        return None, {'configured': False, 'ready': False, 'reason': 'Gravity support is not configured for this tool.'}
    raw = path.read_bytes()
    data = json.loads(raw)
    reason = ''
    try:
        validate_profile(data)
        if (config or {}).get('tool') != 'wingman':
            raise ValueError('Gravity support currently requires the six-motor Wingman assembly.')
        if data['loads']['wingman_tcp']['mass_kg'] != 0:
            raise ValueError('Keep wingman_tcp mass zero in the base profile; select a removable assembly with matching geometry and load in Scene.')
        if data.get('tool_manifest_sha256') != hashlib.sha256((ROOT / 'public/robot/tools/wingman/manifest.json').read_bytes()).hexdigest():
            raise ValueError('Gravity load data does not match the installed Wingman assembly.')
    except (ValueError, TypeError, KeyError) as exc:
        reason = str(exc)
    loads = data.get('loads') if isinstance(data, dict) else None
    installed = loads.get('link6') if isinstance(loads, dict) else None
    return deepcopy(data), {'configured': True, 'ready': not reason, 'reason': reason,
        'estimated': True, 'load_kg': installed.get('mass_kg') if isinstance(installed, dict) else None,
        'note': 'Seeed basic gravity control with estimated Wingman load. Drive or power faults can still release the arm.',
        'profile_sha256': hashlib.sha256(raw).hexdigest(),
        'installation_sha256': identity(config or {})}


# A pose-independent torque the rigid-body model does not explain (for example
# harness/cable preload or drive torque offset), fitted from a two-direction
# static torque survey. Bounded so a bad fit cannot become a large push: the
# constant and each surveyed point are validated within ±MAX_BIAS_NM, and
# gravity_bias clips the per-joint total (constant + interpolated points) to it.
MAX_BIAS_NM = 1.5


MAX_BIAS_POINTS = 64

# Physical corrections fitted from static holds (scripts/fit_gravity_physics.py),
# both optional and absent from the installed profile until an operator adopts a
# fit. base_up_tilt_rad [rx, ry] rotates the support direction (base-frame "up")
# by that rotation vector, for a base that is not level: unlike a bias table it
# changes the load on J2-J6 consistently with J1. link_moment_corrections adds a
# first mass moment (kg m, in that link's frame) to a link of the chain, the
# same effect as moving its centre of mass without changing its weight (the
# MakerMods Maker Arm refit moved link_003's COM this way). Bounds keep a bad
# fit from becoming a large push; max_effort_nm still caps the total.
MAX_BASE_TILT_RAD = .05
MAX_LINK_MOMENT_KG_M = .05


def up_vector(profile):
    """Unit support direction in the base frame (0, 0, 1 when level)."""
    tilt = np.asarray((profile or {}).get('base_up_tilt_rad', (0., 0.)), dtype=float)
    angle = float(np.hypot(*tilt))
    if angle == 0.:
        return np.array([0., 0., 1.])
    axis = np.array([tilt[0], tilt[1], 0.]) / angle
    z = np.array([0., 0., 1.])
    return z * np.cos(angle) + np.cross(axis, z) * np.sin(angle)


def gravity_bias(profile, q=None):
    """Per-joint support added to model gravity (zero when not measured).

    A constant measured_bias_nm plus, when q is given, a Gaussian-weighted
    interpolation of measured residuals at surveyed J1-J3 poses. The prior
    weight fades the interpolated term back to zero away from surveyed poses.
    The per-joint total is clipped to ±MAX_BIAS_NM: points are deviations from
    the constant, so constant plus interpolated deviation could otherwise exceed
    the bound that each value meets on its own. The installed profile never
    reaches the clip at its surveyed poses.
    """
    profile = profile or {}
    bias = np.asarray(profile.get('measured_bias_nm', [0.] * 6), dtype=float)
    points = profile.get('measured_bias_points')
    if points and q is not None:
        poses = np.asarray([p['q'] for p in points], dtype=float)
        values = np.asarray([p['bias_nm'] for p in points], dtype=float)
        sigma = float(profile['measured_bias_kernel_rad'])
        weight = np.exp(-np.sum((poses - np.asarray(q, dtype=float)[:3]) ** 2, axis=1) / (2 * sigma ** 2))
        bias = bias + weight @ values / (weight.sum() + float(profile['measured_bias_prior_weight']))
    return np.clip(bias, -MAX_BIAS_NM, MAX_BIAS_NM)


def validate_profile(data):
    if not isinstance(data, dict) or data.get('schema') != 1 or data.get('tool') != 'wingman':
        raise ValueError('Gravity profile requires schema 1 and tool wingman.')
    loads = data.get('loads')
    if not isinstance(loads, dict) or set(loads) != {'link6', 'wingman_tcp'}:
        raise ValueError('Specify the complete link6 assembly and explicit wingman_tcp payload.')
    for name, load in loads.items():
        if not isinstance(load, dict):
            raise ValueError(f'Missing load data for {name}.')
        mass = load.get('mass_kg')
        com = np.asarray(load.get('com_m'), dtype=float)
        if (type(mass) not in (float, int) or not np.isfinite(mass) or not 0 <= mass <= 5
                or (name == 'link6' and mass == 0) or com.shape != (3,)
                or not np.isfinite(com).all() or np.linalg.norm(com) > .5 or not load.get('source')):
            raise ValueError(f'Missing/invalid mass, COM or source for {name}.')
    effort = np.asarray(data.get('max_effort_nm'), dtype=float)
    if effort.shape != (6,) or not np.all((effort > 0) & (effort <= RATED_NM)):
        raise ValueError('max_effort_nm requires six positive values within the installed motor ratings.')
    for name, low, high in [('effort_slew_nm_s', .01, 20),
                            ('teaching_kd', .1, 5), ('teaching_kp', 0, 30)]:
        a = np.asarray(data.get(name), dtype=float)
        if a.shape != (6,) or not np.isfinite(a).all() or np.any(a < low) or np.any(a > high):
            raise ValueError(f'{name} requires six values in [{low}, {high}].')
    if 'measured_bias_nm' in data:
        bias = np.asarray(data['measured_bias_nm'], dtype=float)
        if bias.shape != (6,) or not np.isfinite(bias).all() or np.any(np.abs(bias) > MAX_BIAS_NM):
            raise ValueError(f'measured_bias_nm requires six values within ±{MAX_BIAS_NM} N·m.')
        if not isinstance(data.get('measured_bias_source'), str) or not data['measured_bias_source'].strip():
            raise ValueError('measured_bias_nm requires a measured_bias_source.')
    if 'measured_bias_points' in data:
        points = data['measured_bias_points']
        if not isinstance(points, list) or not 1 <= len(points) <= MAX_BIAS_POINTS:
            raise ValueError(f'measured_bias_points requires 1-{MAX_BIAS_POINTS} surveyed poses.')
        for point in points:
            q = np.asarray(point.get('q') if isinstance(point, dict) else None, dtype=float)
            bias = np.asarray(point.get('bias_nm'), dtype=float)
            if (q.shape != (3,) or not np.isfinite(q).all() or np.any(np.abs(q) > 2 * np.pi)
                    or bias.shape != (6,) or not np.isfinite(bias).all() or np.any(np.abs(bias) > MAX_BIAS_NM)):
                raise ValueError(f'Each measured bias point needs J1-J3 q and six bias values within ±{MAX_BIAS_NM} N·m.')
            if not isinstance(point.get('source'), str) or not point['source'].strip():
                raise ValueError('Each measured bias point needs a source (the holds it was measured from).')
        for name, low, high in [('measured_bias_kernel_rad', .05, 1.5), ('measured_bias_prior_weight', .001, 10)]:
            value = data.get(name)
            if type(value) not in (float, int) or not np.isfinite(value) or not low <= value <= high:
                raise ValueError(f'Invalid {name}.')
        if not isinstance(data.get('measured_bias_points_source'), str) or not data['measured_bias_points_source'].strip():
            raise ValueError('measured_bias_points requires a measured_bias_points_source.')
    if 'base_up_tilt_rad' in data or 'link_moment_corrections' in data:
        if not isinstance(data.get('gravity_fit_source'), str) or not data['gravity_fit_source'].strip():
            raise ValueError('Physical gravity corrections require a gravity_fit_source.')
    if 'base_up_tilt_rad' in data:
        tilt = np.asarray(data['base_up_tilt_rad'], dtype=float)
        if tilt.shape != (2,) or not np.isfinite(tilt).all() or np.any(np.abs(tilt) > MAX_BASE_TILT_RAD):
            raise ValueError(f'base_up_tilt_rad requires two values within ±{MAX_BASE_TILT_RAD} rad.')
    if 'link_moment_corrections' in data:
        corrections = data['link_moment_corrections']
        if not isinstance(corrections, dict) or not corrections:
            raise ValueError('link_moment_corrections requires a mapping of link names.')
        for name, value in corrections.items():
            moment = np.asarray(value, dtype=float)
            if (name not in ('link1', 'link2', 'link3', 'link4', 'link5', 'link6') or moment.shape != (3,)
                    or not np.isfinite(moment).all() or np.linalg.norm(moment) > MAX_LINK_MOMENT_KG_M):
                raise ValueError(f'link_moment_corrections: {name!r} needs a link1-link6 name and three '
                                 f'values (kg m) with norm <= {MAX_LINK_MOMENT_KG_M}.')
    for name, low, high in [('teaching_transition_s', .1, 3), ('arrival_tolerance_rad', .001, .015),
                            ('teaching_seconds', 1, 300)]:
        value = data.get(name)
        if type(value) not in (float, int) or not np.isfinite(value) or not low <= value <= high:
            raise ValueError(f'Invalid {name}.')
    if 'guide_excursion_rad' in data:
        value = data['guide_excursion_rad']
        if type(value) not in (float, int) or not np.isfinite(value) or not .05 <= value <= GUIDE_EXCURSION_MAX_RAD:
            raise ValueError(f'guide_excursion_rad must be within 0.05-{GUIDE_EXCURSION_MAX_RAD:g} rad.')


# Guide/teaching travel limit (2026-12-06). Hand guiding follows the measured pose,
# so a feedforward error has nothing but damping and friction to stop it: with a
# ~0.3-0.5 N·m J3 over-support (exposed when drive ripple was cancelled) the
# untouched forearm rose 14 -> 109 deg at ~7 deg/s until the support envelope
# tripped. J2-J4 (the joints gravity can drive; J1's axis is vertical, J5/J6 carry
# almost no load) may not move further than this from the anchor; past it the
# session holds stiffly at the measured pose. The anchor is where guiding (re)started
# and moves to wherever the arm has been still (within GUIDE_REST_RAD for
# GUIDE_REST_S): a hand pauses between moves, a feedforward runaway does not.
# Re-arming Guide or resuming gravity mode also re-anchors it. A backstop, not a
# substitute for the model. Loosened 2026-12-06 from 30 deg on all joints, which
# stopped normal hand teaching 9 times in 80 s (5 of them J1/J5).
GUIDE_EXCURSION_RAD = float(np.radians(45.))
GUIDE_EXCURSION_JOINTS = (1, 2, 3)
GUIDE_REST_RAD = float(np.radians(.25))
GUIDE_REST_S = 1.
GUIDE_EXCURSION_MAX_RAD = float(np.radians(90.))


class TeachingTransition:
    """Seeed example 9: blend gains/target, then follow measured position.

    Control behavior adapted from GravityCompensation at upstream revision
    131dcf2c252802be54903e3f14c3222e16ce4125; see gravity-support.md.
    Gravity remains supplied by this installation's isolated model worker.
    """
    def __init__(self, start, config, profile):
        self.start = np.asarray(start).copy()
        self.hold_kp, self.hold_kd = (np.asarray(config[key][:6]) for key in ('kp', 'kd'))
        self.kp, self.kd = (np.asarray(profile[key]) for key in ('teaching_kp', 'teaching_kd'))
        self.duration = profile['teaching_transition_s']
        self.excursion_limit = float(profile.get('guide_excursion_rad', GUIDE_EXCURSION_RAD))
        self.anchor = self.start[:6].copy()
        self._still_q, self._still_since = None, None

    def excursion(self, measured, now):
        """(joint number, degrees moved) for the J2-J4 joint furthest past the travel limit, else None.

        ``now`` is any monotonic time in seconds; the anchor follows the arm whenever it has rested."""
        q = np.asarray(measured, dtype=float)[:6]
        if self._still_q is None or np.max(np.abs(q - self._still_q)) > GUIDE_REST_RAD:
            self._still_q, self._still_since = q.copy(), now
        elif now - self._still_since >= GUIDE_REST_S:
            self.anchor = q.copy()
        joints = list(GUIDE_EXCURSION_JOINTS)
        moved = np.abs(q[joints] - self.anchor[joints])
        k = int(np.argmax(moved))
        return (joints[k] + 1, float(np.degrees(moved[k]))) if moved[k] > self.excursion_limit else None

    def update(self, elapsed, measured):
        u = np.clip(elapsed / self.duration, 0., 1.)
        blend = u * u * (3. - 2. * u)
        target = self.start + blend * (np.asarray(measured) - self.start)
        return (target, self.hold_kp + blend * (self.kp - self.hold_kp),
                self.hold_kd + blend * (self.kd - self.hold_kd), bool(u >= 1.))


# Damping of the live-guard TCP force map (m). The live design's ~1e-3 m never
# regularised the real arm (folded Home has sigma_min ~0.053 m; wrist poses with
# J5 near ±pi/2 reach ~0.004 m), so model residuals of a few tenths of a N·m read
# as 12-20 N phantom TCP force near folded Home and up to ~18 N near singular
# poses. 0.04 m caps the gain at 1/(2*damping) = 12.5 N per N·m. In directions
# whose singular value sigma is about the damping or smaller, a true TCP force
# reads scaled by sigma^2 / (sigma^2 + damping^2): about 64% at folded Home and
# about 92% at the median workspace sigma_min (0.137 m). The per-joint floors and
# rated ceilings are unchanged and remain the detector in those directions.
FORCE_MAP_DAMPING_M = 0.04


class GravityModel:
    """Use RobotModel FK and joint axes, with a virtual-work gravity sum."""
    def __init__(self, model, profile):
        validate_profile(profile)
        if model.tool != 'wingman':
            raise ValueError('Wingman gravity must not use gripper geometry.')
        self.model, self.profile = model, profile
        from .tool_loads import require_carried_load
        scene = getattr(model, 'tool_scene', None)
        require_carried_load(scene)
        root = robot_root('wingman', scene)
        self.joints = {j.get('name'): j for j in root.findall('joint')}
        parents = {j.find('child').get('link'): j for j in self.joints.values()}
        self.loads = []
        for link in root.findall('link'):
            name = link.get('name')
            if name in ('base_link', 'tool_holder', 'docked_tool', 'tool_tcp'):
                continue
            if name in profile['loads']:
                mass, com = profile['loads'][name]['mass_kg'], profile['loads'][name]['com_m']
            else:
                inertial = link.find('inertial')
                if inertial is None:
                    raise ValueError(f'Missing gravity mass for {name}.')
                mass = float(inertial.find('mass').get('value'))
                com = np.fromstring(inertial.find('origin').get('xyz', '0 0 0'), sep=' ')
            upstream, current = [], name
            while current in parents:
                joint = parents[current]
                if joint.get('name') in NAMES[:6]:
                    upstream.append(NAMES.index(joint.get('name')))
                current = joint.find('parent').get('link')
            self.loads.append((name, mass, np.asarray(com), upstream))
        self.up = up_vector(profile)
        corrections = profile.get('link_moment_corrections', {})
        self.moments = [(name, np.asarray(corrections[name], dtype=float), upstream)
                        for name, _, _, upstream in self.loads if name in corrections]
        if len(self.moments) != len(corrections):
            raise ValueError('link_moment_corrections names a link outside this gravity chain.')

    def _evaluate(self, q, jacobian, coupling=None):
        frames = self.model.state(q).link_transforms
        axes, origins = [], []
        for name in NAMES[:6]:
            joint = self.joints[name]
            frame = frames[joint.find('child').get('link')]
            axes.append(frame.rotation() @ np.fromstring(joint.find('axis').get('xyz'), sep=' '))
            origins.append(frame.translation())
        effort = np.zeros(6)
        energy = 0.
        up = self.up
        for name, mass, com, upstream in self.loads:
            frame = frames[name]
            point = frame.translation() + frame.rotation() @ com
            support = 9.81 * mass * up
            energy += mass * 9.81 * np.dot(point, up)
            for i in upstream:
                effort[i] += np.dot(axes[i], np.cross(point - origins[i], support))
        for name, moment, upstream in self.moments:
            # A first mass moment m*c: its weight acts at no single point, so the
            # torque about every upstream axis is the same moment x support.
            arm = frames[name].rotation() @ moment
            energy += 9.81 * np.dot(arm, up)
            for i in upstream:
                effort[i] += np.dot(axes[i], np.cross(arm, 9.81 * up))
        if not np.isfinite(effort).all():
            raise ValueError('Non-finite gravity result.')
        if not jacobian:
            return effort, energy, None
        # Same frames as the gravity sum: no extra FK. All six joints are revolute
        # and upstream of the TCP, so column i = axis_i x (p_tcp - origin_i).
        if coupling is not None:
            frame = frames['wingman_tcp']
            coupling.update(xyz=frame.translation().tolist(), rotation=frame.rotation().tolist())
        tcp = frames['wingman_tcp' if jacobian == 'coupling' else self.model.tcp_link].translation()
        matrix = np.column_stack([np.cross(axes[i], tcp - origins[i]) for i in range(6)])
        if not np.isfinite(matrix).all():
            raise ValueError('Non-finite TCP Jacobian.')
        if jacobian == 'coupling':
            matrix = np.vstack((matrix, np.asarray(axes).T))
        return effort, energy, matrix

    def evaluate_coupling(self, q):
        """Rigid support and six-row geometric Jacobian at the mating center."""
        return self._evaluate(q, 'coupling')

    def evaluate(self, q):
        """Return (support torque list[6] in N·m, potential energy in J) at model q."""
        effort, energy, _ = self._evaluate(q, False)
        return effort.tolist(), float(energy)

    def evaluate_with_jacobian(self, q, *, coupling=None):
        """Return (support torque list[6] N·m, energy J, TCP Jacobian ndarray (3, 6)).

        The Jacobian is the translational velocity Jacobian (m/rad) of the model's
        TCP point (``model.tcp_link`` origin, the point ``model.tcp_pose(q)`` reports
        with no tool offset) in the robot base frame, model coordinates, J1-J6.
        """
        effort, energy, matrix = self._evaluate(q, True, coupling)
        return effort.tolist(), float(energy), matrix

    @staticmethod
    def force_map(jacobian, damping=FORCE_MAP_DAMPING_M):
        """P (3, 6), 1/m, such that f_tcp ≈ P @ tau_ext[:6].

        tau = J^T f maps a TCP force f (N, base frame, the force the TCP exerts on
        its surroundings) to motor torques (N·m, model coordinates). This is the
        damped least-squares inverse f = (J J^T + damping^2 I)^-1 J tau; damping is
        in metres (the units of J). See FORCE_MAP_DAMPING_M for what it trades.
        """
        jacobian = np.asarray(jacobian, dtype=float)
        if jacobian.shape != (3, 6):
            raise ValueError('Force map needs a 3x6 Jacobian.')
        return np.linalg.solve(jacobian @ jacobian.T + damping ** 2 * np.eye(3), jacobian)


class EndpointAccuracy:
    """Record measured waypoint error without changing sequence timing or commands.

    Intermediate reports use the feedback at the first tick reaching that planned
    endpoint. The final report refreshes during the powered hold as the arm settles.
    These are encoder diagnostics, not a claim of physical TCP accuracy.
    """
    def __init__(self, plan, profile):
        from .planning import sample_plan_state
        self.tolerance = profile['arrival_tolerance_rad']
        endpoints = list(plan.get('segments', []))
        if not endpoints or endpoints[-1]['end'] != plan['duration']:
            endpoints.append({'end': plan['duration'], 'name': 'Final pose'})
        self.endpoints = [(step.get('name', f'Step {i+1}'), step['end'],
                           sample_plan_state(plan, step['end'])[0])
                          for i, step in enumerate(endpoints)]
        self.completed = []

    def _report(self, index, elapsed, measured, settled):
        name, end, target = self.endpoints[index]
        error = np.asarray(measured)[:6] - target[:6]
        worst = int(np.argmax(np.abs(error)))
        return {'name': name, 'step': index + 1, 'endpoint_time_s': end,
                'observed_time_s': elapsed, 'target': target.tolist(),
                'measured': list(measured), 'error_rad': error.tolist(),
                'max_error_rad': float(abs(error[worst])), 'worst_joint': worst + 1,
                'within_tolerance': bool(np.all(np.abs(error) <= self.tolerance)),
                'settled': bool(settled), 'final': index == len(self.endpoints) - 1}

    def update(self, elapsed, measured, settled):
        while len(self.completed) < len(self.endpoints):
            index = len(self.completed)
            if elapsed < self.endpoints[index][1]:
                break
            self.completed = [*self.completed, self._report(index, elapsed, measured, settled)]
        if len(self.completed) == len(self.endpoints):
            self.completed = [*self.completed[:-1],
                              self._report(len(self.endpoints)-1, elapsed, measured, settled)]
        return {'tolerance_rad': self.tolerance, 'endpoints': self.completed}
