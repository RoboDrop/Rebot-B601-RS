"""Gravity model for the existing isolated geometry worker; never imports CAN.

Only static mass/COM data are needed. This does not use gripper inertials for
Wingman, infer material density from STL, or treat nominal CAD as calibration.
"""
from copy import deepcopy
import hashlib
import json

import numpy as np

from .model import ROOT, URDF, NAMES, robot_root


def identity(config):
    """Identify the loaded geometry, mapping and controller for trace/restart checks."""
    config = {**config, 'control_hz': config.get('control_hz', 50)}
    files = [URDF, ROOT / 'public/robot/joint_profile.json',
             ROOT / 'public/robot/tools/wingman/assembly.urdf',
             ROOT / 'public/robot/tools/wingman/manifest.json',
             ROOT / 'public/robot/tools/wingman/attachments/manifest.json']
    files += [ROOT / 'rebot_planner' / name for name in
              ('gravity.py', 'hardware.py', 'model.py', 'collision_monitor.py', 'command_limits.py', 'tool_loads.py')]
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
# static torque survey. Bounded so a bad fit cannot become a large push.
MAX_BIAS_NM = 1.5


MAX_BIAS_POINTS = 64


def gravity_bias(profile, q=None):
    """Per-joint support added to model gravity (zero when not measured).

    A constant measured_bias_nm plus, when q is given, a Gaussian-weighted
    interpolation of measured residuals at surveyed J1-J3 poses. The prior
    weight fades the interpolated term back to zero away from surveyed poses.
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
    return bias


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
    for name, low, high in [('max_effort_nm', .01, 12), ('effort_slew_nm_s', .01, 20),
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
        for name, low, high in [('measured_bias_kernel_rad', .05, 1.5), ('measured_bias_prior_weight', .001, 10)]:
            value = data.get(name)
            if type(value) not in (float, int) or not np.isfinite(value) or not low <= value <= high:
                raise ValueError(f'Invalid {name}.')
        if not isinstance(data.get('measured_bias_points_source'), str) or not data['measured_bias_points_source'].strip():
            raise ValueError('measured_bias_points requires a measured_bias_points_source.')
    for name, low, high in [('teaching_transition_s', .1, 3), ('arrival_tolerance_rad', .001, .015),
                            ('teaching_seconds', 1, 300)]:
        value = data.get(name)
        if type(value) not in (float, int) or not np.isfinite(value) or not low <= value <= high:
            raise ValueError(f'Invalid {name}.')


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

    def update(self, elapsed, measured):
        u = np.clip(elapsed / self.duration, 0., 1.)
        blend = u * u * (3. - 2. * u)
        target = self.start + blend * (np.asarray(measured) - self.start)
        return (target, self.hold_kp + blend * (self.kp - self.hold_kp),
                self.hold_kd + blend * (self.kd - self.hold_kd), bool(u >= 1.))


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

    def evaluate(self, q):
        frames = self.model.state(q).link_transforms
        axes, origins = [], []
        for name in NAMES[:6]:
            joint = self.joints[name]
            frame = frames[joint.find('child').get('link')]
            axes.append(frame.rotation() @ np.fromstring(joint.find('axis').get('xyz'), sep=' '))
            origins.append(frame.translation())
        effort = np.zeros(6)
        energy = 0.
        for name, mass, com, upstream in self.loads:
            frame = frames[name]
            point = frame.translation() + frame.rotation() @ com
            support = np.array([0., 0., 9.81 * mass])
            energy += mass * 9.81 * point[2]
            for i in upstream:
                effort[i] += np.dot(axes[i], np.cross(point - origins[i], support))
        if not np.isfinite(effort).all():
            raise ValueError('Non-finite gravity result.')
        return effort.tolist(), float(energy)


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
