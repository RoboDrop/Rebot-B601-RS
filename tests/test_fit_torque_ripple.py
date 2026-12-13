"""scripts/fit_torque_ripple.py recovers a known ripple from a synthetic sweep trace."""
import hashlib
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

from rebot_planner.hardware import ripple_feedforward, torque_ripple_spec
from rebot_planner.model import ROOT

TRUE = [  # (unsigned, signed) per joint: the drive ripple to recover
    ([-.03, -.23, .01, .014, -.002, .007], [.03, -.008, .012, -.005, -.008, .002]),
    ([-.14, -.13, .009, -.002, 0., .002], [.033, -.019, -.012, .012, -.002, .009]),
    ([-.088, -.19, -.028, -.009, -.012, -.007], [.079, -.026, .023, -.031, .002, -.006]),
]


def synthetic_trace(profile, digest, hz=200, kp=150.):
    """J1-J3 sweeps of +-0.3 rad at ~0.2 rad/s; the servo supplies whatever ripple the sent feedforward did not."""
    spec = torque_ripple_spec(profile)
    true_spec = torque_ripple_spec({**profile, 'torque_ripple': {**profile['torque_ripple'], 'joints': [
        {'unsigned_nm': u, 'signed_nm': s} for u, s in TRUE]}})
    rows, segments, t0 = [], [], 0.
    base = np.array([-.8, 1.37, .95, -1., 0., -1.8, 0.])
    for joint in range(3):
        for n, (a, b) in enumerate([(0., .3), (.3, -.3), (-.3, .3), (.3, 0.)]):
            duration = abs(b - a) / .2 + .8
            segments.append({'name': f'J{joint + 1} sweep {n + 1}', 'start': t0, 'end': t0 + duration})
            for t in np.arange(0, duration, 1 / hz):
                u = t / duration
                s = 35 * u**4 - 84 * u**5 + 70 * u**6 - 20 * u**7
                ds = (140 * u**3 * (1 - u)**3) / duration
                q, v = base.copy(), np.zeros(7)
                q[joint] += a + (b - a) * s
                v[joint] = (b - a) * ds
                need = ripple_feedforward(true_spec, q, v)[joint]
                sent = ripple_feedforward(spec, q, v)[joint]
                actual = q.copy()
                actual[joint] -= (need - sent) / kp
                rows.append({'phase': 'motion', 'trajectory_time': t0 + t, 'desired_position': q.tolist(),
                             'actual_position': actual.tolist(), 'desired_velocity': v.tolist()})
            t0 += duration
    return {'control_hz': hz, 'samples': rows, 'plan': {'segments': segments},
            'hardware': {'kp': [kp] * 7, 'kd': [0.] * 7}, 'software': {'hardware_config_sha256': digest}}


class FitTorqueRippleTests(unittest.TestCase):
    def test_recovers_the_drive_ripple_whatever_feedforward_was_sent(self):
        profile = json.loads((ROOT / 'config/hardware.example.json').read_text())
        profile['torque_ripple'] = {'cycles_per_rev': 126, 'harmonics': 3, 'model_offset': profile['model_offset'][:3],
                                    'joints': [{'unsigned_nm': [.1, 0, 0, 0, 0, 0], 'signed_nm': [0] * 6}] * 3}
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            raw = json.dumps(profile).encode()
            (folder / 'profile.json').write_bytes(raw)
            trace = synthetic_trace(profile, hashlib.sha256(raw).hexdigest())
            (folder / 'trace.json').write_text(json.dumps(trace))
            result = subprocess.run([sys.executable, str(ROOT / 'scripts/fit_torque_ripple.py'),
                                     '--trace', str(folder / 'trace.json'), '--profile', str(folder / 'profile.json'),
                                     '--out', str(folder / 'out')], capture_output=True, text=True, cwd=ROOT)
            self.assertEqual(result.returncode, 0, result.stderr)
            block = json.loads((folder / 'out/torque_ripple.json').read_text())
            for fitted, (unsigned, signed) in zip(block['joints'], TRUE):
                np.testing.assert_allclose(fitted['unsigned_nm'][:2], unsigned[:2], atol=.01)
                np.testing.assert_allclose(fitted['signed_nm'][:2], signed[:2], atol=.01)
            # A trace from another profile is refused.
            (folder / 'other.json').write_text(json.dumps({**profile, 'kp': [1] * 7}))
            refused = subprocess.run([sys.executable, str(ROOT / 'scripts/fit_torque_ripple.py'),
                                      '--trace', str(folder / 'trace.json'), '--profile', str(folder / 'other.json'),
                                      '--out', str(folder / 'out2')], capture_output=True, text=True, cwd=ROOT)
            self.assertNotEqual(refused.returncode, 0)
            self.assertIn('ran with hardware profile', refused.stderr + refused.stdout)
            # Moving samples need no named sweep segments, and traces may come from different profiles.
            other = {**profile, 'kp': [1] * 7, 'torque_ripple': {**profile['torque_ripple'], 'joints': [
                {'unsigned_nm': [0, .1, 0, 0, 0, 0], 'signed_nm': [0] * 6}] * 3}}
            raw2 = json.dumps(other).encode()
            (folder / 'other.json').write_bytes(raw2)
            second = synthetic_trace(other, hashlib.sha256(raw2).hexdigest())
            second['plan']['segments'] = [{**g, 'name': 'Delta XYZ'} for g in second['plan']['segments']]
            (folder / 'second.json').write_text(json.dumps(second))
            mixed = subprocess.run([sys.executable, str(ROOT / 'scripts/fit_torque_ripple.py'),
                                    '--trace', str(folder / 'trace.json'), '--trace', str(folder / 'second.json'),
                                    '--profile', str(folder / 'profile.json'), '--profile', str(folder / 'other.json'),
                                    '--samples', 'moving', '--out', str(folder / 'out3')], capture_output=True, text=True, cwd=ROOT)
            self.assertEqual(mixed.returncode, 0, mixed.stderr)
            block = json.loads((folder / 'out3/torque_ripple.json').read_text())
            for fitted, (unsigned, signed) in zip(block['joints'], TRUE):
                np.testing.assert_allclose(fitted['unsigned_nm'][:2], unsigned[:2], atol=.01)
                np.testing.assert_allclose(fitted['signed_nm'][:2], signed[:2], atol=.01)


if __name__ == '__main__':
    unittest.main()
