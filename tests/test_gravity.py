"""Offline checks only. Synthetic tool masses are not commissioning evidence."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from rebot_planner.gravity import GravityModel, EndpointAccuracy, TeachingTransition, load_profile, gravity_bias, validate_profile
from rebot_planner.collision_monitor import CollisionMonitor, GravityPoseLag
from rebot_planner.model import ROOT, HOME, RobotModel


def profile(config=None):
    data = json.loads((ROOT / 'config/gravity.example.json').read_text())
    data['loads']['link6'].update(mass_kg=.4, com_m=[.01, -.008, .025], source='Synthetic test load')
    if config is not None:
        data['tool_manifest_sha256'] = json.loads((ROOT / 'config/gravity.wingman.json').read_text())['tool_manifest_sha256']
    return data


class GravityTests(unittest.TestCase):
    def test_support_is_potential_energy_gradient_with_cad_offsets_and_payload(self):
        data = profile()
        data['loads']['wingman_tcp'].update(mass_kg=.3, com_m=[.015, .02, .04])
        gravity = GravityModel(RobotModel(tool='wingman'), data)
        rng = np.random.default_rng(51)
        for _ in range(8):
            q = np.r_[rng.uniform(-.3, .3, 6), 0.]
            effort, _ = gravity.evaluate(q)
            gradient = []
            for j in range(6):
                delta = np.zeros(7); delta[j] = 1e-6
                gradient.append((gravity.evaluate(q + delta)[1] - gravity.evaluate(q - delta)[1]) / 2e-6)
            np.testing.assert_allclose(effort, gradient, atol=1e-7)
        with self.assertRaisesRegex(ValueError, 'gripper'):
            GravityModel(RobotModel(), data)

    def test_tilt_and_link_moments_stay_energy_gradients_and_default_is_unchanged(self):
        model = RobotModel(tool='wingman')
        base = profile()
        plain = GravityModel(model, base)
        level = GravityModel(model, {**base, 'base_up_tilt_rad': [0., 0.], 'gravity_fit_source': 'test'})
        corrected = GravityModel(model, {**base, 'base_up_tilt_rad': [.02, -.03], 'gravity_fit_source': 'test',
                                         'link_moment_corrections': {'link4': [.03, -.01, .005],
                                                                     'link3': [-.01, .02, 0.]}})
        rng = np.random.default_rng(7)
        for _ in range(6):
            q = np.r_[rng.uniform(-.4, .4, 6), 0.]
            np.testing.assert_array_equal(level.evaluate(q)[0], plain.evaluate(q)[0])
            effort, _ = corrected.evaluate(q)
            gradient = []
            for j in range(6):
                delta = np.zeros(7); delta[j] = 1e-6
                gradient.append((corrected.evaluate(q + delta)[1] - corrected.evaluate(q - delta)[1]) / 2e-6)
            np.testing.assert_allclose(effort, gradient, atol=1e-7)
            self.assertGreater(np.max(np.abs(np.subtract(effort, plain.evaluate(q)[0]))), 1e-3)
        # A level base never loads J1; a tilted one does, depending on J1.
        q = np.r_[0., .8, .9, 0., 0., 0., 0.]
        self.assertAlmostEqual(plain.evaluate(q)[0][0], 0., places=9)
        tilted = GravityModel(model, {**base, 'base_up_tilt_rad': [.02, 0.], 'gravity_fit_source': 'test'})
        self.assertGreater(abs(tilted.evaluate(q)[0][0]), 1e-3)

    def test_physical_corrections_are_bounded_and_sourced(self):
        from rebot_planner.gravity import validate_profile
        data = profile()
        validate_profile({**data, 'base_up_tilt_rad': [.01, 0.], 'gravity_fit_source': 'fit report'})
        validate_profile({**data, 'link_moment_corrections': {'link4': [.04, 0., 0.]}, 'gravity_fit_source': 'fit'})
        for bad in ({'base_up_tilt_rad': [.01, 0.]},
                    {'base_up_tilt_rad': [.06, 0.], 'gravity_fit_source': 'x'},
                    {'base_up_tilt_rad': [.01], 'gravity_fit_source': 'x'},
                    {'link_moment_corrections': {'link4': [.06, 0., 0.]}, 'gravity_fit_source': 'x'},
                    {'link_moment_corrections': {'base_link': [.01, 0., 0.]}, 'gravity_fit_source': 'x'},
                    {'link_moment_corrections': {}, 'gravity_fit_source': 'x'}):
            with self.assertRaises(ValueError):
                validate_profile({**data, **bad})

    def test_installed_profile_supports_j4_where_guide_mode_drifted(self):
        """2026-12-06: Guide mode (target follows the measured pose) let J4 sink 16 deg near the fold because
        the model under-supported it by ~0.5 N m. The installed link4 correction must match the measured
        two-sided J4 holding torque at the fold and across the J4 sweep; the uncorrected model must not."""
        evidence = json.loads((ROOT / 'docs/hardware/gravity-distal-fit-2026-12-06.json').read_text())
        installed = json.loads((ROOT / 'config/gravity.wingman.json').read_text())
        plain = {k: v for k, v in installed.items()
                 if k not in ('link_moment_corrections', 'base_up_tilt_rad', 'gravity_fit_source')}
        model = RobotModel(tool='wingman')
        corrected, uncorrected = GravityModel(model, installed), GravityModel(model, plain)
        checked = [h for h in evidence['holds'] if h['name'].startswith(('nearHome', 'J4'))]
        self.assertGreaterEqual(len(checked), 8)
        new_error, old_error = [], []
        for hold in checked:
            q = hold['q_act'] + [0.]
            base = uncorrected.evaluate(q)[0][3]
            measured = base + hold['residual_nm_j1_j6'][3]
            new_error.append(corrected.evaluate(q)[0][3] + gravity_bias(installed, q)[3] - measured)
            old_error.append(base - measured)
        self.assertLess(max(map(abs, new_error)), .3, new_error)
        self.assertLess(np.sqrt(np.mean(np.square(new_error))), .2)
        near_level = [e for e, h in zip(old_error, checked) if abs(h['q_act'][3]) < .1]
        self.assertGreater(min(abs(e) for e in near_level), .4)  # the drift the old model allowed

    def test_missing_loads_wrong_assembly_and_payloads_are_blocked_without_a_paper_certificate(self):
        config = json.loads((ROOT / 'config/hardware.example.json').read_text())
        config['tool'] = 'wingman'
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'gravity.json'
            payload = profile(config)
            payload['loads']['wingman_tcp']['mass_kg'] = .1
            cases = [json.loads((ROOT / 'config/gravity.example.json').read_text()), profile(),
                     payload,
                     {**profile(config), 'tool_manifest_sha256': 'wrong'},
                     {**profile(config), 'max_effort_nm': [float('nan')]*6},
                     {**profile(config), 'max_effort_nm': [11., 11., 11., 5., 5., 5.1]},
                     {**profile(config), 'teaching_kd': [0]*6},
                     {**profile(config), 'loads': {'link6': None, 'wingman_tcp': {}}}]
            for data in cases:
                path.write_text(json.dumps(data))
                self.assertFalse(load_profile(path, config)[1]['ready'])
            path.write_text(json.dumps(profile(config)))
            self.assertTrue(load_profile(path, config)[1]['ready'])
            config['tool'] = 'gripper'
            self.assertFalse(load_profile(path, config)[1]['ready'])
        self.assertFalse(load_profile(None, config)[1]['configured'])
        self.assertFalse(load_profile('auto', config)[1]['configured'])
        config['tool'] = 'wingman'
        data, state = load_profile('auto', config)
        self.assertTrue(state['ready'])
        self.assertTrue(state['estimated'])
        self.assertEqual(state['load_kg'], .21)
        self.assertNotIn('qualified', data)

    def test_measured_bias_is_optional_bounded_and_sourced(self):
        config = json.loads((ROOT / 'config/hardware.example.json').read_text())
        config['tool'] = 'wingman'
        self.assertEqual(gravity_bias(profile(config)).tolist(), [0.] * 6)
        self.assertEqual(gravity_bias(None).tolist(), [0.] * 6)
        good = {**profile(config), 'measured_bias_nm': [0, -.8, .74, 0, 0, 0], 'measured_bias_source': 'survey'}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'gravity.json'
            for bad in ({**good, 'measured_bias_source': ' '}, {**good, 'measured_bias_nm': [0, 2, 0, 0, 0, 0]},
                        {**good, 'measured_bias_nm': [0, .1, 0]}, {**good, 'measured_bias_nm': [float('nan')] + [0] * 5}):
                path.write_text(json.dumps(bad))
                self.assertFalse(load_profile(path, config)[1]['ready'])
            path.write_text(json.dumps(good))
            data, status = load_profile(path, config)
            self.assertTrue(status['ready'], status['reason'])
            self.assertEqual(gravity_bias(data).tolist(), [0, -.8, .74, 0, 0, 0])

    def test_surveyed_bias_points_interpolate_and_fade_to_constant(self):
        config = {'tool': 'wingman', 'kp': [50]*7}
        points = [{'q': [0, .8, .9], 'bias_nm': [0, -1, .2, 0, 0, 0], 'source': 'test hold A'},
                  {'q': [.8, 1.4, 1.1], 'bias_nm': [0, .1, .4, 0, 0, 0], 'source': 'test hold B'}]
        good = {**profile(config), 'measured_bias_nm': [0, 0, .74, 0, 0, 0], 'measured_bias_source': 'survey',
                'measured_bias_points': points, 'measured_bias_kernel_rad': .3, 'measured_bias_prior_weight': .05,
                'measured_bias_points_source': 'two-direction survey'}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'gravity.json'
            for bad in ({**good, 'measured_bias_points_source': ''}, {**good, 'measured_bias_kernel_rad': 0},
                        {**good, 'measured_bias_points': [{'q': [0, 0], 'bias_nm': [0] * 6, 'source': 'x'}]},
                        {**good, 'measured_bias_points': [{'q': [0, 0, 0], 'bias_nm': [0, 2, 0, 0, 0, 0], 'source': 'x'}]},
                        # Every surveyed point names the holds it came from.
                        {**good, 'measured_bias_points': [points[0], {k: v for k, v in points[1].items() if k != 'source'}]},
                        {**good, 'measured_bias_points': [points[0], {**points[1], 'source': '  '}]}):
                path.write_text(json.dumps(bad))
                self.assertFalse(load_profile(path, config)[1]['ready'])
            path.write_text(json.dumps(good))
            data, status = load_profile(path, config)
            self.assertTrue(status['ready'], status['reason'])
        at_point = gravity_bias(data, [0, .8, .9, 0, 0, 0, 0])
        self.assertAlmostEqual(at_point[1], -0.95, delta=.01)              # nearly the measured value
        far = gravity_bias(data, [-2.5, 2.5, .2, 0, 0, 0, 0])
        np.testing.assert_allclose(far, [0, 0, .74, 0, 0, 0], atol=1e-6)    # fades back to the constant bias
        np.testing.assert_allclose(gravity_bias(data), [0, 0, .74, 0, 0, 0])  # no pose: constant only

    def test_installed_wingman_profile_validates(self):
        from rebot_planner.gravity import validate_profile
        validate_profile(json.loads((ROOT / 'config/gravity.wingman.json').read_text()))

    def test_installed_profile_has_no_folded_home_contact_point(self):
        # Park readings at folded Home are the applied bias plus the servo push into the stop
        # (docs/hardware/gravity-refit-2026-12-03.json folded_home), so they must not become a bias target.
        from rebot_planner.gravity import validate_profile
        data = json.loads((ROOT / 'config/gravity.wingman.json').read_text())
        validate_profile(data)
        home = np.asarray(json.loads((ROOT / 'public/robot/joint_profile.json').read_text())['home_reference']['q'][:6], float)
        points = data.get('measured_bias_points', [])  # none since the 2026-12-06 link4 refit
        for point in points:
            self.assertGreater(np.linalg.norm(np.asarray(point['q'][:3]) - home[:3]), .05, point['pose'])
            self.assertNotIn('contact rest', (point['pose'] + point['source']).lower())
        # J2 support at Home comes from the neighbouring measured holds: it rises monotonically towards
        # nearHome2 and varies smoothly with J1 at the fold (no stop-preload bump that leaks into free space).
        near2 = np.array([-.06, .06, .07])
        path = []
        for t in np.linspace(0, 1, 9):
            q = home.copy(); q[:3] = home[:3] + t * (near2 - home[:3])
            path.append(gravity_bias(data, q)[1])
        if points:
            self.assertTrue(np.all(np.diff(path) > 0), np.round(path, 3))
        else:  # a constant bias: nothing at the fold can bump the support
            np.testing.assert_allclose(path, path[0])
        self.assertLess(path[-1] - path[0], .4)
        j1 = []
        for d in np.linspace(-.3, .3, 25):
            q = home.copy(); q[0] += d
            j1.append(gravity_bias(data, q)[1])
        self.assertLess(np.max(np.abs(np.diff(j1))) / (.6 / 24), 3., np.round(j1, 3))   # N m/rad
        self.assertLess(max([abs(v) for p in points for v in p['bias_nm']] + list(map(abs, data['measured_bias_nm']))), 1.)

    def test_seeed_transition_blends_target_and_gains_over_half_second(self):
        config = {'kp': [150]*7, 'kd': [10]*7}
        transition = TeachingTransition(np.zeros(7), config, profile())
        q = np.r_[np.ones(6)*.05, 0.]
        for elapsed, blend in [(0., 0.), (.125, .15625), (.25, .5), (.5, 1.)]:
            target, kp, kd, ready = transition.update(elapsed, q)
            np.testing.assert_allclose(target, q * blend)
            np.testing.assert_allclose(kp, 150 + blend * (15-150))
            np.testing.assert_allclose(kd, 10 + blend * (2.5-10))
            self.assertEqual(ready, elapsed >= .5)

    def test_travel_limit_covers_j2_to_j4_reanchors_at_rest_and_is_bounded(self):
        config = {'kp': [150]*7, 'kd': [10]*7}
        transition = TeachingTransition(np.zeros(7), config, profile())
        self.assertAlmostEqual(transition.excursion_limit, np.radians(45))
        q = np.zeros(7); q[2] = np.radians(44)
        self.assertIsNone(transition.excursion(q, 0.))
        q[2] = np.radians(46); q[4] = -np.radians(10)
        joint, deg = transition.excursion(q, .02)
        self.assertEqual(joint, 3); self.assertAlmostEqual(deg, 46, places=6)
        # J1, J5 and J6 carry no gravity runaway risk: never limited.
        free = TeachingTransition(np.zeros(7), config, profile())
        self.assertIsNone(free.excursion(np.r_[np.radians([170, 0, 0, 0, 120, 300]), 0.], 0.))
        # A continuous creep (never resting) is stopped once it passes the limit...
        creep = TeachingTransition(np.zeros(7), config, profile())
        stops = [creep.excursion(np.r_[0, 0, np.radians(7 * t), 0, 0, 0, 0], t) for t in np.arange(0, 10, .02)]
        first = next(i for i, s in enumerate(stops) if s is not None) * .02
        self.assertAlmostEqual(first * 7, 45, delta=.5)
        # ...but a hand that pauses for a second re-anchors, so 40 + 40 deg is allowed.
        hand = TeachingTransition(np.zeros(7), config, profile())
        t, results = 0., []
        for target in (40, 80):
            for _ in range(100):
                t += .02
                results.append(hand.excursion(np.r_[0, np.radians(target), 0, 0, 0, 0, 0], t))
        self.assertTrue(all(r is None for r in results))
        narrow = {**profile(), 'guide_excursion_rad': .2}
        self.assertEqual(TeachingTransition(np.zeros(7), config, narrow).excursion_limit, .2)
        for bad in (0.01, 2.0, 'x'):
            with self.assertRaisesRegex(ValueError, 'guide_excursion_rad'):
                validate_profile({**profile(), 'guide_excursion_rad': bad})

    def test_seeed_teaching_target_follows_motion_instead_of_latching_home(self):
        config = {'kp': [150]*7, 'kd': [10]*7}
        transition = TeachingTransition(np.zeros(7), config, profile())
        for elapsed in [.5, 1., 3., 10.]:
            q = np.r_[np.ones(6)*elapsed*.05, 0.]
            target, kp, kd, ready = transition.update(elapsed, q)
            np.testing.assert_allclose(target, q)
            np.testing.assert_allclose(kp, [15]*6)
            np.testing.assert_allclose(kd, [2.5]*6)
            self.assertTrue(ready)

    def test_existing_worker_computes_gravity_and_rejects_old_or_distant_results(self):
        # Retained folded reference already checked by the collision tests.
        q = [.036389431450515985, -.007925568672362715, -.010482193101779558,
             .0008436493517365307, -.012578641122672707, -2.670624751597643, 0.]
        monitor = CollisionMonitor([], lambda: None, tool='wingman', gravity_profile=profile())
        try:
            monitor.initial(q, lambda: None)
            expected = GravityModel(RobotModel(tool='wingman'), profile()).evaluate(q)[0]
            # Model construction above is deliberately outside the live owner.
            with patch('rebot_planner.collision_monitor.time.monotonic', return_value=monitor.gravity.latest_at + .01):
                np.testing.assert_allclose(monitor.gravity_effort(q), expected)
                displaced = list(q); displaced[1] += .04
                with self.assertRaisesRegex(GravityPoseLag, 'fell behind'):
                    monitor.gravity_effort(displaced)
            with patch('rebot_planner.collision_monitor.time.monotonic', return_value=monitor.gravity.latest_at + .251):
                with self.assertRaisesRegex(RuntimeError, 'stale'):
                    monitor.gravity_effort(q)
        finally:
            monitor.close()

    def test_jog_keeps_gravity_support_at_a_pose_with_model_intersection(self):
        q=[.03638943145,-.00792556867,-.0104821931,.00084364935,-.11257864112,-2.67062475,0.]
        model=RobotModel(tool='wingman')
        self.assertIsNotNone(model.collision_report(q))
        expected=GravityModel(model,profile()).evaluate(q)[0]
        monitor=CollisionMonitor([],lambda:None,tool='wingman',gravity_profile=profile(),check_collisions=False)
        self.addCleanup(monitor.close)
        monitor.initial(q,lambda:None)
        np.testing.assert_allclose(monitor.gravity_effort(q),expected)
        monitor.check(q)
        monitor.gravity._wait(5,lambda:None)
        np.testing.assert_allclose(monitor.gravity_effort(q),expected)

    def test_accuracy_reports_every_waypoint_without_a_synthetic_start_gate(self):
        q = np.r_[HOME[:6], 0.]
        other = q.copy(); other[0] += .1
        plan = {'duration': 2., 'interpolation': 'septic',
                'segments': [{'name': 'Out', 'end': 1.}, {'name': 'Back', 'end': 2.}],
                'pieces': [{'start': 0., 'end': 1., 'q0': q, 'q1': other},
                           {'start': 1., 'end': 2., 'q0': other, 'q1': q}]}
        accuracy = EndpointAccuracy(plan, profile())
        self.assertEqual(accuracy.update(0., q, True)['endpoints'], [])
        self.assertEqual(accuracy.update(.5, q, False)['endpoints'], [])
        biased = other.copy(); biased[1] += .0073
        first = accuracy.update(1., biased, False)['endpoints'][0]
        self.assertEqual(first['name'], 'Out')
        self.assertEqual(first['worst_joint'], 2)
        self.assertAlmostEqual(first['max_error_rad'], .0073)
        self.assertFalse(first['within_tolerance'])
        self.assertFalse(first['settled'])
        final = accuracy.update(2., q, True)['endpoints']
        self.assertEqual(len(final), 2)
        self.assertEqual(final[0], first)
        self.assertTrue(final[1]['within_tolerance'])
        self.assertTrue(final[1]['final'])
        # Exported snapshots cannot change when the final hold receives new data.
        drifted = q.copy(); drifted[3] += .005
        later = accuracy.update(3., drifted, True)['endpoints']
        self.assertEqual(final[1]['max_error_rad'], 0.)
        self.assertFalse(later[1]['within_tolerance'])
        self.assertEqual(later[1]['worst_joint'], 4)

    def test_final_report_is_available_for_plans_without_named_segments(self):
        q = np.r_[HOME[:6], 0.]
        plan = {'duration': 1., 'interpolation': 'septic', 'segments': [],
                'pieces': [{'start': 0., 'end': 1., 'q0': q, 'q1': q}]}
        accuracy = EndpointAccuracy(plan, profile())
        self.assertEqual(accuracy.update(.9, q, False)['endpoints'], [])
        state = accuracy.update(1.1, q, False)
        self.assertEqual(state['tolerance_rad'], .003)
        self.assertTrue(state['endpoints'][0]['within_tolerance'])
        self.assertFalse(state['endpoints'][0]['settled'])
        self.assertTrue(accuracy.update(2., q, True)['endpoints'][0]['settled'])


class GravityBiasCapTests(unittest.TestCase):
    """The model baseline of the guard (and support) adds gravity_bias: its total is capped."""

    def profile(self, constant, points):
        data = profile()
        data.update(measured_bias_nm=constant, measured_bias_source='test',
                    measured_bias_points=points, measured_bias_kernel_rad=.075,
                    measured_bias_prior_weight=.01, measured_bias_points_source='test')
        return data

    def test_constant_plus_point_total_is_clipped(self):
        from rebot_planner.gravity import MAX_BIAS_NM, validate_profile
        data = self.profile([0, -1.4, 1.4, 0, 0, 0],
                            [{'q': [0, .5, .5], 'bias_nm': [0, -1.4, 1.4, 0, 0, 0], 'source': 'test'}])
        validate_profile(data)  # Each value is inside the bound on its own.
        np.testing.assert_allclose(gravity_bias(data, [0, .5, .5, 0, 0, 0, 0]),
                                   [0, -MAX_BIAS_NM, MAX_BIAS_NM, 0, 0, 0])
        far = gravity_bias(data, [0, 2.5, -1., 0, 0, 0, 0])
        np.testing.assert_allclose(far, [0, -1.4, 1.4, 0, 0, 0], atol=1e-9)  # Unclipped inside the bound.

    def test_installed_profile_is_unchanged_inside_the_recorded_box(self):
        from rebot_planner.gravity import MAX_BIAS_NM
        data = json.loads((ROOT / 'config/gravity.wingman.json').read_text())
        np.testing.assert_array_less(np.abs(data['measured_bias_nm']), MAX_BIAS_NM)
        for point in data.get('measured_bias_points', []):
            q = np.r_[point['q'], 0, 0, 0, 0]
            total = gravity_bias(data, q)
            self.assertTrue(np.all(np.abs(total) <= MAX_BIAS_NM))
            raw = np.asarray(data['measured_bias_nm'])
            weights = np.exp(-np.sum((np.array([p['q'] for p in data['measured_bias_points']]) - point['q']) ** 2, axis=1)
                             / (2 * data['measured_bias_kernel_rad'] ** 2))
            raw = raw + weights @ np.array([p['bias_nm'] for p in data['measured_bias_points']]) / (
                weights.sum() + data['measured_bias_prior_weight'])
            np.testing.assert_allclose(total, raw)  # The cap is inactive at every surveyed pose.
        self.assertGreaterEqual(gravity_bias(data, [-.06, -.05, -.05, 0, 0, 0, 0])[1], -MAX_BIAS_NM)


if __name__ == '__main__':
    unittest.main()
