"""Opt-in pass-through blending of consecutive Go-to-pose moves (plan_sequence ``blend``)."""
import json
import unittest

import numpy as np

from rebot_planner.model import HOME
from rebot_planner.motion import (PEAKS, blend_junction_velocity, blended_septic, derivatives, motion_limits,
                                  septic)
from rebot_planner.planning import plan_sequence, sample_plan, sample_plan_derivatives, soft_wrist_weight, stiff_weight


class Clear:
    """No obstacles; records every checked pose."""

    def __init__(self):
        self.checked = []

    def collision(self, q):
        self.checked.append(np.array(q))
        return None

    def tcp(self, q):
        return [0., 0., 0.]


class OnlyStraightEdges(Clear):
    """Blocks any pose off the straight joint lines between the given poses."""

    def __init__(self, *poses):
        super().__init__()
        self.edges = list(zip(poses, poses[1:]))

    def collision(self, q):
        q = np.asarray(q, dtype=float)
        for a, b in self.edges:
            a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
            d = b - a
            u = np.clip(np.dot(q - a, d) / np.dot(d, d), 0, 1)
            if np.linalg.norm(q - (a + u * d)) < 1e-9:
                return None
        return 'off the checked line'


def pose(**joints):
    q = np.array(HOME, dtype=float)
    for name, value in joints.items():
        q[int(name[1]) - 1] += value
    return q


class BlendMathTests(unittest.TestCase):
    def test_zero_end_velocities_are_the_existing_septic(self):
        q0, q1 = np.zeros(7), np.linspace(-1, 1, 7)
        for u in np.linspace(0, 1, 11):
            q, v, a, j = blended_septic(q0, q1, np.zeros(7), np.zeros(7), 2., u)
            np.testing.assert_allclose(q, q0 + (q1 - q0) * septic(u), atol=1e-14)
            for value, expected, order in zip((v, a, j), derivatives(u), (1, 2, 3)):
                np.testing.assert_allclose(value, (q1 - q0) * expected / 2.**order, atol=1e-12)

    def test_end_states_and_derivatives_are_consistent(self):
        q0, q1 = np.zeros(7), np.full(7, .6)
        v0, v1 = np.full(7, .2), np.full(7, .1)
        q, v, a, j = blended_septic(q0, q1, v0, v1, 3., 0.)
        np.testing.assert_allclose((q, v, a, j), (q0, v0, np.zeros(7), np.zeros(7)), atol=1e-14)
        q, v, a, j = blended_septic(q0, q1, v0, v1, 3., 1.)
        np.testing.assert_allclose((q, v, a, j), (q1, v1, np.zeros(7), np.zeros(7)), atol=1e-12)
        h = 1e-6
        for u in (.2, .5, .8):
            before, after = (blended_septic(q0, q1, v0, v1, 3., u + s * h / 3.) for s in (-1, 1))
            mid = blended_septic(q0, q1, v0, v1, 3., u)
            for order in range(3):
                np.testing.assert_allclose(mid[order + 1], (after[order] - before[order]) / (2 * h), rtol=1e-5,
                                           atol=1e-7)

    def test_slopes_up_to_the_average_stay_monotone_and_inside_rest_to_rest_peaks(self):
        u = np.linspace(0, 1, 1001)
        for start in np.linspace(0, 1, 11):
            for end in np.linspace(0, 1, 11):
                states = np.array([blended_septic([0.], [1.], [start], [end], 1., x) for x in u])[:, :, 0]
                self.assertGreaterEqual(np.min(np.diff(states[:, 0])), -1e-15)
                for order in (1, 2, 3):
                    self.assertLessEqual(np.max(np.abs(states[:, order])), PEAKS[order - 1] + 1e-9)

    def test_junction_velocity_keeps_direction_and_never_exceeds_either_average(self):
        a = {'q0': [0, 0, 0, 0, 0, 0, 0], 'q1': [.4, .2, -.3, 0, .1, .2, 0], 'start': 0., 'end': 2.}
        b = {'q0': a['q1'], 'q1': [.6, .1, -.9, .2, .3, .2, .01], 'start': 2., 'end': 3.}
        np.testing.assert_allclose(blend_junction_velocity(a, b), [.2, 0, -.15, 0, .05, 0, 0])


class BlendPlanTests(unittest.TestCase):
    def test_default_plans_are_unchanged_and_blend_must_be_boolean(self):
        b, c = pose(j1=.3), pose(j1=.6)
        payload = {'start': HOME, 'speed': .5, 'steps': [{'q': b}, {'q': c}]}
        plain = plan_sequence(payload, Clear())
        self.assertNotIn('blending', plain)
        self.assertFalse(any('v0' in p for p in plain['pieces']))
        explicit = plan_sequence({**payload, 'blend': False}, Clear())
        for key in ('frames', 'pieces', 'duration', 'segments'):
            self.assertEqual(json.dumps(plain[key]), json.dumps(explicit[key]))
        for bad in (1, 'yes', None):
            with self.assertRaisesRegex(ValueError, 'Blend must be true or false'):
                plan_sequence({**payload, 'blend': bad}, Clear())

    def test_same_direction_moves_pass_through_with_unchanged_timing(self):
        b, c = pose(j1=.3, j2=.1), pose(j1=.7, j2=.15)
        payload = {'start': HOME, 'speed': .5, 'steps': [{'q': b, 'name': 'B'}, {'q': c, 'name': 'C'}]}
        plain = plan_sequence(payload, Clear())
        plan = json.loads(json.dumps(plan_sequence({**payload, 'blend': True}, Clear())))
        self.assertEqual(plan['duration'], plain['duration'])
        self.assertEqual([(p['start'], p['end'], p['q0'], p['q1']) for p in plan['pieces']],
                         [(p['start'], p['end'], p['q0'], p['q1']) for p in plain['pieces']])
        self.assertEqual(plan['blending']['passes_through'], 1)
        junction = plan['pieces'][0]['end']
        self.assertTrue(plan['segments'][0]['blend_through'])
        self.assertNotIn('blend_through', plan['segments'][1])
        q, v, a, _ = sample_plan_derivatives(plan, junction)
        np.testing.assert_allclose(q, b, atol=1e-12)
        self.assertGreater(v[0], 0)
        self.assertGreater(v[1], 0)
        np.testing.assert_allclose(a, np.zeros(7), atol=1e-12)
        # Velocity is continuous through the junction; the plan still starts and ends at rest.
        before = sample_plan_derivatives(plan, junction - 1e-7)[1]
        after = sample_plan_derivatives(plan, junction + 1e-7)[1]
        np.testing.assert_allclose(before, after, atol=1e-5)
        for t in (0., plan['duration']):
            np.testing.assert_array_equal(sample_plan_derivatives(plan, t)[1], np.zeros(7))
        np.testing.assert_allclose(sample_plan(plan, plan['duration']), c, atol=1e-12)
        # Every frame is on the commanded curve, and the curve keeps every limit.
        limits = motion_limits(.5)
        for frame in plan['frames']:
            np.testing.assert_allclose(sample_plan(plan, frame['t']), frame['q'], atol=1e-12)
        for t in np.linspace(0, plan['duration'], 400):
            states = sample_plan_derivatives(plan, t)
            for value, limit in zip(states[1:], limits):
                self.assertTrue(np.all(np.abs(value) <= limit * (1 + 1e-6) + 1e-12))
            self.assertTrue(np.all(states[0] >= np.minimum(HOME, c) - 1e-12))
            self.assertTrue(np.all(states[0] <= np.maximum(HOME, c) + 1e-12))
        self.assertTrue(all(np.all(np.abs(p['peaks']['velocity']) <= limits[0] + 1e-9) for p in plan['pieces']))

    def test_reversing_joints_dwells_grippers_and_finger_changes_keep_their_stop(self):
        out, back = pose(j1=.3), pose(j1=.1)
        cases = [
            ([{'q': out}, {'q': back}], 0),                                       # J1 reverses
            ([{'q': out}, {'kind': 'wait', 'seconds': .5}, {'q': pose(j1=.6)}], 0),
            ([{'q': out}, {'kind': 'gripper', 'opening': .04}, {'q': pose(j1=.6)}], 0),
            # The arm flows into the pose, then stops before its finger change.
            ([{'q': out}, {'q': np.r_[pose(j1=.6)[:6], .04]}], 1),
        ]
        for steps, passes in cases:
            plan = plan_sequence({'start': HOME, 'speed': .5, 'steps': steps, 'blend': True}, Clear())
            self.assertEqual(plan['blending']['passes_through'], passes, steps)
            for piece in plan['pieces']:
                still_or_finger = piece['q0'][:6] == piece['q1'][:6]
                for t in (piece['start'], piece['end']):
                    velocity = sample_plan_derivatives(plan, t)[1]
                    if still_or_finger or t in (0., plan['duration']):
                        np.testing.assert_allclose(velocity, np.zeros(7), atol=1e-12)
                    self.assertEqual(velocity[6], 0.)

    def test_blended_curves_are_collision_checked_again(self):
        b, c = pose(j1=.3, j2=.1), pose(j1=.7, j2=.4)
        model = OnlyStraightEdges(HOME, b, c)
        plan_sequence({'start': HOME, 'speed': .5, 'steps': [{'q': b}, {'q': c}]}, model)
        with self.assertRaisesRegex(ValueError, 'Blended trajectory collision at step'):
            plan_sequence({'start': HOME, 'speed': .5, 'steps': [{'q': b}, {'q': c}], 'blend': True},
                          OnlyStraightEdges(HOME, b, c))
        clear = Clear()
        plan = plan_sequence({'start': HOME, 'speed': .5, 'steps': [{'q': b}, {'q': c}], 'blend': True}, clear)
        checked = np.array(clear.checked)
        for frame in plan['frames'][1:]:
            self.assertTrue(np.any(np.all(np.abs(checked - frame['q']) < 1e-12, axis=1)), frame['t'])


class SoftWristPlanTests(unittest.TestCase):
    def test_weight_ramps_in_and_out_of_each_free_space_run(self):
        plan = {'soft_wrist': {'intervals': [[1., 3.], [5., 5.4]], 'ramp_s': .3}}
        for t, expected in ((0., 0.), (1., 0.), (1.15, .5), (1.3, 1.), (2., 1.), (2.85, .5), (3., 0.),
                            (4., 0.), (5.2, 2 / 3), (5.4, 0.), (9., 0.)):
            self.assertAlmostEqual(soft_wrist_weight(plan, t), expected, msg=t)
        self.assertEqual(soft_wrist_weight({}, 2.), 0.)

    def test_only_go_to_pose_runs_are_soft_and_off_by_default(self):
        b, c, d = pose(j1=.3), pose(j1=.6), pose(j1=.7)
        steps = [{'q': b}, {'q': c}, {'kind': 'wait', 'seconds': .5}, {'q': d},
                 {'kind': 'gripper', 'opening': .04}]
        self.assertNotIn('soft_wrist', plan_sequence({'start': HOME, 'steps': steps}, Clear()))
        with self.assertRaisesRegex(ValueError, 'Soft wrist must be true or false'):
            plan_sequence({'start': HOME, 'steps': steps, 'soft_wrist': 1}, Clear())
        plan = plan_sequence({'start': HOME, 'steps': steps, 'soft_wrist': True}, Clear())
        moves = [g for g in plan['segments'] if g['method'] == 'Direct']
        self.assertEqual(plan['soft_wrist']['intervals'],
                         [[moves[0]['start'], moves[1]['end']], [moves[2]['start'], moves[2]['end']]])
        wait, grip = plan['segments'][2], plan['segments'][4]
        for segment in (wait, grip):
            for t in np.linspace(segment['start'], segment['end'], 9):
                self.assertEqual(soft_wrist_weight(plan, t), 0.)


class StiffPlanTests(unittest.TestCase):
    def test_weight_is_full_through_each_stiff_step_and_ramps_outside_it(self):
        plan = {'stiff': {'intervals': [[0., 1.], [2., 3.], [3.4, 4.]], 'ramp_s': .3}}
        for t, expected in ((0., 0.), (.15, .5), (.3, 1.), (1., 1.), (1.15, .5), (1.3, 0.), (1.5, 0.),
                            (1.85, .5), (2., 1.), (3., 1.), (3.2, 1 / 3), (3.25, .5), (3.4, 1.), (4.3, 0.), (9., 0.)):
            self.assertAlmostEqual(stiff_weight(plan, t), expected, msg=t)
        self.assertEqual(stiff_weight({}, 2.), 0.)

    def test_only_steps_marked_stiff_are_stiff_and_never_soft(self):
        b, c, d = pose(j1=.3), pose(j1=.6), pose(j1=.7)
        steps = [{'q': b}, {'q': c, 'stiff': True}, {'kind': 'wait', 'seconds': 1.}, {'q': d}]
        self.assertNotIn('stiff', plan_sequence({'start': HOME, 'steps': [{'q': b}]}, Clear()))
        for bad, message in (([{'q': b, 'stiff': 1}], 'true or false'),
                             ([{'kind': 'wait', 'seconds': .5, 'stiff': True}], 'Go-to-pose, Move and Force')):
            with self.assertRaisesRegex(ValueError, message):
                plan_sequence({'start': HOME, 'steps': bad}, Clear())
        plan = plan_sequence({'start': HOME, 'steps': steps, 'soft_wrist': True}, Clear())
        moves = [g for g in plan['segments'] if g['method'] == 'Direct']
        self.assertEqual(plan['stiff']['intervals'], [[moves[1]['start'], moves[1]['end']]])
        self.assertEqual(plan['soft_wrist']['intervals'],
                         [[moves[0]['start'], moves[0]['end']], [moves[2]['start'], moves[2]['end']]])
        wait = plan['segments'][2]
        self.assertEqual(stiff_weight(plan, (wait['start'] + wait['end']) / 2), 0.)


if __name__ == '__main__':
    unittest.main()
