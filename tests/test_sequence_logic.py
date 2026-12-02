import unittest
from unittest.mock import patch
import numpy as np
from rebot_planner.model import RobotModel, HOME
from rebot_planner.planning import expand_sequence, plan_sequence, route, sample_plan


class SequenceLogicTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = RobotModel()

    def test_repeat_matches_explicit_trajectory_and_keeps_pause_speed_and_source(self):
        a, b = HOME.copy(), HOME.copy()
        a[0], b[0] = .12, .24
        children = [{'kind': 'move', 'name': 'A', 'q': a, 'speed': 1.2},
                    {'kind': 'wait', 'name': 'Pause', 'seconds': .7},
                    {'kind': 'move', 'name': 'B', 'q': b}]
        payload = {'start': HOME, 'steps': [{'kind': 'loop', 'count': 3, 'steps': children}]}
        loop = plan_sequence(payload, self.model)
        flat = plan_sequence({**payload, 'steps': children * 3}, self.model)
        self.assertAlmostEqual(loop['duration'], flat['duration'])
        self.assertEqual(len(loop['segments']), 9)
        for t in np.linspace(0, loop['duration'], 27):
            np.testing.assert_array_equal(sample_plan(loop, t), sample_plan(flat, t))
        for index, segment in enumerate(loop['segments']):
            self.assertEqual(segment['source_path'], [0, index % 3])
            self.assertEqual(segment['loop_iteration'], index // 3 + 1)
            if index % 3 == 0:
                self.assertEqual(segment['speed'], 1.2)
            if index % 3 == 1:
                self.assertAlmostEqual(segment['end'] - segment['start'], .7)

    def test_return_between_iterations_is_planned_and_can_reject_collision(self):
        a, b = HOME.copy(), HOME.copy()
        a[0], b[0] = .12, .24
        def checked(model, start, goal, **kwargs):
            if np.array_equal(start, b) and np.array_equal(goal, a):
                raise ValueError('Blocked return between repetitions')
            return route(model, start, goal, **kwargs)
        with patch('rebot_planner.planning.route', side_effect=checked):
            with self.assertRaisesRegex(ValueError, 'Blocked return'):
                plan_sequence({'start': HOME, 'steps': [{'kind': 'loop', 'count': 2, 'steps': [
                    {'kind': 'move', 'q': a}, {'kind': 'move', 'q': b}]}]}, self.model)

    def test_repeat_cannot_bypass_tool_checks_or_duration_limit(self):
        with self.assertRaisesRegex(ValueError, 'motor assembly'):
            plan_sequence({'start': HOME, 'steps': [{'kind': 'loop', 'count': 2, 'steps': [
                {'kind': 'move', 'q': HOME, 'tool_context': {'tool': 'wingman', 'tool_scene': None}}]}]}, self.model)
        with self.assertRaisesRegex(ValueError, 'five-minute'):
            plan_sequence({'start': HOME, 'steps': [{'kind': 'loop', 'count': 11,
                'steps': [{'kind': 'wait', 'seconds': 30}]}]}, self.model)

    def test_invalid_and_excessive_repeats_are_rejected_before_planning(self):
        child = {'kind': 'wait', 'seconds': 1}
        for count in [0, 1, 21, 2.5, '2', True, None]:
            with self.subTest(count=count), self.assertRaises(ValueError):
                expand_sequence([{'kind': 'loop', 'count': count, 'steps': [child]}])
        for children in [[], None, [None], [{'kind': 'loop'}], [child] * 31]:
            with self.subTest(children=children), self.assertRaises(ValueError):
                expand_sequence([{'kind': 'loop', 'count': 2, 'steps': children}])
        with self.assertRaises(ValueError):
            expand_sequence([{'kind': 'loop', 'count': 20, 'steps': [child] * 3}, child])
        self.assertEqual(len(expand_sequence([{'kind': 'loop', 'count': 20, 'steps': [child] * 3}])), 60)

    def test_absolute_pose_resets_repeated_delta_and_home_remains_absolute(self):
        from tests.test_cartesian_motion import CurvedJointModel
        model = CurvedJointModel()
        home = [0, .2, .3, 0, .1, .1, .025]
        dock = [.02, .21, .31, -.02, .1, .1, .025]
        plan = plan_sequence({'start': home, 'speed': 20, 'steps': [
            {'kind': 'loop', 'count': 5, 'steps': [
                {'kind': 'move', 'q': dock},
                {'kind': 'delta_xyz', 'delta_xyz': [0, -.00015, 0]}]},
            {'kind': 'move', 'name': 'Home', 'q': home}]}, model)
        for segment in plan['segments'][1:-1:2]:
            np.testing.assert_allclose(segment['cartesian']['start_pose']['xyz'], model.tcp(dock))
            np.testing.assert_allclose(segment['cartesian']['target_pose']['xyz'],
                                       np.array(model.tcp(dock)) + [0, -.00015, 0])
        np.testing.assert_array_equal(plan['pieces'][-1]['q1'], home)
        np.testing.assert_array_equal(sample_plan(plan, plan['duration']), home)

    def test_delta_xyz_uses_each_prior_endpoint_through_pauses_and_repeats(self):
        from tests.test_cartesian_motion import CurvedJointModel
        from scipy.spatial.transform import Rotation
        model = CurvedJointModel()
        start = [0, .2, .3, 0, .1, .1, .025]
        joint_target = [.02, .21, .31, -.02, .1, .1, .025]
        delta = [.01, -.005, .008]
        plan = plan_sequence({'start': start, 'speed': 20, 'steps': [
            {'kind': 'move', 'q': joint_target}, {'kind': 'wait', 'seconds': .1},
            {'kind': 'loop', 'count': 3, 'steps': [
                {'kind': 'delta_xyz', 'delta_xyz': delta, 'speed': 10}]}]}, model)
        origin = np.array(model.tcp(joint_target))
        rotation = Rotation.from_quat(model.tcp_pose(joint_target)['quaternion'])
        for index, segment in enumerate(plan['segments'][2:]):
            self.assertEqual(segment['method'], 'Delta XYZ')
            self.assertEqual(segment['source_path'], [2, 0])
            self.assertEqual(segment['loop_iteration'], index + 1)
            self.assertEqual(segment['speed'], 10)
            metrics = segment['cartesian']
            np.testing.assert_allclose(metrics['start_pose']['xyz'], origin + index * np.array(delta), atol=1e-9)
            np.testing.assert_allclose(metrics['target_pose']['xyz'], origin + (index + 1) * np.array(delta), atol=1e-9)
            for t in np.linspace(segment['start'], segment['end'], 19):
                q = sample_plan(plan, t)
                pose = model.tcp_pose(q)
                self.assertEqual(q[6], start[6])
                self.assertLess((rotation.inv() * Rotation.from_quat(pose['quaternion'])).magnitude(), .01)
        np.testing.assert_allclose(model.tcp(plan['frames'][-1]['q']), origin + 3 * np.array(delta), atol=1e-9)

    def test_delta_xyz_rejects_invalid_displacements_and_never_detours(self):
        from tests.test_cartesian_motion import CurvedJointModel
        model = CurvedJointModel()
        payload = {'start': [0, .2, .3, 0, .1, .1, .025]}
        for delta in (None, [], [.01, 0], [0, 0, 0, 0], [0, 0, 0],
                      [float('nan'), 0, 0], [0, float('inf'), 0], [0, 0, 1.01], [True, 0, 0], ['.01', 0, 0]):
            with self.subTest(delta=delta), self.assertRaisesRegex(ValueError, 'Delta XYZ'):
                plan_sequence({**payload, 'steps': [{'kind': 'delta_xyz', 'delta_xyz': delta}]}, model)
        with patch('rebot_planner.planning.route', side_effect=AssertionError('No joint detour')), \
             patch.object(model, 'ik_pose', side_effect=ValueError('unreachable')):
            with self.assertRaisesRegex(ValueError, 'unreachable'):
                plan_sequence({**payload, 'steps': [{'kind': 'delta_xyz', 'delta_xyz': [0, 0, .02]}]}, model)
        with self.assertRaisesRegex(ValueError, 'saved joint pose'):
            plan_sequence({**payload, 'steps': [{'kind': 'delta_xyz', 'delta_xyz': [.01, 0, 0],
                'tool_context': {'tool': 'wingman', 'tool_scene': None}}]}, model)
