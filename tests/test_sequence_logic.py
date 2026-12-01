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
