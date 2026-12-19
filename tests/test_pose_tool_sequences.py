"""Pose-declared pickup/return schedules. All control uses fake motors."""
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import numpy as np

from rebot_planner.planning import plan_sequence, sample_plan_derivatives
from rebot_planner.tool_loads import tool_context, plan_tool_scene
from tests.test_removable_tools import DOCK, scene


class Geometry:
    calls = []
    blocked = None

    def __init__(self, obstacles=(), tool='wingman', tool_scene=None):
        self.tool = tool
        self.tool_scene = deepcopy(tool_scene)

    def tcp(self, q):
        return [0., 0., 0.]

    def collision(self, q):
        state = self.tool_scene['attachment'] if self.tool_scene else None
        self.calls.append((state, list(q)))
        return 'synthetic holder obstruction' if state == self.blocked else None


class PoseToolSequenceTests(unittest.TestCase):
    def setUp(self):
        Geometry.calls = []; Geometry.blocked = None
        self.loaded = scene()
        self.empty = scene(attachment='docked')
        self.away = list(DOCK); self.away[0] -= .1

    def move(self, q, selected):
        return {'kind': 'move', 'name': 'Test point', 'q': list(q),
                'tool_context': tool_context('wingman', selected)}

    def plan(self, selected, start, steps):
        # Synthetic clear geometry isolates state ordering, never changes real CAD.
        with patch('rebot_planner.planning.RobotModel', Geometry), patch.object(Path, 'is_file', return_value=False):
            return plan_sequence({'tool': 'wingman', 'tool_scene': selected, 'start': start,
                                  'steps': steps, 'speed': 1})

    def test_explicit_transfer_inherits_across_repeats_without_an_approach(self):
        pickup = {'kind': 'tool_change', 'tool_context': tool_context('wingman', self.loaded)}
        drop = {'kind': 'tool_change', 'tool_context': tool_context('wingman', self.empty)}
        with self.assertRaisesRegex(ValueError, 'docking pose'):
            self.plan(self.empty, self.away, [pickup])
        with patch('rebot_planner.planning.RobotModel', Geometry), patch.object(Path, 'is_file', return_value=False):
            plan = plan_sequence({'tool': 'wingman', 'tool_scene': self.empty, 'start': DOCK,
                                  'inherit_tools': True, 'steps': [{'kind': 'loop', 'count': 2, 'steps': [
                                      pickup, self.move(self.away, self.empty), self.move(DOCK, self.loaded), drop]}]})
        self.assertEqual([c['tool_scene']['attachment'] for c in plan['tool_changes']],
                         ['attached', 'docked'] * 2)
        self.assertTrue(any(state == 'attached' and q == self.away for state, q in Geometry.calls))

    def test_return_approaches_loaded_and_leaves_empty_with_stationary_transfer(self):
        plan = self.plan(self.loaded, self.away,
                         [self.move(DOCK, self.empty), self.move(self.away, self.empty)])
        change, = plan['tool_changes']
        self.assertGreater(change['start'], 0)
        self.assertEqual(plan_tool_scene(plan, change['start'] - 1e-6)['attachment'], 'attached')
        self.assertEqual(plan_tool_scene(plan, change['start'])['attachment'], 'docked')
        self.assertEqual(plan['end_tool_context']['tool_scene']['attachment'], 'docked')
        for t in (change['start'], (change['start'] + change['end']) / 2, change['end']):
            q, v, a, j = sample_plan_derivatives(plan, t)
            np.testing.assert_allclose(q, DOCK)
            for derivative in (v, a, j): np.testing.assert_allclose(derivative, 0., atol=1e-9)
        self.assertTrue(any(state == 'attached' and q == self.away for state, q in Geometry.calls))
        self.assertTrue(any(state == 'docked' and q == self.away for state, q in Geometry.calls))

    def test_pickup_at_departure_and_return_inside_repeats(self):
        children = [self.move(self.away, self.loaded), self.move(DOCK, self.empty)]
        plan = self.plan(self.empty, DOCK, [{'kind': 'loop', 'count': 2, 'steps': children}])
        self.assertEqual([c['tool_scene']['attachment'] for c in plan['tool_changes']],
                         ['attached', 'docked', 'attached', 'docked'])
        self.assertEqual([c['source_path'] for c in plan['tool_changes']], [[0, 0], [0, 1]] * 2)
        self.assertEqual(plan['tool_changes'][0]['start'], 0.)

    def test_midair_transfer_and_direct_loaded_swap_rejected(self):
        with self.assertRaisesRegex(ValueError, 'saved docking pose'):
            self.plan(self.loaded, self.away, [self.move(self.away, self.empty)])
        with self.assertRaisesRegex(ValueError, 'Return the carried tool'):
            self.plan(self.loaded, DOCK, [self.move(DOCK, scene('pipette'))])
        revised = deepcopy(self.loaded); revised['loads']['adapter']['mass_kg'] += .01
        with self.assertRaisesRegex(ValueError, 'load/TCP revisions'):
            self.plan(self.loaded, DOCK, [self.move(DOCK, revised)])

    def test_collision_in_new_state_blocks_transfer(self):
        Geometry.blocked = 'docked'
        with self.assertRaisesRegex(ValueError, 'Tool transfer.*collides'):
            self.plan(self.loaded, self.away, [self.move(DOCK, self.empty)])

    def test_unassigned_steps_and_moving_holder_are_not_silently_accepted(self):
        with self.assertRaisesRegex(ValueError, 'no saved tool'):
            self.plan(self.loaded, self.away, [{'kind': 'move', 'q': DOCK}])
        changed = deepcopy(self.empty); changed['dock']['q'][0] += .1
        with self.assertRaisesRegex(ValueError, 'fixed holder'):
            self.plan(self.loaded, self.away, [self.move(DOCK, changed)])

    def test_absent_start_scene_keeps_holder_from_pose_and_does_not_mutate_input(self):
        steps = [self.move(self.away, self.loaded)]
        before = deepcopy(steps)
        plan = self.plan(None, DOCK, steps)
        self.assertEqual(plan['tool_scene']['attachment'], 'docked')
        self.assertEqual(plan['tool_scene']['dock'], self.loaded['dock'])
        self.assertEqual(steps, before)
