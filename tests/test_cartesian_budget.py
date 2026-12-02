"""Deterministic planning-budget checks with simulated expensive geometry."""
import unittest
from unittest.mock import patch

from rebot_planner.planning import plan_sequence


class SlowGeometry:
    def __init__(self):
        self.clock = 0.0
        self.checks = 0

    def collision(self, q):
        # Collision samples are spaced <=1 mm along the stroke; pose-tolerance
        # frames are denser and cheap. Simulate expensive geometry per check.
        self.clock += .6
        self.checks += 1
        return None

    def tcp_pose(self, q, _offset=None):
        return {"xyz": list(q[:3]), "quaternion": [0, 0, 0, 1]}

    def tcp(self, q):
        return list(q[:3])

    def ik_pose(self, target, seed, _offset=None, **_limits):
        return [*target["xyz"], *seed[3:]]


class CartesianBudgetTests(unittest.TestCase):
    def setUp(self):
        self.model = SlowGeometry()
        self.payload = {"start": [0, .2, .3, 0, 0, 0, .025], "steps": [
            {"kind": "delta_xyz", "name": "Out", "delta_xyz": [.02, .01, 0]},
            {"kind": "delta_xyz", "name": "Back", "delta_xyz": [-.02, -.01, 0]},
        ]}
        clock = patch("rebot_planner.planning.time.monotonic", side_effect=lambda: self.model.clock)
        clock.start()
        self.addCleanup(clock.stop)

    def test_default_budget_allows_dense_validation_beyond_fifteen_seconds(self):
        plan = plan_sequence(self.payload, self.model)
        self.assertGreater(self.model.clock, 15)
        self.assertLess(self.model.clock, 45)
        # The larger allowance completes every collision check: >=1 per mm
        # of each 22.4 mm stroke, fewer than the dense pose frames.
        self.assertGreaterEqual(self.model.checks, 2 * 23)
        self.assertLess(self.model.checks, len(plan["frames"]))
        self.assertEqual(len(plan["segments"]), 2)

    def test_budget_is_shared_and_timeout_identifies_validation_progress(self):
        with self.assertRaisesRegex(ValueError, r"Step 2 \(Back\): Cartesian collision validation.*20 s.*sample"):
            plan_sequence(self.payload, self.model, cartesian_budget_seconds=20)

    def test_repeated_strokes_keep_all_checks_beyond_old_worker_deadline(self):
        payload = {**self.payload, 'steps': [
            {'kind': 'loop', 'count': 3, 'steps': self.payload['steps']}]}
        plan = plan_sequence(payload, self.model, deadline=120)
        self.assertGreater(self.model.clock, 45)
        self.assertLess(self.model.clock, 120)
        self.assertEqual(len(plan['segments']), 6)
        self.assertGreaterEqual(self.model.checks, 6 * 23)

    def test_worker_deadline_includes_joint_work_and_identifies_current_step(self):
        self.payload['steps'].insert(0, {'kind': 'move', 'name': 'Approach',
                                       'q': self.payload['start']})
        def slow_joint_route(_model, start, goal, **_kwargs):
            self.model.clock += 119
            return [start, goal], 'Direct'
        with patch('rebot_planner.planning.route', side_effect=slow_joint_route):
            with self.assertRaisesRegex(ValueError, r'deadline.*step 1 \(Approach\).*collision sample'):
                plan_sequence(self.payload, self.model, deadline=120)

    def test_intervening_joint_work_does_not_consume_cartesian_budget(self):
        self.payload["steps"].insert(1, {"kind": "move", "q": [.02, .21, .3, 0, 0, 0, .025]})

        def slow_joint_route(_model, start, goal, **_kwargs):
            self.model.clock += 90
            return [start, goal], "Direct"

        with patch("rebot_planner.planning.route", side_effect=slow_joint_route):
            plan = plan_sequence(self.payload, self.model)
        self.assertGreater(self.model.clock, 90)
        self.assertEqual([s["method"] for s in plan["segments"]], ["Delta XYZ", "Direct", "Delta XYZ"])


if __name__ == "__main__":
    unittest.main()
