"""Fast planning decisions must agree with full signed CAD contact reports."""
import unittest
from unittest.mock import patch

import numpy as np

from rebot_planner.model import HOME, RobotModel


class CollisionQueryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = RobotModel()

    def test_self_collision_decisions_match_full_reports_at_contact_boundaries(self):
        folded = [0, 0, 0, 0, 0, 0, .0017]
        poses = []
        for wrist in np.linspace(-.5, .2, 15):
            poses.append([*folded[:4], wrist, *folded[5:]])
        # Deliberately bypass input limits to straddle the finger contact.
        for opening in (-.002, -1e-6, -1e-9, 0, 1e-9, 1e-6, .025):
            poses.append([*HOME[:6], opening])
        blocked = clear = 0
        for q in poses:
            with self.subTest(q=q):
                report = self.model.collision_report(q)
                expected = report["detail"] if report else None
                self.assertEqual(self.model.collision(q), expected)
                blocked += report is not None
                clear += report is None
        self.assertGreater(blocked, 0)
        self.assertGreater(clear, 0)

    def test_obstacles_preserve_positive_clearance_margin_and_signed_reports(self):
        origin = np.array(self.model.tcp(HOME))
        # A 100 mm box just beyond the fingers: overlap, 0.9 mm clearance
        # inside the required 2 mm margin, and clearance outside that margin.
        for dx, expected in ((.05, "overlap"), (.051, "clearance"), (.054, None)):
            with self.subTest(dx=dx):
                model = RobotModel([{"center": (origin + [dx, 0, 0]).tolist(),
                                     "size": [.1, .1, .1]}])
                report = model.collision_report(HOME)
                if expected is None:
                    self.assertIsNone(report)
                    self.assertIsNone(model.collision(HOME))
                else:
                    self.assertIn(expected, report["detail"])
                    self.assertEqual(model.collision(HOME), report["detail"])
                    if expected == "clearance":
                        self.assertGreater(report["distance_m"], 0)
                        self.assertLess(report["distance_m"], .002)

    def test_disabled_obstacle_does_not_block_a_clear_pose(self):
        model = RobotModel([{"center": self.model.tcp(HOME),
                             "size": [.1, .1, .1], "enabled": False}])
        self.assertIsNone(model.collision(HOME))
        self.assertIsNone(model.collision_report(HOME))

    def test_contact_without_diagnostic_report_fails_closed(self):
        blocked = [*HOME[:6], -.002]
        with patch.object(self.model, "collision_report", return_value=None):
            with self.assertRaisesRegex(RuntimeError, "Collision detected"):
                self.model.collision(blocked)


if __name__ == "__main__":
    unittest.main()
