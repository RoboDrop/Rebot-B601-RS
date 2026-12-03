"""Fast planning decisions must agree with full signed CAD contact reports."""
import unittest
from unittest.mock import patch

import numpy as np

from rebot_planner.model import (
    HOME, LINK2_LINK5_REST_CONTACT_M, RobotModel, SELF_COLLISION_TOLERANCE_M, active_limits,
    configure_limits,
)
from rebot_planner.planning import plan_sequence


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

    def test_half_millimeter_self_contact_boundary_preserves_full_depth(self):
        # Original finger CAD has a small gap at zero. Bypass pose limits only
        # to put the opposing surfaces immediately either side of 0.5 mm overlap.
        for opening, depth_mm, blocked in ((-.0003257, .498796, False),
                                           (-.0003268, .500996, True),
                                           (-.002, 3.847396, True)):
            with self.subTest(depth_mm=depth_mm):
                q = [*HOME[:6], opening]
                report = self.model.collision_report(q)
                if blocked:
                    self.assertLessEqual(report["distance_m"], -SELF_COLLISION_TOLERANCE_M)
                    self.assertAlmostEqual(-report["distance_m"] * 1000, depth_mm, places=5)
                    self.assertEqual(self.model.collision(q), report["detail"])
                else:
                    self.assertIsNone(report)
                    self.assertIsNone(self.model.collision(q))

    def test_reported_wingman_start_passes_without_changing_measured_pose(self):
        # Captured starting pose: link2/link5 had 0.045 mm modeled overlap.
        q = [0.036389431450515985, -0.007925568672362715, -0.010482193101779558,
             0.0008436493517365307, -0.012578641122672707, -2.670624751597643, 0.0]
        # Replay the recorded limits active at capture; the older commissioned
        # baseline excludes this measured J3 angle. Do not clip the saved pose.
        self.addCleanup(configure_limits, active_limits())
        configure_limits({
            "lower": [-2.586542302276939, -0.018961708119604737, -0.012271847095689736,
                      -1.9046106578025501, -1.82733336702222, -8.668405443429947, 0.0],
            "upper": [2.6517782867886126, 3.544200122298207, 4.238135722014704,
                      1.6370754002418835, 1.8090790151036344, 3.1248160302639008, 0.05],
        })
        model = RobotModel(tool="wingman")
        self.assertIsNone(model.collision_report(q))
        self.assertIsNone(model.collision(q))
        plan = plan_sequence({"tool": "wingman", "start": q,
                              "steps": [{"kind": "wait"}]}, model)
        np.testing.assert_array_equal(plan["start"], q)
        # Tolerated self-contact must not hide a simultaneous obstacle contact.
        obstacle_model = RobotModel([{"center": model.tcp(q), "size": [.1, .1, .1]}],
                                    tool="wingman")
        self.assertIn("obstacle_1", obstacle_model.collision(q))

    def test_measured_folded_home_rest_contact_is_not_a_self_collision(self):
        # Released at folded Home on 2026-12-03 the wrist settled twice at
        # J4 = -0.0030 rad (J4 motor resting on J2): 0.504 mm modeled overlap.
        rest = [-0.06, -0.0114, -0.01227, -0.0030, -0.0095, -2.6714, 0.0]
        model = RobotModel(tool="wingman")
        for j4 in (-0.0030, -0.0060):
            with self.subTest(j4=j4):
                q = [*rest[:3], j4, *rest[4:]]
                self.assertIsNone(model.collision(q))
                self.assertIsNone(model.collision_report(q))
        # Deeper link2/link5 overlap and every other pair keep their limits.
        deeper = [*rest[:3], -0.0075, *rest[4:]]
        self.assertIn("link2 / link5", model.collision(deeper))
        self.assertLessEqual(model.collision_report(deeper)["distance_m"], -LINK2_LINK5_REST_CONTACT_M)
        self.assertGreater(LINK2_LINK5_REST_CONTACT_M, SELF_COLLISION_TOLERANCE_M)
        self.assertLess(LINK2_LINK5_REST_CONTACT_M, 0.001)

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
