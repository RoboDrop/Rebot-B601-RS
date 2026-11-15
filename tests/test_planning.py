import unittest
import numpy as np
from rebot_planner.model import RobotModel, HOME, vector, VELOCITY, ACCELERATION
from rebot_planner.planning import plan_sequence, edge_valid, route, sample_plan, sample_plan_state


class PlanningTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = RobotModel()

    def test_official_model_fk_and_nominal_pose(self):
        self.assertIsNone(self.model.collision(HOME))
        np.testing.assert_allclose(
            self.model.tcp(HOME), [0.38299736, 0.00000179, 0.63357116], atol=1e-7
        )

    def test_closed_fingers_and_factory_fold_are_valid_but_penetration_is_checked(self):
        self.assertIsNone(self.model.collision([0, 0, 0, 0, -0.0064, 0.087, 0]))
        q = HOME.copy()
        q[6] = 0
        self.assertIsNone(self.model.collision(q))
        # Bypass input limits only to exercise the retained collision pair.
        q[6] = -0.002
        self.assertIn("gripper", self.model.collision(q))

    def test_folded_wrist_reports_deepest_overlap_and_requires_clear_start(self):
        # Measured/saved Home that originally displayed "-0.0 mm clearance".
        # Its first Bullet contact is only 0.048 mm deep; the deepest is 0.607 mm.
        q = np.array([
            -0.1901284009218216, 0.003664506832137704, 0.011291795410215855,
            -0.019289780408143997, -0.17533400654792786, 0.08640146255493164,
            0.00005780916459336403,
        ])
        hit = self.model.collision(q)
        self.assertIn("link2", hit)
        self.assertIn("link5", hit)
        self.assertIn("0.607 mm overlap", hit)
        with self.assertRaisesRegex(ValueError, r"Start collides: .*0\.607 mm overlap"):
            plan_sequence({"start": q, "steps": [{"kind": "wait"}]}, self.model)

        # Adjusting the virtual elbow by half a degree clears the geometry;
        # do not turn this into automatic correction of live or saved positions.
        q[2] += np.deg2rad(0.5)
        self.assertIsNone(self.model.collision(q))
        plan = plan_sequence({"start": q, "steps": [{"kind": "wait"}]}, self.model)
        np.testing.assert_array_equal(plan["start"], q)

    def test_folded_housing_patch_removes_false_contact_but_keeps_real_overlap(self):
        # One encoder increment from the settled execution-stop pose. The old
        # hull reports 0.033 mm overlap, while the original CAD is clear here.
        q = [-0.09395932406187057, 0.0019174760673195124, 0.0004,
             -0.00767, -0.02723, 0.08705640584230423, 0.000006873200147268373]
        self.assertIsNone(self.model.collision(q))
        # Nearby original-CAD intersections must still stop, even below 0.1 mm.
        for elbow, wrist_pitch, wrist_roll in (
            (0.0004, -0.00767, -0.03),
            (0.0008, -0.009, -0.02723),
        ):
            blocked = q.copy()
            blocked[2:5] = [elbow, wrist_pitch, wrist_roll]
            hit = self.model.collision(blocked)
            self.assertIn("link2", hit)
            self.assertIn("link5", hit)
            self.assertIn("overlap", hit)

    def test_invalid_pose_and_speed(self):
        for q in (
            [0] * 6,
            [0] * 8,
            [0, 0, float("nan"), 0, 0, 0, 0],
            [9, 0, 0, 0, 0, 0, 0],
        ):
            with self.assertRaises(ValueError):
                vector(q)
        with self.assertRaises(ValueError):
            plan_sequence(
                {"start": HOME, "speed": 0, "steps": [{"kind": "wait"}]}, self.model
            )

    def test_timing_limits_dwell_and_exact_endpoint(self):
        target = HOME.copy()
        target[0] = 0.4
        plan = plan_sequence(
            {
                "start": HOME,
                "speed": 0.5,
                "steps": [
                    {"kind": "move", "q": target},
                    {"kind": "wait", "seconds": 1.3},
                    {"kind": "gripper", "opening": 0.04},
                ],
            },
            self.model,
        )
        frames = plan["frames"]
        ts = np.array([f["t"] for f in frames])
        q = np.array([f["q"] for f in frames])
        self.assertTrue(np.all(np.diff(ts) > 0))
        dt = np.diff(ts)
        velocity = np.diff(q, axis=0) / dt[:, None]
        self.assertTrue(np.all(np.abs(velocity) <= VELOCITY * 0.5 + 1e-5))
        accel = np.diff(velocity, axis=0) / ((dt[:-1] + dt[1:]) / 2)[:, None]
        self.assertTrue(np.all(np.abs(accel) <= ACCELERATION * 0.5 + 0.005))
        self.assertAlmostEqual(
            plan["segments"][1]["end"] - plan["segments"][1]["start"], 1.3
        )
        target[6] = 0.04
        np.testing.assert_allclose(frames[-1]["q"], target, atol=1e-10)
        np.testing.assert_allclose(sample_plan(plan, 1e6), target, atol=1e-10)
        self.assertTrue(all(self.model.collision(f["q"]) is None for f in frames))

    def test_wait_only_cannot_bypass_collision(self):
        box = {"center": self.model.tcp(HOME), "size": [0.1, 0.1, 0.1]}
        model = RobotModel([box])
        with self.assertRaisesRegex(ValueError, "Start collides"):
            plan_sequence(
                {"start": HOME, "steps": [{"kind": "wait", "seconds": 1}]}, model
            )

    def test_analytic_commands_match_checked_frames_and_obey_limits_between_them(self):
        target = np.array(HOME)
        target[0] = -0.13
        target[6] = 0.031
        plan = plan_sequence({
            "start": HOME, "speed": 0.45,
            "steps": [{"kind": "move", "q": target},
                      {"kind": "wait", "seconds": 0.3},
                      {"kind": "move", "q": HOME}],
        }, self.model)
        # Plan output survives JSON transport without a private sampler cache.
        import json
        plan = json.loads(json.dumps(plan))
        for frame in plan["frames"]:
            np.testing.assert_allclose(sample_plan(plan, frame["t"]), frame["q"], atol=1e-14)
        for piece in plan["pieces"]:
            a, b = np.array(piece["q0"]), np.array(piece["q1"])
            for t in np.linspace(piece["start"], piece["end"], 33)[1:-1]:
                q, velocity = sample_plan_state(plan, t)
                self.assertTrue(np.all(q >= np.minimum(a, b) - 1e-12))
                self.assertTrue(np.all(q <= np.maximum(a, b) + 1e-12))
                self.assertTrue(np.all(np.abs(velocity) <= VELOCITY * plan["speed"] + 1e-12))
                h = 1e-5
                before, v_before = sample_plan_state(plan, t - h)
                after, v_after = sample_plan_state(plan, t + h)
                np.testing.assert_allclose(velocity, (after - before) / (2 * h), atol=1e-8)
                acceleration = (v_after - v_before) / (2 * h)
                self.assertTrue(np.all(np.abs(acceleration) <= ACCELERATION * plan["speed"] + 1e-8))
                self.assertIsNone(self.model.collision(q))
            for t in (piece["start"], piece["end"]):
                _, velocity = sample_plan_state(plan, t)
                np.testing.assert_array_equal(velocity, np.zeros(7))
        for t, expected in ((-10, HOME), (plan["duration"] + 10, HOME)):
            q, velocity = sample_plan_state(plan, t)
            np.testing.assert_allclose(q, expected, atol=1e-14)
            np.testing.assert_array_equal(velocity, np.zeros(7))
        dwell = plan["segments"][1]
        q, velocity = sample_plan_state(plan, (dwell["start"] + dwell["end"]) / 2)
        np.testing.assert_allclose(q, target)
        np.testing.assert_array_equal(velocity, np.zeros(7))

    def test_detour_corners_have_zero_velocity_and_do_not_cut_checked_edges(self):
        class Wall:
            def collision(self, q):
                return "wall" if abs(q[0]) < 0.15 and 0.7 < q[1] < 1.7 else None

            def tcp(self, q):
                return [0, 0, 0]

        a, b = np.array(HOME), np.array(HOME)
        a[0], b[0] = -0.4, 0.4
        model = Wall()
        plan = plan_sequence({"start": a, "steps": [{"q": b}]}, model)
        self.assertGreater(len(plan["pieces"]), 1)
        for piece in plan["pieces"]:
            q, velocity = sample_plan_state(plan, piece["end"])
            np.testing.assert_allclose(q, piece["q1"], atol=1e-12)
            np.testing.assert_array_equal(velocity, np.zeros(7))
            for t in np.linspace(piece["start"], piece["end"], 101):
                self.assertIsNone(model.collision(sample_plan(plan, t)))

    def test_legacy_frames_keep_position_only_commands(self):
        target = np.array(HOME)
        target[0] = 0.1
        plan = {"frames": [{"t": 0, "q": HOME}, {"t": 2, "q": target}]}
        q, velocity = sample_plan_state(plan, 1)
        np.testing.assert_allclose(q, (np.array(HOME) + target) / 2)
        np.testing.assert_array_equal(velocity, np.zeros(7))

    def test_scene_box_blocks_target(self):
        box = {
            "center": self.model.tcp(HOME),
            "size": [0.12, 0.12, 0.12],
            "enabled": True,
        }
        model = RobotModel([box])
        self.assertIn("obstacle", model.collision(HOME))
        with self.assertRaises(ValueError):
            plan_sequence(
                {"start": HOME, "steps": [{"kind": "move", "q": HOME}]}, model
            )
        disabled = RobotModel([{**box, "enabled": False}])
        self.assertIsNone(disabled.collision(HOME))

    def test_real_mesh_detour_preserves_gripper(self):
        model = RobotModel([{"center": [0.38, 0, 0.63], "size": [0.06, 0.07, 0.1]}])
        a = np.array(HOME)
        a[0] = -0.55
        b = a.copy()
        b[0] = 0.55
        self.assertFalse(edge_valid(model, a, b))
        path, method = route(model, a, b)
        self.assertEqual(method, "RRT detour")
        self.assertTrue(all(edge_valid(model, x, y) for x, y in zip(path, path[1:])))
        self.assertTrue(all(abs(q[6] - 0.025) < 1e-10 for q in path))

    def test_gripper_actions_never_move_arm(self):
        plan = plan_sequence(
            {"start": HOME, "steps": [{"kind": "gripper", "opening": 0.04}]}, self.model
        )
        for frame in plan["frames"]:
            np.testing.assert_allclose(frame["q"][:6], HOME[:6])
        closed = plan_sequence(
            {"start": HOME, "steps": [{"kind": "gripper", "opening": 0}]}, self.model
        )
        self.assertEqual(closed["frames"][-1]["q"][6], 0)

    def test_position_ik(self):
        target = HOME.copy()
        target[0] = 0.15
        target[1] = 1.25
        xyz = self.model.tcp(target)
        q = self.model.ik(xyz, HOME)
        self.assertLess(np.linalg.norm(np.array(self.model.tcp(q)) - xyz), 0.002)
        self.assertIsNone(self.model.collision(q))
        with self.assertRaises(ValueError):
            self.model.ik([5, 0, 0], HOME)

    def test_rrt_detours_and_validates_edges(self):
        # A two-dimensional wall embedded in the seven-coordinate joint space.
        class Wall:
            def collision(self, q):
                return "wall" if abs(q[0]) < 0.15 and 0.7 < q[1] < 1.7 else None

        a = np.array(HOME)
        a[0] = -0.4
        b = a.copy()
        b[0] = 0.4
        self.assertFalse(edge_valid(Wall(), a, b))
        path, method = route(Wall(), a, b, timeout=4)
        self.assertEqual(method, "RRT detour")
        self.assertTrue(all(edge_valid(Wall(), x, y) for x, y in zip(path, path[1:])))
        np.testing.assert_allclose(path[-1], b)


if __name__ == "__main__":
    unittest.main()
