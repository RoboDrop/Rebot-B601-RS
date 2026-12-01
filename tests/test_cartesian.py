import copy
import json
from pathlib import Path
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from rebot_planner.model import RobotModel
from rebot_planner.motion import septic
from rebot_planner.planning import plan_sequence, sample_plan


START = [0.06, 1.2, 1.6, 0.08, 0.22, 0.05, 0.025]
TOOL_OFFSET = [0, 0.005, 0.028]


class CartesianTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = RobotModel()

    def test_tool_offset_rotates_with_gripper_and_pose_ik_preserves_opening(self):
        target_joints = np.array(START) + [0.07, 0.03, -0.02, 0.01, 0.04, -0.02, 0]
        wrist = self.model.tcp_pose(target_joints)
        target = self.model.tcp_pose(target_joints, TOOL_OFFSET)
        rotation = Rotation.from_quat(wrist["quaternion"])
        np.testing.assert_allclose(wrist["xyz"], self.model.tcp(target_joints))
        np.testing.assert_allclose(target["xyz"], wrist["xyz"] + rotation.apply(TOOL_OFFSET))

        q = self.model.ik_pose(target, START, TOOL_OFFSET)
        self.assertEqual(q[6], START[6])
        self.assertIsNone(self.model.collision(q))
        reached = self.model.tcp_pose(q, TOOL_OFFSET)
        np.testing.assert_allclose(reached["xyz"], target["xyz"], atol=1e-6)
        self.assertLess((rotation.inv() * Rotation.from_quat(reached["quaternion"])).magnitude(), 1e-6)

    def test_orientation_only_target_accepts_quaternion_sign_and_rejects_branch_jump(self):
        target_joints = START.copy()
        target_joints[5] += 0.25
        target = self.model.tcp_pose(target_joints)
        np.testing.assert_allclose(target["xyz"], self.model.tcp(START))
        target["quaternion"] = [-value for value in target["quaternion"]]
        q = self.model.ik_pose(target, START)
        self.assertAlmostEqual(q[5], target_joints[5], places=6)
        with self.assertRaisesRegex(ValueError, "unreachable near the seed"):
            self.model.ik_pose(target, START, max_joint_delta=0.02)

    def test_cartesian_plan_checks_timed_motion_and_holds_gripper(self):
        target_joints = np.array(START) + [0.07, 0.03, -0.02, 0.01, 0.04, -0.02, 0]
        start = self.model.tcp_pose(START, TOOL_OFFSET)
        goal = self.model.tcp_pose(target_joints, TOOL_OFFSET)
        plan = plan_sequence({
            "start": START, "tool_offset": TOOL_OFFSET,
            "steps": [{"kind": "cartesian", "target": goal}],
        }, self.model)
        metrics = plan["segments"][0]["cartesian"]
        self.assertGreater(metrics["waypoints"], 1)
        self.assertEqual(plan["segments"][0]["method"], "Cartesian")
        self.assertEqual(plan["tool_offset"], TOOL_OFFSET)
        np.testing.assert_allclose(plan["frames"][0]["tcp"], start["xyz"])

        linear = np.array(goal["xyz"]) - start["xyz"]
        rotations = Slerp([0, 1], Rotation.from_quat([start["quaternion"], goal["quaternion"]]))
        self.assertEqual(len(plan["pieces"]), 1)
        for piece in plan["pieces"]:
            for fraction in np.linspace(0, 1, 19):
                elapsed = piece["start"] + (piece["end"] - piece["start"]) * fraction
                progress = septic(fraction)
                q = sample_plan(plan, elapsed)
                self.assertEqual(q[6], START[6])
                self.assertIsNone(self.model.collision(q))
                pose = self.model.tcp_pose(q, TOOL_OFFSET)
                position_error = np.linalg.norm(np.array(pose["xyz"]) - (start["xyz"] + linear * progress))
                angular_error = (rotations(progress).inv() * Rotation.from_quat(pose["quaternion"])).magnitude()
                self.assertLessEqual(position_error, plan["cartesian"]["position_tolerance_m"])
                self.assertLessEqual(angular_error, plan["cartesian"]["angular_tolerance_rad"])

    def test_valid_endpoints_do_not_hide_cartesian_drift_or_collision(self):
        class NonlinearPath:
            def __init__(self, failure):
                self.failure = failure

            def collision(self, q):
                return "intermediate obstacle" if self.failure == "collision" and 0.04 < q[0] < 0.06 else None

            def tcp(self, q):
                return self.tcp_pose(q)["xyz"]

            def tcp_pose(self, q, _offset=None):
                bump = np.sin(np.pi * q[0] / 0.1)
                y = 0.01 * bump if self.failure == "position" else 0
                angle = 0.1 * bump if self.failure == "angle" else 0
                return {"xyz": [0.04 * q[0], y, 0], "quaternion": Rotation.from_rotvec([0, 0, angle]).as_quat()}

            def ik_pose(self, target, seed, _offset, **_limits):
                return [target["xyz"][0] / 0.04, *seed[1:]]

        start = [0, *START[1:]]
        target = {"xyz": [0.004, 0, 0], "quaternion": [0, 0, 0, 1]}
        for step in ({"kind": "cartesian", "target": target}, {"kind": "linear_xy", "delta_xy": [.004, 0]},
                     {"kind": "delta_xyz", "delta_xyz": [.004, 0, 0]}):
            for failure in ("position", "angle", "collision"):
                with self.subTest(kind=step["kind"], failure=failure):
                    model = NonlinearPath(failure)
                    expect = "intermediate obstacle" if failure == "collision" else "Timed Cartesian path exceeds"
                    with self.assertRaisesRegex(ValueError, expect):
                        plan_sequence({"start": start, "steps": [step]}, model)

    def test_linear_xy_holds_entire_pose_along_diagonal_and_returns_after_prior_move(self):
        approach = np.array(START) + [.03, .02, -.02, .01, .01, -.01, 0]
        payload = {"start": START, "tool_offset": TOOL_OFFSET, "steps": [
            {"kind": "move", "q": approach.tolist()},
            {"kind": "linear_xy", "delta_xy": [-.015, .01]},
            {"kind": "wait", "seconds": .1},
            {"kind": "linear_xy", "delta_xy": [.015, -.01]},
        ]}
        before = copy.deepcopy(payload)
        plan = plan_sequence(payload, self.model)
        self.assertEqual(payload, before)
        initial = self.model.tcp_pose(approach, TOOL_OFFSET)
        first = plan["segments"][1]["cartesian"]["start_pose"]
        np.testing.assert_allclose(first["xyz"], initial["xyz"], atol=1e-9)
        for segment in (plan["segments"][1], plan["segments"][3]):
            self.assertEqual(segment["method"], "Linear XY")
            metrics = segment["cartesian"]
            origin = np.array(metrics["start_pose"]["xyz"])
            displacement = np.array([*metrics["delta_xy"], 0])
            np.testing.assert_allclose(metrics["target_pose"]["xyz"], origin + displacement)
            rotation = Rotation.from_quat(metrics["start_pose"]["quaternion"])
            pieces = [p for p in plan["pieces"] if p["start"] >= segment["start"] and p["end"] <= segment["end"]]
            self.assertEqual(len(pieces), 1)
            for edge, piece in enumerate(pieces):
                # Sample between the planner's own checks as well as at its endpoints.
                for fraction in np.linspace(0, 1, 23):
                    q = sample_plan(plan, piece["start"] + fraction * (piece["end"] - piece["start"]))
                    pose = self.model.tcp_pose(q, TOOL_OFFSET)
                    progress = (edge + septic(fraction)) / len(pieces)
                    self.assertLessEqual(np.linalg.norm(np.array(pose["xyz"]) - origin - displacement * progress), .001)
                    self.assertLessEqual(abs(pose["xyz"][2] - origin[2]), .001)
                    self.assertLessEqual((rotation.inv() * Rotation.from_quat(pose["quaternion"])).magnitude(), .01)
                    self.assertEqual(q[6], START[6])
        np.testing.assert_allclose(self.model.tcp_pose(plan["frames"][-1]["q"], TOOL_OFFSET)["xyz"], initial["xyz"], atol=1e-6)

    def test_linear_xy_invalid_or_unreachable_motion_never_uses_joint_route(self):
        for delta in (None, [], [0], [0, 0, 0], [float("nan"), 0], [float("inf"), 0],
                      [1.01, 0], [True, 0], [".01", 0], [0, 0]):
            with self.subTest(delta=delta), self.assertRaisesRegex(ValueError, "Linear XY"):
                plan_sequence({"start": START, "steps": [{"kind": "linear_xy", "delta_xy": delta}]}, self.model)
        with patch("rebot_planner.planning.route", side_effect=AssertionError("Must not detour")):
            with patch.object(self.model, "ik_pose", side_effect=ValueError("unreachable")):
                with self.assertRaisesRegex(ValueError, "Cartesian waypoint.*unreachable"):
                    plan_sequence({"start": START, "steps": [{"kind": "linear_xy", "delta_xy": [.02, .01]}]}, self.model)

    def test_delta_xyz_moves_the_offset_tool_tip_in_three_base_axes(self):
        delta = np.array([-.005, .003, .004])
        initial = self.model.tcp_pose(START, TOOL_OFFSET)
        plan = plan_sequence({'start': START, 'tool_offset': TOOL_OFFSET, 'speed': 5,
            'steps': [{'kind': 'delta_xyz', 'delta_xyz': delta.tolist()}]}, self.model)
        rotation = Rotation.from_quat(initial['quaternion'])
        for fraction in np.linspace(0, 1, 23):
            q = sample_plan(plan, plan['duration'] * fraction)
            pose = self.model.tcp_pose(q, TOOL_OFFSET)
            np.testing.assert_allclose(pose['xyz'], np.array(initial['xyz']) + delta * septic(fraction), atol=.001)
            self.assertLess((rotation.inv() * Rotation.from_quat(pose['quaternion'])).magnitude(), .01)
            self.assertIsNone(self.model.collision(q))
            self.assertEqual(q[6], START[6])
        np.testing.assert_allclose(pose['xyz'], np.array(initial['xyz']) + delta, atol=1e-6)

    def test_saved_linear_xy_example_plans_with_constant_height_and_orientation(self):
        project = json.loads((Path(__file__).resolve().parents[1] / "projects/linear-xy-example.json").read_text())
        plan = plan_sequence({**project, "start": project["steps"][0]["q"]}, self.model)
        self.assertEqual([s["method"] for s in plan["segments"]][2:4], ["Linear XY", "Linear XY"])
        outward, returning = [s["cartesian"] for s in plan["segments"] if s["method"] == "Linear XY"]
        np.testing.assert_allclose(outward["target_pose"]["xyz"], np.array(outward["start_pose"]["xyz"]) + [.02, .01, 0])
        np.testing.assert_allclose(returning["target_pose"]["xyz"], outward["start_pose"]["xyz"], atol=1e-6)
        for metrics in (outward, returning):
            self.assertLessEqual(metrics["max_position_error_m"], .001)
            self.assertLessEqual(metrics["max_angular_error_rad"], .01)

    def test_folded_home_100mm_xy_return_completes_dense_cad_validation(self):
        # User-reported timeout at return section 16/21: raising the budget to
        # 45 s alone was insufficient. Exercise the full 100 mm user sequence.
        home = [0, 0, .00008522139978595078, .00007667541649425402,
                -.00011504888971103355, .0000766992598073557, .0016927528659910244]
        plan = plan_sequence({"start": home, "speed": 10, "ramp": .5, "steps": [
            {"kind": "move", "q": home},
            {"kind": "linear_xy", "delta_xy": [.1, .01]},
            {"kind": "linear_xy", "delta_xy": [-.1, -.01]},
            {"kind": "move", "q": home},
        ]}, self.model)
        self.assertEqual(len(plan["pieces"]), 4)
        # Shorter execution removes repeated stopped-time frames, but spatial
        # validation remains dense throughout both uninterrupted strokes.
        self.assertGreater(len(plan["frames"]), 1700)
        for segment in plan["segments"][1:3]:
            self.assertEqual(segment["method"], "Linear XY")
            metrics = segment["cartesian"]
            self.assertEqual(metrics["waypoints"], 21)
            self.assertLessEqual(metrics["max_position_error_m"], .001)
            self.assertLessEqual(metrics["max_angular_error_rad"], .01)
            self.assertEqual(metrics["start_pose"]["xyz"][2], metrics["target_pose"]["xyz"][2])
        np.testing.assert_allclose(plan["segments"][2]["cartesian"]["target_pose"]["xyz"],
                                   self.model.tcp(home), atol=1e-6)

    def test_invalid_pose_offset_and_waypoint_budget(self):
        target = self.model.tcp_pose(START)
        for quaternion in ([0, 0, 0, 0], [0, 0, 0, 2], [0, 0, float("nan"), 1], [0, 0, 1]):
            with self.subTest(quaternion=quaternion):
                with self.assertRaisesRegex(ValueError, "quaternion"):
                    self.model.ik_pose({**target, "quaternion": quaternion}, START)
        with self.assertRaisesRegex(ValueError, "Tool offset"):
            self.model.tcp_pose(START, [10, 0, 0])
        with self.assertRaisesRegex(ValueError, "waypoint budget"):
            plan_sequence({
                "start": START,
                "steps": [{"kind": "cartesian", "target": {**target, "xyz": [-1.9, 0, 0]}}],
            }, self.model)


if __name__ == "__main__":
    unittest.main()
