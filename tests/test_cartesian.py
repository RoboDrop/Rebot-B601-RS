import copy
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from rebot_planner.jog import plan_live
from rebot_planner.jog_stream import live_items
from rebot_planner.model import RobotModel, coupling_transform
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
        for step in ({"kind": "cartesian", "target": target},
                     {"kind": "delta_xyz", "delta_xyz": [.004, 0, 0]}):
            for failure in ("position", "angle", "collision"):
                with self.subTest(kind=step["kind"], failure=failure):
                    model = NonlinearPath(failure)
                    expect = "intermediate obstacle" if failure == "collision" else "Timed Cartesian path exceeds"
                    with self.assertRaisesRegex(ValueError, expect):
                        plan_sequence({"start": start, "steps": [step]}, model)

    def test_delta_xy_holds_entire_pose_along_diagonal_and_returns_after_prior_move(self):
        approach = np.array(START) + [.03, .02, -.02, .01, .01, -.01, 0]
        payload = {"start": START, "tool_offset": TOOL_OFFSET, "steps": [
            {"kind": "move", "q": approach.tolist()},
            {"kind": "delta_xyz", "delta_xyz": [-.015, .01, 0]},
            {"kind": "wait", "seconds": .1},
            {"kind": "delta_xyz", "delta_xyz": [.015, -.01, 0]},
        ]}
        before = copy.deepcopy(payload)
        plan = plan_sequence(payload, self.model)
        self.assertEqual(payload, before)
        initial = self.model.tcp_pose(approach, TOOL_OFFSET)
        first = plan["segments"][1]["cartesian"]["start_pose"]
        np.testing.assert_allclose(first["xyz"], initial["xyz"], atol=1e-9)
        for segment in (plan["segments"][1], plan["segments"][3]):
            self.assertEqual(segment["method"], "Delta XYZ")
            metrics = segment["cartesian"]
            origin = np.array(metrics["start_pose"]["xyz"])
            displacement = np.array(metrics["delta_xyz"])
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

    def test_delta_xyz_invalid_or_unreachable_motion_never_uses_joint_route(self):
        for delta in (None, [], [0], [0, 0], [0, 0, 0, 0], [float("nan"), 0, 0], [float("inf"), 0, 0],
                      [1.01, 0, 0], [True, 0, 0], [".01", 0, 0], [0, 0, 0]):
            with self.subTest(delta=delta), self.assertRaisesRegex(ValueError, "Delta XYZ"):
                plan_sequence({"start": START, "steps": [{"kind": "delta_xyz", "delta_xyz": delta}]}, self.model)
        invalid = {"frame": "wrong", "delta_xyz": [.001, 0, 0]}
        with self.assertRaisesRegex(ValueError, "frame"):
            plan_sequence({"start": START, "steps": [{"kind": "delta_xyz", **invalid}]}, self.model)
        with self.assertRaisesRegex(ValueError, "frame"):
            live_items([{"kind": "move", "id": "a", "speed": 1., "delta_m": invalid["delta_xyz"],
                         "frame": invalid["frame"]}], "wingman")
        with patch("rebot_planner.planning.route", side_effect=AssertionError("Must not detour")):
            with patch.object(self.model, "ik_pose", side_effect=ValueError("unreachable")):
                with self.assertRaisesRegex(ValueError, "Cartesian waypoint.*unreachable"):
                    plan_sequence({"start": START, "steps": [{"kind": "delta_xyz", "delta_xyz": [.02, .01, 0]}]}, self.model)

    def test_changer_axes_match_across_repeat_push_and_live_items(self):
        model = RobotModel(tool="wingman")
        start = [*START[:6], 0.]
        turned = [*start[:5], .8, 0.]
        delta = [.003, -.001, .002]
        stroke = {"delta_xyz": delta, "frame": "tool"}
        plan = plan_sequence({"start": start, "speed": 5, "steps": [
            {"kind": "loop", "count": 2, "steps": [
                {"kind": "delta_xyz", **stroke}, {"kind": "move", "q": turned}]},
            {"kind": "force_xyz", **stroke, "force_n": 2.},
        ]}, model)
        for i, q, kind in [(0, start, "move"), (2, turned, "nudge")]:
            origin = coupling_transform(q)
            displacement = origin[:3, :3] @ delta
            target = origin[:3, 3] + displacement
            cart = plan["segments"][i]["cartesian"]
            self.assertEqual(cart["frame"], "tool")
            np.testing.assert_allclose(cart["target_pose"]["xyz"], target, atol=1e-10)
            item, = live_items([{"kind": kind, "frame": "tool", "delta_m": delta,
                                 "id": "a", "speed": 1.}], "wingman")
            live = plan_live({"tool": "wingman", "live": item, "state": [q] + [[0.] * 7] * 3}, model)
            np.testing.assert_allclose(model.tcp(live["end"]), target, atol=2e-5)
        np.testing.assert_allclose(plan["force_moves"][0]["direction"], displacement / np.linalg.norm(delta))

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

    def test_folded_home_100mm_xy_return_completes_dense_cad_validation(self):
        # User-reported timeout at return section 16/21: raising the budget to
        # 45 s alone was insufficient. Exercise the full 100 mm user sequence.
        home = [0, 0, .00008522139978595078, .00007667541649425402,
                -.00011504888971103355, .0000766992598073557, .0016927528659910244]
        plan = plan_sequence({"start": home, "speed": 10, "ramp": .5, "steps": [
            {"kind": "move", "q": home},
            {"kind": "delta_xyz", "delta_xyz": [.1, .01, 0]},
            {"kind": "delta_xyz", "delta_xyz": [-.1, -.01, 0]},
            {"kind": "move", "q": home},
        ]}, self.model)
        self.assertEqual(len(plan["pieces"]), 4)
        # Shorter execution removes repeated stopped-time frames, but spatial
        # validation remains dense throughout both uninterrupted strokes.
        self.assertGreater(len(plan["frames"]), 1700)
        for segment in plan["segments"][1:3]:
            self.assertEqual(segment["method"], "Delta XYZ")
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
