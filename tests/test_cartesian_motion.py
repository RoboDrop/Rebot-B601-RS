"""No internal stops, continuous derivatives, and matching preview/commands."""
import json
import subprocess
import unittest

import numpy as np
from scipy.optimize import brentq
from scipy.spatial.transform import Rotation

from rebot_planner.cartesian_motion import build_cartesian_motion
from rebot_planner.model import HOME, LOWER, ROOT
from rebot_planner.motion import motion_limits, septic
from rebot_planner.planning import plan_sequence, sample_plan_derivatives


class CurvedJointModel:
    """A straight Cartesian line requires nonlinear joint motion."""
    def collision(self, q):
        return None

    def tcp(self, q):
        return [q[0], q[1] + q[0]**2, q[2]]

    def tcp_pose(self, q, _offset=None):
        return {"xyz": self.tcp(q), "quaternion": Rotation.from_rotvec([0, 0, q[3] + np.sin(q[0])]).as_quat().tolist()}

    def ik_pose(self, target, seed, _offset=None, **_limits):
        x, y, z = target["xyz"]
        angle = Rotation.from_quat(target["quaternion"]).as_rotvec()[2]
        return [x, y - x*x, z, angle - np.sin(x), *seed[4:]]


class CartesianMotionTests(unittest.TestCase):
    def setUp(self):
        self.model = CurvedJointModel()
        self.payload = {"start": [0, .2, .3, 0, .1, .1, .025], "speed": 10, "ramp": .5,
                        "steps": [{"kind": "delta_xyz", "delta_xyz": [.1, .015, 0]},
                                  {"kind": "delta_xyz", "delta_xyz": [-.1, -.015, 0]}]}

    def test_straight_strokes_have_no_internal_stops_and_hold_orientation(self):
        plan = plan_sequence(self.payload, self.model)
        self.assertEqual(len(plan["pieces"]), 2)
        for index, piece in enumerate(plan["pieces"]):
            direction = 1 if index == 0 else -1
            frames = [f for f in plan["frames"] if piece["start"] <= f["t"] <= piece["end"]]
            self.assertLessEqual(np.diff([f["t"] for f in frames]).max(), .02 + 1e-12)
            self.assertLessEqual(np.linalg.norm(np.diff([f["tcp"] for f in frames], axis=0), axis=1).max(), .00025 + 1e-10)
            for u in np.linspace(.01, .99, 151):
                q, v, _, _ = sample_plan_derivatives(plan, piece["start"] + u * (piece["end"] - piece["start"]))
                tcp = self.model.tcp(q)
                self.assertAlmostEqual(tcp[1], .2 + .15 * tcp[0], places=10)
                self.assertEqual(tcp[2], .3)
                self.assertAlmostEqual(q[3] + np.sin(q[0]), 0, places=9)
                self.assertEqual(q[6], .025)
                self.assertGreater(direction * v[0], 0)
                self.assertAlmostEqual(v[1] + 2*q[0]*v[0], .15*v[0], places=10)
            # Internal spline knots must not introduce stops or derivative jumps.
            for section in piece["cartesian_spline"][:-1]:
                u = brentq(lambda u: float(septic(u)) - section["end"], 0, 1)
                t = piece["start"] + u * (piece["end"] - piece["start"])
                before, after = [sample_plan_derivatives(plan, t + side*1e-8) for side in (-1, 1)]
                self.assertGreater(direction * before[1][0], 1e-5)
                for a, b in zip(before, after):
                    np.testing.assert_allclose(a, b, atol=1e-7)
        # Start, turnaround, and final stop remain smooth through jerk.
        for t in (0, plan["pieces"][0]["end"], plan["duration"]):
            for side in (-1, 0, 1):
                for derivative in sample_plan_derivatives(plan, t + side*1e-8)[1:]:
                    np.testing.assert_allclose(derivative, 0, atol=1e-7)

    def test_analytic_derivatives_and_conservative_limits_cover_the_entire_curve(self):
        for speed, ramp in ((.5, .25), (10, .5), (60, 1)):
            with self.subTest(speed=speed, ramp=ramp):
                plan = plan_sequence({**self.payload, "speed": speed, "ramp": ramp}, self.model)
                for t in np.linspace(0, plan["duration"], 501):
                    q, *actual = sample_plan_derivatives(plan, t)
                    for name, value in zip(("velocity", "acceleration", "jerk"), actual):
                        self.assertTrue(np.all(np.abs(value) <= np.array(plan["peaks"][name]) + 1e-10))
                        self.assertTrue(np.all(np.array(plan["peaks"][name]) <= np.array(plan["limits"][name]) + 1e-12))
                for t in np.linspace(.1, plan["pieces"][0]["end"] - .1, 17):
                    actual = sample_plan_derivatives(plan, t)
                    # Keep the finite-difference interval proportional to motion time.
                    dt = 1e-5 / max(1, speed / 20)
                    before, after = [sample_plan_derivatives(plan, t + side*dt) for side in (-1, 1)]
                    for order in range(1, 4):
                        np.testing.assert_allclose(actual[order], (after[order-1] - before[order-1]) / (2 * dt), atol=1e-8)

    def test_short_strokes_and_speed_scaling(self):
        for length in (.001, .008, .014, .019, .024, .1):
            steps = [{"kind": "delta_xyz", "delta_xyz": [length, 0, 0]}]
            slow, fast = [plan_sequence({**self.payload, "steps": steps, "speed": speed}, self.model) for speed in (20, 60)]
            self.assertAlmostEqual(fast["duration"], slow["duration"] / 3)
            np.testing.assert_array_equal(sample_plan_derivatives(slow, -1)[0], slow["start"])
            np.testing.assert_array_equal(sample_plan_derivatives(slow, slow["duration"])[0], slow["pieces"][-1]["q1"])
            for frame in slow["frames"]:
                np.testing.assert_allclose(sample_plan_derivatives(slow, frame["t"])[0], frame["q"], atol=1e-14)

    def test_step_override_preserves_spline_and_retimes_only_selected_stroke(self):
        from copy import deepcopy
        payload = {**self.payload, "speed": 57.25}
        baseline = plan_sequence(payload, self.model)
        changed = deepcopy(payload)
        changed["steps"][1]["speed"] = 28.625
        slower = plan_sequence(changed, self.model)
        self.assertEqual(baseline["pieces"][0], slower["pieces"][0])
        a, b = baseline["pieces"][1], slower["pieces"][1]
        self.assertEqual(a["cartesian_spline"], b["cartesian_spline"])
        self.assertAlmostEqual(b["end"]-b["start"], 2*(a["end"]-a["start"]))
        for u in np.linspace(.01, .99, 101):
            before = sample_plan_derivatives(baseline, a["start"]+u*(a["end"]-a["start"]))
            after = sample_plan_derivatives(slower, b["start"]+u*(b["end"]-b["start"]))
            for order in range(4):
                np.testing.assert_allclose(after[order], before[order]/2**order, atol=1e-11)

    def test_smoothing_is_collision_checked_on_the_new_curve(self):
        class BlockedCurve(CurvedJointModel):
            def collision(self, q):
                return "spline obstacle" if .047 < q[0] < .053 and .204 < q[1] < .206 else None
        with self.assertRaisesRegex(ValueError, "spline obstacle"):
            plan_sequence(self.payload, BlockedCurve())

    def test_between_waypoint_joint_limit_overshoot_is_rejected(self):
        path = np.tile(HOME, (6, 1))
        path[:, 0] = LOWER[0] + np.array([0, .01, .001, .01, 0, .01])
        with self.assertRaisesRegex(ValueError, "joint limits between waypoints"):
            build_cartesian_motion(path, motion_limits(10), .25)

    def test_exported_curve_matches_browser_preview_and_hardware_sampler(self):
        mixed = {**self.payload, "steps": [
            {"kind": "move", "q": [.02, .21, .31, -.02, .1, .1, .025]},
            {**self.payload["steps"][0], "speed": 5}, self.payload["steps"][1], {"kind": "wait", "seconds": .3},
            {"kind": "move", "q": self.payload["start"]},
        ]}
        plan = json.loads(json.dumps(plan_sequence(mixed, self.model)))
        times = list(np.linspace(-1, plan["duration"] + 1, 401)) + [p["end"] for p in plan["pieces"]]
        code = "import {sample} from './web/src/document.js'; let s=''; for await (const c of process.stdin) s+=c; const {plan,times}=JSON.parse(s); console.log(JSON.stringify(times.map(t=>sample(plan,t))));"
        result = subprocess.run(["node", "--input-type=module", "-e", code], cwd=ROOT,
                                input=json.dumps({"plan": plan, "times": times}), text=True,
                                capture_output=True, check=True)
        np.testing.assert_allclose(json.loads(result.stdout),
                                   [sample_plan_derivatives(plan, t)[0] for t in times], atol=1e-14)


if __name__ == "__main__":
    unittest.main()
