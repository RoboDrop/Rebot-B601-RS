import copy
import unittest
from unittest.mock import patch

from rebot_planner.server import Application


class ClearModel:
    def collision(self, q):
        return None

    def tcp(self, q):
        return [0, 0, 0]


class LinearModel(ClearModel):
    def tcp_pose(self, q, _offset=None):
        return {"xyz": [q[0], q[1], q[2]], "quaternion": [0, 0, 0, 1]}

    def ik_pose(self, target, seed, _offset=None, **_limits):
        return [*target["xyz"], *seed[3:]]


class ReadOnlyHardware:
    def __init__(self):
        self.reads = 0
        self.state = {
            "phase": "ready",
            "calibrated": True,
            "actual": [0.0005, 0, 0, -0.001, -0.0065, 0.0887, 0],
            "motor_states": [0] * 7,
        }

    def read(self):
        self.reads += 1
        return self.state


class LiveStartTests(unittest.TestCase):
    def setUp(self):
        self.hw = ReadOnlyHardware()
        self.app = Application(self.hw)
        self.app.model = lambda _: ClearModel()
        home = list(self.hw.state["actual"])
        edited = list(home)
        edited[0] = -0.537
        self.payload = {
            "start_source": "live",
            "start": edited,
            "speed": 0.45,
            "obstacles": [],
            "steps": [
                {"kind": "move", "name": "home", "q": home},
                {"kind": "move", "name": "basemove", "q": edited},
                {"kind": "move", "name": "home", "q": home},
            ],
        }

    def test_last_edited_target_never_becomes_live_start(self):
        before = copy.deepcopy(self.payload)
        plan = self.app.post("/api/plan", self.payload)
        self.assertEqual(self.hw.reads, 1)
        self.assertEqual(plan["start"], self.hw.state["actual"])
        self.assertEqual(plan["frames"][0]["q"], self.hw.state["actual"])
        self.assertEqual(plan["start_source"], "live")
        self.assertEqual(
            [s["name"] for s in plan["segments"]], ["home", "basemove", "home"]
        )
        # The first step is already at home; it must not add travel from the
        # edited target. Total duration depends on the smoothing profile.
        self.assertAlmostEqual(plan["segments"][0]["end"], 0.25)
        self.assertEqual(plan["pieces"][0]["q0"], plan["pieces"][0]["q1"])
        self.assertEqual(self.payload, before)
        for actual, expected in zip(plan["frames"][-1]["q"], before["steps"][-1]["q"]):
            self.assertAlmostEqual(actual, expected, places=12)

    def test_simulation_keeps_editor_start_without_reading_hardware(self):
        self.payload["start_source"] = "editor"
        plan = self.app.post("/api/plan", self.payload)
        self.assertEqual(self.hw.reads, 0)
        self.assertEqual(plan["start"], self.payload["start"])

    def test_delta_xyz_resolves_from_fresh_live_pose_and_is_retained(self):
        self.app.model = lambda _: LinearModel()
        self.payload["steps"] = [{"kind": "delta_xyz", "delta_xyz": [.02, .01, 0]}]
        plan = self.app.post("/api/plan", self.payload)
        self.assertEqual(self.hw.reads, 1)
        self.assertEqual(plan["start"], self.hw.state["actual"])
        metrics = plan["segments"][0]["cartesian"]
        actual = self.hw.state["actual"]
        self.assertEqual(metrics["start_pose"]["xyz"], actual[:3])
        self.assertEqual(metrics["target_pose"]["xyz"], [actual[0] + .02, actual[1] + .01, actual[2]])
        self.assertIs(self.app.plans[plan["id"]], plan)

    def test_live_start_never_silently_falls_back_to_editor(self):
        for changes in (
            {"pose_warning": "Live pose outside model limits: J2"},
            {"actual": None},
            {"calibrated": False},
            {"phase": "running"},
            {"motor_states": [2] * 7},
        ):
            original = self.hw.state.copy()
            self.hw.state.update(changes)
            with self.assertRaises(ValueError):
                self.app.post("/api/plan", self.payload)
            self.hw.state = original
        with patch.object(self.hw, "read", side_effect=RuntimeError("offline")):
            with self.assertRaisesRegex(RuntimeError, "offline"):
                self.app.post("/api/plan", self.payload)

    def test_resting_on_a_recorded_stop_is_not_a_collision(self):
        from rebot_planner.model import PROFILE
        stop = PROFILE["lower"][2]

        class StopCollisionModel(ClearModel):
            def collision(self, q):
                return "past the J3 stop" if q[2] < stop - 1e-12 else None

        self.app.model = lambda _: StopCollisionModel()
        # Bumper compression inside the feedback noise band: plans normally.
        self.hw.state["measured"] = list(self.hw.state["actual"])
        self.hw.state["measured"][2] = stop - 0.0005
        self.app.post("/api/plan", self.payload)
        # A real overrun beyond the band is still checked as measured.
        self.hw.state["measured"][2] = stop - 0.01
        with self.assertRaisesRegex(ValueError, "Live pose collision: past the J3 stop"):
            self.app.post("/api/plan", self.payload)

    def test_projected_start_does_not_hide_measured_collision(self):
        self.hw.state["measured"] = list(self.hw.state["actual"])
        self.hw.state["measured"][1] = -0.003835

        class BoundaryCollisionModel(ClearModel):
            def collision(self, q):
                return "measured contact" if q[1] < 0 else None

        self.app.model = lambda _: BoundaryCollisionModel()
        with self.assertRaisesRegex(ValueError, "Live pose collision: measured contact"):
            self.app.post("/api/plan", self.payload)
