import copy
import unittest
from unittest.mock import patch

from rebot_planner.server import Application


class ClearModel:
    def collision(self, q):
        return None

    def tcp(self, q):
        return [0, 0, 0]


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

    def test_live_start_never_silently_falls_back_to_editor(self):
        for changes in (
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
