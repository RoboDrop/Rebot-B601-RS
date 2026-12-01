import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from rebot_planner.hardware import Hardware
from rebot_planner.model import HOME, ROOT

from tests.test_hardware import ClearMonitor, FakeController


class TelemetryTests(unittest.TestCase):
    def setUp(self):
        folder = self.enterContext(TemporaryDirectory())
        config = json.loads((ROOT / "config/hardware.example.json").read_text())
        config.update(calibration_verified=True, profile_verified=True)
        path = Path(folder) / "hardware.json"
        path.write_text(json.dumps(config))
        self.hw = Hardware(path, allow_execution=True, controller_factory=FakeController)
        self.addCleanup(self.hw.shutdown)
        self.hw.connect()

    def attach_torque(self, index, torque, sequence):
        motor = self.hw.motors[index]
        original = motor.get_state_snapshot

        def snapshot():
            sample = original()
            sample.state.torq = torque
            sample.feedback_sequence = sequence
            return sample

        motor.get_state_snapshot = snapshot

    def test_cached_telemetry_is_reported_with_its_sequence_without_sending_commands(self):
        self.attach_torque(6, -0.35, 72)
        state = self.hw.refresh()
        self.assertTrue(state["feedback_valid"])
        self.assertEqual(state["torque_nm"], [None] * 6 + [-0.35])
        self.assertEqual(state["feedback_sequence"], [None] * 6 + [72])
        self.assertIn("Jaw force is unmeasured", state["torque_feedback_note"])
        self.assertEqual(self.hw.controller.calls, [])
        self.hw.feedback_sample_at -= 1
        self.assertFalse(self.hw.status()["feedback_valid"])
        self.assertEqual(self.hw.status()["torque_nm"], [])
        self.assertEqual(self.hw.refresh()["torque_nm"][-1], -0.35)
        disconnected = self.hw.disconnect()
        self.assertFalse(disconnected["feedback_valid"])
        self.assertEqual(disconnected["torque_nm"], [])
        self.assertEqual(disconnected["feedback_sequence"], [])

    def test_invalid_effort_or_stale_snapshot_clears_displayed_telemetry(self):
        self.attach_torque(6, 0.4, 80)
        self.assertEqual(self.hw.refresh()["torque_nm"][-1], 0.4)
        self.hw.controller.age = 0.31
        stale = self.hw.refresh()
        self.assertFalse(stale["feedback_valid"])
        self.assertEqual(stale["torque_nm"], [])
        self.assertEqual(stale["feedback_sequence"], [])
        self.hw.controller.age = 0
        self.attach_torque(6, float("nan"), 81)
        invalid = self.hw.refresh()
        self.assertEqual(invalid["phase"], "fault")
        self.assertIn("J7 non-finite motor torque", invalid["error"])
        self.assertFalse(invalid["feedback_valid"])
        self.assertEqual(invalid["torque_nm"], [])
        self.assertEqual(invalid["feedback_sequence"], [])

    def test_delayed_send_records_failed_cycle_before_disabling(self):
        self.attach_torque(6, 0.2, 102)
        clock = SimpleNamespace(now=100)
        clock.monotonic = lambda: clock.now

        class TimedMonitor(ClearMonitor):
            def check(self, q):
                clock.now += 0.008

        motor = self.hw.motors[6]
        send = motor.send_mit

        def slow_send(*args):
            send(*args)
            if motor.enabled:
                clock.now += 0.18

        motor.send_mit = slow_send
        plan = {"id": "test-overrun", "start": HOME, "duration": 0.05,
                "frames": [{"t": 0, "q": HOME}, {"t": 0.05, "q": HOME}]}
        with (
            patch("rebot_planner.hardware.time", clock),
            patch("rebot_planner.hardware.CollisionMonitor", TimedMonitor),
        ):
            self.hw.execute(plan)
            self.hw.worker.join(timeout=2)
        self.assertFalse(self.hw.worker.is_alive())
        self.assertEqual(self.hw.last_fault["error"], "Control loop overrun")
        self.assertTrue(all(not motor.enabled for motor in self.hw.motors))

        trace = self.hw.motion_trace()
        self.assertEqual(len(trace["samples"]), 1)
        failed = trace["samples"][0]
        self.assertEqual(failed, trace["overrun_sample"])
        self.assertTrue(failed["control_overrun"])
        self.assertAlmostEqual(failed["command_latency"], 0.008)
        self.assertAlmostEqual(failed["send_duration"], 0.18)
        self.assertAlmostEqual(failed["cycle_elapsed_s"], 0.188)
        self.assertEqual(failed["torque_nm"][-1], 0.2)
        self.assertEqual(failed["feedback_sequence"][-1], 102)

    def test_late_wakeup_without_gravity_records_gap_before_disabling(self):
        clock = SimpleNamespace(now=100.)
        clock.monotonic = lambda: clock.now
        def wait(abort, deadline, **kwargs): clock.now = deadline + .151
        plan = {"id": "test-wakeup", "start": HOME, "duration": 1.,
                "frames": [{"t": 0, "q": HOME}, {"t": 1, "q": HOME}]}
        with patch('rebot_planner.hardware.time', clock), \
             patch('rebot_planner.hardware.CollisionMonitor', ClearMonitor), \
             patch('rebot_planner.hardware.wait_control_deadline', wait):
            self.hw.execute(plan)
            self.hw.worker.join(2)
        self.assertFalse(self.hw.worker.is_alive())
        self.assertEqual(self.hw.last_fault['error'], 'Control loop overrun')
        self.assertFalse(any(m.enabled for m in self.hw.motors))
        event = self.hw.trace.metadata['control_overruns']['first']
        self.assertEqual(event['stage'], 'loop_start')
        self.assertAlmostEqual(event['lateness_s'], .151)
        self.assertTrue(all(age > .15 for age in event['command_age_s']))


if __name__ == "__main__":
    unittest.main()
