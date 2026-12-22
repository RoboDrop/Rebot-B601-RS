"""Fake-motor checks for observing and replanning without releasing the arm."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import patch

import numpy as np

from rebot_planner.hardware import Hardware, _HoldPositionWindow
from rebot_planner.model import HOME, ROOT
from rebot_planner.server import Application
from rebot_planner.planning_worker import PlanningWorker
from tests.test_hardware import ClearModel, ClearMonitor, FakeController
from tests.test_planning_worker import clear_planner_process


class HeldExecutionTests(unittest.TestCase):
    def setUp(self):
        folder = Path(self.enterContext(TemporaryDirectory()))
        path = folder / "hardware.json"
        config = json.loads((ROOT / "config/hardware.example.json").read_text())
        config.update(calibration_verified=True, profile_verified=True)
        path.write_text(json.dumps(config))
        self.hw = Hardware(path, allow_execution=True, controller_factory=FakeController)
        self.addCleanup(self.hw.shutdown)
        self.enterContext(patch("rebot_planner.hardware.CollisionMonitor", ClearMonitor))
        self.hw.connect()
        for motor in self.hw.motors:
            snapshot = motor.get_state_snapshot
            counter = [0]

            def sequenced_snapshot(snapshot=snapshot, counter=counter):
                state = snapshot()
                counter[0] += 1
                state.feedback_sequence = counter[0]
                return state

            motor.get_state_snapshot = sequenced_snapshot
        self.app = Application(self.hw)
        self.app.held_planner = PlanningWorker(worker_target=clear_planner_process)
        self.addCleanup(self.app.held_planner.close)
        self.app.model = lambda _: ClearModel()

    def wait_for(self, predicate, timeout=4):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            state = self.hw.heartbeat(self.hw.lease)
            if predicate(state):
                return state
            if state["phase"] == "fault":
                self.fail(state["error"])
            time.sleep(0.01)
        self.fail(f"Timed out: {self.hw.status()}")

    def start_hold(self, max_run_seconds=30):
        plan = self.app.post("/api/plan", {
            "start_source": "live", "obstacles": [],
            "steps": [{"kind": "wait", "seconds": 0.05}],
        })
        result = self.app.post("/api/execute", {
            "plan_id": plan["id"], "confirm": "EXECUTE ON REBOT",
            "max_run_seconds": max_run_seconds,
        })
        self.wait_for(lambda state: state["hold_settled"])
        return result["lease"]

    def held_plan(self, lease, shift=0.025):
        target = list(self.hw.hold_target)
        target[0] += shift
        return self.app.post("/api/plan", {
            "start_source": "held", "lease": lease, "obstacles": [],
            "speed": 5, "steps": [{"q": target}],
        })

    def test_continue_preserves_torque_owner_watchdog_gains_and_command_start(self):
        lease = self.start_hold()
        worker = self.hw.worker
        deadline = self.hw.run_deadline
        held_target = list(self.hw.hold_target)
        calls = len(self.hw.controller.calls)
        with patch.object(self.hw, "read", side_effect=AssertionError("CAN read during held planning")):
            plan = self.held_plan(lease)
        self.assertEqual(plan["start"], held_target)
        self.assertNotIn("lease", plan)
        result = self.app.post("/api/continue", {
            "plan_id": plan["id"], "lease": lease, "confirm": "EXECUTE ON REBOT",
        })
        self.assertTrue(result["continuation_pending"])
        self.wait_for(lambda state: state["plan_id"] == plan["id"] and state["hold_settled"])
        self.assertIs(self.hw.worker, worker)
        self.assertEqual(self.hw.lease, lease)
        self.assertEqual(self.hw.run_deadline, deadline)
        continued = self.hw.controller.calls[calls:]
        self.assertFalse(any(c[0] in ("enable", "disable", "mode", "watchdog") for c in continued))
        self.assertTrue(all(m.enabled for m in self.hw.motors))
        self.assertTrue(all(c[4] == self.hw.config["kp"][c[1]] for c in continued if c[0] == "command"))
        np.testing.assert_allclose(self.hw.actual, plan["frames"][-1]["q"])
        trace = self.hw.motion_trace()
        self.assertEqual(len(trace["previous_traces"]), 1)
        self.assertEqual(trace["samples"][0]["desired_position"], held_target)
        with self.assertRaisesRegex(ValueError, "this held pose"):
            self.hw.continue_plan(plan, lease)
        self.hw.stop()
        worker.join(1)
        self.assertFalse(any(m.enabled for m in self.hw.motors))

    def test_wrong_owner_and_simulation_cannot_continue(self):
        lease = self.start_hold()
        with self.assertRaisesRegex(ValueError, "different execution session"):
            self.held_plan("wrong-owner")
        plan = self.held_plan(lease)
        with self.assertRaisesRegex(ValueError, "different execution session"):
            self.hw.continue_plan(plan, "wrong-owner")
        with self.assertRaisesRegex(ValueError, "ordinary physical"):
            self.hw.continue_plan({**plan, "simulation_only": True}, lease)
        with self.assertRaisesRegex(ValueError, "preserve the held command"):
            self.hw.continue_plan({**plan, "start": [0] * 7}, lease)
        self.assertTrue(all(m.enabled for m in self.hw.motors))

    def test_worker_rechecks_pose_after_queue_and_rejects_drift_without_releasing(self):
        lease = self.start_hold()
        plan = self.held_plan(lease)
        previous_id = self.hw.active_plan_id
        original_feedback = self.hw._feedback

        def changed_feedback(*args, **kwargs):
            result = original_feedback(*args, **kwargs)
            if self.hw.pending_plan is not None:
                self.hw.measured = list(self.hw.measured)
                self.hw.measured[0] += 0.04
            return result

        with patch.object(self.hw, "_feedback", changed_feedback):
            self.hw.continue_plan(plan, lease)
            state = self.wait_for(lambda status: bool(status["continuation_error"]))
        self.assertEqual(state["plan_id"], previous_id)
        self.assertTrue(all(m.enabled for m in self.hw.motors))
        self.assertFalse(any(c[0] == "disable" for c in self.hw.controller.calls))

    def test_stable_measured_offset_continues_without_jumping_to_measured_position(self):
        motor = self.hw.motors[0]
        original_send = motor.send_mit

        def offset_servo(*args):
            original_send(*args)
            if motor.enabled:
                motor.pos -= .04  # Stable load error beyond the initial-enable tolerance.

        motor.send_mit = offset_servo
        lease = self.start_hold()
        state = self.hw.held_state(lease)
        self.assertTrue(state["hold_settled"])
        self.assertFalse(state["hold_position_check"]["target_reached"])
        self.assertAlmostEqual(state["hold_position_check"]["target_error_rad_m"][0], -.04)
        commanded_start = list(state["hold_target"])
        measured_start = list(state["measured"])
        plan = self.held_plan(lease)
        self.assertEqual(plan["start"], commanded_start)
        self.assertEqual(plan["checked_measured"], measured_start)
        self.hw.continue_plan(plan, lease)
        result = self.wait_for(lambda s: s["plan_id"] == plan["id"] and s["hold_settled"])
        self.assertAlmostEqual(result["measured"][0] - result["hold_target"][0], -.04)
        trace = self.hw.motion_trace()
        self.assertEqual(trace["samples"][0]["desired_position"], commanded_start)
        self.assertNotEqual(trace["samples"][0]["desired_position"], measured_start)
        self.assertFalse(any(c[0] in ("disable",) for c in self.hw.controller.calls))

    def test_offset_beyond_existing_tracking_cutoff_still_faults(self):
        motor = self.hw.motors[0]
        original_send = motor.send_mit

        def failed_servo(*args):
            original_send(*args)
            if motor.enabled:
                motor.pos -= .181

        motor.send_mit = failed_servo
        plan = self.app.post("/api/plan", {
            "start_source": "live", "obstacles": [],
            "steps": [{"kind": "wait", "seconds": .05}],
        })
        self.hw.execute(plan)
        self.hw.worker.join(2)
        self.assertEqual(self.hw.phase, "fault")
        self.assertIn("Tracking error exceeded 0.18", self.hw.error)
        self.assertFalse(any(m.enabled for m in self.hw.motors))

    def test_genuinely_drifting_encoder_pose_cannot_be_used_for_held_planning(self):
        lease = self.start_hold()
        motor = self.hw.motors[0]
        original_send = motor.send_mit
        began = time.monotonic()

        def drifting_servo(*args):
            original_send(*args)
            motor.pos += .025 * (time.monotonic() - began)

        motor.send_mit = drifting_servo
        state = self.wait_for(lambda s: not s["hold_settled"]
                              and abs(s["measured"][0] - s["hold_target"][0]) > .003)
        self.assertEqual(state["phase"], "holding")
        self.assertLess(abs(state["measured"][0] - state["hold_target"][0]), .18)
        with self.assertRaisesRegex(ValueError, "settled hold"):
            self.hw.held_state(lease)

    def test_deadline_holds_without_torque_off_and_cannot_be_extended_by_continuation(self):
        lease = self.start_hold()
        plan = self.held_plan(lease, shift=0.3)
        self.hw.run_deadline = time.monotonic() + .15
        self.hw.continue_plan(plan, lease)
        self.wait_for(lambda state: state["deadline_expired"])
        held = self.wait_for(lambda state: state["hold_settled"])
        position = list(held["actual"])
        self.wait_for(lambda state: state["deadline_expired"])
        self.assertEqual(self.hw.phase, "holding")
        self.assertTrue(all(m.enabled for m in self.hw.motors))
        self.assertFalse(any(c[0] == "disable" for c in self.hw.controller.calls))
        np.testing.assert_allclose(self.hw.hold_target, position)
        with self.assertRaisesRegex(ValueError, "deadline"):
            self.held_plan(lease)
        # The existing independent heartbeat watchdog still handles owner loss.
        self.hw.last_heartbeat = time.monotonic() - 3
        self.hw.worker.join(1)
        self.assertFalse(any(m.enabled for m in self.hw.motors))
        self.assertIn("heartbeat", self.hw.error)

    def test_deadline_validation_cannot_start_a_run(self):
        for value in (0, -1, 1801, True, float("nan")):
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, "deadline"):
                self.hw.execute({"start": HOME}, max_run_seconds=value)
        self.assertFalse(any(m.enabled for m in self.hw.motors))

    def test_noisy_firmware_velocity_does_not_prevent_stable_encoder_hold(self):
        for motor in self.hw.motors:
            original = motor.get_state
            original_snapshot = motor.get_state_snapshot

            def noisy_state(original=original):
                state = original()
                state.vel = .5  # Encoder position is steady despite this raw estimate.
                return state

            motor.get_state = noisy_state
            def noisy_snapshot(original_snapshot=original_snapshot):
                snapshot = original_snapshot()
                snapshot.state.vel = .5
                return snapshot

            motor.get_state_snapshot = noisy_snapshot
        lease = self.start_hold()
        state = self.hw.held_state(lease)
        self.assertTrue(state["hold_settled"])
        self.assertGreater(state["actual_velocity"][0], .1)
        self.assertTrue(all(abs(v) < 1e-12 for v in state["hold_position_check"]["slope_rad_m_s"]))

    def test_held_native_planning_does_not_stall_can_commands_or_heartbeats(self):
        lease = self.start_hold()
        self.app.model = lambda _: self.fail("Held planning accessed parent-process geometry")
        # Warm the child, then deliberately hold its GIL for 400 ms.
        self.held_plan(lease)
        stopped = __import__("threading").Event()
        heartbeats = []

        def beat():
            while not stopped.wait(.02):
                heartbeats.append(self.hw.heartbeat(lease))

        thread = __import__("threading").Thread(target=beat)
        thread.start()
        calls = len(self.hw.controller.calls)
        try:
            target = list(self.hw.hold_target)
            target[0] += .02
            plan = self.app.post("/api/plan", {
                "start_source": "held", "lease": lease, "steps": [{"q": target}],
                "test_mode": "native_delay", "obstacles": [], "speed": 5,
            })
        finally:
            stopped.set()
            thread.join(1)
        self.assertTrue(all(m.enabled for m in self.hw.motors))
        self.assertEqual(self.hw.phase, "holding")
        self.assertGreater(len(heartbeats), 8)
        self.assertGreater(sum(call[0] == "command" for call in self.hw.controller.calls[calls:]), 70)
        self.assertEqual(plan["checked_measured"], plan["measured_start"])

    def test_changed_hold_during_planning_never_retains_the_plan(self):
        lease = self.start_hold()
        retained = set(self.app.plans)
        original = self.hw.held_state
        calls = [0]

        def changed(lease):
            state = original(lease)
            calls[0] += 1
            if calls[0] > 2:
                state["hold_generation"] += 1
            return state

        with patch.object(self.hw, "held_state", changed):
            with self.assertRaisesRegex(ValueError, "changed during planning"):
                self.held_plan(lease)
        self.assertEqual(set(self.app.plans), retained)


class HoldPositionWindowTests(unittest.TestCase):
    def test_high_rate_dock_can_prove_rest_without_shortening_the_window(self):
        stable = _HoldPositionWindow(6)
        for i in range(160):
            result = stable.update([i]*6, [0.]*6, [0.]*7, i/400)
            if i < 80:
                self.assertFalse(result['settled'])
        self.assertTrue(result['settled'])

    def sample(self, window, i, q, sequences=None, ages=None):
        return window.update(sequences or [i] * 7, ages or [0] * 7, q, 100 + .02 * i)

    def test_stable_unique_positions_accept_but_drift_in_any_axis_rejects(self):
        stable = _HoldPositionWindow()
        for i in range(20):
            result = self.sample(stable, i, [(-1)**i * .0002] * 6 + [0.000003 * (i % 2)])
        self.assertTrue(result["settled"])
        for joint in range(7):
            drift = _HoldPositionWindow()
            for i in range(20):
                q = [0] * 7
                q[joint] = .02 * i * (.02 if joint < 6 else .001)
                result = self.sample(drift, i, q)
            self.assertFalse(result["settled"], f"J{joint+1} drift accepted")

    def test_repeated_missing_stale_or_backward_reports_do_not_establish_rest(self):
        for mode in ("duplicate", "missing", "stale"):
            window = _HoldPositionWindow()
            for i in range(25):
                sequences = [1 if mode == "duplicate" else None if mode == "missing" else i] * 7
                result = self.sample(window, i, [0] * 7, sequences,
                                     [.2] * 7 if mode == "stale" else [0] * 7)
            self.assertFalse(result["settled"], mode)
        window = _HoldPositionWindow()
        for i in range(20):
            result = self.sample(window, i, [0] * 7)
        self.assertTrue(result["settled"])
        result = self.sample(window, 20, [0] * 7, [1] * 7)
        self.assertFalse(result["settled"])


if __name__ == "__main__":
    unittest.main()
