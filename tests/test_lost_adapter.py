"""An unplugged CAN adapter must not leave MotorBridge retrying (it leaks threads)."""
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch

from rebot_planner.hardware import ADAPTER_LOST
from tests import test_hardware


class LostAdapterTests(unittest.TestCase):
    def setUp(self):
        fixture = test_hardware.HardwareTests()
        fixture.setUp()
        self.addCleanup(fixture.tearDown)
        self.plan = fixture.plan
        self.hw = fixture.make()
        self.hw.connect()
        self.hw.bus_lock = open(fixture.path)  # A claimed adapter; the factory skips the real claim.
        self.controller = self.hw.controller
        platform = patch("rebot_planner.hardware.sys.platform", "darwin")
        platform.start()
        self.addCleanup(platform.stop)

    def check(self, devices):
        with patch.object(self.hw, "_adapter_devices", side_effect=devices) as lookup:
            return self.hw.release_lost_adapter(), lookup.call_count

    def test_idle_connection_closes_once_the_adapter_is_gone(self):
        self.controller.age = 1
        self.assertEqual(self.check([[]]), (True, 1))
        state = self.hw.status()
        self.assertEqual((state["phase"], state["error"]), ("disconnected", ADAPTER_LOST))
        self.assertEqual(state["motor_states"], [])
        self.assertIsNone(self.hw.bus_lock)
        self.assertEqual([c for c in self.controller.calls if c[0] in ("enable", "disable")], [])
        self.assertEqual(self.check([]), (False, 0))
        self.assertEqual(self.hw.connect()["phase"], "ready")
        self.assertEqual(self.hw.error, "")

    def test_unpowered_motors_with_the_adapter_present_stay_connected(self):
        self.controller.age = 1
        self.assertEqual(self.check([[{"idVendor": 1}]]), (False, 1))
        self.assertIs(self.hw.controller, self.controller)

    def test_fresh_feedback_and_unknown_usb_state_keep_the_connection(self):
        self.assertEqual(self.check([]), (False, 0))
        self.controller.age = 1
        with self.assertRaises(OSError):
            self.check(OSError("ioreg failed"))
        self.assertIs(self.hw.controller, self.controller)
        self.assertTrue(self.hw.lock.acquire(blocking=False))
        self.hw.lock.release()

    def test_the_usb_lookup_never_delays_stop(self):
        self.controller.age = 1
        looking, finish, closed = threading.Event(), threading.Event(), []

        def slow_lookup():
            looking.set()
            finish.wait(5)
            return []
        with patch.object(self.hw, "_adapter_devices", side_effect=slow_lookup):
            check = threading.Thread(target=lambda: closed.append(self.hw.release_lost_adapter()))
            check.start()
            self.assertTrue(looking.wait(5))
            stop = threading.Thread(target=self.hw.stop)
            stop.start()
            stop.join(2)
            self.assertFalse(stop.is_alive())
            self.hw.worker.join(2)
            self.assertEqual(len([c for c in self.controller.calls if c[0] == "disable"]), 7)
            finish.set()
            check.join(5)
        self.assertEqual(closed, [True])

    def test_a_reconnect_during_the_lookup_is_left_alone(self):
        self.controller.age = 1

        def reconnect():
            self.hw._close()
            self.hw.connect()
            return []
        with patch.object(self.hw, "_adapter_devices", side_effect=reconnect):
            self.assertFalse(self.hw.release_lost_adapter())
        self.assertIsNotNone(self.hw.controller)

    def test_a_failed_disable_stays_visible(self):
        self.controller.age = 1
        self.hw.error = "Disable failed: J2 no reply"
        self.assertEqual(self.check([[]]), (True, 1))
        self.assertEqual(self.hw.error, "Disable failed: J2 no reply. " + ADAPTER_LOST)

    def test_an_active_run_keeps_its_connection_and_fault_handling(self):
        self.controller.age = 1
        done = threading.Event()
        self.hw.worker = threading.Thread(target=done.wait, daemon=True)
        self.hw.worker.start()
        try:
            self.assertEqual(self.check([]), (False, 0))
            self.assertIs(self.hw.controller, self.controller)
        finally:
            done.set()
            self.hw.worker.join()


class ThreadLimitTests(unittest.TestCase):
    def setUp(self):
        fixture = test_hardware.HardwareTests()
        fixture.setUp()
        self.addCleanup(fixture.tearDown)
        self.hw = fixture.make()
        self.hw.connect()
        self.controller, self.plan = self.hw.controller, fixture.plan
        limit = patch.object(threading.Thread, "start", side_effect=RuntimeError("can't start new thread"))
        limit.start()
        self.addCleanup(limit.stop)

    def disabled(self):
        return [c for c in self.controller.calls if c[0] == "disable"]

    def test_stop_disables_motors_without_a_new_thread(self):
        self.hw.stop()
        self.assertEqual(len(self.disabled()), 7)
        self.assertEqual(self.hw.phase, "ready")

    def test_disconnect_finishes_without_a_new_thread(self):
        self.assertEqual(self.hw.disconnect()["phase"], "disconnected")
        self.assertEqual(len(self.disabled()), 7)
        self.assertIsNone(self.hw.controller)

    def test_stop_works_after_a_recording_that_cannot_start(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.hw.survey_directory = Path(folder.name)
        with self.assertRaisesRegex(RuntimeError, "new thread"):
            self.hw.start_recording()
        self.assertFalse(self.hw.recording_active)
        self.assertEqual(self.hw.stop()["phase"], "ready")
        self.assertEqual(len(self.disabled()), 7)

    def test_a_run_that_cannot_start_returns_to_ready(self):
        with self.assertRaisesRegex(RuntimeError, "new thread"):
            self.hw.execute(self.plan())
        self.assertEqual(self.hw.phase, "ready")
        self.assertIsNone(self.hw.lease)
        self.assertFalse(any(c[0] == "enable" for c in self.controller.calls))
        self.hw.shutdown()


if __name__ == "__main__":
    unittest.main()
