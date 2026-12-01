"""Offline regressions: independent RX cache, real waits, fake drive watchdogs."""
import copy
import threading
import time
import unittest
from unittest.mock import patch

from tests import test_gravity_support as gravity
from tests.test_hardware import FakeMotor


class AsyncMotor(FakeMotor):
    def __init__(self, index, owner):
        super().__init__(index, owner)
        self.received_at = time.monotonic()
        self.sequence = 0
        self.cached = super().get_state()
        self.last_send = time.monotonic()
        self.drive_fault = 0
        self.drive_temperature = 25

    def receive(self):
        if self.enabled and time.monotonic() - self.last_send >= self.watchdog / 20000:
            self.enabled = False
            self.owner.expired.add(self.index)
        self.cached = super().get_state()
        self.cached.fault_code = self.drive_fault
        self.cached.t_mos = self.drive_temperature
        self.received_at = time.monotonic()
        self.sequence += 1

    def get_state(self):
        return copy.copy(self.cached)

    def get_state_snapshot(self):
        from types import SimpleNamespace
        return SimpleNamespace(state=copy.copy(self.cached), feedback_sequence=self.sequence,
                               feedback_age_s=time.monotonic() - self.received_at)

    def send_mit(self, *command):
        # Model a native call which releases the GIL; don't fabricate RX here.
        time.sleep(.00025)
        if self.enabled and time.monotonic() - self.last_send >= self.watchdog / 20000:
            self.enabled = False
            self.owner.expired.add(self.index)
        self.last_send = time.monotonic()
        self.owner.sent.append((self.index, self.last_send, command, self.enabled))
        super().send_mit(*command)


class AsyncController(gravity.Controller):
    def __init__(self, channel):
        super().__init__(channel)
        self.done = threading.Event()
        self.pause_until = 0.
        self.expired = set()
        self.sent = []
        self.reader = threading.Thread(target=self.receive, daemon=True, name='fake-can-rx')
        self.reader.start()

    def add_robstride_motor(self, motor_id, host, model):
        self.assert_motor_id(motor_id)
        motor = AsyncMotor(motor_id - 1, self)
        self.motors.append(motor)
        return motor

    def poll_feedback_once(self):
        pass  # A read does not manufacture feedback or advance the sequence.

    def receive(self):
        while not self.done.wait(.002):
            if time.monotonic() < self.pause_until:
                continue
            for motor in self.motors:
                motor.receive()

    def close(self):
        self.done.set()
        self.reader.join(1)


class FaultHoldTests(unittest.TestCase):
    setUp = gravity.GravitySupportTests.setUp

    def run_fault(self, fault):
        from rebot_planner.hardware import Hardware, wait_control_deadline
        hw = Hardware(self.path, True, AsyncController, gravity_profile_path=self.gravity_path)
        self.addCleanup(hw.shutdown)
        hw.connect()
        started = time.monotonic()
        injected = False
        before = None
        captured = {}
        observed = threading.Event()
        checks = []

        def wait(abort, deadline, **kwargs):
            nonlocal injected, before
            wait_control_deadline(abort, deadline, **kwargs)
            if not injected and hw.phase in ('teaching_transition', 'teaching'):
                injected = True
                before = len(hw.controller.calls)
                captured['commands'] = [next(c[2:] for c in reversed(hw.controller.calls)
                                             if c[0] == 'command' and c[1] == i) for i in range(6)]
                if fault in ('incident', 'rx_loss', 'watchdog'):
                    # Same late wake as the recorded incident; RX can lag too.
                    delay = .34 if fault == 'watchdog' else .243
                    hw.controller.pause_until = time.monotonic() + (1.2 if fault == 'rx_loss' else delay + .015)
                    time.sleep(delay)
                elif fault == 'drive': hw.motors[2].drive_fault = 4
                elif fault == 'temperature': hw.motors[2].drive_temperature = 90
                elif fault == 'send':
                    def fail(*args): raise RuntimeError('injected send failure')
                    hw.motors[2].send_mit = fail
                elif fault == 'monitor': monitor.failed = True
                elif fault == 'wait':
                    def fail_wait(seconds): raise RuntimeError('injected native wait failure')
                    hw.control_timing.sleep = fail_wait
            if hw.phase == 'support_hold':
                checks.append(hw.status()['support_health'])
                if len(checks) >= 12:
                    captured['disabled'] = [c[1] for c in hw.controller.calls[before:] if c[0] == 'disable']
                    captured['enabled'] = [c for c in hw.controller.calls[before:] if c[0] == 'enable']
                    captured['sent'] = [c for c in hw.controller.calls[before:] if c[0] == 'command']
                    captured['health'] = hw.status()['support_health']
                    captured['expired'] = sorted(hw.controller.expired)
                    observed.set()
                    hw.release()  # Explicit release only after evidence captured.
            if time.monotonic() - started > 4: hw.release()

        class Monitor(gravity.GravityMonitor):
            failed = False
            def check(self, q):
                if self.failed: raise RuntimeError('injected geometry timeout')
        monitor = Monitor()
        with patch('rebot_planner.hardware.CollisionMonitor', return_value=monitor), \
             patch('rebot_planner.hardware.wait_control_deadline', wait):
            hw.teach([])
            hw.worker.join(5)
            if hw.worker.is_alive():
                hw.release(); hw.worker.join(2)
                self.fail('Fake worker did not terminate on explicit release')
        self.assertTrue(observed.is_set(), hw.error)
        self.assertTrue(hw.timing_hold_latched)
        self.assertFalse(captured['enabled'])
        for command in captured['sent']:
            # A latched fault hold must never send a velocity target.
            self.assertEqual(command[3], 0.)
            self.assertEqual(command[2], captured['commands'][command[1]][0])
        return hw, captured, checks

    def test_control_feedback_never_enters_manual_native_receive_drain(self):
        with patch.object(AsyncController, 'poll_feedback_once', side_effect=AssertionError('manual RX called')):
            _, result, _ = self.run_fault('incident')
        self.assertEqual(result['disabled'], [])

    def test_incident_delay_with_independent_rx_does_not_release_torque(self):
        hw, result, checks = self.run_fault('incident')
        self.assertEqual(result['disabled'], [])
        self.assertEqual(result['expired'], [])
        self.assertTrue(any(not check['verified'] for check in checks))
        self.assertTrue(result['health']['verified'])
        self.assertIn('control_overruns', hw.trace.metadata)

    def test_missing_feedback_and_software_or_send_failure_keep_other_motors_supported(self):
        for fault in ('rx_loss', 'monitor', 'send'):
            with self.subTest(fault=fault):
                hw, result, _ = self.run_fault(fault)
                self.assertEqual(result['disabled'], [])
                self.assertFalse(result['health']['verified'])
                self.assertEqual({c[1] for c in result['sent'][-5:] if c[1] != 2}, {0, 1, 3, 4, 5} if fault == 'send' else {1, 3, 4, 5})

    def test_native_wait_failure_keeps_fixed_hold_with_emergency_wait(self):
        hw, result, _ = self.run_fault('wait')
        self.assertEqual(result['disabled'], [])
        self.assertEqual(result['expired'], [])
        self.assertIn('native wait failure', hw.error)

    def test_fault_or_overtemperature_isolates_only_affected_motor(self):
        for fault in ('drive', 'temperature'):
            with self.subTest(fault=fault):
                _, result, _ = self.run_fault(fault)
                self.assertEqual(result['disabled'], [])
                protective = [c for c in result['sent'] if c[1] == 2 and c[4:] == (0., 0., 0.)]
                self.assertEqual(len(protective), 1)
                self.assertEqual(result['health']['unavailable_joints'], [3])
                self.assertEqual({c[1] for c in result['sent'][-5:]}, {0, 1, 3, 4, 5})

    def test_expired_drive_is_not_reenabled_or_reported_supported(self):
        _, result, _ = self.run_fault('watchdog')
        self.assertEqual(result['disabled'], [])
        self.assertTrue(result['expired'])
        self.assertFalse(result['health']['verified'])
        self.assertTrue(result['health']['unavailable_joints'])
