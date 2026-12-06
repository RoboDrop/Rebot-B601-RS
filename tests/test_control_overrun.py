"""Timing interruptions on the real worker, using only fake six-motor hardware."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from rebot_planner.model import UPPER
from tests import test_gravity_support as gravity


class TimingOverrunTests(unittest.TestCase):
    setUp = gravity.GravitySupportTests.setUp
    make = gravity.GravitySupportTests.make

    def run_interruption(self, stage='loop_start', failure=None, teaching=False, jog=False):
        hw = self.make()
        clock = SimpleNamespace(now=100.)
        clock.monotonic = lambda: clock.now
        injected, repeated = False, False
        held = []
        last_target = None
        streams = []

        class Stream:
            def __init__(self, start, *args, **kwargs):
                self.start = np.asarray(start)
                self.closed = False
                streams.append(self)
            def sample(self, now, measured):
                self.assert_open()
                q = self.start.copy(); q[0] += (now - 100.) * .01
                v = np.zeros(7); v[0] = .01
                return (q, v, np.zeros(7), np.zeros(7)), False
            def assert_open(self):
                if self.closed: raise AssertionError('Cancelled jog was sampled again')
            def status(self): return {'stopped': False}
            def close(self, *, wait=True, reason=None): self.closed = True

        def inject():
            nonlocal injected, last_target
            injected = True
            last_target = [m.pos for m in hw.motors]
            clock.now += .3 if failure == 'watchdog' else .18 if stage != 'loop_start' else .151
            if failure == 'stale': hw.controller.age = .31
            elif failure == 'old_feedback': hw.controller.age = .11
            elif failure == 'frozen_sequence': hw.controller.freeze_feedback = True
            elif failure == 'motor_off': hw.motors[2].enabled = False
            elif failure == 'temperature': hw.controller.temperature = 90
            elif failure == 'drive': hw.controller.fault = 4
            elif failure == 'tracking': hw.motors[1].pos += .3
            elif failure == 'bounds': hw.motors[1].pos = UPPER[1] + 1
            elif failure == 'release': hw.release()

        class Monitor(gravity.GravityMonitor):
            def check(self, q):
                if stage == 'before_send' and not injected and clock.now >= 100.2:
                    inject()

        motor = hw.motors[-1]
        send = motor.send_mit
        def delayed_send(*args):
            send(*args)
            if stage == 'cycle_end' and motor.enabled and not injected and clock.now >= 100.2:
                inject()
        motor.send_mit = delayed_send

        def wait(abort, deadline, **kwargs):
            nonlocal repeated
            clock.now = max(clock.now, deadline)
            hw.last_heartbeat = clock.now
            if stage == 'loop_start' and not injected and clock.now >= 100.2:
                inject()
                return
            if hw.phase == 'support_hold':
                state = hw.status()
                held.append(state)
                self.assertTrue(hw.timing_hold_latched)
                self.assertTrue(hw.control_timing.active)
                if not hw.controller.fault and hw.controller.temperature < 70:
                    self.assertFalse(any(c[0] == 'disable' for c in hw.controller.calls))
                    expected = [True] * 6
                    if failure == 'motor_off': expected[2] = False
                    self.assertEqual([m.enabled for m in hw.motors], expected)
                self.assertFalse(state['teaching_resume_ready'])
                with self.assertRaisesRegex(ValueError, 'cannot resume'):
                    hw.resume_teaching(hw.lease, hw.hold_generation)
                if jog:
                    self.assertTrue(streams[0].closed)
                    self.assertEqual(hw.cancel_jog(hw.lease, 999)['phase'], 'support_hold')
                    with self.assertRaisesRegex(ValueError, 'Control timing interrupted'):
                        hw.jog_input(hw.lease, {'j1': 1}, .3, 1000)
                if failure in ('hold_send', 'hold_fault') and len(held) >= 3:
                    hw.release()
                elif failure == 'hold_send':
                    def failed(*args): raise RuntimeError('CAN hold send failed')
                    hw.motors[2].send_mit = failed
                elif failure == 'hold_fault': hw.controller.fault = 4
                elif not repeated:
                    repeated = True
                    clock.now += .151
                else:
                    hw.release()
            if clock.now > 102.: abort.set()

        with patch('rebot_planner.hardware.CollisionMonitor', Monitor), \
             patch('rebot_planner.hardware.time', clock), \
             patch('rebot_planner.hardware.JogStream', Stream), \
             patch('rebot_planner.hardware.wait_control_deadline', wait):
            if teaching:
                hw.teach([])
            else:
                start = list(hw.actual)
                end = list(start); end[0] += .1
                hw.execute({'id': 'timing-interruption', 'tool': 'wingman', 'start': start,
                            'jog': jog, 'jog_setup_generation': hw.setup_generation,
                            'duration': 2., 'obstacles': [], 'interpolation': 'septic',
                            'pieces': [{'start': 0., 'end': 2., 'q0': start, 'q1': end}]})
            hw.worker.join(3)
        self.assertFalse(hw.worker.is_alive(), hw.error)
        self.assertFalse(hw.control_timing.active)
        self.assertTrue(injected)
        self.assertEqual(len([c for c in hw.controller.calls if c[0] == 'enable']), 6)
        self.assertEqual({c[1] for c in hw.controller.calls if c[0] == 'disable'}, set(range(6)))
        self.assertFalse(any(m.enabled for m in hw.motors))
        return hw, held, last_target

    def test_held_jog_input_is_cancelled_without_torque_release_or_automatic_restart(self):
        hw, held, last_target = self.run_interruption(jog=True)
        self.assertEqual(len(held), 2)
        self.assertEqual(hw.error, '')
        self.assertEqual(hw.phase, 'ready')
        self.assertTrue(hw.trace.metadata['support_pause']['timing_hold_latched'])
        before = list(hw.controller.calls)
        self.assertEqual(hw.cancel_jog('retired-lease', 1001)['phase'], 'ready')
        self.assertEqual(hw.controller.calls, before)
        for row in hw.motion_trace()['samples']:
            if row['phase'] == 'support_hold':
                np.testing.assert_allclose([c[0] for c in row['motor_commands']], last_target)
                self.assertEqual([c[1] for c in row['motor_commands']], [0.] * 6)

    def test_late_wakeup_slow_computation_and_slow_send_latch_hold_until_release(self):
        for stage in ('loop_start', 'before_send', 'cycle_end'):
            for teaching in (False, True):
                with self.subTest(stage=stage, teaching=teaching):
                    hw, held, last_target = self.run_interruption(stage, teaching=teaching)
                    self.assertEqual(len(held), 2)
                    self.assertEqual(hw.error, '')
                    self.assertEqual(hw.phase, 'ready')
                    trace = hw.motion_trace()
                    self.assertNotIn('fault', trace)
                    events = trace['control_overruns']
                    self.assertEqual(events['count'], 2)
                    self.assertEqual(events['first']['stage'], stage)
                    self.assertEqual(events['last']['stage'], 'support_hold_start')
                    self.assertGreater(events['first']['lateness_s'], .15)
                    self.assertEqual(len(events['first']['command_age_s']), 6)
                    rows = [r for r in trace['samples'] if r['phase'] == 'support_hold']
                    self.assertTrue(rows)
                    for row in rows:
                        commands = row['motor_commands']
                        np.testing.assert_allclose([c[0] for c in commands], last_target)
                        self.assertEqual([c[1] for c in commands], [0.] * 6)
                        self.assertEqual([c[2] for c in commands], hw.config['kp'][:6])
                        self.assertTrue(any(c[4] for c in commands))

    def test_delayed_feedback_and_watchdog_margin_never_trigger_global_disable(self):
        for failure in ('stale', 'old_feedback', 'frozen_sequence', 'tracking', 'bounds', 'watchdog'):
            with self.subTest(failure=failure):
                hw, held, _ = self.run_interruption(failure=failure)
                self.assertEqual(len(held), 2)
                self.assertTrue(all(state['timing_hold_latched'] for state in held))
                self.assertIn('support_pause', hw.trace.metadata)
                self.assertEqual(hw.trace.metadata['control_overruns']['first']['stage'], 'loop_start')

    def test_unexpected_hold_return_cannot_fall_through_to_global_disable(self):
        from rebot_planner.hardware import Hardware
        original = Hardware._powered_hold
        returns = 0
        def interrupted_hold(hw, *args):
            nonlocal returns
            returns += 1
            if returns <= 2:
                return None
            return original(hw, *args)
        with patch.object(Hardware, '_powered_hold', interrupted_hold):
            _, held, _ = self.run_interruption()
        self.assertEqual(len(held), 2)
        self.assertEqual(returns, 3)

    def test_drive_protection_does_not_reenable_and_explicit_release_wins(self):
        for failure in ('motor_off', 'temperature', 'drive', 'hold_send', 'hold_fault', 'release'):
            with self.subTest(failure=failure):
                hw, held, _ = self.run_interruption(failure=failure)
                if failure == 'release':
                    self.assertFalse(held)
                    self.assertEqual(hw.phase, 'ready')
                else:
                    self.assertGreaterEqual(len(held), 2)
                    self.assertIn('hold_issues', hw.trace.metadata)
                    self.assertEqual(len([c for c in hw.controller.calls if c[0] == 'enable']), 6)


if __name__ == '__main__':
    unittest.main()
