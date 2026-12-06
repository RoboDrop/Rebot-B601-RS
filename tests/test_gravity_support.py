"""Exercise the real control worker with synthetic gravity and fake motors."""
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from rebot_planner.hardware import Hardware, SupportPause
from rebot_planner.collision_monitor import GravityPoseLag
from rebot_planner.model import ROOT
from rebot_planner.server import Application
from tests.test_hardware import FakeController, FakeMotor, ClearMonitor
from tests.test_gravity import profile


class SequencedMotor(FakeMotor):
    def get_state_snapshot(self):
        snap = super().get_state_snapshot()
        if snap:
            if not getattr(self.owner, "freeze_feedback", False):
                self.owner.sequence += 1
            snap.feedback_sequence = self.owner.sequence
        return snap


class Controller(FakeController):
    def __init__(self, channel):
        super().__init__(channel)
        self.sequence = 0

    def add_robstride_motor(self, motor_id, host, model):
        self.assert_motor_id(motor_id)
        motor = SequencedMotor(motor_id - 1, self)
        self.motors.append(motor)
        return motor

    @staticmethod
    def assert_motor_id(motor_id):
        assert 1 <= motor_id <= 6, 'Wingman must never access J7'

    def poll_feedback_once(self):
        self.sequence += 1


class GravityMonitor(ClearMonitor):
    def gravity_effort(self, q):
        return np.array([0., -4., 3., .5, .1, 0.])


class GravitySupportTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.config = json.loads((ROOT / 'config/hardware.example.json').read_text())
        self.config.update(tool='wingman', calibration_verified=True, profile_verified=True)
        self.path = Path(self.temp.name) / 'hardware.json'
        self.path.write_text(json.dumps(self.config))
        self.gravity_path = Path(self.temp.name) / 'gravity.json'
        self.gravity_path.write_text(json.dumps(profile(self.config)))

    def make(self):
        hw = Hardware(self.path, True, Controller, gravity_profile_path=self.gravity_path)
        self.addCleanup(hw.shutdown)
        hw.connect()
        return hw

    def run_scenario(self, scenario, teaching=True, monitor=GravityMonitor):
        hw = self.make()
        clock = SimpleNamespace(now=100.)
        clock.monotonic = lambda: clock.now
        observations = []
        injected = False
        def wait(abort, deadline, **kwargs):
            nonlocal injected
            clock.now = max(clock.now, deadline)
            if scenario != 'heartbeat': hw.last_heartbeat = clock.now
            if scenario == 'runaway' and hw.phase == 'teaching':
                hw.motors[2].pos += .01  # Untouched creep, ~0.5 rad/s at 50 Hz.
            if scenario == 'guide' and hw.phase == 'teaching' and 102. < clock.now < 102.5:
                hw.motors[1].pos += .005  # .25 rad/s, previously latched a stiff hold.
            inject_at = 100.2 if scenario == 'release_transition' else 106.5 if scenario in ('guide', 'release_teaching') else 101.6
            if not injected and clock.now >= inject_at:
                injected = True
                if scenario == 'stop' or scenario.startswith('hold_'): hw.stop()
                elif scenario == 'fault': hw.controller.fault = 4
                elif scenario == 'stale': hw.controller.age = .5
                elif scenario == 'temperature': hw.controller.temperature = 90
                elif scenario == 'motor_off': hw.motors[2].enabled = False
                elif scenario in ('guide', 'release_teaching', 'release_transition'):
                    self.assertEqual(hw.phase, 'teaching_transition' if scenario == 'release_transition' else 'teaching')
                    app = Application(hw)
                    with app.planning_lock:
                        app.post('/api/release', {'confirm': 'RELEASE SUPPORTED ARM'})
                elif scenario == 'send':
                    def failed(*args): raise RuntimeError('CAN send failed')
                    hw.motors[3].send_mit = failed
            if hw.phase == 'support_hold':
                observations.append((hw.support_reason or hw.error, [m.enabled for m in hw.motors],
                    [c for c in hw.controller.calls if c[0] == 'disable']))
                if scenario in ('hold_fault', 'hold_send', 'hold_stale') and len(observations) >= 2:
                    hw.release()
                elif scenario == 'hold_fault': hw.controller.fault = 4
                elif scenario == 'hold_send':
                    def failed(*args): raise RuntimeError('CAN hold send failed')
                    hw.motors[3].send_mit = failed
                elif scenario == 'hold_stale': hw.controller.age = .5
                else: hw.release()
            if scenario == 'playback_bias' and hw.phase == 'holding' and hw.status()['hold_settled']:
                hw.release()
            if clock.now >= 113.: abort.set()
        with patch('rebot_planner.hardware.CollisionMonitor', monitor), \
             patch('rebot_planner.hardware.time', clock), \
             patch('rebot_planner.hardware.wait_control_deadline', wait):
            if teaching:
                hw.teach([])
            elif scenario == 'playback_bias':
                start = list(hw.actual)
                home = list(start); home[1] += .0134
                box = list(home); box[0] += .1; box[1] += .1
                hw.execute({'id': 'synthetic-home-box-home', 'tool': 'wingman', 'start': start,
                    'duration': 2.5, 'obstacles': [], 'interpolation': 'septic',
                    'segments': [{'name': 'Home', 'end': .5}, {'name': 'Box', 'end': 1.5},
                                 {'name': 'Home', 'end': 2.5}],
                    'pieces': [{'start': 0., 'end': .5, 'q0': start, 'q1': home},
                               {'start': .5, 'end': 1.5, 'q0': home, 'q1': box},
                               {'start': 1.5, 'end': 2.5, 'q0': box, 'q1': home}]})
            else:
                q = list(hw.actual); q[0] += .02  # below existing start tolerance
                hw.execute({'id': 'synthetic', 'tool': 'wingman', 'start': list(hw.actual),
                    'duration': .5, 'obstacles': [], 'segments': [{'end': .5}],
                    'interpolation': 'septic',
                    'pieces': [{'start': 0., 'end': .5, 'q0': list(hw.actual), 'q1': q}]})
            hw.worker.join(4)
            self.assertFalse(hw.worker.is_alive(), 'Fake run did not finish')
        disabled = {c[1] for c in hw.controller.calls if c[0] == 'disable'}
        self.assertEqual(disabled, set(range(6)))
        self.assertFalse(any(m.enabled for m in hw.motors))
        self.assertTrue(any(c[0] == 'command' and c[-1] != 0 for c in hw.controller.calls))
        return hw, observations

    def test_stop_heartbeat_and_teaching_deadline_hold_before_explicit_release(self):
        for scenario in ('stop', 'heartbeat', 'timeout'):
            with self.subTest(scenario=scenario):
                if scenario == 'timeout':
                    data = profile(self.config); data['teaching_seconds'] = 2.
                    self.gravity_path.write_text(json.dumps(data))
                hw, observations = self.run_scenario(scenario)
                self.assertEqual(len(observations), 1, hw.error)
                self.assertEqual(observations[0][1:], ([True]*6, []))
                self.assertIn('support_pause', hw.trace.metadata)
                commands = [c for c in hw.controller.calls if c[0] == 'command']
                # Supported hold restores position stiffness after hand guidance.
                self.assertGreater(commands[-1][4], 0.)
                self.assertNotIn('fault', hw.trace.metadata)
                self.assertEqual(hw.phase, 'ready')
                self.assertEqual(hw.error, '')

    def test_teaching_runaway_past_the_travel_limit_holds_stiffly(self):
        hw, observations = self.run_scenario('runaway')
        self.assertEqual(len(observations), 1, hw.error)
        reason, enabled, disabled = observations[0]
        self.assertIn('Gravity mode stopped: J3 moved', reason)
        self.assertIn('limit 45°', reason)
        self.assertEqual((enabled, disabled), ([True] * 6, []))
        guided = [r for r in hw.motion_trace()['samples'] if r['phase'] == 'teaching']
        moved = abs(guided[-1]['actual_position'][2] - guided[0]['actual_position'][2])
        self.assertLess(moved, np.radians(45) + .05)       # Stopped at the limit, not the envelope.
        commands = [c for c in hw.controller.calls if c[0] == 'command']
        self.assertGreater(commands[-1][4], 15.)             # Stiff hold, not hand guiding.
        self.assertEqual(hw.phase, 'ready')

    def test_guidance_follows_hand_with_seeed_basic_gains_without_latching(self):
        hw, observations = self.run_scenario('guide')
        self.assertFalse(observations, hw.support_reason)
        rows = hw.motion_trace()['samples']
        guided = [r for r in rows if r['phase'] == 'teaching']
        self.assertTrue(guided)
        self.assertGreater(guided[-1]['actual_position'][1] - guided[0]['actual_position'][1], .005)
        for row in guided:
            for command in row['motor_commands']:
                self.assertEqual(command[2], 15.)
                self.assertEqual(command[3], 2.5)
            np.testing.assert_allclose(row['desired_position'], row['actual_position'])
        self.assertEqual(hw.phase, 'ready')

    def test_release_during_transition_and_guidance_bypasses_planner_lock(self):
        for scenario in ('release_transition', 'release_teaching'):
            with self.subTest(scenario=scenario):
                hw, observations = self.run_scenario(scenario)
                self.assertFalse(observations)
                self.assertEqual(hw.phase, 'ready')
                self.assertTrue(hw.abort.is_set())

    def test_repeated_hold_capture_resume_uses_current_pose_without_cycling_motors(self):
        hw = self.make()
        app = Application(hw)
        clock = SimpleNamespace(now=100.)
        clock.monotonic = lambda: clock.now
        stage, resumes, captures, moved_at = 'guide', [], [], 0.
        initial = list(hw.measured)
        def wait(abort, deadline, **kwargs):
            nonlocal stage, moved_at
            clock.now = max(clock.now, deadline)
            hw.last_heartbeat = clock.now
            if stage == 'guide' and hw.phase == 'teaching':
                hw.motors[1].pos += .025
                moved_at, stage = clock.now, 'moved'
            elif stage == 'moved' and clock.now - moved_at > .4:
                hw.stop()
                stage = 'held'
            elif stage == 'held' and hw.status()['teaching_resume_ready']:
                state = app.post('/api/read', {})
                self.assertTrue(state['teaching_capture_ready'])
                self.assertEqual(state['motor_states'], [2]*6)
                captures.append(state['measured'])
                self.assertFalse(any(c[0] == 'disable' for c in hw.controller.calls))
                self.assertEqual(len([c for c in hw.controller.calls if c[0] == 'enable']), 6)
                if len(captures) == 3:
                    hw.release()
                    stage = 'done'
                    return
                payload = {'confirm': 'RESUME GRAVITY MODE', 'lease': hw.lease,
                           'hold_generation': state['hold_generation']}
                with app.planning_lock:
                    for change in ({'confirm': ''}, {'lease': 'wrong'},
                                   {'hold_generation': state['hold_generation'] - 1}):
                        with self.assertRaises(ValueError):
                            app.post('/api/teach/resume', {**payload, **change})
                    app.post('/api/teach/resume', payload)
                    with self.assertRaises(ValueError): app.post('/api/teach/resume', payload)
                resumes.append((hw.lease, state['hold_generation'], state['measured']))
                stage = 'resuming'
            elif stage == 'resuming' and hw.phase == 'teaching_transition':
                self.assertFalse(hw.status()['teaching_capture_ready'])
                np.testing.assert_allclose(hw.measured, resumes[-1][2])
                self.assertEqual(hw.lease, resumes[-1][0])
                stage = 'guide'
            if clock.now > 110.: abort.set()
        with patch('rebot_planner.hardware.CollisionMonitor', GravityMonitor), \
             patch('rebot_planner.hardware.time', clock), \
             patch('rebot_planner.hardware.wait_control_deadline', wait):
            hw.teach([])
            hw.worker.join(4)
        self.assertFalse(hw.worker.is_alive())
        self.assertEqual(stage, 'done', hw.error or hw.support_reason)
        self.assertEqual(hw.trace.metadata['teaching_resumes'], 2)
        self.assertGreater(resumes[1][1], resumes[0][1])
        for i, captured in enumerate(captures):
            self.assertAlmostEqual(captured[1], initial[1] + .025*(i+1))
        rows = hw.motion_trace()['samples']
        for previous, row in zip(rows, rows[1:]):
            if previous['phase'] == 'support_hold' and row['phase'] == 'teaching_transition':
                np.testing.assert_allclose(row['desired_position'], previous['actual_position'])
                self.assertGreater(row['wall_time'], previous['wall_time'])
        self.assertEqual(hw.phase, 'ready')
        self.assertEqual(hw.error, '')

    def test_queued_resume_rechecks_stop_release_feedback_faults_and_session(self):
        for event in ('stop', 'release', 'stale', 'fault', 'moved', 'heartbeat', 'playback'):
            with self.subTest(event=event):
                hw = self.make()
                clock = SimpleNamespace(now=100.)
                clock.monotonic = lambda: clock.now
                stage = 'guide'
                def wait(abort, deadline, **kwargs):
                    nonlocal stage
                    clock.now = max(clock.now, deadline)
                    hw.last_heartbeat = clock.now
                    if stage == 'guide' and hw.phase == 'teaching':
                        hw.stop()
                        stage = 'held'
                    elif stage == 'held' and hw.status()['teaching_resume_ready']:
                        if event == 'playback':
                            hw.teaching_session = False
                            with self.assertRaises(ValueError): hw.resume_teaching(hw.lease, hw.hold_generation)
                            hw.release()
                        else:
                            hw.resume_teaching(hw.lease, hw.hold_generation)
                            if event == 'stop': hw.stop()
                            elif event == 'release': hw.release()
                            elif event == 'stale': hw.controller.age = .5
                            elif event == 'fault': hw.controller.fault = 4
                            elif event == 'moved': hw.motors[1].pos += .02
                            elif event == 'heartbeat': hw.last_heartbeat -= 3.
                        stage = 'cancelled'
                    elif stage == 'cancelled':
                        self.assertEqual(hw.phase, 'support_hold')
                        self.assertFalse(hw.pending_teaching_resume)
                        if event != 'fault':
                            self.assertFalse(any(c[0] == 'disable' for c in hw.controller.calls))
                        hw.release()
                        stage = 'done'
                    if clock.now > 110.: abort.set()
                with patch('rebot_planner.hardware.CollisionMonitor', GravityMonitor), \
                     patch('rebot_planner.hardware.time', clock), \
                     patch('rebot_planner.hardware.wait_control_deadline', wait):
                    hw.teach([])
                    hw.worker.join(4)
                self.assertFalse(hw.worker.is_alive())
                self.assertNotIn('teaching_resumes', hw.trace.metadata)
                self.assertEqual(hw.phase, 'fault' if event in ('fault', 'stale') else 'ready', hw.error)
                self.assertEqual({c[1] for c in hw.controller.calls if c[0] == 'disable'}, set(range(6)))

    def test_supported_faults_latch_hold_instead_of_global_shutdown(self):
        for scenario in ('fault', 'stale', 'temperature', 'motor_off', 'send'):
            with self.subTest(scenario=scenario):
                hw, observations = self.run_scenario(scenario)
                self.assertEqual(len(observations), 1)
                if scenario not in ('fault', 'temperature'):
                    self.assertFalse(observations[0][2])
                self.assertEqual(hw.phase, 'fault')
                self.assertIn('fault', hw.trace.metadata)

    def test_collision_failure_latches_fixed_hold_without_torque_release(self):
        class FailedMonitor(GravityMonitor):
            def check(self, q): raise RuntimeError('Live pose collision: test obstacle')
        hw, observations = self.run_scenario('collision', monitor=FailedMonitor)
        self.assertEqual(observations[0][1:], ([True]*6, []))
        self.assertIn('collision', hw.error)

    def test_hold_failure_retains_support_and_reports_fault(self):
        for scenario in ('hold_fault', 'hold_send', 'hold_stale'):
            with self.subTest(scenario=scenario):
                hw, observations = self.run_scenario(scenario)
                self.assertEqual(observations[0][1:], ([True]*6, []))
                self.assertEqual(hw.phase, 'fault')
                self.assertEqual(len(observations), 2)
                if scenario != 'hold_fault': self.assertFalse(observations[-1][2])
                self.assertTrue(hw.error)
                self.assertIn('fault', hw.trace.metadata)

    def test_effort_envelope_cancels_guidance_without_applying_excess_effort(self):
        class EnvelopeMonitor(GravityMonitor):
            ticks = 0
            def check(self, q): self.ticks += 1
            def gravity_effort(self, q):
                return np.ones(6)*20 if self.ticks > 80 else super().gravity_effort(q)
        hw, observations = self.run_scenario('envelope', monitor=EnvelopeMonitor)
        self.assertEqual(observations[0][1:], ([True]*6, []))
        self.assertIn('support envelope', observations[0][0])
        self.assertLess(max(abs(c[-1]) for c in hw.controller.calls if c[0] == 'command'), 20.)
        self.assertNotIn('fault', hw.trace.metadata)

    def test_gravity_pose_lag_and_invalid_worker_results_retain_hold(self):
        for teaching in (True, False):
            for failure in (GravityPoseLag('Gravity calculation fell behind the measured pose'),
                            RuntimeError('Gravity result is stale or missing'),
                            RuntimeError('Invalid gravity result')):
                class LaggingMonitor(GravityMonitor):
                    ticks = 0
                    def check(self, q): self.ticks += 1
                    def gravity_effort(self, q):
                        if self.ticks > 80: raise failure
                        return super().gravity_effort(q)
                with self.subTest(teaching=teaching, failure=str(failure)):
                    hw, observations = self.run_scenario('gravity_lag', teaching, LaggingMonitor)
                    if isinstance(failure, GravityPoseLag):
                        self.assertEqual(observations[0][1:], ([True]*6, []))
                        self.assertIn('fell behind', observations[0][0])
                        self.assertNotIn('fault', hw.trace.metadata)
                        # Latched hold retains the last valid support effort.
                        np.testing.assert_allclose(hw.gravity_effort, GravityMonitor().gravity_effort(None))
                    else:
                        self.assertEqual(observations[0][1:], ([True]*6, []))
                        self.assertIn('fault', hw.trace.metadata)

    def test_missing_sequence_or_interruption_during_enable_never_enters_guidance(self):
        hw = self.make()
        with patch('rebot_planner.hardware.CollisionMonitor', GravityMonitor), \
             patch.object(SequencedMotor, 'get_state_snapshot', FakeMotor.get_state_snapshot):
            hw.teach([])
            hw.worker.join(2)
        self.assertFalse(hw.worker.is_alive())
        self.assertIn('sequenced', hw.error)
        self.assertFalse(any(c[0] == 'enable' for c in hw.controller.calls))
        hw = self.make()
        original = hw.motors[0].enable
        def stop_after_first_enable():
            original()
            hw.stop()
        hw.motors[0].enable = stop_after_first_enable
        with patch('rebot_planner.hardware.CollisionMonitor', GravityMonitor):
            hw.teach([])
            hw.worker.join(2)
        self.assertFalse(hw.worker.is_alive())
        self.assertEqual({c[1] for c in hw.controller.calls if c[0] == 'disable'}, set(range(6)))
        self.assertEqual(len([c for c in hw.controller.calls if c[0] == 'enable']), 1)

    def test_playback_reports_observed_shoulder_bias_and_runs_home_box_home(self):
        # Reproduce the reported 0.0073-rad shoulder bias that blocked time zero.
        original = SequencedMotor.send_mit
        def loaded(motor, *command):
            original(motor, *command)
            if motor.enabled and motor.index == 1:
                motor.pos += .0073
        with patch.object(SequencedMotor, 'send_mit', loaded):
            hw, observations = self.run_scenario('playback_bias', teaching=False)
        self.assertEqual(observations, [], hw.error or hw.support_reason)
        self.assertEqual(hw.phase, 'ready')
        self.assertEqual(hw.error, '')
        self.assertAlmostEqual(hw.elapsed, 2.5)
        report = hw.status()['playback_accuracy']
        self.assertEqual(report['tolerance_rad'], .003)
        self.assertEqual([e['name'] for e in report['endpoints']], ['Home', 'Box', 'Home'])
        self.assertTrue(all(not e['within_tolerance'] for e in report['endpoints']))
        self.assertAlmostEqual(report['endpoints'][-1]['max_error_rad'], .0073)
        self.assertTrue(report['endpoints'][-1]['settled'])
        trace = hw.motion_trace()
        self.assertEqual(trace['endpoint_accuracy'], report)
        rows = [r for r in trace['samples'] if r['phase'] == 'motion']
        self.assertGreater(max(r['desired_position'][0] for r in rows) - rows[0]['desired_position'][0], .09)
        for row in rows:
            for i, command in enumerate(row['motor_commands']):
                self.assertEqual(command[2], self.config['kp'][i])
                self.assertEqual(command[3], self.config['kd'][i])
        self.assertLess(max(r['wall_time'] - r['trajectory_time'] for r in rows), 1.05)

    def test_missing_or_changed_load_setup_never_enables(self):
        self.gravity_path.write_text(json.dumps(profile()))
        hw = self.make()
        self.assertFalse(hw.status()['gravity']['ready'])
        with self.assertRaises(ValueError): hw.teach([])
        self.assertEqual(hw.controller.calls, [])
        self.gravity_path.write_text(json.dumps(profile(self.config)))
        hw = self.make()
        hw.config['kd'][0] += .1
        with self.assertRaisesRegex(ValueError, 'configuration changed'): hw.teach([])
        self.assertEqual(hw.controller.calls, [])

    def test_compensation_cancels_static_load_with_motor_sign_and_slew_bounds(self):
        hw = self.make()
        hw.config['model_sign'][1] = -1
        q = np.asarray(hw.actual)
        effort = GravityMonitor().gravity_effort(q)
        legacy = hw.position_commands(q, np.zeros(7))
        supported = hw.position_commands(q, np.zeros(7), gravity=effort)
        for i in range(6):
            # Static balance: Kp * error + feedforward = external gravity load.
            load_motor = effort[i] * hw.config['model_sign'][i]
            old_error = (load_motor - legacy[i][4]) / legacy[i][2]
            new_error = (load_motor - supported[i][4]) / supported[i][2]
            self.assertEqual(new_error, 0.)
            if effort[i]: self.assertNotEqual(old_error, 0.)
        hw.gravity_effort[:] = 0.
        limited = hw._gravity_update(GravityMonitor(), q, .02)
        self.assertTrue(np.all(np.abs(limited) <= np.array(hw.gravity_profile['effort_slew_nm_s']) * .02))
        with patch.object(GravityMonitor, 'gravity_effort', return_value=np.ones(6)*20):
            with self.assertRaises(SupportPause): hw._gravity_update(GravityMonitor(), q, .02)
        np.testing.assert_array_equal(hw.gravity_effort, limited)

    def test_measured_bias_adds_to_model_gravity_within_the_envelope(self):
        hw = self.make()
        q = np.asarray(hw.actual)
        model = GravityMonitor().gravity_effort(q)
        hw.gravity_profile = {**hw.gravity_profile, 'measured_bias_nm': [0, -.8, .74, 0, 0, 0]}
        np.testing.assert_allclose(hw._gravity_update(GravityMonitor(), q), model + [0, -.8, .74, 0, 0, 0])
        # An over-cap bias is clipped to the ±1.5 N·m total bound before it is added.
        hw.gravity_profile = {**hw.gravity_profile, 'measured_bias_nm': [0, 0, 20, 0, 0, 0]}
        np.testing.assert_allclose(hw._gravity_update(GravityMonitor(), q), model + [0, 0, 1.5, 0, 0, 0])
        # The envelope bounds model gravity plus the (capped) bias: 1 N·m below the J3 limit,
        # a 0.74 bias fits and the capped 1.5 does not.
        near = model.copy()
        near[2] = hw.gravity_profile['max_effort_nm'][2] - 1.
        with patch.object(GravityMonitor, 'gravity_effort', return_value=near):
            hw.gravity_profile = {**hw.gravity_profile, 'measured_bias_nm': [0, 0, .74, 0, 0, 0]}
            np.testing.assert_allclose(hw._gravity_update(GravityMonitor(), q), near + [0, 0, .74, 0, 0, 0])
            hw.gravity_profile = {**hw.gravity_profile, 'measured_bias_nm': [0, 0, 20, 0, 0, 0]}
            with self.assertRaises(SupportPause): hw._gravity_update(GravityMonitor(), q)

    def test_release_requires_confirmation_and_bypasses_planning_lock(self):
        hw = self.make()
        app = Application(hw)
        with app.planning_lock:
            with self.assertRaisesRegex(ValueError, 'explicitly confirm'):
                app.post('/api/release', {})
            app.post('/api/release', {'confirm': 'RELEASE SUPPORTED ARM'})
        if hw.worker: hw.worker.join(2)
        self.assertEqual({c[1] for c in hw.controller.calls if c[0] == 'disable'}, set(range(6)))

    def test_teaching_endpoint_accepts_explicit_enable_without_restraint_acknowledgement(self):
        hw = self.make()
        app = Application(hw)
        for value in (None, False, 'true', 1):
            with self.assertRaisesRegex(ValueError, 'Explicitly confirm motor enable'):
                app.post('/api/teach', {'confirm': value, 'obstacles': []})
        self.assertEqual(hw.controller.calls, [])
        with patch.object(hw, 'teach', return_value={'phase': 'starting'}) as teach:
            self.assertEqual(app.post('/api/teach', {'confirm': 'TEACH ON REBOT', 'obstacles': []}),
                             {'phase': 'starting'})
            teach.assert_called_once_with([])


if __name__ == '__main__':
    unittest.main()
