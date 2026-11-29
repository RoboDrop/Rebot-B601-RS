"""Recorded setup and motor-zero transactions, using fake CAN motors only."""
from copy import deepcopy
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import numpy as np

from rebot_planner import joint_recording
from rebot_planner.hardware import Hardware
from rebot_planner.model import (HOME, LOWER, UPPER, PROFILE, ROOT, RobotModel,
                                 active_limits, configure_limits, model_xml, vector)
from rebot_planner.server import Application
from tests.test_hardware import FakeController, FakeMotor


class SetupMotor(FakeMotor):
    def get_state_snapshot(self):
        if self.owner.moving and self.index == 2:
            self.pos += .0008
        snap = super().get_state_snapshot()
        if snap:
            self.sequence = getattr(self, "sequence", 0) + (0 if self.owner.freeze else 1)
            snap.feedback_sequence = self.sequence
        return snap

    def robstride_get_param_u8(self, *args, **kwargs):
        return self.owner.range_flag

    def set_zero_position(self):
        self.owner.calls.append(("zero", self.index))
        self.pos = 0.
        if self.index == self.owner.fail_zero:
            raise RuntimeError("lost zero acknowledgement")
        if self.index == self.owner.bad_zero:
            self.pos = .02
        if self.owner.after_zero:
            self.owner.after_zero()


class SetupController(FakeController):
    freeze = False
    moving = False
    range_flag = 1
    fail_zero = -1
    bad_zero = -1
    after_zero = None

    def add_robstride_motor(self, motor_id, host, model):
        motor = SetupMotor(motor_id - 1, self)
        self.motors.append(motor)
        return motor


class RecordedSetupTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.path = Path(self.temp.name) / "hardware.json"
        self.config = json.loads((ROOT / "config/hardware.rebot.json").read_text())
        self.path.write_text(json.dumps(self.config))
        self.hw = Hardware(self.path, True, SetupController)
        self.hw.survey_directory = Path(self.temp.name) / "records"
        self.hw.connect()
        self.app = Application(self.hw)
        self.checked = []
        self.colliding = False
        class Model:
            def collision(_, q):
                self.checked.append(list(q))
                return "link2 / obstacle" if self.colliding else None
        self.app.model = lambda obstacles: Model()
        self.pose(HOME)
        self.record()

    def tearDown(self):
        self.hw.shutdown()
        self.app.held_planner.close()
        configure_limits()
        self.temp.cleanup()

    def pose(self, q):
        raw = np.asarray(q).copy()
        raw[6] /= self.hw.config['gripper_m_per_rad']
        raw = (raw - self.hw.config['model_offset']) * self.hw.config['model_sign']
        for motor, position in zip(self.hw.motors, raw):
            motor.pos = position

    def persist(self):
        self.path.write_text(json.dumps(self.hw.config))

    def record(self, lower=None, upper=None, shift=None):
        lower = np.array(PROFILE['lower'] if lower is None else lower)
        upper = np.array(PROFILE['upper'] if upper is None else upper)
        record = joint_recording.JointRecording(self.hw.config, self.hw.survey_directory)
        for i in range(12):
            raw = (lower if i % 2 == 0 else upper).copy()
            raw[6] /= self.hw.config['gripper_m_per_rad']
            raw = (raw - self.hw.config['model_offset']) * self.hw.config['model_sign']
            if shift is not None:
                raw += shift
            record.append({'raw_rad': raw.tolist(), 'measured': [0.] * 7, 'fresh': [True] * 7,
                           'motor_states': [0] * 7, 'motor_faults': [0] * 7,
                           'temperatures_c': [25] * 7, 'feedback_sequence': [i] * 7})
        record.finish('Recording stopped')
        self.hw.survey = record
        return record

    def review(self, joints=None):
        return self.app.post('/api/recording/review' if joints is None else '/api/recording/review-zero',
                             {'obstacles': [], **({'joints': joints} if joints is not None else {})})

    def apply(self, proposal):
        zero = proposal['kind'] == 'zero'
        return self.app.post('/api/recording/zero' if zero else '/api/recording/apply',
                             {'id': proposal['id'], 'confirm': 'ZERO SELECTED MOTORS' if zero else 'APPLY RECORDED FULL TRAVEL'})

    def test_apply_updates_planner_model_commands_and_persisted_limits(self):
        lower, upper = np.array(PROFILE['lower']), np.array(PROFILE['upper'])
        lower[0] -= .1
        upper[1] -= .2
        self.record(lower, upper)
        self.app.plans['old'] = {'id': 'old'}
        original_profile = (ROOT / 'public/robot/joint_profile.json').read_bytes()
        proposal = self.review()
        self.assertEqual(self.app.plans, {})
        self.assertNotIn('joint_limits', json.loads(self.path.read_text()))
        result = self.apply(proposal)
        self.assertTrue(result['status']['calibrated'])
        self.assertTrue(result['status']['recording_applied'])
        self.assertFalse(result['status']['recording_current'])
        np.testing.assert_allclose(LOWER, lower)
        np.testing.assert_allclose(UPPER, upper)
        q = list(HOME)
        q[0] = lower[0]
        vector(q)
        q[1] = upper[1] + .01
        with self.assertRaises(ValueError):
            vector(q)
        xml, _ = model_xml([])
        self.assertAlmostEqual(float(ET.fromstring(xml).find("joint[@name='joint1']/limit").get('lower')), lower[0])
        reopened = Hardware(self.path)
        self.assertEqual(reopened.status()['joint_limits'], active_limits())
        np.testing.assert_allclose(self.hw.to_motor(self.hw.to_model(self.hw.raw)), self.hw.raw)
        self.assertEqual(self.hw.controller.calls, [])
        self.assertEqual(self.hw.config['kp'], self.config['kp'])
        self.assertEqual(original_profile, (ROOT / 'public/robot/joint_profile.json').read_bytes())
        self.assertEqual(json.loads(self.path.read_text()), self.hw.config)
        with self.assertRaisesRegex(ValueError, 'expired'):
            self.apply(proposal)

    def test_unverified_full_recording_sets_all_references_together(self):
        self.hw.config['calibration_verified'] = False
        self.persist()
        shift = np.array([.4] * 7)
        for motor in self.hw.motors:
            motor.pos += .4
        self.record(shift=shift)
        result = self.apply(self.review())
        self.assertTrue(result['status']['calibrated'])
        np.testing.assert_allclose(result['status']['measured'], HOME, atol=1e-12)
        np.testing.assert_allclose(LOWER, PROFILE['lower'], atol=1e-12)
        self.assertFalse(result['receipt']['motor_zero_written'])

    def test_real_recorder_collects_eligible_extrema_without_writes(self):
        self.hw.start_recording()
        deadline = time.monotonic() + 2
        while self.hw.survey.count < 8 and time.monotonic() < deadline:
            time.sleep(.02)
        self.hw.stop_recording()
        self.assertGreaterEqual(min(self.hw.survey.summary()['setup_samples_per_joint']), 6)
        self.assertEqual(self.hw.controller.calls, [])
        with self.assertRaisesRegex(ValueError, 'full travel'):
            self.review()

    def test_bad_or_repeated_samples_are_kept_but_cannot_define_limits(self):
        record = joint_recording.JointRecording(self.hw.config, self.hw.survey_directory)
        for i in range(12):
            record.append({'raw_rad': [float(i)] * 7, 'fresh': [True] * 7,
                'motor_states': [0, 2, 0, 0, 0, 0, 0], 'motor_faults': [0, 0, 4, 0, 0, 0, 0],
                'temperatures_c': [25, 25, 25, 99, 25, 25, 25],
                'feedback_sequence': [i, i, i, i, 1, None, i]})
        record.finish('test')
        self.assertEqual(record.maximum, [11.] * 7)
        self.assertEqual(record.setup_counts, [12, 0, 0, 0, 1, 0, 12])
        with self.assertRaisesRegex(ValueError, 'J2.*J3.*J4.*J5.*J6'):
            joint_recording.propose_setup(self.hw.config, record.summary())

    def test_collision_is_reported_without_discarding_the_recorded_setup(self):
        self.colliding = True
        proposal = self.review()
        self.assertIn('collides', proposal['pose']['warning'])
        result = self.apply(proposal)
        self.assertTrue(result['status']['calibrated'])
        self.assertIn('collides', result['warning'])
        with self.assertRaisesRegex(ValueError, 'collision'):
            self.app.post('/api/plan', {'start_source': 'live', 'steps': []})
        self.assertEqual(self.hw.controller.calls, [])

    def test_zero_all_preserves_physical_model_pose_and_limits(self):
        self.apply(self.review())
        self.pose(HOME)
        before = self.hw.to_model([m.pos for m in self.hw.motors], check_limits=False)
        model = RobotModel()
        tcp = model.tcp(before)
        limits = deepcopy(self.hw.config['joint_limits'])
        proposal = self.review(list(range(1, 8)))
        result = self.apply(proposal)
        self.assertEqual(self.hw.controller.calls, [('zero', i) for i in range(7)])
        np.testing.assert_allclose(self.hw.raw, [0] * 7)
        np.testing.assert_allclose(self.hw.measured, before, atol=1e-12)
        np.testing.assert_allclose(model.tcp(self.hw.measured), tcp, atol=1e-12)
        self.assertEqual(limits, result['status']['joint_limits'])
        self.assertTrue(Hardware(self.path).status()['calibrated'])
        self.assertEqual(len(result['receipt']['zero_results']), 7)
        np.testing.assert_allclose(self.hw.to_motor(HOME), [0] * 7, atol=1e-12)

    def test_individual_negative_sign_zero_preserves_other_mappings(self):
        self.hw.config['model_sign'][1] = -1
        self.persist()
        self.pose(HOME)
        before = deepcopy(self.hw.config)
        self.apply(self.review([2]))
        self.assertEqual(self.hw.controller.calls, [('zero', 1)])
        np.testing.assert_allclose(self.hw.measured, HOME, atol=1e-12)
        other = [0, 2, 3, 4, 5, 6]
        np.testing.assert_array_equal(np.array(self.hw.config['model_offset'])[other],
                                      np.array(before['model_offset'])[other])

    def test_partial_zero_failure_stays_disarmed_after_restart_and_can_rerecord(self):
        self.hw.controller.fail_zero = 2
        proposal = self.review(list(range(1, 8)))
        with self.assertRaisesRegex(RuntimeError, 'acknowledgement'):
            self.apply(proposal)
        self.assertFalse(Hardware(self.path).status()['calibrated'])
        self.assertTrue(self.hw.config['zero_pending'])
        receipt = json.loads(Path(self.hw.config['zero_pending']).read_text())
        self.assertIsNone(receipt['motor_zero_written'])
        self.assertEqual(receipt['zero_attempts'][-1]['joint'], 3)
        self.assertEqual(receipt['zero_attempts'][-1]['state'], 'unverified')
        self.assertEqual([c for c in self.hw.controller.calls if c[0] == 'zero'], [('zero', 0), ('zero', 1), ('zero', 2)])
        self.assertEqual({c[1] for c in self.hw.controller.calls if c[0] == 'disable'}, set(range(7)))
        self.hw.phase = 'ready'
        self.hw.error = ''
        with self.assertRaisesRegex(ValueError, 'Setup changed'):
            self.review()
        # A NEW full recording re-identifies every physical minimum after the
        # interrupted write; old recordings must never unlock stale coordinates.
        self.record()
        self.apply(self.review())
        self.assertTrue(self.hw.status()['calibrated'])
        self.assertNotIn('zero_pending', self.hw.config)

    def test_zero_readback_failure_disarms_and_attempts_all_disables(self):
        self.hw.controller.bad_zero = 0
        proposal = self.review([1])
        with self.assertRaisesRegex(RuntimeError, 'readback'):
            self.apply(proposal)
        self.assertFalse(Hardware(self.path).status()['calibrated'])
        self.assertEqual({c[1] for c in self.hw.controller.calls if c[0] == 'disable'}, set(range(7)))

    def test_stop_after_zero_write_leaves_persistent_disarm(self):
        proposal = self.review([1, 2])
        self.hw.controller.after_zero = self.hw.stop
        with self.assertRaisesRegex(ValueError, 'cancelled'):
            self.apply(proposal)
        self.assertFalse(Hardware(self.path).status()['calibrated'])
        self.assertEqual([c for c in self.hw.controller.calls if c[0] == 'zero'], [('zero', 0)])

    def test_confirmation_and_server_retained_values_are_required(self):
        proposal = self.review()
        for body in ({'id': proposal['id']}, {'id': 'invented', 'confirm': 'APPLY RECORDED FULL TRAVEL'},
                     {'id': proposal['id'], 'confirm': 'APPLY RECORDED FULL TRAVEL', 'lower': [0] * 7}):
            with self.assertRaises(ValueError):
                self.app.post('/api/recording/apply', body)
        zero = self.review([1])
        with self.assertRaises(ValueError):
            self.app.post('/api/recording/apply', {'id': zero['id'], 'confirm': 'APPLY RECORDED FULL TRAVEL'})
        self.assertEqual(self.hw.controller.calls, [])

    def test_moved_expired_changed_or_stopped_review_cannot_save(self):
        for kind in ('moved', 'expired', 'disk', 'stopped', 'recording'):
            with self.subTest(kind=kind):
                self.hw.phase, self.hw.error = 'ready', ''
                self.persist()
                proposal = self.review()
                before = self.path.read_bytes()
                if kind == 'moved':
                    self.hw.motors[0].pos += .01
                elif kind == 'expired':
                    self.hw.recording_draft['expires'] = time.monotonic() - 1
                elif kind == 'disk':
                    self.path.write_text(self.path.read_text() + '\n')
                    before = self.path.read_bytes()
                elif kind == 'recording':
                    self.record()
                else:
                    self.hw.stop()
                    self.hw.worker.join(timeout=1)
                with self.assertRaises(ValueError):
                    self.apply(proposal)
                self.assertEqual(self.path.read_bytes(), before)
                self.pose(HOME)

    def test_stale_enabled_faulted_or_frozen_feedback_cannot_save(self):
        for kind in ('stale', 'enabled', 'fault', 'frozen'):
            with self.subTest(kind=kind):
                self.hw.phase, self.hw.error = 'ready', ''
                self.hw.controller.age = .15 if kind == 'stale' else 0
                self.hw.controller.fault = 4 if kind == 'fault' else 0
                self.hw.controller.freeze = kind == 'frozen'
                self.hw.motors[0].enabled = kind == 'enabled'
                with self.assertRaises(RuntimeError):
                    self.review()
                self.assertNotIn('joint_limits', json.loads(self.path.read_text()))
                self.assertEqual({c[1] for c in self.hw.controller.calls if c[0] == 'disable'}, set(range(7)))

    def test_moving_capture_or_stop_during_geometry_prevents_save(self):
        self.hw.controller.moving = True
        with self.assertRaisesRegex(ValueError, 'moved'):
            self.review()
        self.hw.controller.moving = False
        self.app.model = lambda _: type('StopModel', (), {'collision': lambda _, q: self.hw.stop() and None})()
        with self.assertRaisesRegex(ValueError, 'cancelled'):
            self.review()
        self.assertNotIn('joint_limits', json.loads(self.path.read_text()))

    def test_disk_failure_before_zero_never_writes_motors(self):
        proposal = self.review([1])
        original = joint_recording.atomic_json
        def fail_config(path, value):
            if path == self.path:
                raise OSError('disk full')
            original(path, value)
        with patch('rebot_planner.joint_recording.atomic_json', side_effect=fail_config):
            with self.assertRaisesRegex(OSError, 'disk full'):
                self.apply(proposal)
        self.assertFalse(any(c[0] == 'zero' for c in self.hw.controller.calls))
        self.assertTrue(Hardware(self.path).status()['calibrated'])

    def test_wrong_mode_range_and_active_session_reject_zero_without_writes(self):
        proposal = self.review([1])
        self.hw.controller.range_flag = 0
        with self.assertRaisesRegex(ValueError, 'range'):
            self.apply(proposal)
        self.assertFalse(any(c[0] == 'zero' for c in self.hw.controller.calls))
        self.hw.phase = 'holding'
        with self.assertRaises(ValueError):
            self.review([1])
        self.hw.phase = 'ready'
        self.hw.allow_execution = False
        with self.assertRaisesRegex(ValueError, 'launcher'):
            self.review()

    def test_normal_planning_and_execution_still_work_after_setup(self):
        from tests.test_hardware import ClearModel, ClearMonitor
        self.apply(self.review())
        self.app.model = lambda _: ClearModel()
        plan = self.app.post('/api/plan', {'start_source': 'live',
            'steps': [{'kind': 'wait', 'seconds': .05}], 'speed': .5})
        with patch('rebot_planner.hardware.CollisionMonitor', ClearMonitor):
            result = self.app.post('/api/execute', {'plan_id': plan['id'], 'confirm': 'EXECUTE ON REBOT'})
            deadline = time.monotonic() + 3
            while self.hw.phase not in ('holding', 'fault') and time.monotonic() < deadline:
                self.hw.heartbeat(result['lease'])
                time.sleep(.02)
            self.assertEqual(self.hw.phase, 'holding', self.hw.error)
            self.hw.stop()
            self.hw.worker.join(timeout=2)
        self.assertTrue(any(c[0] == 'command' for c in self.hw.controller.calls))
        self.assertEqual({c[1] for c in self.hw.controller.calls if c[0] == 'disable'}, set(range(7)))

    def test_rejected_active_setup_does_not_close_geometry_worker(self):
        self.hw.phase = 'holding'
        with patch.object(self.app.held_planner, 'close') as close:
            with self.assertRaises(ValueError):
                self.review()
            close.assert_not_called()
        self.assertFalse(self.app.planning_lock.locked())

    def test_simulation_setup_rejection_releases_planner_lock(self):
        app = Application(Hardware())
        with self.assertRaisesRegex(ValueError, 'launcher'):
            app.post('/api/recording/review', {})
        self.assertFalse(app.planning_lock.locked())
        self.assertIsNone(app.hardware.controller)

    def test_removed_apis_and_status_are_absent(self):
        for route in ('calibration/prepare', 'calibration/apply', 'limit-sweep/plan',
                      'limit-sweep/return-plan', 'maintenance/zero-j3'):
            with self.assertRaisesRegex(ValueError, 'Unknown API'):
                self.app.post('/api/' + route, {})
        for key in ('calibration_supported', 'limit_sweep_start', 'limit_sweep_supported', 'torque_recovery'):
            self.assertNotIn(key, self.hw.status())
        self.assertEqual(self.hw.controller.calls, [])


if __name__ == '__main__':
    unittest.main()
