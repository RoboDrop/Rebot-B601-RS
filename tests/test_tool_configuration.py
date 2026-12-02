"""Tool geometry and six-motor control regressions. Fake CAN only."""
from copy import deepcopy
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET
import numpy as np

from rebot_planner.model import HOME, ROOT, PROFILE, RobotModel, model_xml, robot_root
from rebot_planner.hardware import Hardware
from rebot_planner.planning import plan_sequence
from rebot_planner.planning_worker import PlanningWorker
from rebot_planner.collision_monitor import CollisionMonitor, CollisionMonitorError
from rebot_planner.server import Application
from rebot_planner.joint_recording import JointRecording, propose_setup
from tests.test_hardware import ClearMonitor
from tests.test_recorded_setup import SetupController


class ToolGeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = RobotModel(tool='wingman')

    def test_assembly_alignment_preserves_cad_fit_and_follows_wrist_turn(self):
        from scripts.build_wingman_assets import read
        evidence = json.loads((ROOT / 'docs/cad/rebot-wingman-adapter-v1/references/wingman_interface_evidence.json').read_text())
        parameters = json.loads((ROOT / 'docs/cad/rebot-wingman-adapter-v2/parameters.json').read_text())
        np.testing.assert_allclose(evidence['mount']['dowel_hole_xy'], parameters['index_hole_xy'])
        source = read(ROOT / 'docs/cad/triplea-wingman/stl/WM1-P-01-01-01_robot-side.stl')
        centered = source - evidence['step_alignment']['mount_center']
        expected = np.stack([centered[:, :, 0], centered[:, :, 2], -centered[:, :, 1]], axis=-1) / 1000
        expected[:, :, 2] += .022
        alignment = json.loads((ROOT / 'docs/hardware/wingman-mount-alignment.json').read_text())
        yaw = alignment['assembly_yaw_rad']
        c, s = np.cos(yaw), np.sin(yaw)
        rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        expected = expected @ rotation.T
        actual = read(ROOT / 'public/robot/tools/wingman/robot_side.stl')
        np.testing.assert_allclose(actual, expected, atol=4e-9, rtol=0)
        adapter = read(ROOT / 'docs/cad/rebot-wingman-adapter-v2/rebot_wingman_adapter_v2_PROTOTYPE.stl') / 1000
        adapter[:, :, 2] -= .0002
        np.testing.assert_allclose(read(ROOT / 'public/robot/tools/wingman/adapter.stl'),
                                   adapter @ rotation.T, atol=4e-9, rtol=0)
        from scripts.build_wingman_assets import shells
        rotor = [part for part in shells(read(ROOT / 'public/robot/meshes/shared/link6.STL'))
                 if np.isclose(part[:, :, 2].max(), .006, atol=1e-7)][0]
        np.testing.assert_allclose(read(ROOT / 'public/robot/tools/wingman/rotor.stl'),
                                   rotor @ rotation.T, atol=4e-9, rtol=0)
        # A wrist turn rotates the installed geometry through FK, without changing
        # the changer's rigid mounting or its axial TCP.
        q = list(HOME)
        q[5] += np.pi
        a = self.model.state(HOME).link_transforms['link6'].rotation()
        b = self.model.state(q).link_transforms['link6'].rotation()
        np.testing.assert_allclose(b @ [0, -1, 0], -(a @ [0, -1, 0]), atol=1e-10)
        np.testing.assert_allclose(self.model.tcp(q), self.model.tcp(HOME), atol=1e-10)

    def test_photo_reference_has_upright_face_and_correct_asymmetric_side(self):
        alignment = json.loads((ROOT / 'docs/hardware/wingman-mount-alignment.json').read_text())
        q = alignment['reference_model_q_rad']
        neutral = list(q)
        neutral[5] = 0
        # The reference photo has the CAD face upright relative to the upstream
        # wrist housing, including the paired small holes on viewer right.
        expected = self.model.state(neutral).link_transforms['link6'].rotation()
        frame = self.model.state(q).link_transforms['wingman_tcp']
        np.testing.assert_allclose(frame.rotation(), expected, atol=1e-10)
        # Front latch surfaces run along native CAD X, and small holes along -Y.
        # TCP axes and baked mesh must agree, not just the symmetric bolt square.
        manifest = json.loads((ROOT / 'public/robot/tools/wingman/manifest.json').read_text())
        actual_direction = self.model.state(q).link_transforms['link6'].rotation() @ manifest['pneumatic_port_direction_link6']
        np.testing.assert_allclose(actual_direction, expected @ [0, -1, 0], atol=1e-10)

    def test_replaces_receiver_motor_and_fingers_preserving_arm_and_collision_pairs(self):
        original, wingman = robot_root(), robot_root('wingman')
        for i in range(1, 7):
            self.assertEqual(ET.tostring(original.find(f"joint[@name='joint{i}']")),
                             ET.tostring(wingman.find(f"joint[@name='joint{i}']")))
        self.assertIsNone(wingman.find("link[@name='gripper_end']"))
        self.assertIsNone(wingman.find("joint[@name='gripper_joint1']"))
        xml, semantic = model_xml([], 'wingman')
        self.assertNotIn('motor_7', xml)
        self.assertNotIn('collision_parts/link6', xml)
        self.assertIn('robot_side_collision.stl', xml)
        pairs = {(p.get('link1'), p.get('link2')) for p in ET.fromstring(semantic).findall('disable_collisions')}
        self.assertNotIn(('link4', 'link6'), pairs)
        self.assertEqual(len(pairs), 7)  # Six kinematic joints plus the fixed TCP.

    def test_tcp_is_coupling_face_and_obstacles_include_changer(self):
        state = self.model.state(HOME)
        frame = state.link_transforms['link6']
        expected = frame.translation() + frame.rotation() @ [0, 0, .046]
        np.testing.assert_allclose(self.model.tcp(HOME), expected, atol=1e-10)
        self.assertIsNone(self.model.collision(HOME))
        center = frame.translation() + frame.rotation() @ [0, 0, .035]
        obstacle = {'center': center.tolist(), 'size': [.012] * 3}
        model = RobotModel([obstacle], tool='wingman')
        self.assertIn('obstacle_1', model.collision(HOME))
        monitor = CollisionMonitor([obstacle], lambda: None, tool='wingman')
        try:
            with self.assertRaises(CollisionMonitorError):
                monitor.initial(HOME, lambda: None)
        finally:
            monitor.close()

    def test_joint_delta_xyz_and_ik_use_wingman_frame_without_gripper_motion(self):
        payload = {'tool': 'wingman', 'start': HOME, 'speed': 1,
                   'steps': [{'kind': 'move', 'q': [.05, *HOME[1:]]},
                             {'kind': 'delta_xyz', 'delta_xyz': [.003, 0, 0]}]}
        plan = plan_sequence(payload, self.model)
        self.assertEqual(plan['tool'], 'wingman')
        self.assertTrue(all(f['q'][6] == 0 for f in plan['frames']))
        segment = plan['segments'][-1]['cartesian']
        np.testing.assert_allclose(np.array(segment['target_pose']['xyz']) - segment['start_pose']['xyz'],
                                   [.003, 0, 0], atol=1e-10)
        solved = self.model.ik(self.model.tcp(HOME), HOME)
        np.testing.assert_allclose(self.model.tcp(solved), self.model.tcp(HOME), atol=.002)
        with self.assertRaisesRegex(ValueError, 'removed gripper'):
            plan_sequence({**payload, 'steps': [{'kind': 'gripper', 'opening': 0}]}, self.model)
        with self.assertRaisesRegex(ValueError, 'same tool'):
            plan_sequence({**payload, 'tool': 'gripper'}, self.model)

    def test_isolated_planner_uses_tool_in_model_cache_key(self):
        worker = PlanningWorker()
        try:
            for tool in ('gripper', 'wingman', 'gripper'):
                plan = worker.plan({'tool': tool, 'start': HOME,
                                    'steps': [{'kind': 'wait', 'seconds': .05}]}, HOME)
                self.assertEqual(plan['tool'], tool)
                model = self.model if tool == 'wingman' else RobotModel()
                np.testing.assert_allclose(plan['frames'][0]['tcp'], model.tcp(HOME))
        finally:
            worker.close()


class SixMotorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = RobotModel(tool="wingman")

    def setUp(self):
        self.folder = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.path = self.folder / 'hardware.json'
        config = json.loads((ROOT / 'config/hardware.example.json').read_text())
        config.update(tool='wingman', calibration_verified=True, profile_verified=True)
        self.path.write_text(json.dumps(config))
        self.hw = Hardware(self.path, True, SetupController)
        self.addCleanup(self.hw.shutdown)
        self.hw.survey_directory = self.folder / 'recordings'

    def plan(self):
        return plan_sequence({'tool': 'wingman', 'start': HOME,
                              'steps': [{'kind': 'wait', 'seconds': .05}]}, self.model)

    def wait_hold(self):
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            state = self.hw.heartbeat(self.hw.lease)
            if state['phase'] == 'fault':
                self.fail(state['error'])
            if state['hold_settled']:
                return
            time.sleep(.02)
        self.fail('No settled hold: ' + self.hw.status()['error'])

    def test_six_ids_telemetry_watchdog_commands_hold_trace_and_stop(self):
        self.enterContext(patch('rebot_planner.hardware.CollisionMonitor', ClearMonitor))
        state = self.hw.connect()
        self.assertEqual([m.index for m in self.hw.motors], list(range(6)))
        self.assertTrue(state['feedback_valid'])
        self.assertEqual(len(state['raw']), 6)
        self.assertEqual(state['actual'][6], 0)
        self.assertFalse(any(m.enabled for m in self.hw.motors))
        self.hw.set_control_rate(100)
        self.hw.execute(self.plan())
        self.wait_hold()
        self.assertTrue(self.hw.held_state(self.hw.lease)['hold_settled'])
        self.hw.stop()
        self.hw.worker.join(2)
        calls = self.hw.controller.calls
        for name in ('enable', 'disable', 'command', 'watchdog'):
            self.assertEqual({c[1] for c in calls if c[0] == name}, set(range(6)))
        trace = self.hw.motion_trace()
        self.assertEqual(trace['motor_count'], 6)
        self.assertGreater(len(trace['samples']), 10)
        for row in trace['samples']:
            self.assertEqual(len(row['raw_position']), 6)
            self.assertEqual(len(row['motor_commands']), 6)
            self.assertEqual(len(row['motor_states']), 6)
            self.assertEqual(row['desired_position'][6], 0)
        self.assertFalse(any(m.enabled for m in self.hw.motors))

    def test_fault_attempts_disable_every_installed_motor(self):
        self.enterContext(patch('rebot_planner.hardware.CollisionMonitor', ClearMonitor))
        self.hw.connect()
        self.hw.execute(self.plan())
        self.wait_hold()
        self.hw.controller.temperature = 80
        self.hw.worker.join(2)
        self.assertEqual(self.hw.phase, 'fault')
        self.assertIn('temperature', self.hw.error)
        self.assertFalse(any(m.enabled for m in self.hw.motors))
        self.assertEqual({c[1] for c in self.hw.controller.calls if c[0] == 'disable'}, set(range(6)))

    def test_switch_requires_disconnect_preserves_mapping_and_invalidates_plans(self):
        before = deepcopy(self.hw.config)
        app = Application(self.hw)
        self.addCleanup(app.held_planner.close)
        plan = app.post('/api/plan', {'tool': 'wingman', 'start': HOME,
                                     'steps': [{'kind': 'wait', 'seconds': .05}]})
        self.hw.connect()
        with self.assertRaisesRegex(ValueError, 'Disconnect'):
            app.post('/api/tool', {'tool': 'gripper'})
        with self.assertRaisesRegex(ValueError, 'tool differs'):
            self.hw.execute({**plan, 'tool': 'gripper'})
        with self.assertRaisesRegex(ValueError, 'unused J7'):
            self.hw.position_commands(HOME, np.zeros(7))
        self.hw.disconnect()
        app.post('/api/tool', {'tool': 'gripper'})
        self.assertEqual(app.plans, {})
        self.assertEqual({**self.hw.config, 'tool': 'wingman'}, before)
        self.assertEqual(json.loads(self.path.read_text())['tool'], 'gripper')
        self.assertEqual(self.hw.connect()['motor_count'], 7)
        self.assertEqual(len(self.hw.motors), 7)
        with self.assertRaisesRegex(ValueError, 'Project tool differs'):
            app.post('/api/pose', {'tool': 'wingman', 'q': HOME})

    def test_recording_and_setup_preserve_absent_gripper_calibration(self):
        self.hw.connect()
        record = JointRecording(self.hw.config, self.hw.survey_directory)
        for n in range(12):
            q = np.array(PROFILE['lower'] if n % 2 == 0 else PROFILE['upper'])
            raw = ((q[:6] - self.hw.config['model_offset'][:6]) * self.hw.config['model_sign'][:6]).tolist()
            record.append({'raw_rad': raw, 'fresh': [True]*6, 'motor_states': [0]*6,
                           'motor_faults': [0]*6, 'temperatures_c': [25]*6, 'feedback_sequence': [n]*6})
        record.finish('complete')
        self.hw.survey = record
        proposed = propose_setup(self.hw.config, record.summary())
        self.assertEqual(proposed['model_offset'][6], self.hw.config['model_offset'][6])
        self.assertEqual(proposed['gripper_m_per_rad'], self.hw.config['gripper_m_per_rad'])
        self.assertEqual(record.summary()['setup_samples_per_joint'][6], 0)
        app = Application(self.hw)
        self.addCleanup(app.held_planner.close)
        review = app.post('/api/recording/review', {})
        result = app.post('/api/recording/apply', {'id': review['id'], 'confirm': 'APPLY RECORDED FULL TRAVEL'})
        self.assertTrue(result['status']['calibrated'])
        self.assertEqual(result['status']['motor_count'], 6)
        with self.assertRaisesRegex(ValueError, 'installed joints'):
            self.hw.prepare_recorded_setup(lambda *args: None, [], [7])
        review = app.post('/api/recording/review-zero', {'joints': list(range(1, 7))})
        measured = self.hw.to_model(self.hw.raw, check_limits=False).copy()
        app.post('/api/recording/zero', {'id': review['id'], 'confirm': 'ZERO SELECTED MOTORS'})
        np.testing.assert_allclose(self.hw.measured, measured, atol=1e-10)
        self.assertEqual({c[1] for c in self.hw.controller.calls if c[0] == 'zero'}, set(range(6)))
        self.assertFalse(any(c[0] == 'enable' for c in self.hw.controller.calls))


if __name__ == '__main__':
    unittest.main()
