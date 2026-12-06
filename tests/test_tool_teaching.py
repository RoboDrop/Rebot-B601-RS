"""Tool snapshot, isolated load calculation and fake-motor integration checks."""
from copy import deepcopy
import json
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import numpy as np

from rebot_planner.model import ROOT, RobotModel
from rebot_planner.gravity import GravityModel
from rebot_planner.hardware import Hardware
from rebot_planner.collision_monitor import CollisionMonitor
from rebot_planner.server import Application
from rebot_planner.planning import plan_sequence
from rebot_planner.tool_loads import tool_context, installed_tool, same_installed_tool, load_properties, identity
from tests.test_removable_tools import scene, DOCK
from tests.test_gravity_support import Controller
from tests.test_hardware import ClearMonitor

ESTIMATES = json.loads((ROOT/'public/robot/tools/wingman/attachments/load_estimates.json').read_text())['loads']
PROFILE = json.loads((ROOT/'config/gravity.wingman.json').read_text())
from rebot_planner.gravity import gravity_bias


def estimated_scene(configuration):
    result = scene(configuration)
    result['loads'] = deepcopy(ESTIMATES)
    return result


class ToolTeachingTests(unittest.TestCase):
    def make(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        config = json.loads((ROOT/'config/hardware.example.json').read_text())
        config.update(tool='wingman', calibration_verified=True, profile_verified=True)
        path = Path(temp.name)/'hardware.json'
        path.write_text(json.dumps(config))
        hw = Hardware(path, True, Controller, gravity_profile_path='auto')
        self.addCleanup(hw.shutdown)
        return hw

    def test_pose_selected_start_load_needs_no_settings_confirmation(self):
        hw = self.make(); hw.connect(); app = Application(hw)
        self.addCleanup(app.held_planner.close)
        selected = estimated_scene('adapter')
        q = list(DOCK); q[0] -= .8
        for motor, value in zip(hw.motors, hw.to_motor(q)): motor.pos = value
        result = app.post('/api/plan', {'tool': 'wingman', 'tool_scene': selected,
            'start_source': 'live', 'start': DOCK, 'speed': .05, 'steps': [
                {'kind': 'move', 'q': q, 'tool_context': tool_context('wingman', selected)}]})
        self.assertFalse(result['simulation_only'])
        self.assertEqual(result['tool_changes'], [])
        self.assertIsNone(hw.tool_scene, 'Planning must not mutate active support')
        hw._check_plan_tool(result)
        self.assertFalse(any(c[0] in ('enable', 'command') for c in hw.controller.calls))

    def test_jog_prepare_accepts_docked_and_carried_tools_without_changing_active_load(self):
        hw = self.make()
        parked = {**estimated_scene('adapter'), 'attachment': 'docked'}
        hw.set_tool_scene(parked); hw.connect(); app = Application(hw)
        self.addCleanup(app.held_planner.close)
        for selected in (None, parked, estimated_scene('adapter'), estimated_scene('pipette')):
            with self.subTest(selected=selected and (selected['configuration'], selected['attachment'])):
                result = app.post('/api/jog/prepare', {'tool': 'wingman', 'obstacles': [],
                    'tool_context': tool_context('wingman', selected)})
                self.assertEqual(result['tool_scene'], tool_context('wingman', selected)['tool_scene'])
                self.assertEqual(result['tool_context'], tool_context('wingman', selected))
                self.assertEqual(result['tool_generation'], hw.tool_generation)
                self.assertTrue(result['pose_tools'])
                hw._check_plan_tool(result)
                self.assertEqual(hw.tool_scene, parked)
        # Older requests inherit the active scene, including a parked tool.
        result = app.post('/api/jog/prepare', {'tool': 'wingman', 'obstacles': []})
        self.assertEqual(result['tool_scene'], tool_context('wingman', parked)['tool_scene'])
        self.assertFalse(any(c[0] in ('enable', 'command') for c in hw.controller.calls))
        with self.assertRaisesRegex(ValueError, 'cannot transfer tools'):
            hw._check_plan_tool({**result, 'tool_changes': [{'tool_scene': estimated_scene('adapter')}]})
        hw.stop()
        with self.assertRaisesRegex(ValueError, 'expired'):
            hw.execute(result)

    def test_jog_prepare_rejects_unknown_load_or_mismatched_motor_assembly(self):
        hw = self.make(); hw.connect(); app = Application(hw)
        self.addCleanup(app.held_planner.close)
        unknown = {**estimated_scene('adapter'), 'loads': {}}
        for context, reason in [(tool_context('wingman', unknown), 'unknown'),
                                (tool_context('gripper'), 'motor assembly')]:
            with self.assertRaisesRegex(ValueError, reason):
                app.post('/api/jog/prepare', {'tool': 'wingman', 'obstacles': [], 'tool_context': context})
        self.assertFalse(any(c[0] in ('enable', 'command') for c in hw.controller.calls))

    def test_isolated_xyz_jog_uses_the_selected_pipette_tcp(self):
        from rebot_planner.planning_worker import PlanningWorker
        from rebot_planner.jog import desired_velocity
        from rebot_planner.jog_stream import JogStream
        selected = tool_context('wingman', estimated_scene('pipette'))['tool_scene']
        q = list(DOCK); q[0] -= .8
        model = RobotModel(tool='wingman', tool_scene=selected)
        direction = {'z': .1}
        expected = desired_velocity(model, q, direction, .3, 'wingman')
        bare_tcp = RobotModel(tool='wingman').tcp(q)
        self.assertGreater(np.linalg.norm(np.asarray(model.tcp(q)) - bare_tcp), .1)
        worker = PlanningWorker()
        self.addCleanup(worker.close)
        # Use the stream's payload builder, including the same load used on warmup.
        stream = JogStream(q, 'wingman', [], tool_scene=selected, planner=worker)
        self.addCleanup(stream.close)
        payload = stream._payload([q, [0.]*7, [0.]*7, [0.]*7], direction, .3)
        pose = worker.plan({**payload, '_query': 'pose', 'q': q}, q)
        np.testing.assert_allclose(pose['tcp'], model.tcp(q))
        result = worker.plan(payload, q)
        np.testing.assert_allclose(result['velocity'], expected)
        self.assertEqual(result['velocity'][6], 0.)

    def test_live_transfer_switches_worker_and_trace_or_holds_on_missing_result(self):
        for failure in (False, True):
            with self.subTest(missing_result=failure):
                hw = self.make(); hw.connect()
                for motor, value in zip(hw.motors, hw.to_motor(DOCK)): motor.pos = value
                hw.read()
                empty = {**estimated_scene('adapter'), 'attachment': 'docked'}
                loaded = estimated_scene('adapter')
                selected = []
                class Monitor(ClearMonitor):
                    def __init__(self, *args, **kwargs):
                        super().__init__(*args, **kwargs)
                        self.latest = {'q': DOCK}; self.index = 0
                        self.scenes = kwargs['tool_scenes']
                    def select_scene(self, index):
                        self.index = index; self.latest = None; selected.append(self.scenes[index])
                    def check(self, q):
                        if not failure or self.index == 0: self.latest = {'q': list(q)}
                    def gravity_effort(self, q):
                        return np.full(6, .2 * self.index)
                clock = SimpleNamespace(now=100.)
                clock.monotonic = lambda: clock.now
                def wait(abort, deadline, **kwargs):
                    clock.now = max(clock.now, deadline); hw.last_heartbeat = clock.now
                    if clock.now >= 104.: hw.release()
                plan = hw.bind_tool_plan({'id': 'transfer-test', 'tool': 'wingman', 'pose_tools': True,
                    'tool_scene': empty, 'start': DOCK, 'duration': 1.5, 'interpolation': 'septic',
                    'obstacles': [], 'segments': [], 'pieces': [{'start': 0., 'end': 1.5, 'q0': DOCK, 'q1': DOCK}],
                    'tool_changes': [{'start': .2, 'end': 1.2, 'q': DOCK, 'tool_scene': loaded}]})
                with patch('rebot_planner.hardware.CollisionMonitor', Monitor), \
                     patch('rebot_planner.hardware.time', clock), \
                     patch('rebot_planner.hardware.wait_control_deadline', wait):
                    hw.execute(plan); hw.worker.join(4)
                    self.assertFalse(hw.worker.is_alive())
                self.assertEqual(selected, [loaded])
                self.assertEqual(hw.trace.metadata['plan']['tool_changes'], plan['tool_changes'])
                self.assertEqual(hw.status()['tool_context'], tool_context('wingman', loaded))
                commands = [c for c in hw.controller.calls if c[0] == 'command']
                self.assertEqual({c[1] for c in commands}, set(range(6)))
                if failure:
                    self.assertIn('model feedback missing', hw.trace.metadata['support_pause']['reason'])
                    bias = gravity_bias(PROFILE, DOCK) * np.array(hw.config['model_sign'][:6])
                    self.assertFalse(any(abs(c[-1] - bias[c[1]]) > 1e-9 for c in commands), 'Keep the last valid feedforward on failure')
                else:
                    self.assertTrue(any(abs(c[-1]) > .1 for c in commands))

    def run_dock_contact(self, scenario):
        """Latch resistance in the real worker, with synthetic time and motors."""
        hw = self.make(); hw.connect()
        start = list(DOCK); start[0] -= .05
        end = list(DOCK); end[0] += .05
        for motor, value in zip(hw.motors, hw.to_motor(start)): motor.pos = value
        hw.read()
        empty = {**estimated_scene('adapter'), 'attachment': 'docked'}
        loaded = estimated_scene('adapter')
        clock = SimpleNamespace(now=100.)
        clock.monotonic = lambda: clock.now
        selected, commands, holds = [], [], []
        dock_motor = hw.to_motor(DOCK)[0]
        for motor in hw.motors:
            send = motor.send_mit
            def resisted(pos, vel, kp, kd, tau, motor=motor, send=send):
                send(pos, vel, kp, kd, tau)
                if motor.index == 0:
                    commands.append((clock.now, pos, vel, kp, kd))
                    if scenario.startswith('axis'):
                        # Within the 15 mrad joint tolerance, but short along the slot.
                        if 101.1 <= clock.now:
                            motor.pos = min(pos, dock_motor - (.008 if scenario == 'axis_short' else .003))
                    elif 101.1 <= clock.now and (scenario not in ('delayed', 'frozen') or clock.now < 103.):
                        motor.pos = min(pos, dock_motor - .03)
            motor.send_mit = resisted
            snapshot = motor.get_state_snapshot
            def noisy_velocity(snapshot=snapshot):
                snap = snapshot()
                snap.state.vel = .12  # Observed firmware noise must not gate docking.
                return snap
            motor.get_state_snapshot = noisy_velocity
        class Monitor(ClearMonitor):
            latest = {'q': start}
            def select_scene(self, index):
                selected.append(clock.now)
                self.latest = None
            def check(self, q):
                if scenario == 'collision' and clock.now >= 102.:
                    raise RuntimeError('Live pose collision: link4 / tool_holder')
                self.latest = {'q': list(q)}
            def gravity_effort(self, q):
                return np.full(6, .2 if selected else 0.)
        def wait(abort, deadline, **kwargs):
            clock.now = max(clock.now, deadline)
            if scenario != 'heartbeat' or clock.now < 102.:
                hw.last_heartbeat = clock.now
            if clock.now >= 102.:
                if scenario == 'stop': hw.stop()
                elif scenario == 'stale': hw.controller.age = .5
                elif scenario == 'tracking': hw.motors[0].pos = dock_motor - .2
                elif scenario == 'temperature': hw.controller.temperature = 90
                elif scenario == 'fault': hw.controller.fault = 4
                elif scenario == 'frozen': hw.controller.freeze_feedback = True
            if hw.phase == 'support_hold':
                holds.append({'reason': hw.support_reason, 'at': clock.now,
                    'target': list(hw.hold_target), 'enabled': [m.enabled for m in hw.motors],
                    'disabled': [c for c in hw.controller.calls if c[0] == 'disable']})
                hw.release()
            if clock.now >= 109.: hw.release()
        plan = hw.bind_tool_plan({'id': 'resisted-latch', 'tool': 'wingman', 'pose_tools': True,
            'tool_scene': empty, 'start': start, 'duration': 2., 'interpolation': 'septic',
            'obstacles': [], 'segments': [], 'pieces': [
                {'start': 0., 'end': .5, 'q0': start, 'q1': DOCK},
                {'start': .5, 'end': 1.5, 'q0': DOCK, 'q1': DOCK},
                {'start': 1.5, 'end': 2., 'q0': DOCK, 'q1': end}],
            'tool_changes': [{'start': .5, 'end': 1.5, 'q': DOCK, 'tool_scene': loaded,
                              # 0.2 m of slot travel per rad of J1 (model coordinates).
                              **({'axis': [1., 0., 0.], 'axis_tolerance_m': .001,
                                  'axis_unit': [.2, 0., 0., 0., 0., 0.]} if scenario.startswith('axis') else {})}]})
        with patch('rebot_planner.hardware.CollisionMonitor', Monitor), \
             patch('rebot_planner.hardware.time', clock), \
             patch('rebot_planner.hardware.wait_control_deadline', wait):
            hw.execute(plan, max_run_seconds=3. if scenario == 'deadline' else None)
            hw.worker.join(4)
            self.assertFalse(hw.worker.is_alive())
        return hw, selected, commands, holds

    def test_latch_pressure_waits_for_delayed_encoders_despite_noisy_velocity(self):
        hw, selected, commands, holds = self.run_dock_contact('delayed')
        self.assertFalse(holds)
        self.assertEqual(len(selected), 1)
        self.assertGreater(selected[0], 103.2, 'Require a fresh stable encoder window after contact releases')
        dock_motor = hw.to_motor(DOCK)[0]
        waiting = [c for c in commands if 101.51 < c[0] < selected[0] + 1.]
        self.assertGreater(len(waiting), 100)
        for _, pos, vel, kp, kd in waiting:
            self.assertAlmostEqual(pos, dock_motor)
            self.assertAlmostEqual(vel, 0.)
            self.assertEqual((kp, kd), (hw.config['kp'][0], hw.config['kd'][0]))
        departure = next(c[0] for c in commands if c[1] > dock_motor + 1e-8)
        self.assertGreaterEqual(departure, selected[0] + 1., 'Retain a full load-transfer interval')
        event = hw.trace.metadata['dock_waits'][0]
        self.assertEqual(event['status'], 'settled')
        self.assertGreater(event['wait_seconds'], 1.7)
        self.assertEqual(hw.elapsed, 2.)
        self.assertEqual(hw.status()['tool_context']['tool_scene']['attachment'], 'attached')

    def test_blocked_latch_times_out_without_departure_or_automatic_release(self):
        for scenario in ('blocked', 'frozen'):
            with self.subTest(scenario=scenario):
                hw, selected, commands, holds = self.run_dock_contact(scenario)
                self.assertFalse(selected)
                self.assertEqual(len(holds), 1)
                self.assertIn('did not settle within 5 seconds', holds[0]['reason'])
                self.assertGreaterEqual(holds[0]['at'], 106.5)
                self.assertTrue(all(holds[0]['enabled']))
                self.assertFalse(holds[0]['disabled'])
                np.testing.assert_allclose(holds[0]['target'], DOCK)
                self.assertEqual(hw.trace.metadata['dock_waits'][0]['status'], 'timed_out')
                self.assertEqual(hw.status()['tool_context']['tool_scene']['attachment'], 'docked')
                self.assertLessEqual(max(c[1] for c in commands), hw.to_motor(DOCK)[0] + 1e-10)

    def test_transfer_after_a_force_move_requires_the_tool_at_the_dock_along_the_slot(self):
        hw, selected, commands, holds = self.run_dock_contact('axis_short')
        self.assertFalse(selected, 'A tool 1.6 mm short along the slot is not docked')
        self.assertEqual(len(holds), 1)
        self.assertIn('1.6 mm from the dock along the slot', holds[0]['reason'])
        self.assertTrue(all(holds[0]['enabled']))
        self.assertFalse(holds[0]['disabled'])
        event = hw.trace.metadata['dock_waits'][0]
        self.assertEqual(event['status'], 'timed_out')
        self.assertAlmostEqual(abs(event['axis_error_m']), .0016, places=6)
        self.assertEqual(hw.status()['tool_context']['tool_scene']['attachment'], 'docked')
        hw, selected, commands, holds = self.run_dock_contact('axis_ok')
        self.assertFalse(holds)
        self.assertEqual(len(selected), 1)
        self.assertAlmostEqual(abs(hw.trace.metadata['dock_waits'][0]['axis_error_m']), .0006, places=6)

    def test_dock_wait_keeps_stop_tracking_feedback_temperature_and_collision_checks(self):
        for scenario, reason in [('stop', 'Stopped by operator'), ('tracking', 'Tracking error'),
                ('stale', 'stale'), ('temperature', 'temperature'), ('collision', 'Live pose collision'),
                ('fault', 'motor fault'), ('deadline', 'Run deadline'), ('heartbeat', 'heartbeat')]:
            with self.subTest(scenario=scenario):
                hw, selected, _, holds = self.run_dock_contact(scenario)
                self.assertFalse(selected)
                self.assertEqual(len(holds), 1)
                self.assertIn(reason, holds[0]['reason'])
                self.assertLess(holds[0]['at'], 104.1)
                self.assertFalse(holds[0]['disabled'])
                self.assertEqual(hw.status()['tool_context']['tool_scene']['attachment'], 'docked')

    def test_bare_wrist_matches_docked_scenes_without_rewriting_snapshots(self):
        bare = tool_context('wingman')
        for configuration in ('adapter', 'pipette'):
            saved = tool_context('wingman', {**estimated_scene(configuration), 'attachment': 'docked'})
            original = deepcopy(saved)
            self.assertTrue(same_installed_tool(saved, bare))
            self.assertNotEqual(identity(saved['tool_scene']), identity(None))
            self.assertEqual(saved, original)
        self.assertFalse(same_installed_tool(bare, tool_context('gripper')))

    def test_installed_load_ignores_dock_but_rejects_mass_com_inertia_tip_and_provenance_changes(self):
        saved = tool_context('wingman', estimated_scene('adapter'))
        changed = deepcopy(saved)
        changed['tool_scene']['dock']['name'] = 'New holder location'
        changed['tool_scene']['dock']['q'][0] += .2
        changed['tool_scene']['effort_envelope'] = {'limit_nm': [10]*6, 'source': 'Test planning constraint'}
        self.assertTrue(same_installed_tool(saved, changed))
        self.assertNotEqual(identity(saved['tool_scene']), identity(changed['tool_scene']))
        for field in ('mass_kg', 'com_m', 'inertia_kg_m2', 'source', 'tcp_m', 'configuration', 'attachment'):
            with self.subTest(field=field):
                different = deepcopy(changed)
                s = different['tool_scene']; load = s['loads']['adapter']
                if field == 'mass_kg': load[field] += .01
                elif field == 'com_m': load[field][0] += .001
                elif field == 'inertia_kg_m2': load[field] = (np.array(load[field])*1.1).tolist()
                elif field == 'source': load[field] += ' revised'
                elif field == 'tcp_m': s[field][0] += .001
                elif field == 'configuration': s[field] = 'pipette'; s['loads']['pipette'] = deepcopy(load)
                else: s[field] = 'docked'
                self.assertFalse(same_installed_tool(saved, different))

    def test_connected_bare_pose_query_keeps_holder_collision_checks(self):
        hw = self.make(); hw.connect(); app = Application(hw)
        self.addCleanup(app.held_planner.close)
        selected = {**estimated_scene('adapter'), 'attachment': 'docked'}
        before = deepcopy(selected)
        result = app.post('/api/pose', {'tool': 'wingman', 'tool_scene': selected, 'q': DOCK, 'obstacles': []})
        self.assertIsNone(result['collision'], 'Mating contact at the dock is allowed')
        # Move J3 into the holder: arm contact remains blocking even though the
        # robot-side and tool-side mating meshes may contact the holder.
        blocked = list(DOCK); blocked[2] -= .15
        result = app.post('/api/pose', {'tool': 'wingman', 'tool_scene': selected, 'q': blocked, 'obstacles': []})
        # Which holder-assembly part is reported first depends on the holder registration.
        self.assertRegex(result['collision'], r'link4 / (tool_holder|wingman_tool_side)')
        self.assertEqual(selected, before)
        self.assertIsNone(hw.tool_scene)
        result = app.post('/api/pose', {'tool': 'wingman', 'tool_scene': estimated_scene('adapter'), 'q': DOCK})
        self.assertIn('collision', result)
        self.assertFalse(any(c[0] in ('enable', 'command') for c in hw.controller.calls))

    def test_matching_bare_scene_live_plan_retains_geometry_and_installation_generation(self):
        hw = self.make(); hw.connect(); app = Application(hw)
        self.addCleanup(app.held_planner.close)
        selected = {**estimated_scene('adapter'), 'attachment': 'docked'}
        q = np.array(DOCK); q[0] -= .8
        for motor, value in zip(hw.motors, hw.to_motor(q)): motor.pos = value
        step = {'kind': 'move', 'name': 'Bare Home', 'q': q.tolist(), 'tool_context': tool_context('wingman')}
        before = deepcopy(step)
        plan = app.post('/api/plan', {'tool': 'wingman', 'tool_scene': selected,
            'start_source': 'live', 'start': DOCK, 'speed': .05, 'obstacles': [], 'steps': [step]})
        self.assertFalse(plan['simulation_only'])
        self.assertEqual(plan['tool_scene'], selected)
        self.assertEqual(plan['tool_context'], tool_context('wingman', selected))
        hw._check_plan_tool(plan)
        self.assertEqual(step, before)
        self.assertIsNone(hw.tool_scene)
        hw.disconnect(); hw.set_tool_scene(None)
        with self.assertRaisesRegex(ValueError, 'changed since planning'): hw._check_plan_tool(plan)

    def test_geometry_cache_still_requires_the_complete_scene(self):
        selected = estimated_scene('adapter')
        moved = deepcopy(selected); moved['dock']['q'][0] += .2
        model = SimpleNamespace(tool='wingman', tool_scene=moved)
        with self.assertRaisesRegex(ValueError, 'geometry attachment models differ'):
            plan_sequence({'tool':'wingman', 'tool_scene':selected, 'start':DOCK,
                'steps':[{'kind':'move', 'q':DOCK, 'tool_context':tool_context('wingman', moved)}]}, model)

    def test_controller_home_checks_the_requested_dock_and_passes_it_to_live_monitor(self):
        hw = self.make(); app = Application(hw)
        self.addCleanup(app.held_planner.close)
        selected = {**estimated_scene('adapter'), 'attachment': 'docked'}
        context = tool_context('wingman', selected)
        q = list(DOCK); q[0] -= .8
        state = {'hold_target':q, 'measured':q, 'jog_generation':1, 'hold_generation':2}
        hw.jog_session = True; hw.jog_generation = 1
        request = {'lease':'test-lease', 'tool':'wingman', 'target':q, 'speed':.05, 'ramp':1., 'tool_context':context}
        with patch.object(hw, 'home_state', return_value=state), patch.object(hw, 'held_state', return_value=state):
            plan = app.post('/api/jog/home/plan', request)
            self.assertEqual(plan['tool_scene'], context['tool_scene'])
            self.assertFalse(plan['simulation_only'])
            with patch('rebot_planner.hardware.CollisionMonitor', wraps=ClearMonitor) as monitor:
                hw.last_heartbeat = time.monotonic()
                hw.continue_plan(plan, 'test-lease')
                self.assertEqual(monitor.call_args.kwargs['tool_scene'], context['tool_scene'])
                hw.home_monitor.close(); hw.home_monitor = None
            with self.assertRaisesRegex(ValueError, 'installed tool/load'):
                app.post('/api/jog/home/plan', {**request, 'tool_context':tool_context('wingman', estimated_scene('adapter'))})
            blocked = list(DOCK); blocked[2] -= .15
            with self.assertRaisesRegex(ValueError, 'colli'):
                app.post('/api/jog/home/plan', {**request, 'target':blocked})

    def test_teaching_uses_requested_scene_and_binding_preserves_plan_geometry(self):
        for configuration in (None, 'adapter'):
            hw = self.make()
            if configuration: hw.set_tool_scene(estimated_scene(configuration))
            hw.connect()
            selected = estimated_scene(configuration or 'pipette')
            if configuration is None: selected['attachment'] = 'docked'
            selected['dock']['q'][0] += .2
            context = tool_context('wingman', selected)
            original = deepcopy(context)
            with patch.object(hw, 'execute', side_effect=lambda plan: plan):
                plan = hw.teach([], context)
            self.assertEqual(plan['tool_scene'], context['tool_scene'])
            self.assertEqual(plan['tool_context'], context)
            self.assertEqual(context, original)
            hw._check_plan_tool(plan)
            self.assertTrue(plan['pose_tools'])  # Planning/teaching preparation alone does not change the live load.
            self.assertFalse(any(c[0] in ('enable', 'command') for c in hw.controller.calls))

    def test_estimates_are_physical_and_gravity_matches_energy_gradient(self):
        efforts = []
        for config in ('adapter', 'pipette'):
            load_properties(ESTIMATES[config])
            model = GravityModel(RobotModel(tool='wingman', tool_scene=estimated_scene(config)), PROFILE)
            q = np.array(DOCK); q[0] -= .8
            effort, _ = model.evaluate(q)
            gradient = []
            for j in range(6):
                delta = np.zeros(7); delta[j] = 1e-6
                gradient.append((model.evaluate(q+delta)[1]-model.evaluate(q-delta)[1])/2e-6)
            np.testing.assert_allclose(effort, gradient, atol=1e-7)
            efforts.append(effort)
        self.assertGreater(np.linalg.norm(np.array(efforts[1])-efforts[0]), .3)
        self.assertAlmostEqual(ESTIMATES['adapter']['mass_kg'], .156)
        self.assertGreater(ESTIMATES['pipette']['mass_kg'], .356)

    def test_isolated_monitor_uses_the_selected_load(self):
        q = list(DOCK); q[0] -= .8
        for config in ('adapter', 'pipette'):
            selected = estimated_scene(config)
            expected = GravityModel(RobotModel(tool='wingman', tool_scene=selected), PROFILE).evaluate(q)[0]
            monitor = CollisionMonitor([], lambda: None, tool='wingman', gravity_profile=PROFILE, tool_scene=selected)
            try:
                monitor.initial(q, lambda: None)
                np.testing.assert_allclose(monitor.gravity_effort(q), expected, atol=1e-12)
            finally:
                monitor.close()

    def test_isolated_monitor_discards_previous_load_result_when_switching(self):
        q = list(DOCK); q[0] -= .8
        scenes = [estimated_scene('adapter'), estimated_scene('pipette')]
        expected = GravityModel(RobotModel(tool='wingman', tool_scene=scenes[1]), PROFILE).evaluate(q)[0]
        monitor = CollisionMonitor([], lambda: None, tool='wingman', gravity_profile=PROFILE, tool_scenes=scenes)
        try:
            monitor.initial(q, lambda: None)
            original = monitor.gravity_effort(q).copy()
            monitor.select_scene(1)
            with self.assertRaisesRegex(RuntimeError, 'stale or missing'):
                monitor.gravity_effort(q)
            monitor.initial(q, lambda: None)
            np.testing.assert_allclose(monitor.gravity_effort(q), expected, atol=1e-12)
            self.assertGreater(np.max(abs(expected-original)), .1)
        finally:
            monitor.close()

    def test_installation_and_load_revisions_reject_old_or_missing_context_before_commands(self):
        hw = self.make()
        hw.set_tool_scene(estimated_scene('adapter'))
        plan = hw.bind_tool_plan({'tool': 'wingman', 'tool_scene': deepcopy(hw.tool_scene)})
        hw._check_plan_tool(plan)
        with self.assertRaisesRegex(ValueError, 'installed tool/load'):
            hw._check_plan_tool({'tool': 'wingman'})
        hw.set_tool_scene(estimated_scene('pipette'))
        with self.assertRaisesRegex(ValueError, 'installed tool/load'):
            hw._check_plan_tool(plan)
        hw.set_tool_scene(estimated_scene('adapter'))
        with self.assertRaisesRegex(ValueError, 'changed since planning'):
            hw._check_plan_tool(plan)
        hw.connect()
        before = list(hw.controller.calls)
        with self.assertRaisesRegex(ValueError, 'Disconnect'):
            hw.set_tool_scene(estimated_scene('pipette'))
        with patch.object(hw, 'execute', side_effect=lambda plan: plan):
            taught = hw.teach([], tool_context('wingman', estimated_scene('pipette')))
        self.assertEqual(taught['tool_scene']['configuration'], 'pipette')
        self.assertEqual(before, hw.controller.calls)
        self.assertEqual(len(hw.motors), 6)

    def test_pose_snapshots_are_independent_and_mixed_or_legacy_loads_are_rejected(self):
        selected = estimated_scene('adapter')
        saved = tool_context('wingman', selected)
        step = {'kind': 'move', 'name': 'Bench', 'tool_context': saved}
        self.assertTrue(same_installed_tool(step['tool_context'], saved))
        selected['loads']['pipette']['mass_kg'] += .1  # Unused catalogue entry is not the carried model.
        self.assertEqual(tool_context('wingman', selected), saved)
        selected['loads']['adapter']['mass_kg'] += .1
        self.assertEqual(saved['tool_scene']['loads']['adapter']['mass_kg'], .156)
        self.assertFalse(same_installed_tool(step['tool_context'], tool_context('wingman', selected)))

    def test_install_api_invalidates_server_plans_without_motor_actions(self):
        hw = self.make(); app = Application(hw)
        self.addCleanup(app.held_planner.close)
        app.plans['old'] = {'id': 'old'}
        result = app.post('/api/tool-scene/install', {'tool': 'wingman', 'tool_scene': estimated_scene('pipette'),
            'confirm': 'CONFIRM INSTALLED ASSEMBLY'})
        self.assertFalse(app.plans)
        self.assertIsNone(hw.controller)
        self.assertEqual(result['tool_context']['tool_scene']['configuration'], 'pipette')
        self.assertFalse(result['gravity']['active'])
        with self.assertRaisesRegex(ValueError, 'unknown'):
            hw.set_tool_scene({**estimated_scene('pipette'), 'loads': {}})

    def test_live_plans_use_fresh_start_and_bind_loads_after_isolated_dynamics(self):
        for configuration in ('adapter', 'pipette'):
            hw = self.make(); hw.set_tool_scene(estimated_scene(configuration)); hw.connect()
            q = np.array(DOCK); q[0] -= .8
            for motor, value in zip(hw.motors, hw.to_motor(q)):
                motor.pos = value
            app = Application(hw)
            self.addCleanup(app.held_planner.close)
            selected = deepcopy(hw.tool_scene)
            context = tool_context('wingman', selected)
            selected['dock']['name'] = 'Updated holder'
            selected['dock']['q'][0] += .02
            payload = {'tool': 'wingman', 'tool_scene': selected, 'start_source': 'live',
                'start': DOCK, 'speed': .05, 'obstacles': [],
                'steps': [{'kind': 'move', 'name': 'Taught', 'q': q.tolist(), 'tool_context': context}]}
            result = app.post('/api/plan', payload)
            self.assertFalse(result['simulation_only'])
            self.assertTrue(result['load_analysis']['ready'])
            np.testing.assert_allclose(result['start'], q, atol=1e-12)
            self.assertEqual(result['tool_generation'], hw.tool_generation)
            self.assertEqual(result['tool_scene'], selected)
            self.assertEqual(result['tool_context'], tool_context('wingman', selected))
            self.assertIs(app.plans[result['id']], result)
            hw._check_plan_tool(result)
            wrong = {**payload, 'tool_scene': estimated_scene('pipette' if configuration == 'adapter' else 'adapter')}
            with self.assertRaisesRegex(ValueError, 'Return the carried tool'):
                app.post('/api/plan', wrong)
            missing = {**payload, 'tool_scene': None}
            with self.assertRaisesRegex(ValueError, 'saved docking pose'):
                app.post('/api/plan', missing)
            self.assertFalse(any(c[0] in ('enable', 'command') for c in hw.controller.calls))

    def test_teaching_and_playback_pass_load_to_worker_and_trace_with_only_six_motors(self):
        for configuration in ('adapter', 'pipette'):
            for teaching in (True, False):
                with self.subTest(configuration=configuration, teaching=teaching):
                    hw = self.make(); hw.set_tool_scene(estimated_scene(configuration)); hw.connect()
                    selected = deepcopy(hw.tool_scene)
                    selected['dock']['q'][0] += .02
                    expected = GravityModel(RobotModel(tool='wingman', tool_scene=selected), PROFILE).evaluate(hw.measured)[0]
                    seen = []
                    class Monitor(ClearMonitor):
                        def __init__(self, *args, **kwargs):
                            super().__init__(*args, **kwargs)
                            seen.append(kwargs['tool_scene'])
                        def gravity_effort(self, q):
                            return np.array(expected)
                    clock = SimpleNamespace(now=100.)
                    clock.monotonic = lambda: clock.now
                    def wait(abort, deadline, **kwargs):
                        clock.now = max(clock.now, deadline)
                        hw.last_heartbeat = clock.now
                        if clock.now >= 102.: hw.release()
                    with patch('rebot_planner.hardware.CollisionMonitor', Monitor), \
                         patch('rebot_planner.hardware.time', clock), \
                         patch('rebot_planner.hardware.wait_control_deadline', wait):
                        if teaching:
                            hw.teach([], tool_context('wingman', selected))
                        else:
                            q = list(hw.actual)
                            plan = hw.bind_tool_plan({'id': 'loaded', 'tool': 'wingman', 'tool_scene': selected,
                                'start': q, 'duration': .5, 'interpolation': 'septic', 'obstacles': [], 'segments': [],
                                'pieces': [{'start': 0., 'end': .5, 'q0': q, 'q1': q}]})
                            hw.execute(plan)
                        hw.worker.join(4)
                        self.assertFalse(hw.worker.is_alive())
                    self.assertEqual(seen, [tool_context('wingman', selected)['tool_scene'] if teaching else selected])
                    self.assertEqual(hw.trace.metadata['plan']['tool_context'], tool_context('wingman', selected))
                    commands = [c for c in hw.controller.calls if c[0] == 'command']
                    self.assertTrue(commands, hw.error)
                    self.assertEqual({c[1] for c in commands}, set(range(6)))
                    last = {c[1]: c[-1] for c in commands}
                    np.testing.assert_allclose([last[i] for i in range(6)], (expected + gravity_bias(PROFILE, hw.measured)) * np.array(hw.config['model_sign'][:6]), atol=1e-10)
