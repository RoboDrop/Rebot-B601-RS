import json
import math
import random
from pathlib import Path
import tempfile
import time
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
from rebot_planner.hardware import Hardware
from rebot_planner.jog import plan_jog, sample_jog, sample_piece, extrema, JOG_LIMITS, JOINT_RATE, PREFIX_SECONDS, JogTransitionUnavailable, JogDirectionBlocked, velocity_curve
from rebot_planner.jog_stream import JogStream, INPUT_TIMEOUT
from rebot_planner.planning_worker import PlanningWorker
from rebot_planner.model import HOME, UPPER, ROOT, RobotModel
from rebot_planner.planning import plan_sequence
from rebot_planner.server import Application
from rebot_planner.switch_controller import decode_report, SwitchController, BUTTON_BITS
from tests.test_hardware import ClearModel, ClearMonitor, FakeController
from tests import test_gravity_support as gravity
from tests.test_gravity import profile


class ControllerDecodeTests(unittest.TestCase):
    def test_packed_axes_and_every_button_from_reference_protocol(self):
        report = [9, 0, 0, 0, 0, 0, 0, 8, 128, 0, 8, 128]
        self.assertEqual(decode_report(report), {'axes':dict.fromkeys(('lx','ly','rx','ry'),0.),'buttons':[]})
        for name, (byte, mask) in BUTTON_BITS.items():
            sample = report.copy(); sample[byte] = mask
            self.assertEqual(decode_report(sample)['buttons'], [name])
        sample = report.copy(); sample[6:9] = [255,15,0]
        self.assertGreater(decode_report(sample)['axes']['lx'],.99)
        self.assertEqual(decode_report(sample)['axes']['ly'],1)
        for malformed in ([],[9]*11,[0]*64):
            self.assertIsNone(decode_report(malformed))

    def test_stale_reader_and_other_dialogs_cannot_replay_input(self):
        pad = SwitchController()
        pad.token = 'owner'; pad.process = SimpleNamespace(poll=lambda:None)
        pad.sample = {'axes':{'lx':1},'buttons':['A']}
        pad.sample_at = time.monotonic() - 1
        self.assertEqual(pad.snapshot('owner')['axes'],{})
        self.assertFalse(pad.snapshot('owner')['connected'])
        with self.assertRaises(ValueError): pad.snapshot('other')
        with self.assertRaises(ValueError): pad.close('other')


def payload(start=HOME, **changes):
    return {'state':[list(start),[0.]*7,[0.]*7,[0.]*7], 'tool':'gripper',
            'obstacles':[], 'jog_speed':1., 'direction':{'j1':1}, **changes}


class FastPlanner:
    def __init__(self, tool='gripper'):
        self.model = ClearModel(); self.model.tool = tool
        self.block = None
        self.fail = False
    def plan(self, data, measured, **kwargs):
        if self.block: self.block.wait(2)
        if self.fail: raise ValueError('Test geometry failure')
        if kwargs.get('check_state'): kwargs['check_state']()
        return plan_jog(data, self.model)
    def close(self): pass


class JogPlanningTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls): cls.model = RobotModel()

    def check_curve(self, plan):
        for i, piece in enumerate(plan['pieces']):
            for order, cap in enumerate(JOG_LIMITS, 1):
                self.assertTrue(np.all(np.abs(extrema(piece,order)) <= cap + 1e-8))
            if i:
                previous = plan['pieces'][i-1]
                np.testing.assert_allclose(sample_piece(previous,previous['span']), sample_piece(piece,0), atol=1e-9)
        end = sample_piece(plan['pieces'][-1],plan['pieces'][-1]['span'])
        np.testing.assert_allclose(end[1:],np.zeros((3,7)),atol=1e-9)

    def test_real_geometry_cartesian_joint_and_complete_stop(self):
        for direction in ({'x':1,'y':.5},{'z':-1},{'j6':1},{'j2':-1},{}):
            plan = plan_jog(payload(direction=direction),self.model)
            self.check_curve(plan)
            self.assertTrue(plan['jog'])

    def test_tool_axis_jog_matches_the_equivalent_base_direction(self):
        from scipy.spatial.transform import Rotation
        model = RobotModel(tool='wingman')
        q = [.06, 1.2, 1.6, .08, .22, .05, 0.]
        rotation = Rotation.from_quat(model.tcp_pose(q)['quaternion'])
        local = [.1, -.2, .3]
        def jog(direction):
            return plan_jog(payload(q, tool='wingman', direction=direction), model)
        tool = jog(dict(zip(('tool_x', 'tool_y', 'tool_z'), local)))
        base = jog(dict(zip('xyz', rotation.apply(local).tolist())))
        np.testing.assert_allclose(tool['velocity'], base['velocity'], atol=1e-10)
        self.assertFalse(np.allclose(tool['velocity'], jog(dict(zip('xyz', local)))['velocity']))
        self.check_curve(tool)
        for mixed in [{'tool_z': 1, 'x': 1}, {'tool_x': .1, 'j1': 1}]:
            with self.assertRaises(ValueError):
                jog(mixed)

    def test_joined_curves_reach_full_rate_and_reverse_without_derivative_jumps(self):
        model=ClearModel();state=np.array(payload()['state'])
        velocities=[]
        for i in range(200):
            direction={'j1':1 if i<100 else -1}
            plan=plan_jog(payload(state=state.tolist(),direction=direction),model)
            self.check_curve(plan)
            np.testing.assert_allclose(sample_jog(plan,0),state,atol=1e-9)
            state=np.array(sample_jog(plan,.02));velocities.append(state[1,0])
        self.assertAlmostEqual(velocities[90],JOINT_RATE,places=7)
        self.assertTrue(all(v>.1 for v in velocities[30:100]))
        self.assertAlmostEqual(velocities[-1],-JOINT_RATE,places=7)
        brake=plan_jog(payload(state=state.tolist(),direction={}),model)
        self.check_curve(brake)

    def test_invalid_directions_limits_and_missing_fingers_are_rejected(self):
        for direction in ({'j7':1},{'j1':float('nan')},{'x':2},{'x':True},{'x':1,'j1':1}):
            with self.assertRaises(ValueError): plan_jog(payload(direction=direction),self.model)
        for speed in (0,1.1,True,float('nan')):
            with self.assertRaises(ValueError): plan_jog(payload(jog_speed=speed),self.model)
        start=list(HOME);start[0]=UPPER[0]
        with self.assertRaisesRegex(ValueError,'joint limit'): plan_jog(payload(start=start),self.model)
        with self.assertRaises(ValueError):
            plan_jog(payload(tool='wingman',direction={'gripper':1}),self.model)

    def test_speed_changes_and_long_cruises_at_varied_update_cadences(self):
        rng=random.Random(12);state=np.array(payload()['state']);active=None;elapsed=0.
        for i in range(300):
            if i%10==0: direction={'j1':rng.choice([-1,-.3,.2,1])}
            try:
                plan=plan_jog(payload(state=state.tolist(),direction=direction),ClearModel())
            except JogTransitionUnavailable:
                self.assertIsNotNone(active)
            else:
                self.check_curve(plan)
                np.testing.assert_allclose(sample_jog(plan,0),state,atol=1e-9)
                active,elapsed=plan,0.
            elapsed+=rng.uniform(.015,.035)
            state=np.array(sample_jog(active,elapsed))

    def test_jog_never_queries_collision_geometry(self):
        with patch.object(self.model,'collision',side_effect=AssertionError('No collision query')):
            for direction in ({'j1':1},{'z':-.1}):
                self.check_curve(plan_jog(payload(direction=direction),self.model))

    def test_isolated_jog_model_cannot_bypass_later_sequence_checks(self):
        worker=PlanningWorker();self.addCleanup(worker.close)
        plan=worker.plan(payload(jog_stream=True),HOME,timeout=15)
        self.check_curve(plan)
        folded = [0., 0., 0., 0., -.5, 0., .025]
        with self.assertRaisesRegex(ValueError, 'link2 / link5'):
            worker.plan({'start': folded, 'steps': [{'kind': 'wait'}]}, folded, timeout=15)

    def test_small_inputs_and_one_percent_speed_have_no_minimum_step(self):
        distances=[]
        for deflection,speed in ((1.,.1),(.1,.1),(.1,.01)):
            state=np.array(payload()['state'])
            for _ in range(5):
                plan=plan_jog(payload(state=state.tolist(),direction={'j1':deflection},jog_speed=speed),ClearModel())
                self.check_curve(plan)
                state=np.array(sample_jog(plan,.02))
            brake=plan_jog(payload(state=state.tolist(),direction={},jog_speed=speed),ClearModel())
            self.check_curve(brake)
            distances.append(math.degrees(brake['end'][0]-HOME[0]))
        self.assertGreater(distances[0],0)
        self.assertLess(distances[1],.1,distances)
        self.assertLess(distances[2],.01,distances)
        self.assertTrue(0<distances[1]<distances[0]/2,distances)
        self.assertTrue(0<distances[2]<distances[1]/2,distances)

    def test_retrace_keeps_curved_path_and_scales_derivatives_in_both_directions(self):
        source=velocity_curve(payload()['state'],np.array([.02,.01,0,0,0,0,0]),.7)
        for rate,offset in ((.4,.1),(-.5,.3)):
            span=.06
            q,v,a,j=sample_piece(source,offset)
            state=[q,v*rate,a*rate**2,j*rate**3]
            plan=plan_jog(payload(state=[x.tolist() for x in state],replay=[{
                'piece':source,'offset':offset,'span':span,'rate':rate}],replay_complete=False),ClearModel())
            self.check_curve(plan)
            for t in np.linspace(0,span,13):
                expected=sample_piece(source,offset+rate*t)
                expected=[x*rate**order for order,x in enumerate(expected)]
                np.testing.assert_allclose(sample_jog(plan,t),expected,atol=1e-8)

    def test_xyz_jog_keeps_tool_orientation(self):
        from scipy.spatial.transform import Rotation
        state=np.array(payload()['state'])
        orientation=Rotation.from_quat(self.model.tcp_pose(state[0])['quaternion'])
        for direction in ({'x':.1,'y':.1},{'z':.1}):
            for _ in range(45):
                plan=plan_jog(payload(state=state.tolist(),direction=direction,jog_speed=.3),self.model)
                state=np.array(sample_jog(plan,.02))
                actual=Rotation.from_quat(self.model.tcp_pose(state[0])['quaternion'])
                self.assertLess((actual*orientation.inv()).magnitude(),.001)


class JogStreamTests(unittest.TestCase):
    def test_held_button_renews_input_without_rebuilding_history(self):
        stream, _ = self.make()
        with stream.lock:
            stream.update({'j1': 1}, .3, 1)
            recorded_at = stream.recorded_at
            with patch.object(stream, '_record', side_effect=AssertionError('Redundant history work')):
                stream.update({'j1': 1}, .3, 2)
            self.assertEqual(stream.sequence, 2)
            self.assertEqual(stream.recorded_at, recorded_at)
            self.assertEqual(stream.direction, {'j1': 1})
            stream.input_at = time.monotonic() - INPUT_TIMEOUT - .01
            with self.assertRaisesRegex(ValueError, 'Release both sticks'):
                stream.update({'j1': 1}, .3, 3)
            self.assertTrue(stream.needs_neutral)

    def test_can_sampling_uses_approved_stop_without_waiting_for_planner_lock(self):
        stream, _ = self.make()
        stream.close()
        plan = plan_jog(payload(direction={'j1': 1}), ClearModel())
        stream.timeline = [(10., plan)]
        locked, release, sampled = threading.Event(), threading.Event(), threading.Event()
        result = []
        def block():
            with stream.lock:
                locked.set()
                release.wait(2)
        def sample():
            result.extend([stream.sample(10.04), stream.sample(11. + plan['duration'])])
            sampled.set()
        writer = threading.Thread(target=block)
        reader = threading.Thread(target=sample)
        writer.start()
        try:
            self.assertTrue(locked.wait(1))
            reader.start()
            self.assertTrue(sampled.wait(.2), 'CAN sampling blocked behind the planner lock')
        finally:
            release.set()
            writer.join(2)
            if reader.ident is not None: reader.join(2)
        np.testing.assert_allclose(result[0][0], sample_jog(plan, .04), atol=1e-12)
        self.assertTrue(result[1][1])
        np.testing.assert_allclose(result[1][0][1:], np.zeros((3, 7)))

    def make(self):
        worker=FastPlanner();stream=JogStream(HOME,'gripper',[],planner=worker)
        self.addCleanup(stream.close)
        return stream,worker

    def feed(self,stream,duration,direction,sequence=0):
        deadline=time.monotonic()+duration
        while time.monotonic()<deadline:
            sequence+=1;stream.update(direction,1.,sequence)
            stream.sample(time.monotonic())
            time.sleep(.035)
        return sequence

    def finish(self,stream,sequence):
        deadline=time.monotonic()+6
        while time.monotonic()<deadline:
            sequence+=1;stream.update({},1.,sequence)
            stream.sample(time.monotonic())
            status=stream.status()
            self.assertFalse(status['error'],status)
            self.assertFalse(status['blocked_reason'],status)
            if status['stopped'] and not status['replay'] and stream.recording is None:
                return sequence
            time.sleep(.02)
        self.fail(str(stream.status()))

    def test_rewind_redo_and_new_direction_replace_redo_branch(self):
        stream,_=self.make()
        sequence=self.feed(stream,.35,{'j1':1})
        sequence=self.feed(stream,.35,{'j2':1},sequence)
        sequence=self.finish(stream,sequence)
        end=stream.sample(time.monotonic())[0][0].copy()
        self.assertEqual(stream.status()['undo_count'],1)
        self.assertGreater(len(stream.history[0]['segments']),5)
        sequence+=1;stream.retrace('rewind',1.,sequence)
        sequence=self.finish(stream,sequence)
        np.testing.assert_allclose(stream.sample(time.monotonic())[0][0],HOME,atol=1e-8)
        self.assertEqual(stream.status()['redo_count'],1)
        sequence+=1;stream.retrace('redo',1.,sequence)
        sequence=self.finish(stream,sequence)
        np.testing.assert_allclose(stream.sample(time.monotonic())[0][0],end,atol=1e-8)
        sequence+=1;stream.retrace('rewind',1.,sequence)
        sequence=self.finish(stream,sequence)
        sequence=self.feed(stream,.25,{'j3':.2},sequence)
        self.finish(stream,sequence)
        self.assertEqual(stream.status()['redo_count'],0)
        with self.assertRaisesRegex(ValueError,'No movement'):
            stream.retrace('redo',1.,stream.sequence+1)

    def test_cancel_and_stale_input_stop_retracing_without_restoring_old_history(self):
        for stale in (False,True):
            with self.subTest(stale=stale):
                stream,worker=self.make()
                sequence=self.feed(stream,.6,{'j1':.5})
                sequence=self.finish(stream,sequence)
                sequence+=1;stream.retrace('rewind',1.,sequence)
                sequence=self.feed(stream,.2,{},sequence)
                if stale:
                    time.sleep(INPUT_TIMEOUT+.02)
                    stream.sample(time.monotonic())
                    self.assertTrue(stream.status()['neutral_required'])
                else:
                    stream.update({},1.,sequence+1,cancel=True)
                self.assertFalse(stream.status()['replay'])
                self.assertEqual(stream.status()['undo_count'],0)
                self.assertEqual(stream.status()['redo_count'],0)
                state,stopped=stream.sample(time.monotonic()+5)
                self.assertTrue(stopped)
                np.testing.assert_allclose(state[1:],0,atol=1e-8)
                # Late/reordered history requests never restart motion.
                if not stale:
                    stream.retrace('rewind',1.,sequence)
                    self.assertFalse(stream.status()['replay'])

    def test_stale_input_brakes_and_cannot_be_renewed_by_reordered_requests(self):
        stream,_=self.make();sequence=self.feed(stream,1.4,{'j1':1})
        self.assertGreater(stream.sample(time.monotonic())[0][1][0],.4)
        time.sleep(INPUT_TIMEOUT+.03)
        stream.sample(time.monotonic())
        self.assertTrue(stream.status()['neutral_required'])
        stream.update({'j1':1},1.,sequence-1)
        with self.assertRaisesRegex(ValueError,'Controller input stopped arriving.*Release both sticks'):
            stream.update({'j1':1},1.,sequence+1)
        state,stopped=stream.sample(time.monotonic()+5)
        self.assertTrue(stopped);np.testing.assert_allclose(state[1:],0,atol=1e-9)
        stream.update({},1.,sequence+2)
        self.assertFalse(stream.status()['neutral_required'])

    def test_fine_tap_starts_promptly_and_stops_without_a_large_step(self):
        stream,_=self.make();began=time.monotonic();first_motion=None;sequence=0
        while time.monotonic()-began<.12:
            sequence+=1;stream.update({'j1':.1},.1,sequence)
            q=stream.sample(time.monotonic())[0][0]
            if first_motion is None and q[0]>HOME[0]+1e-8:
                first_motion=time.monotonic()-began
            time.sleep(.01)
        self.assertIsNotNone(first_motion)
        self.assertLess(first_motion,.1)
        stream.update({},.1,sequence+1)
        time.sleep(.06)
        state,stopped=stream.sample(time.monotonic()+3)
        self.assertTrue(stopped)
        distance=math.degrees(state[0][0]-HOME[0])
        self.assertTrue(0<distance<.15,distance)
        self.assertFalse(stream.status()['collision_checking'])

    def test_cancel_keeps_active_checked_braking_and_rejects_late_planner_result(self):
        stream,worker=self.make();sequence=self.feed(stream,.9,{'j1':1})
        worker.block=threading.Event();self.addCleanup(worker.block.set)
        time.sleep(.15)
        before=stream.sample(time.monotonic())[0]
        stream.update({},1.,sequence+1)
        stream.update({'j1':1},1.,sequence)  # old request arriving after cancel
        self.assertEqual(stream.direction,{})
        self.assertTrue(all(at<=time.monotonic() for at,_ in stream.timeline))
        worker.block.set();time.sleep(.05)
        after=stream.sample(time.monotonic())[0]
        self.assertLess(np.max(np.abs(after[0]-before[0])),.1)
        state,stopped=stream.sample(time.monotonic()+5)
        self.assertTrue(stopped);np.testing.assert_allclose(state[1:],0,atol=1e-9)

    def test_geometry_failure_uses_previously_checked_stop(self):
        stream,worker=self.make();sequence=self.feed(stream,.7,{'j1':1})
        worker.fail=True
        deadline=time.monotonic()+1
        while not stream.status()['error'] and time.monotonic()<deadline:
            sequence+=1;stream.update({'j1':1},1.,sequence);time.sleep(.02)
        self.assertIn('geometry failure',stream.status()['error'])
        self.assertTrue(stream.status()['neutral_required'])
        state,stopped=stream.sample(time.monotonic()+5)
        self.assertTrue(stopped);np.testing.assert_allclose(state[1:],0,atol=1e-9)

    def test_unavailable_blend_keeps_advancing_checked_curve_then_retries(self):
        stream,worker=self.make();sequence=self.feed(stream,.8,{'j1':1})
        original=worker.plan;attempts=[]
        def deferred(*args,**kwargs):
            attempts.append(1)
            if len(attempts)<3: raise JogTransitionUnavailable('Finish approved braking first')
            return original(*args,**kwargs)
        worker.plan=deferred
        accepted=stream.accepted
        self.feed(stream,.8,{'j1':-1},sequence)
        self.assertGreaterEqual(stream.deferred,2)
        self.assertGreater(stream.accepted,accepted)
        self.assertFalse(stream.status()['error'])

    def test_slow_first_check_starts_from_unchanged_hold_without_neutral_prompt(self):
        stream,worker=self.make();original=worker.plan
        def slow(*args,**kwargs):
            time.sleep(.8)
            return original(*args,**kwargs)
        worker.plan=slow
        self.feed(stream,2.,{'j1':1})
        self.assertGreater(stream.accepted,0)
        self.assertGreater(stream.sample(time.monotonic())[0][0][0],HOME[0]+.0001)
        self.assertFalse(stream.status()['neutral_required'])
        self.assertFalse(stream.status()['error'])
        # Late results may be shifted only from an unchanged stationary pose.
        curves=list(stream.approved)
        for (before,p),(after,q) in zip(curves,curves[1:]):
            np.testing.assert_allclose(sample_jog(p,after-before),sample_jog(q,0),atol=1e-9)

    def test_blocked_direction_stays_explained_and_other_directions_work_without_resume(self):
        stream,worker=self.make();original=worker.plan
        def blocked(data,*args,**kwargs):
            if data['direction'].get('j1')==1:
                raise JogDirectionBlocked('J1 would cross its upper joint limit')
            return original(data,*args,**kwargs)
        worker.plan=blocked
        sequence=self.feed(stream,.3,{'j1':1})
        self.assertIn('J1',stream.status()['blocked_reason'])
        self.assertFalse(stream.status()['neutral_required'])
        self.assertFalse(stream.status()['error'])
        self.assertEqual(stream.accepted,0)
        self.feed(stream,.7,{'j2':1},sequence)
        self.assertFalse(stream.status()['blocked_reason'])
        self.assertGreater(stream.accepted,0)
        self.assertIn('J1',stream.status()['last_issue'])


class JogExecutionTests(unittest.TestCase):
    def test_loaded_jog_binds_selected_load_to_gravity_stream_and_trace(self):
        from tests.test_tool_teaching import estimated_scene
        from rebot_planner.tool_loads import tool_context
        selected = tool_context('wingman', estimated_scene('pipette'))['tool_scene']
        with patch.object(gravity, 'GravityMonitor', wraps=gravity.GravityMonitor) as monitors:
            hw, app = self.make(wingman=True)
            plan = app.post('/api/jog/prepare', {'tool': 'wingman', 'obstacles': [],
                'tool_context': tool_context('wingman', selected)})
            self.assertIsNone(hw.tool_scene)
            app.post('/api/execute', {'plan_id': plan['id'], 'confirm': 'EXECUTE ON REBOT'})
            self.settled(hw)
            self.assertEqual(monitors.call_args.kwargs['tool_scene'], selected)
            self.assertEqual(hw.tool_scene, selected)
            self.assertEqual(hw.jog_stream.tool_scene, selected)
            self.assertEqual(hw.trace.metadata['plan']['tool_scene'], selected)
            self.assertEqual(hw.status()['gravity']['load'], selected['loads']['pipette'])
            stream_scene = hw.jog_stream._payload([hw.actual, *[[0.]*7]*3], {'x': .1}, .3)['tool_scene']
            self.assertEqual(stream_scene, selected)
            selected['tcp_m'][2] += .1
            self.assertNotEqual(hw.jog_stream.tool_scene, selected, 'Editor changes cannot change an active jog model')
            self.assertEqual({c[1] for c in hw.controller.calls if c[0] == 'command'}, set(range(6)))
            hw.release(); hw.worker.join(3)

    def test_late_cancel_is_noop_only_when_no_execution_session_exists(self):
        hw = Hardware()
        self.assertEqual(hw.cancel_jog('retired', 1)['phase'], 'disconnected')
        hw.lease, hw.jog_session = 'replacement', True
        with self.assertRaisesRegex(ValueError, 'different execution session'):
            hw.cancel_jog('retired', 2)
        self.assertEqual(hw.lease, 'replacement')

    def make(self, wingman=False):
        folder = Path(self.enterContext(tempfile.TemporaryDirectory()))
        config = json.loads((ROOT/'config/hardware.example.json').read_text())
        config.update(calibration_verified=True,profile_verified=True,tool='wingman' if wingman else 'gripper')
        path = folder/'hardware.json';path.write_text(json.dumps(config))
        gp = folder/'gravity.json';gp.write_text(json.dumps(profile(config)))
        hw = Hardware(path,True,gravity.Controller if wingman else FakeController,gravity_profile_path=gp if wingman else None)
        self.addCleanup(hw.shutdown)
        monitor_type=gravity.GravityMonitor if wingman else ClearMonitor
        def monitor(*args,**kwargs):
            self.assertIs(kwargs.get('check_collisions'),False)
            return monitor_type(*args,**kwargs)
        self.enterContext(patch('rebot_planner.hardware.CollisionMonitor',monitor))
        hw.connect()
        if not wingman:
            for motor in hw.motors:
                original = motor.get_state_snapshot; counter = [0]
                def snapshot(original=original,counter=counter):
                    state = original();counter[0]+=1;state.feedback_sequence=counter[0];return state
                motor.get_state_snapshot = snapshot
        app = Application(hw)
        # Fake geometry only in the parent; real isolated-worker coverage is in
        # test_planning_worker and the real CAD tests above.
        model = ClearModel();model.tool=hw.tool
        def plan(payload, measured, **kwargs):
            if kwargs.get('check_state'): kwargs['check_state']()
            return plan_jog(payload,model) if 'direction' in payload else plan_sequence(payload,model)
        app.held_planner = SimpleNamespace(plan=plan,close=lambda:None)
        self.enterContext(patch('rebot_planner.hardware.JogStream',lambda start,tool,obstacles,check,**options: JogStream(start,tool,obstacles,check,planner=FastPlanner(tool),**options)))
        return hw,app

    def settled(self,hw):
        deadline=time.monotonic()+5
        while time.monotonic()<deadline:
            state=hw.heartbeat(hw.lease)
            if state['hold_settled'] and not state['continuation_pending']: return state
            if state['error']: self.fail(state['error'])
            time.sleep(.01)
        self.fail(f'Hold timeout: {hw.phase}')

    def start(self,hw,app):
        with patch.object(app.held_planner,'plan',side_effect=AssertionError('Jog prepare must not check collision')):
            p=app.post('/api/jog/prepare',{'tool':hw.tool,'obstacles':[]})
        self.assertFalse(p['collision_checking'])
        state=app.post('/api/execute',{'plan_id':p['id'],'confirm':'EXECUTE ON REBOT'})
        self.settled(hw)
        return state['lease']

    def home_plan(self, hw, app, lease):
        target = list(hw.hold_target); target[0] += .05
        return app.post('/api/jog/home/plan', {'lease': lease, 'tool': hw.tool,
            'target': target, 'speed': .5, 'ramp': 1.})

    def test_home_return_uses_checked_plan_same_worker_and_holds_with_torque(self):
        for wingman in (False, True):
            with self.subTest(wingman=wingman):
                hw, app = self.make(wingman); lease = self.start(hw, app)
                worker = hw.worker; count = len(hw.controller.calls)
                plan = self.home_plan(hw, app, lease)
                self.assertTrue(plan['return_home'])
                self.assertNotIn('jog', plan)
                with patch('rebot_planner.hardware.CollisionMonitor', ClearMonitor) as monitor:
                    app.post('/api/continue', {'plan_id': plan['id'], 'lease': lease, 'confirm': 'EXECUTE ON REBOT'})
                deadline = time.monotonic() + 8; sequence = 0
                while time.monotonic() < deadline:
                    sequence += 1
                    hw.jog_input(lease, {}, .3, sequence); state = hw.heartbeat(lease)
                    if state['plan_id'] == plan['id'] and state['hold_settled']: break
                    self.assertFalse(state['error']); time.sleep(.025)
                else: self.fail('Home did not finish')
                self.assertTrue(hw.returning_home)
                self.assertIs(hw.worker, worker); self.assertEqual(hw.lease, lease)
                np.testing.assert_allclose(hw.actual, plan['frames'][-1]['q'])
                self.assertTrue(all(m.enabled for m in hw.motors))
                self.assertFalse(any(c[0] in ('enable','disable','mode','watchdog') for c in hw.controller.calls[count:]))
                self.assertTrue(hw.trace.metadata['collision_checking'])
                with self.assertRaises(ValueError): hw.jog_history(lease, 'rewind', .3, sequence+1)
                hw.release(); worker.join(3)
                self.assertFalse(any(m.enabled for m in hw.motors))
                self.assertIsNone(hw.home_monitor)

    def test_home_rejects_stale_cancelled_wrong_tool_or_unconfirmed_plans(self):
        hw, app = self.make(); lease = self.start(hw, app)
        with self.assertRaises(ValueError): self.home_plan(hw, app, 'wrong')
        plan = self.home_plan(hw, app, lease)
        with self.assertRaises(ValueError):
            app.post('/api/continue', {'plan_id':plan['id'], 'lease':lease})
        with self.assertRaises(ValueError): hw.execute(plan)
        hw.cancel_jog(lease, 1)
        with patch('rebot_planner.hardware.CollisionMonitor', ClearMonitor):
            with self.assertRaisesRegex(ValueError, 'changed'):
                hw.continue_plan(plan, lease)
        self.assertIsNone(hw.home_monitor)
        self.assertIsNone(hw.pending_plan)
        with self.assertRaisesRegex(ValueError, 'tool'):
            app.post('/api/jog/home/plan', {'lease':lease, 'tool':'wingman',
                'target':list(HOME), 'speed':.3, 'ramp':1})

    def test_home_collision_rejection_stays_in_hold_and_live_collision_disables_all(self):
        hw, app = self.make(); lease = self.start(hw, app)
        plan = self.home_plan(hw, app, lease)
        class BlockedMonitor(ClearMonitor):
            def initial(self, q, check_abort): raise ValueError('Live pose collision')
        with patch('rebot_planner.hardware.CollisionMonitor', BlockedMonitor):
            with self.assertRaisesRegex(ValueError, 'collision'): hw.continue_plan(plan, lease)
        self.assertIsNone(hw.pending_plan); self.assertIsNone(hw.home_monitor)
        self.assertTrue(all(m.enabled for m in hw.motors))
        class FaultMonitor(ClearMonitor):
            def check(self, q): raise RuntimeError('Live collision')
        with patch('rebot_planner.hardware.CollisionMonitor', FaultMonitor):
            hw.continue_plan(plan, lease)
        hw.worker.join(3)
        self.assertEqual(hw.phase, 'fault')
        self.assertIn('collision', hw.error)
        self.assertFalse(any(m.enabled for m in hw.motors))

    def test_home_input_loss_and_pause_use_existing_stop_policy(self):
        for wingman, cancel in ((False,False),(True,False),(True,True)):
            with self.subTest(wingman=wingman,cancel=cancel):
                hw,app=self.make(wingman);lease=self.start(hw,app)
                plan=self.home_plan(hw,app,lease)
                with patch('rebot_planner.hardware.CollisionMonitor',ClearMonitor):
                    hw.continue_plan(plan,lease)
                if cancel: hw.cancel_jog(lease,1)
                deadline=time.monotonic()+3
                while time.monotonic()<deadline:
                    state=hw.heartbeat(lease)
                    if state['phase'] in ('ready','fault','support_hold'): break
                    time.sleep(.02)
                self.assertEqual(hw.phase,'support_hold' if wingman else 'fault')
                self.assertEqual(all(m.enabled for m in hw.motors),wingman)
                hw.release();hw.worker.join(3)
                self.assertFalse(any(m.enabled for m in hw.motors))

    def test_continuous_commands_keep_one_can_owner_and_six_or_seven_motors(self):
        for wingman in (False,True):
            with self.subTest(wingman=wingman):
                hw,app=self.make(wingman);lease=self.start(hw,app)
                worker=hw.worker;count=len(hw.controller.calls)
                deadline=time.monotonic()+2.0;sequence=0
                while time.monotonic()<deadline:
                    sequence+=1
                    app.post('/api/jog/input',{'lease':lease,'sequence':sequence,'direction':{'j1':1},'jog_speed':1.})
                    hw.heartbeat(lease);time.sleep(.04)
                self.assertIs(hw.worker,worker);self.assertEqual(hw.lease,lease)
                self.assertTrue(hw.status()['jog']);self.assertEqual(hw.status()['jog_protocol'],7)
                self.assertEqual(len(hw.motors),6 if wingman else 7)
                self.assertEqual(hw.support_enabled,wingman)
                calls=hw.controller.calls[count:]
                self.assertFalse(any(c[0] in ('enable','disable','mode','watchdog') for c in calls))
                first=[c for c in calls if c[0]=='command' and c[1]==0]
                self.assertGreater(len(first),65)
                self.assertTrue(all(c[3]>.6 for c in first[-20:]))
                app.post('/api/jog/cancel',{'lease':lease,'sequence':sequence+1})
                self.settled(hw)
                self.assertIsNotNone(hw.hold_target)
                hw.release();worker.join(3)
                self.assertFalse(any(m.enabled for m in hw.motors))
                self.assertFalse(hw.trace.metadata['collision_checking'])

    def test_history_api_retraces_with_the_same_motor_session_and_validates_lease(self):
        hw,app=self.make(wingman=True);lease=self.start(hw,app)
        worker=hw.worker;initial=np.array(hw.hold_target);sequence=0
        def feed(direction):
            nonlocal sequence
            sequence+=1
            app.post('/api/jog/input',{'lease':lease,'sequence':sequence,'direction':direction,'jog_speed':.3})
            hw.heartbeat(lease)
            time.sleep(.025)
        def retrace(action):
            nonlocal sequence
            sequence+=1
            return app.post('/api/jog/history',{'lease':lease,'sequence':sequence,'action':action,'jog_speed':.3})
        for _ in range(20): feed({'j1':.5})
        with self.assertRaisesRegex(ValueError,'settled hold'):
            retrace('rewind')
        feed({});self.settled(hw)
        end=np.array(hw.hold_target)
        self.assertGreater(np.linalg.norm(end-initial),.001)
        with self.assertRaisesRegex(ValueError,'different execution session'):
            app.post('/api/jog/history',{'lease':'other','sequence':sequence+1,'action':'rewind','jog_speed':.3})
        for action,expected,cursor in (('rewind',initial,0),('redo',end,1)):
            retrace(action)
            deadline=time.monotonic()+5
            while time.monotonic()<deadline:
                feed({})
                state=hw.status()
                self.assertFalse(state['error'],state['error'])
                if state['hold_settled'] and not state['jog_stream']['replay']:
                    break
            else: self.fail('Physical history did not finish')
            self.assertEqual(state['jog_stream']['undo_count'],cursor)
            np.testing.assert_allclose(hw.hold_target,expected,atol=1e-8)
            self.assertIs(hw.worker,worker)
            self.assertEqual(hw.lease,lease)
        hw.release();worker.join(3)
        self.assertFalse(any(m.enabled for m in hw.motors))

    def test_cancel_and_stop_do_not_require_planner_lock(self):
        hw,app=self.make();lease=self.start(hw,app)
        with app.planning_lock:
            app.post('/api/jog/cancel',{'lease':lease,'sequence':1})
            hw.stop()
        with self.assertRaises(ValueError):
            app.post('/api/jog/input',{'lease':'other','sequence':2,'direction':{'j1':1},'jog_speed':1.})
        hw.worker.join(3)
        self.assertFalse(any(m.enabled for m in hw.motors))
        p=app.post('/api/jog/prepare',{'tool':hw.tool,'obstacles':[]})
        hw.stop()
        with self.assertRaisesRegex(ValueError,'expired'):
            app.post('/api/execute',{'plan_id':p['id'],'confirm':'EXECUTE ON REBOT'})

    def test_editor_preview_api_is_removed_and_cannot_enable_motors(self):
        hw=Hardware();app=Application(hw)
        self.addCleanup(app.held_planner.close)
        for action in ('start','input','read','close'):
            with self.assertRaisesRegex(ValueError,'Unknown API endpoint'):
                app.post('/api/jog/preview/'+action,{})
        self.assertIsNone(hw.controller)
