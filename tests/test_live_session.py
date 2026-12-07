"""Live sessions on the real control worker: fake torque-reporting motors, real jog stream.

The guard, back-off, guide mode, halt and recorded passes run through Hardware._run
exactly as on the arm; only CAN, the gravity worker and the planning child are fakes
(the planner is the in-process plan_jog with a real RobotModel for FK).
"""
from itertools import count
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from rebot_planner.hardware import (Hardware, LIVE_PASS_POOL, LIVE_SUPPORT_REQUIRED, _LiveControl,
                                   moving_friction, ripple_feedforward, torque_ripple_spec)
from rebot_planner.force_guard import GRACE_FACTOR, GRACE_S
from rebot_planner.model import PROFILE, validate_limits
from rebot_planner.jog_stream import JogStream, LIVE_DEFAULT_FORCE_N
from rebot_planner.model import HOME, ROOT, RobotModel
from rebot_planner.server import Application
from tests import test_gravity_support as gravity
from tests.test_gravity import profile
from tests.test_hardware import FakeController, ClearMonitor
from tests.test_live_stream import LivePlanner

FORCE_MAP = np.zeros((3, 6))
FORCE_MAP[0, 0] = FORCE_MAP[1, 1] = FORCE_MAP[2, 2] = 10.  # 1 N·m on J1-J3 reads as 10 N.


def synthetic_gravity(q):
    """Pose-dependent test gravity: J2 changes steeply (30 N·m/rad near Home, bounded inside the
    support envelope) and J3 linearly with J1, so the 2 N·m/s feedforward slew lags them during
    the test gotos (slewed and unslewed gravity differ). Depends on J1 only (J1 gravity is 0, so
    J1 is never deflected): measured and commanded poses give the same gravity."""
    shift = float(q[0]) - HOME[0]
    return np.array([0., -4. - 1.5 * np.sin(20. * shift), 3. + 5. * shift, .5, .1, 0.])


class PhysicalMotor(gravity.SequencedMotor):
    """Reports the physical joint load instead of the sent feedforward: unslewed gravity at
    the current pose + moving friction at the commanded velocity + external torque (the
    servo still settles external/kp off the command). Motor = model frame here (example
    config: signs +1, offsets 0). Free air then reads exactly the guard's model baseline only
    if hardware.py feeds the guard unslewed gravity and the commanded-velocity friction."""
    def get_state_snapshot(self):
        snapshot = super().get_state_snapshot()
        if (snapshot is not None and getattr(snapshot.state, 'torq', None) is not None
                and self.enabled and self.command is not None):
            q = np.r_[[motor.pos for motor in self.owner.motors], 0.]
            velocity = np.zeros(7)
            velocity[self.index] = self.command[1]
            snapshot.state.torq = float(synthetic_gravity(q)[self.index] + moving_friction(velocity)[self.index]
                                        + self.owner.external_nm.get(self.index, 0.))
        return snapshot


class TorqueController(gravity.Controller):
    def __init__(self, channel):
        super().__init__(channel)
        self.report_torque = True
        self.external_nm = {}

    def add_robstride_motor(self, motor_id, host, model):
        self.assert_motor_id(motor_id)
        motor = PhysicalMotor(motor_id - 1, self)
        self.motors.append(motor)
        return motor


class LiveMonitor(gravity.GravityMonitor):
    def __init__(self, *args, **kwargs):
        assert kwargs.get('check_collisions') is False, 'Live sessions never check collisions'
        super().__init__(*args, **kwargs)

    def gravity_effort(self, q):
        return synthetic_gravity(q)

    def gravity_and_force_map(self, q):
        return self.gravity_effort(q), FORCE_MAP


class Model:
    model = None

    @classmethod
    def get(cls):
        if cls.model is None:
            cls.model = RobotModel(tool='wingman')
        return cls.model


class LiveSessionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        Model.get()

    def make(self, wingman=True, teaching_seconds=120, stiff_gains=None):
        folder = Path(self.enterContext(tempfile.TemporaryDirectory()))
        config = json.loads((ROOT / 'config/hardware.example.json').read_text())
        config.update(calibration_verified=True, profile_verified=True, tool='wingman' if wingman else 'gripper')
        if stiff_gains:
            config['stiff_gains'] = stiff_gains
        path = folder / 'hardware.json'
        path.write_text(json.dumps(config))
        data = profile(config)
        data['teaching_seconds'] = teaching_seconds
        gp = folder / 'gravity.json'
        gp.write_text(json.dumps(data))
        hw = Hardware(path, True, TorqueController if wingman else FakeController,
                      gravity_profile_path=gp if wingman else None)
        self.addCleanup(hw.shutdown)
        self.enterContext(patch('rebot_planner.hardware.CollisionMonitor', LiveMonitor if wingman else ClearMonitor))
        model = Model.get()
        self.enterContext(patch('rebot_planner.hardware.JogStream', lambda start, tool, obstacles, check, **options:
                                JogStream(start, tool, obstacles, check, planner=LivePlanner(model, tool), **options)))
        hw.connect()
        if not wingman:
            hw.controller.sequenced = True
        app = Application(hw)
        self.addCleanup(app.held_planner.close)
        self.sequence = count(1)
        return hw, app

    def start(self, hw, app, live=True):
        body = {'tool': hw.tool, 'obstacles': []}
        if live:
            body['live'] = True
        plan = app.post('/api/jog/prepare', body)
        self.assertEqual(plan.get('live'), True if live else None)
        lease = app.post('/api/execute', {'plan_id': plan['id'], 'confirm': 'EXECUTE ON REBOT'})['lease']
        self.pump(hw, lease, lambda s: s['hold_settled'], keepalive=False)
        self.start_q = np.array(hw.hold_target)
        return lease

    def pump(self, hw, lease, until, timeout=10., on_tick=None, keepalive=True, speed=.5):
        """Browser stand-in: 100 ms-class keepalives ({} jog input) and heartbeats."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if keepalive:
                hw.jog_input(lease, {}, speed, next(self.sequence))
            state = hw.heartbeat(lease)
            json.dumps(state, allow_nan=False)  # Every status the server sends must encode.
            if on_tick:
                on_tick(state)
            if until(state):
                return state
            if state['phase'] in ('support_hold', 'fault', 'ready'):
                self.fail(f"Session ended: {state['phase']} {state['error']} {state['support_reason']}")
            time.sleep(.02)
        state = hw.status()
        self.fail(f"Timed out: phase {state['phase']} live {state['live']} error {state['error']}")

    def goto(self, name, delta, speed=.5, **extra):
        q = (self.start_q + np.r_[delta, [0.] * (7 - len(delta))]).tolist()
        return {'kind': 'goto', 'id': name, 'q': q, 'mode': 'joint', 'speed': speed, 'force_n': 15., **extra}

    def live_run(self, app, lease, items, speed=.5, **extra):
        return app.post('/api/live/run', {'lease': lease, 'sequence': next(self.sequence), 'items': items,
                                          'jog_speed': speed, **extra})

    @staticmethod
    def idle(state, index=None):
        live = state['live']
        return (live['mode'] in ('hold', 'halted') and live['queue']['item_id'] is None
                and (index is None or live['queue']['index'] == index) and state['hold_settled']
                and state['jog_stream']['stopped'] and not state['jog_stream']['replay'])

    @staticmethod
    def free_air_residual(rows):
        """Largest |reported torque - guard baseline| (N·m) over trace rows with an armed guard."""
        return max(np.max(np.abs(np.subtract(r['torque_nm'][:6], r['guard_baseline_nm'][:6]))) for r in rows)

    @staticmethod
    def no_cycling(hw, since):
        return not any(c[0] in ('enable', 'disable', 'mode', 'watchdog') for c in hw.controller.calls[since:])

    def release(self, hw):
        worker = hw.worker
        json.dumps(hw.release(), allow_nan=False)
        worker.join(3)
        self.assertFalse(any(m.enabled for m in hw.motors))
        json.dumps(hw.motion_trace(), allow_nan=False)  # GET /api/trace after a live session

    # ------------------------------------------------------------------

    def test_prepare_options_are_strict(self):
        hw, app = self.make()
        for body in ({'tool': 'wingman', 'obstacles': [], 'live': False},
                     {'tool': 'wingman', 'obstacles': [], 'live': 1},
                     {'tool': 'wingman', 'obstacles': [], 'live': True, 'extra': 1}):
            with self.assertRaises(ValueError):
                app.post('/api/jog/prepare', body)
        for path, body in (('/api/live/run', {'lease': 'x', 'sequence': 1, 'items': []}),
                           ('/api/live/halt', {'lease': 'x'}),
                           ('/api/live/guide', {'lease': 'x', 'sequence': 1, 'on': True, 'extra': 0}),
                           ('/api/live/recording', {'lease': 'x'})):
            with self.assertRaisesRegex(ValueError, 'Specify'):
                app.post(path, body)

    def test_session_start_joint_goto_and_status(self):
        hw, app = self.make()
        lease = self.start(hw, app)
        state = hw.status()
        self.assertTrue(state['jog'])
        self.assertEqual((state['jog_protocol'], state['live_protocol']), (7, 1))
        self.assertEqual(state['live']['mode'], 'hold')
        self.assertIsNone(state['live']['trip'])
        self.assertTrue(state['live_capture_ready'])
        self.assertFalse(hw.trace.metadata['collision_checking'])
        calls = len(hw.controller.calls)
        guards = []
        self.live_run(app, lease, [self.goto('a', [.15, -.05])])
        state = self.pump(hw, lease, lambda s: self.idle(s, 1),
                          on_tick=lambda s: guards.append(dict(s['live']['guard'])))
        np.testing.assert_allclose(state['hold_target'], self.goto('a', [.15, -.05])['q'], atol=1e-9)
        self.assertTrue(state['live_capture_ready'])
        self.assertTrue(self.no_cycling(hw, calls))
        active = [g for g in guards if g['threshold_n'] is not None]
        self.assertTrue(active)
        self.assertTrue(all(g['baseline'] == 'model' for g in active))
        # TCP force of the free-air residual (the ratio also carries the rated share, about
        # 0.5 here from the steep test gravity on J2).
        self.assertLess(max(g['force_n'] for g in active), .5)
        self.assertTrue(np.isfinite([r.get('guard_force_n') for r in hw.trace.snapshot()['samples']
                                     if r.get('guard_force_n') is not None]).all())
        # Free air: the physical load (PhysicalMotor) matches the guard's model baseline on every
        # armed tick, although the sent feedforward's slew visibly lags the steep test gravity.
        rows = [r for r in hw.trace.snapshot()['samples'] if r.get('guard_baseline_nm') is not None]
        self.assertTrue(rows)
        self.assertLess(self.free_air_residual(rows), .05)
        lag = max(np.max(np.abs(np.subtract(r['gravity_nm'][:6], synthetic_gravity(r['actual_position']))))
                  for r in rows)
        self.assertGreater(lag, .1)
        self.assertIsNone(hw.status()['live']['trip'])
        with self.assertRaisesRegex(ValueError, 'not available in a live session'):
            app.post('/api/jog/home/plan', {'lease': lease, 'tool': hw.tool, 'target': list(self.start_q),
                                            'speed': .5, 'ramp': 1.})
        self.release(hw)

    def test_external_torque_trips_unloads_backs_off_and_latches(self):
        hw, app = self.make()
        lease = self.start(hw, app)
        self.live_run(app, lease, [self.goto('a', [.3]), self.goto('b', [0.])], backoff_mm=5)
        self.pump(hw, lease, lambda s: s['live']['mode'] == 'moving' and s['phase'] == 'running'
                  and hw.actual[0] > self.start_q[0] + .1)
        controller = hw.controller
        mark = len(controller.calls)
        controller.external_nm = {1: 8.}  # A push on J2: 80 N through the test force map.
        state = self.pump(hw, lease, lambda s: s['live']['trip'] is not None, timeout=3)
        controller.external_nm = {}       # The contact is released by the unload.
        trip = state['live']['trip']
        self.assertEqual(trip['item_id'], 'a')
        self.assertIn('TCP force', trip['reason'])
        self.assertEqual(trip['baseline'], 'model')
        self.assertEqual(trip['backoff_mm'], 5.)
        self.assertGreater(trip['force_n'], 15.)
        # Ticks from the first deflected J2 command to the tick that holds the measured pose.
        j1 = [c for c in controller.calls[mark:] if c[0] == 'command' and c[1] == 0]
        j2 = [c for c in controller.calls[mark:] if c[0] == 'command' and c[1] == 1]
        stop = next(i for i, c in enumerate(j1) if c[3] == 0.)
        self.assertLessEqual(stop, 4)
        # The trip tick commands the measured (deflected) J2, not the moving command.
        self.assertAlmostEqual(j2[stop][2], j2[stop - 1][2] - 8. / hw.config['kp'][1], places=9)
        np.testing.assert_allclose(trip['at_q'][1], j2[stop][2], atol=1e-12)
        self.assertEqual(j2[stop][3], 0.)
        backoff = []
        state = self.pump(hw, lease, lambda s: s['live']['trip']['backoff_done'] and self.idle(s), timeout=15,
                          on_tick=lambda s: backoff.append(s['live']['mode']))
        self.assertIn('backoff', backoff)
        trip = state['live']['trip']
        self.assertEqual(trip['backoff_result'], 'done')
        self.assertAlmostEqual(trip['backoff_moved_mm'], 5., delta=1.)
        self.assertEqual(state['live']['mode'], 'hold')
        self.assertEqual(state['phase'], 'holding')
        self.assertEqual(state['live']['queue']['item_id'], None)  # Never resumes 'a' or runs 'b'.
        held = np.array(state['hold_target'])
        self.assertLess(held[0], trip['at_q'][0] - 1e-3)           # Backed along the J1 path.
        self.assertGreater(held[0], self.start_q[0])
        # Back-off = the measured hold shifted by the path's own joint step (only J1 moved),
        # 5 mm of tool travel (TCP + 50 mm x rotation); the J2 servo deflection is kept.
        np.testing.assert_allclose(held[1:6], trip['at_q'][1:6], atol=1e-9)
        pose = lambda q: Model.get().tcp_pose(q)
        a, b = pose(trip['at_q']), pose(list(held))
        travel = (np.linalg.norm(np.subtract(a['xyz'], b['xyz']))
                  + .05 * (Rotation.from_quat(a['quaternion']).inv() * Rotation.from_quat(b['quaternion'])).magnitude())
        self.assertAlmostEqual(travel, .005, delta=.001)
        # Keepalives never clear the latch; the next explicit run does.
        time.sleep(.2)
        state = self.pump(hw, lease, lambda s: True)
        self.assertIsNotNone(state['live']['trip'])
        np.testing.assert_allclose(hw.hold_target, held, atol=0)
        self.live_run(app, lease, [self.goto('c', [.05])])
        self.assertIsNone(hw.status()['live']['trip'])
        self.pump(hw, lease, lambda s: self.idle(s, 1))
        self.assertTrue(all(m.enabled for m in hw.motors))
        self.release(hw)

    def test_trip_during_backoff_stops_without_further_motion(self):
        hw, app = self.make()
        lease = self.start(hw, app)
        self.live_run(app, lease, [self.goto('a', [.3])])
        self.pump(hw, lease, lambda s: hw.actual[0] > self.start_q[0] + .1 and s['live']['mode'] == 'moving')
        hw.controller.external_nm = {1: 8.}  # Stays applied: the back-off trips as well.
        self.pump(hw, lease, lambda s: s['live']['trip'] is not None, timeout=3)
        state = self.pump(hw, lease, lambda s: s['live']['trip']['backoff_done'], timeout=10)
        hw.controller.external_nm = {}
        trip = state['live']['trip']
        self.assertIn('skipped: tripped during back-off', trip['backoff_result'])
        state = self.pump(hw, lease, lambda s: self.idle(s))
        held = list(state['hold_target'])
        time.sleep(.3)
        state = self.pump(hw, lease, lambda s: True)
        self.assertEqual(state['hold_target'], held)
        self.assertEqual(state['live']['mode'], 'hold')
        self.assertEqual(state['phase'], 'holding')
        self.release(hw)

    def test_missing_torque_feedback_while_moving_trips(self):
        hw, app = self.make()
        lease = self.start(hw, app)
        hw.controller.missing_torque = {4}
        state = self.pump(hw, lease, lambda s: s['live_capture_ready'])
        self.assertIsNone(state['live']['trip'])  # At rest the guard is not armed.
        self.live_run(app, lease, [self.goto('a', [.3])])
        state = self.pump(hw, lease, lambda s: s['live']['trip'] is not None, timeout=3)
        hw.controller.missing_torque = ()
        self.assertEqual(state['live']['trip']['reason'], 'torque feedback missing')
        self.assertEqual(state['live']['trip']['item_id'], 'a')
        self.pump(hw, lease, lambda s: s['live']['trip']['backoff_done'] and self.idle(s), timeout=10)
        self.assertTrue(all(m.enabled for m in hw.motors))
        self.release(hw)

    def test_rated_torque_at_hold_holds_the_commanded_pose_once_latched(self):
        hw, app = self.make()
        lease = self.start(hw, app)
        calls = len(hw.controller.calls)
        kp = hw.config['kp'][2]
        hw.controller.external_nm = {2: 9.}  # J3 reports 9 + 3 (gravity) = 12 N·m > 11 rated.
        state = self.pump(hw, lease, lambda s: s['live']['trip'] is not None, timeout=3)
        trip = state['live']['trip']
        self.assertIn('rated', trip['reason'])
        self.assertTrue(trip['backoff_done'])
        self.assertIn('skipped', trip['backoff_result'])
        self.assertIsNone(trip['item_id'])
        # The sustained load stays: no re-trip every 3 ticks and no step-wise yield toward
        # measured (each re-hold at measured would give way by 9/kp); the commanded hold stays.
        notes = []
        deadline = time.monotonic() + 1.
        self.pump(hw, lease, lambda s: time.monotonic() > deadline,
                  on_tick=lambda s: notes.append(s['live']['guard']['note']))
        state = hw.status()
        trips = hw.trace.metadata['live_trips']
        self.assertEqual(len([t for t in trips if 'suppressed' not in t]), 1)
        self.assertLessEqual(len(trips), 2)  # Latched: at most one suppressed repeat, not one per 3 ticks.
        np.testing.assert_allclose(state['hold_target'], self.start_q, atol=1e-12)
        self.assertLess(abs(state['measured'][2] - self.start_q[2]), 9. / kp + 1e-6)
        self.assertIn('rated torque exceeded at rest', notes[-1])
        self.assertEqual(state['phase'], 'holding')
        hw.controller.external_nm = {}
        state = self.pump(hw, lease, lambda s: self.idle(s) and s['live']['guard']['note'] is None)
        self.assertEqual(state['live']['mode'], 'hold')
        self.assertTrue(self.no_cycling(hw, calls))
        self.assertTrue(all(m.enabled for m in hw.motors))
        self.release(hw)

    def test_rated_torque_at_rest_never_replaces_a_pending_backoff(self):
        hw, app = self.make()
        lease = self.start(hw, app)
        planned = LivePlanner.plan

        def slow_backoff(planner, data, measured, **kwargs):
            if data.get('live', {}).get('kind') == 'backoff':
                time.sleep(.4)  # The at-rest window between the trip and its back-off.
            return planned(planner, data, measured, **kwargs)
        self.enterContext(patch.object(LivePlanner, 'plan', slow_backoff))
        self.live_run(app, lease, [self.goto('a', [.3])])
        self.pump(hw, lease, lambda s: hw.actual[0] > self.start_q[0] + .1 and s['live']['mode'] == 'moving')
        hw.controller.external_nm = {2: 9.}  # Trips the moving guard, then exceeds rated at rest.
        state = self.pump(hw, lease, lambda s: s['live']['trip'] is not None, timeout=3)
        reason = state['live']['trip']['reason']
        self.assertNotIn('at rest', reason)
        self.pump(hw, lease, lambda s: any(t.get('suppressed') for t in hw.trace.metadata.get('live_trips', [])),
                  timeout=2)
        hw.controller.external_nm = {}
        state = self.pump(hw, lease, lambda s: s['live']['trip']['backoff_done'] and self.idle(s), timeout=10)
        trip = state['live']['trip']
        self.assertEqual(trip['reason'], reason)
        self.assertEqual(trip['backoff_result'], 'done')
        self.assertTrue(all(m.enabled for m in hw.motors))
        self.release(hw)

    def test_trip_reading_past_a_recorded_stop_holds_the_stop(self):
        """J3 on the folded-Home bumper reads inside the noise band past its stop:
        the unload hold commands the stop (the raw reading cannot be commanded)."""
        hw, app = self.make()
        lower, _ = validate_limits(hw.config.get('joint_limits', PROFILE))
        hw.motors[2].pos = lower[2] + .0003
        lease = self.start(hw, app)
        self.live_run(app, lease, [self.goto('a', [.3])])
        self.pump(hw, lease, lambda s: hw.actual[0] > self.start_q[0] + .1 and s['live']['mode'] == 'moving')
        motor, send = hw.motors[2], hw.motors[2].send_mit

        def past_stop(*args):
            send(*args)
            motor.pos = lower[2] - .001  # 1 mrad past the stop, inside the 2 mrad band.
        motor.send_mit = past_stop
        hw.controller.external_nm = {1: 8.}
        state = self.pump(hw, lease, lambda s: s['live']['trip'] is not None, timeout=3)
        hw.controller.external_nm = {}
        trip = state['live']['trip']
        self.assertIn('TCP force', trip['reason'])
        self.assertEqual(trip['at_q'][2], lower[2])
        self.assertAlmostEqual(trip['measured_q'][2], lower[2] - .001, places=9)
        state = self.pump(hw, lease, lambda s: s['live']['trip']['backoff_done'] and self.idle(s), timeout=10)
        self.assertEqual(state['live']['trip']['backoff_result'], 'done')
        self.assertEqual(state['hold_target'][2], lower[2])
        self.assertEqual(state['phase'], 'holding')
        self.assertIsNone(hw.last_fault)
        motor.send_mit = send
        self.release(hw)

    def test_guide_on_off_without_torque_cycling_clears_history(self):
        hw, app = self.make()
        lease = self.start(hw, app)
        self.live_run(app, lease, [self.goto('a', [.1])])
        self.pump(hw, lease, lambda s: self.idle(s, 1))
        self.assertEqual(hw.status()['jog_stream']['undo_count'], 1)
        calls = len(hw.controller.calls)
        app.post('/api/live/guide', {'lease': lease, 'sequence': next(self.sequence), 'on': True})
        with self.assertRaisesRegex(ValueError, 'guide'):
            hw.jog_input(lease, {'j1': 1}, .5, next(self.sequence))
        with self.assertRaisesRegex(ValueError, 'guide'):
            self.live_run(app, lease, [self.goto('b', [0.])])
        ready = []
        self.pump(hw, lease, lambda s: s['phase'] == 'teaching' and s['live']['mode'] == 'guide'
                  and s['live_capture_ready'], on_tick=lambda s: ready.append(s['live']['guide_remaining_s']))
        self.assertTrue(all(r is None or 0 < r <= 120 for r in ready))
        teaching = [c for c in hw.controller.calls[calls:] if c[0] == 'command' and c[1] == 0]
        self.assertAlmostEqual(teaching[-1][4], 15.)  # Teaching gains, same powered session.
        for motor in hw.motors[:3]:
            motor.pos += .03                          # Moved by hand.
        self.pump(hw, lease, lambda s: abs(s['actual'][0] - (self.start_q[0] + .13)) < 1e-6)
        moved = np.array(hw.actual)
        app.post('/api/live/guide', {'lease': lease, 'sequence': next(self.sequence), 'on': False})
        state = self.pump(hw, lease, lambda s: s['live']['mode'] == 'hold' and self.idle(s))
        self.assertEqual(state['phase'], 'holding')
        np.testing.assert_allclose(state['hold_target'], moved, atol=1e-9)
        self.assertEqual(state['jog_stream']['undo_count'], 0)  # Hand motion is not retraceable.
        last = [c for c in hw.controller.calls if c[0] == 'command' and c[1] == 0][-1]
        self.assertEqual(last[4], hw.config['kp'][0])           # Commissioned stiffness again.
        self.assertEqual(last[3], 0.)
        self.assertTrue(self.no_cycling(hw, calls))
        self.assertTrue(all(m.enabled for m in hw.motors))
        # The session keeps working: a goto from the guided pose.
        self.start_q = moved
        self.live_run(app, lease, [self.goto('b', [-.05])])
        self.pump(hw, lease, lambda s: self.idle(s, 1))
        np.testing.assert_allclose(hw.hold_target, self.goto('b', [-.05])['q'], atol=1e-9)
        self.release(hw)

    def test_guide_runaway_past_the_travel_limit_ends_in_a_stiff_hold(self):
        hw, app = self.make()
        lease = self.start(hw, app)
        app.post('/api/live/guide', {'lease': lease, 'sequence': next(self.sequence), 'on': True})
        self.pump(hw, lease, lambda s: s['phase'] == 'teaching' and s['live']['mode'] == 'guide')
        start = np.array(hw.actual)
        def creep(state):
            if state['live']['mode'] == 'guide':
                hw.motors[1].pos += .02        # Untouched J2 drift, ~1 rad/s at the 50 ms pump.
        state = self.pump(hw, lease, lambda s: s['live']['mode'] == 'hold' and self.idle(s), on_tick=creep)
        self.assertEqual(state['phase'], 'holding')
        self.assertIn('Guide stopped: J2 moved', hw.live_guide_error)
        moved = abs(np.array(hw.actual)[1] - start[1])
        self.assertGreater(moved, np.radians(45)); self.assertLess(moved, np.radians(45) + .1)
        last = [c for c in hw.controller.calls if c[0] == 'command' and c[1] == 1][-1]
        self.assertEqual(last[4], hw.config['kp'][1])  # Commissioned stiffness.
        self.assertTrue(all(m.enabled for m in hw.motors))
        self.release(hw)

    def test_guide_time_limit_returns_to_stiff_hold(self):
        hw, app = self.make(teaching_seconds=1)
        lease = self.start(hw, app)
        calls = len(hw.controller.calls)
        app.post('/api/live/guide', {'lease': lease, 'sequence': next(self.sequence), 'on': True})
        self.pump(hw, lease, lambda s: s['phase'] == 'teaching')
        state = self.pump(hw, lease, lambda s: s['phase'] == 'holding' and s['live']['mode'] == 'hold'
                          and self.idle(s), timeout=4)
        self.assertIn('Guide time ended', state['live']['error'])
        self.assertFalse(hw.timing_hold_latched)
        self.assertEqual(state['support_reason'], '')
        last = [c for c in hw.controller.calls if c[0] == 'command' and c[1] == 1][-1]
        self.assertEqual(last[4], hw.config['kp'][1])
        self.assertTrue(self.no_cycling(hw, calls))
        self.release(hw)

    def test_halt_does_not_need_the_planner_lock(self):
        hw, app = self.make()
        lease = self.start(hw, app)
        self.live_run(app, lease, [self.goto('a', [.3]), self.goto('b', [0.])])
        self.pump(hw, lease, lambda s: hw.actual[0] > self.start_q[0] + .05 and s['live']['mode'] == 'moving')
        with app.planning_lock:
            state = app.post('/api/live/halt', {'lease': lease, 'sequence': next(self.sequence)})
            self.assertEqual(state['live']['mode'], 'halted')
            self.assertIsNone(state['live']['queue']['item_id'])
        state = self.pump(hw, lease, lambda s: self.idle(s))
        held = list(state['hold_target'])
        self.assertLess(held[0], self.start_q[0] + .3 - .01)
        time.sleep(.3)
        self.assertEqual(self.pump(hw, lease, lambda s: True)['hold_target'], held)
        self.assertIsNone(state['live']['trip'])
        self.assertTrue(all(m.enabled for m in hw.motors))
        self.release(hw)

    def test_recorded_pass_is_served_and_used_only_when_it_matches(self):
        hw, app = self.make()
        lease = self.start(hw, app)
        item = self.goto('a', [.15], speed=.5)
        self.live_run(app, lease, [item])
        # completed_ids: the stream's clean completions (at once); recorded_ids: what
        # /api/live/recording serves once the pass is binned on a request thread.
        state = self.pump(hw, lease, lambda s: self.idle(s, 1) and 'a' in s['live']['completed_ids']
                          and 'a' in s['live']['recorded_ids'])
        self.assertEqual(state['live']['recording_issues'], {})
        # Per-completion serials (repeats kept) and the undo count, read under one stream lock.
        self.assertEqual([(c['item_id'], c['kind']) for c in state['live']['completions']], [('a', 'goto')])
        self.assertIsInstance(state['live']['completions'][0]['serial'], int)
        self.assertEqual(state['live']['undo_count'], 1)
        identity = state['live']['baseline_identity']
        self.assertEqual(identity['hardware_sha'], hw._live_hardware_sha)
        self.assertEqual(identity['gravity_sha'], hw.gravity_status['profile_sha256'])
        baseline = app.post('/api/live/recording', {'lease': lease, 'id': 'a'})
        self.assertEqual(baseline['key']['hardware_sha'], hw._live_hardware_sha)
        # Gains, encoder zero (ripple phase) and the friction feedforward shape measured
        # torque against the model baseline: each changes the hardware identity.
        config = hw.config
        for change in ({'kp': [config['kp'][0] + 1, *config['kp'][1:]]},
                       {'model_offset': [config['model_offset'][0] + .01, *config['model_offset'][1:]]}):
            with patch.object(hw, 'config', {**config, **change}):
                self.assertNotEqual(hw._live_hardware_identity(), hw._live_hardware_sha)
        with patch('rebot_planner.hardware.MOVING_FRICTION_NEGATIVE_NM',
                   np.array([.5, .07, .55, 0., 0., 0., 0.])):
            self.assertNotEqual(hw._live_hardware_identity(), hw._live_hardware_sha)
        self.assertEqual(hw._live_hardware_identity(), hw._live_hardware_sha)
        self.assertEqual((baseline['version'], baseline['bins']), (1, 64))
        self.assertEqual(baseline['key']['direction'], 'forward')
        np.testing.assert_allclose(baseline['key']['q0'], self.start_q, atol=1e-12)
        # Free air with the physical fake: the recorded residual is only the trace's float noise.
        self.assertLess(np.max(np.abs(baseline['residual_nm'])), .05)
        with self.assertRaisesRegex(ValueError, 'No recorded pass'):
            app.post('/api/live/recording', {'lease': lease, 'id': 'zzz'})
        with self.assertRaisesRegex(ValueError, 'different execution session'):
            app.post('/api/live/recording', {'lease': 'other', 'id': 'a'})
        mismatched = json.loads(json.dumps(baseline))
        mismatched['key']['q1'][0] += 1e-3
        over = json.loads(json.dumps(baseline))
        over['residual_nm'][10][0] = 2.
        other_hardware = json.loads(json.dumps(baseline))
        other_hardware['key']['hardware_sha'] = '0' * 64
        unkeyed = json.loads(json.dumps(baseline))
        del unkeyed['key']['hardware_sha']  # Recorded before the hardware identity existed.
        for supplied, expected, note in ((baseline, 'recorded', 'recorded baseline'),
                                         (mismatched, 'model', 'end pose differs'),
                                         (over, 'model', 'exceeds the model floor'),
                                         (other_hardware, 'model', 'hardware_sha differs'),
                                         (unkeyed, 'model', 'hardware_sha differs')):
            with self.subTest(expected=expected, note=note):
                self.live_run(app, lease, [{'kind': 'rewind'}, {**item, 'baseline': supplied}])
                guards = []
                self.pump(hw, lease, lambda s: self.idle(s, 2), timeout=15,
                          on_tick=lambda s: guards.append(dict(s['live']['guard'])))
                forward = [g for g in guards if g['baseline_note'] is not None]
                self.assertTrue(forward)
                self.assertTrue(all(g['baseline'] == expected for g in forward))
                self.assertIn(note, forward[-1]['baseline_note'])
                self.assertIsNone(hw.status()['live']['trip'])
        self.release(hw)

    def test_heartbeat_loss_and_stop_keep_the_powered_support_hold(self):
        for action in ('heartbeat', 'stop'):
            with self.subTest(action=action):
                hw, app = self.make()
                lease = self.start(hw, app)
                self.live_run(app, lease, [self.goto('a', [.3])])
                self.pump(hw, lease, lambda s: s['live']['mode'] == 'moving' and hw.actual[0] > self.start_q[0] + .05)
                if action == 'stop':
                    app.post('/api/stop', {})
                deadline = time.monotonic() + 4
                while time.monotonic() < deadline and hw.phase != 'support_hold':
                    if action == 'stop':
                        hw.heartbeat(lease)
                    time.sleep(.02)
                self.assertEqual(hw.phase, 'support_hold')
                self.assertTrue(all(m.enabled for m in hw.motors))
                self.assertIn('heartbeat' if action == 'heartbeat' else 'Stopped by operator', hw.support_reason)
                with self.assertRaises(ValueError):
                    self.live_run(app, lease, [self.goto('b', [0.])])
                self.release(hw)

    def test_control_overrun_still_latches_a_fixed_powered_hold(self):
        hw, app = self.make()
        lease = self.start(hw, app)
        self.live_run(app, lease, [self.goto('a', [.3])])
        self.pump(hw, lease, lambda s: s['live']['mode'] == 'moving')
        motor, original, stalled = hw.motors[3], hw.motors[3].send_mit, threading.Event()

        def slow(*args):
            if not stalled.is_set():
                stalled.set()
                time.sleep(.2)
            return original(*args)
        motor.send_mit = slow
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline and not hw.timing_hold_latched:
            hw.heartbeat(lease)
            time.sleep(.02)
        self.assertTrue(hw.timing_hold_latched)
        self.assertEqual(hw.phase, 'support_hold')
        self.assertTrue(all(m.enabled for m in hw.motors))
        with self.assertRaises(ValueError):
            app.post('/api/live/halt', {'lease': lease, 'sequence': next(self.sequence)})
        self.release(hw)

    def test_plain_jog_session_is_unchanged(self):
        for wingman in (False, True):
            with self.subTest(wingman=wingman):
                hw, app = self.make(wingman)
                lease = self.start(hw, app, live=False)
                state = hw.status()
                self.assertIsNone(state['live'])
                self.assertFalse(state['live_capture_ready'])
                self.assertIsNone(hw._live)
                for path, body in (('/api/live/run', {'lease': lease, 'sequence': 99, 'items': [], 'jog_speed': .5}),
                                   ('/api/live/halt', {'lease': lease, 'sequence': 99}),
                                   ('/api/live/guide', {'lease': lease, 'sequence': 99, 'on': True}),
                                   ('/api/live/recording', {'lease': lease, 'id': 'a'})):
                    with self.assertRaisesRegex(ValueError, 'live session'):
                        app.post(path, body)
                start = hw.actual[0]
                for _ in range(25):
                    hw.jog_input(lease, {'j1': 1}, .5, next(self.sequence))
                    hw.heartbeat(lease)
                    time.sleep(.03)
                self.pump(hw, lease, lambda s: s['hold_settled'])
                self.assertGreater(hw.actual[0], start + .01)
                self.assertNotIn('guard_force_n', hw.trace.snapshot()['samples'][-1])
                self.release(hw)

    def test_stop_during_backoff_reports_it_interrupted_not_done(self):
        hw, app = self.make()
        lease = self.start(hw, app)
        self.live_run(app, lease, [self.goto('a', [.3])], backoff_mm=20)
        self.pump(hw, lease, lambda s: s['live']['mode'] == 'moving' and hw.actual[0] > self.start_q[0] + .1)
        hw.controller.external_nm = {1: 8.}
        self.pump(hw, lease, lambda s: s['live']['trip'] is not None, timeout=3)
        hw.controller.external_nm = {}
        stream = hw.jog_stream
        self.pump(hw, lease, lambda s: (c := stream.live_context(time.monotonic())) is not None
                  and c['kind'] == 'backoff', timeout=5)
        app.post('/api/stop', {})
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline and hw.phase != 'support_hold':
            hw.heartbeat(lease)
            time.sleep(.02)
        self.assertEqual(hw.phase, 'support_hold')
        stream.thread.join(3)
        self.assertFalse(stream.thread.is_alive())  # The hold never resumes: the stream is closed.
        time.sleep(1.5)  # Past where the 20 mm back-off would have ended on its own timeline.
        trip = hw.heartbeat(lease)['live']['trip']
        self.assertTrue(trip['backoff_done'])
        self.assertTrue(trip['backoff_result'].startswith('interrupted: '), trip['backoff_result'])
        self.assertIn('Stopped by operator', trip['backoff_result'])
        self.assertNotIn('backoff_moved_mm', trip)
        self.assertTrue(all(m.enabled for m in hw.motors))
        self.release(hw)

    def test_nudges_are_not_recorded_as_passes(self):
        hw, app = self.make()
        lease = self.start(hw, app)
        self.live_run(app, lease, [self.goto('a', [.1])])
        self.pump(hw, lease, lambda s: self.idle(s, 1) and 'a' in s['live']['recorded_ids'])
        missed = 'missed its splice deadline'
        for i in range(3):
            nudge = {'kind': 'nudge', 'id': f'nudge-{i}', 'delta_m': [.001, 0., 0.], 'speed': .3, 'force_n': 15.}
            # This test is about recording, not timing. Under a loaded parallel test run the
            # in-process planner can miss a 35 ms splice; the stream then stops safely (no
            # late motion) and reports it. Retry such a nudge; any other outcome fails.
            for attempt in range(4):
                self.live_run(app, lease, [nudge])
                state = self.pump(hw, lease, lambda s: self.idle(s) and (
                    f'nudge-{i}' in s['live']['completed_ids'] or missed in (s['live']['error'] or '')))
                if f'nudge-{i}' in state['live']['completed_ids']:
                    break
                self.assertIn(missed, state['live']['error'])
            else:
                self.fail(f'nudge-{i} never completed: {state["live"]}')
        state = self.pump(hw, lease, lambda s: True)
        self.assertEqual(state['live']['recorded_ids'], ['a'])
        self.assertEqual(state['live']['recording_issues'], {})
        self.assertEqual(len(hw._live.free) + len(hw._live_recorders), LIVE_PASS_POOL)
        self.assertEqual(hw._live_events, {})
        self.release(hw)

    def test_direction_jog_in_a_live_session_is_guarded(self):
        hw, app = self.make()
        lease = self.start(hw, app)
        guards, refused = [], []

        def hold_j1(state):
            try:
                hw.jog_input(lease, {'j1': 1}, .5, next(self.sequence))
            except ValueError as exc:
                refused.append(str(exc))
            guards.append(dict(state['live']['guard']))
        self.pump(hw, lease, lambda s: hw.actual[0] > self.start_q[0] + .05 and s['phase'] == 'running',
                  on_tick=hold_j1, keepalive=False)
        armed = [g for g in guards if g['threshold_n'] is not None]
        self.assertTrue(armed)
        self.assertTrue(all(g['baseline'] == 'model' for g in armed))
        self.assertTrue(all(g['threshold_n'] in (LIVE_DEFAULT_FORCE_N, LIVE_DEFAULT_FORCE_N * GRACE_FACTOR)
                            for g in armed), armed)
        controller = hw.controller
        mark = len(controller.calls)
        controller.external_nm = {1: 8.}
        state = self.pump(hw, lease, lambda s: s['live']['trip'] is not None, timeout=3, on_tick=hold_j1,
                          keepalive=False)
        controller.external_nm = {}
        trip = state['live']['trip']
        self.assertIsNone(trip['item_id'])
        self.assertIn('TCP force', trip['reason'])
        j1 = [c for c in controller.calls[mark:] if c[0] == 'command' and c[1] == 0]
        j2 = [c for c in controller.calls[mark:] if c[0] == 'command' and c[1] == 1]
        stop = next(i for i, c in enumerate(j1) if c[3] == 0.)
        np.testing.assert_allclose(trip['at_q'][1], j2[stop][2], atol=1e-12)
        state = self.pump(hw, lease, lambda s: s['live']['trip']['backoff_done'] and s['jog_stream']['stopped']
                          and s['hold_settled'], timeout=10, on_tick=hold_j1, keepalive=False)
        trip = state['live']['trip']
        self.assertEqual(trip['backoff_result'], 'done')
        self.assertLess(state['hold_target'][0], trip['at_q'][0] - 1e-3)  # Backed off along -J1.
        self.assertTrue(state['jog_stream']['neutral_required'])
        self.assertTrue(refused and all('tripped while jogging' in text for text in refused), set(refused))
        self.assertTrue(all(m.enabled for m in hw.motors))
        self.release(hw)

    def test_controller_rewind_in_a_live_session_retraces_the_last_jog(self):
        hw, app = self.make()
        lease = self.start(hw, app)

        def hold_j1(state):
            hw.jog_input(lease, {'j1': 1}, .5, next(self.sequence))
        self.pump(hw, lease, lambda s: hw.actual[0] > self.start_q[0] + .05, on_tick=hold_j1, keepalive=False)
        state = self.pump(hw, lease, lambda s: s['jog_stream']['stopped'] and s['hold_settled'], timeout=10)
        self.assertGreater(state['hold_target'][0], self.start_q[0] + .05)
        self.assertGreaterEqual(state['jog_stream']['undo_count'], 1)
        app.post('/api/jog/history', {'lease': lease, 'action': 'rewind', 'jog_speed': .5,
                                      'sequence': next(self.sequence)})
        state = self.pump(hw, lease, lambda s: s['jog_stream']['replay'] is None and s['jog_stream']['stopped']
                          and s['hold_settled'], timeout=10)
        self.assertAlmostEqual(state['hold_target'][0], self.start_q[0], delta=1e-3)
        self.assertIsNone(state['live']['trip'])
        self.assertTrue(all(m.enabled for m in hw.motors))
        self.release(hw)

    def test_a_move_step_runs_from_wherever_the_arm_is_and_records_its_pass(self):
        hw, app = self.make()
        lease = self.start(hw, app)
        move = {'kind': 'move', 'id': 'm', 'delta_m': [0., 0., .02], 'speed': .5, 'force_n': 15.}

        def tcp(q):
            return np.asarray(Model.get().tcp_pose(q)['xyz'])
        ends = []
        for name, delta in (('a', [.1]), ('b', [-.1, .05])):
            self.live_run(app, lease, [self.goto(name, delta)])
            start = self.pump(hw, lease, lambda s: self.idle(s, 1))['hold_target']
            self.live_run(app, lease, [move])
            state = self.pump(hw, lease, lambda s: self.idle(s, 1), timeout=15)
            self.assertIsNone(state['live']['trip'])
            self.assertEqual(state['live']['completions'][-1]['item_id'], 'm')
            self.assertEqual(state['live']['completions'][-1]['kind'], 'move')
            np.testing.assert_allclose(tcp(state['hold_target']) - tcp(start), move['delta_m'], atol=1e-4)
            ends.append(tcp(state['hold_target']))
        self.assertGreater(np.linalg.norm(ends[0] - ends[1]), .01)  # Not a stored pose.
        state = self.pump(hw, lease, lambda s: 'm' in s['live']['recorded_ids'])
        baseline = app.post('/api/live/recording', {'lease': lease, 'id': 'm'})
        self.assertEqual(baseline['key']['mode'], 'line')
        self.release(hw)

    def test_a_stiff_step_raises_the_gains_only_while_it_runs(self):
        stiff = {'kp': [100, 300, 300, 100, 100, 100], 'kd': [6, 20, 20, 5, 5, 5], 'source': 'test'}
        hw, app = self.make()
        lease = self.start(hw, app)
        with self.assertRaisesRegex(ValueError, 'stiff_gains'):
            self.live_run(app, lease, [self.goto('a', [.15], stiff=True)])
        self.release(hw)
        hw, app = self.make(stiff_gains=stiff)
        lease = self.start(hw, app)
        self.live_run(app, lease, [self.goto('a', [.15], stiff=True)])
        self.pump(hw, lease, lambda s: self.idle(s, 1))
        self.pump(hw, lease, lambda s: False if hw.trace.snapshot()['samples'][-1]['stiff_weight'] else True)
        self.live_run(app, lease, [self.goto('b', [.05])])
        state = self.pump(hw, lease, lambda s: self.idle(s, 1))
        self.assertIsNone(state['live']['trip'])
        rows = hw.trace.snapshot()['samples']
        full = [r for r in rows if r['stiff_weight'] == 1.]
        self.assertTrue(full)
        for r in full:
            np.testing.assert_allclose([c[2] for c in r['motor_commands'][:6]], stiff['kp'])
            np.testing.assert_allclose([c[3] for c in r['motor_commands'][:6]], stiff['kd'])
        weights = [r['stiff_weight'] for r in rows]
        self.assertEqual(weights[-1], 0.)  # step b and the hold after it run at commissioned gains
        self.assertTrue(any(0. < w < 1. for w in weights))  # blended in and out, never switched
        self.assertEqual([c[2] for c in rows[-1]['motor_commands'][:6]], hw.config['kp'][:6])
        self.release(hw)

    def test_status_and_trace_stay_json_after_a_long_straight_line_goto(self):
        # 2026-12-04: after a straight-line goto the stream's stopped flag was a numpy
        # bool, so status, heartbeat, jog input and release replies (and the trace's
        # jog_status) failed to encode while the arm was powered. pump() and release()
        # encode every status and the final trace.
        hw, app = self.make()
        lease = self.start(hw, app)
        self.live_run(app, lease, [self.goto('a', [.15, -.05])])
        self.pump(hw, lease, lambda s: self.idle(s, 1))
        self.live_run(app, lease, [{**self.goto('L', [-.1, .05, .05]), 'mode': 'line'}])
        state = self.pump(hw, lease, lambda s: self.idle(s, 1) or bool(s['live']['error']), timeout=20)
        self.assertEqual(state['live']['error'], '')
        self.assertIs(state['jog_stream']['stopped'], True)
        self.release(hw)

    def guide_on(self, hw, app, lease):
        app.post('/api/live/guide', {'lease': lease, 'sequence': next(self.sequence), 'on': True})
        self.pump(hw, lease, lambda s: s['phase'] == 'teaching' and s['live']['mode'] == 'guide')
        return len(hw.controller.calls)

    def test_rated_torque_while_guiding_ends_in_a_stiff_measured_hold(self):
        hw, app = self.make()
        lease = self.start(hw, app)
        calls = self.guide_on(hw, app, lease)
        # Reported J3 torque +9 N·m without moving the joint: external_nm would move the
        # fake J3 9/15 rad per tick at teaching kp and reach the limit check first.
        motor, snapshot = hw.motors[2], hw.motors[2].get_state_snapshot
        extra = {'nm': 9.}

        def loaded():
            state = snapshot()
            if state is not None and state.state.torq is not None:
                state.state.torq += extra['nm']
            return state
        motor.get_state_snapshot = loaded
        state = self.pump(hw, lease, lambda s: s['live']['trip'] is not None, timeout=3)
        trip = state['live']['trip']
        self.assertIn('exceeds rated', trip['reason'])
        self.assertEqual(trip['backoff_result'], 'skipped: rated torque exceeded while hand guiding')
        state = self.pump(hw, lease, lambda s: s['phase'] == 'holding' and s['live']['mode'] == 'hold'
                          and s['hold_settled'], timeout=3)
        last = [c for c in hw.controller.calls if c[0] == 'command' and c[1] == 2][-1]
        self.assertEqual(last[4], hw.config['kp'][2])  # Commissioned stiffness, not teaching kp.
        held = list(state['hold_target'])
        time.sleep(.3)
        self.assertEqual(self.pump(hw, lease, lambda s: True)['hold_target'], held)
        self.assertEqual(len([t for t in hw.trace.metadata['live_trips'] if 'suppressed' not in t]), 1)
        self.assertTrue(self.no_cycling(hw, calls))
        self.assertTrue(all(m.enabled for m in hw.motors))
        extra['nm'] = 0.
        self.release(hw)

    def test_guide_ends_in_a_hold_when_keepalives_stop(self):
        hw, app = self.make()
        lease = self.start(hw, app)
        calls = self.guide_on(hw, app, lease)
        for motor in hw.motors[:3]:
            motor.pos += .02  # Moved by hand.
        state = self.pump(hw, lease, lambda s: s['phase'] == 'holding' and s['live']['mode'] == 'hold',
                          keepalive=False, timeout=1.)
        self.assertIn('Controller input stopped arriving; guide ended in a hold.', state['live']['error'])
        np.testing.assert_allclose(state['hold_target'][:6], np.asarray(hw.actual)[:6], atol=1e-6)
        last = [c for c in hw.controller.calls if c[0] == 'command' and c[1] == 0][-1]
        self.assertEqual(last[4], hw.config['kp'][0])
        self.assertTrue(self.no_cycling(hw, calls))
        self.assertTrue(all(m.enabled for m in hw.motors))
        self.release(hw)

    def test_halt_ends_guide(self):
        hw, app = self.make()
        lease = self.start(hw, app)
        calls = self.guide_on(hw, app, lease)
        app.post('/api/live/halt', {'lease': lease, 'sequence': next(self.sequence)})
        self.pump(hw, lease, lambda s: s['phase'] == 'holding' and s['live']['mode'] == 'halted', timeout=3)
        last = [c for c in hw.controller.calls if c[0] == 'command' and c[1] == 0][-1]
        self.assertEqual(last[4], hw.config['kp'][0])
        self.assertTrue(self.no_cycling(hw, calls))
        self.assertTrue(all(m.enabled for m in hw.motors))
        self.release(hw)

    def test_live_sessions_need_wingman_gravity_support(self):
        # No collision checking in live sessions: their force guard needs the gravity model.
        hw, app = self.make(wingman=False)
        plans = dict(app.plans)
        with self.assertRaisesRegex(ValueError, 'Wingman gravity support'):
            app.post('/api/jog/prepare', {'tool': hw.tool, 'obstacles': [], 'live': True})
        self.assertEqual(app.plans, plans)  # Refused before planning: nothing retained.
        plan = app.post('/api/jog/prepare', {'tool': hw.tool, 'obstacles': []})
        app.plans[plan['id']]['live'] = True
        calls = len(hw.controller.calls)
        with self.assertRaisesRegex(ValueError, 'Wingman gravity support'):
            app.post('/api/execute', {'plan_id': plan['id'], 'confirm': 'EXECUTE ON REBOT'})
        self.assertIsNone(hw.worker)
        self.assertFalse(any(m.enabled for m in hw.motors))
        self.assertFalse(any(c[0] == 'enable' for c in hw.controller.calls[calls:]))
        # Wingman whose gravity model is not ready (execute re-checks; never armed unguarded).
        hw, app = self.make()
        plan = app.post('/api/jog/prepare', {'tool': hw.tool, 'obstacles': [], 'live': True})
        hw.gravity_status = {**hw.gravity_status, 'configured': False, 'ready': False}
        with self.assertRaisesRegex(ValueError, LIVE_SUPPORT_REQUIRED[:40]):
            hw.execute(plan)
        self.assertIsNone(hw.worker)
        self.assertFalse(any(m.enabled for m in hw.motors))


class LiveControlTests(unittest.TestCase):
    """_LiveControl per-tick logic without the control worker."""

    GRAVITY = np.array([0., -4., 3., .5, .1, 0.])

    @staticmethod
    def context(kind, force_n=15., progress=.1, move_id=1):
        return {'move_id': move_id, 'kind': kind, 'direction': 1, 'baseline': None, 'force_n': force_n,
                'progress': progress, 'item_id': 'a', 'baseline_note': None}

    def test_nudges_start_without_grace_gotos_with_it(self):
        force_map = np.zeros((3, 6))
        q, v = np.zeros(7), np.zeros(7)
        for kind, grace in (('nudge', 1.), ('goto', GRACE_FACTOR)):
            with self.subTest(kind=kind):
                live = _LiveControl([1.] * 7)
                tau = self.GRAVITY.copy()
                self.assertIsNone(live.update(10., self.context(kind), True, tau, self.GRAVITY, force_map, v, q))
                self.assertEqual(live.readout['threshold_n'], 15. * grace)
                live.update(10. + GRACE_S + .01, self.context(kind), True, tau, self.GRAVITY, force_map, v, q)
                self.assertEqual(live.readout['threshold_n'], 15.)
        # A nudge into a standing 20 N contact trips at 1x on its third tick.
        force_map[2, 2] = 10.
        live = _LiveControl([1.] * 7)
        tau = self.GRAVITY + [0., 0., 2., 0., 0., 0.]
        trips = [live.update(10. + .02 * i, self.context('nudge'), True, tau, self.GRAVITY, force_map, v, q)
                 for i in range(3)]
        self.assertEqual(trips[:2], [None, None])
        self.assertIn('TCP force', trips[2]['reason'])

    def test_model_baseline_includes_the_drive_ripple(self):
        config = json.loads((ROOT / 'config/hardware.example.json').read_text())
        harmonics = 2
        config['torque_ripple'] = {
            'cycles_per_rev': 126, 'harmonics': harmonics, 'model_offset': config['model_offset'][:3],
            'joints': [{'unsigned_nm': [.1, -.05, .02, .01], 'signed_nm': [.03, .02, 0., 0.]}] * 3}
        spec = torque_ripple_spec(config)
        self.assertIsNotNone(spec)
        force_map = np.eye(3, 6) * 10.
        q = np.array([.3, .9, -.4, 0., 0., 0., 0.])
        # Sent commands carry no ripple at rest (unchanged); the drive's torque still does.
        np.testing.assert_array_equal(ripple_feedforward(spec, q, np.zeros(7)), np.zeros(7))
        self.assertTrue(np.any(ripple_feedforward(spec, q, np.zeros(7), unsigned_at_rest=True)[:3]))
        v = np.array([.2, 0., 0., 0., 0., 0., 0.])  # J1 moving; J2/J3 static during the move.
        expected = (self.GRAVITY + moving_friction(v)[:6]
                    + ripple_feedforward(spec, q, v, unsigned_at_rest=True)[:6])
        for ripple, near_zero in ((spec, True), (None, False)):
            live = _LiveControl([1.] * 7, ripple)
            for i in range(5):
                trip = live.update(10. + .02 * i, self.context('goto'), True, expected.copy(), self.GRAVITY,
                                   force_map, v, q)
                self.assertIsNone(trip)
            if near_zero:
                self.assertLess(live.readout['force_n'], 1e-9)
            else:
                self.assertGreater(live.readout['force_n'], .1)

    def test_recorded_baseline_keeps_the_model_ceiling(self):
        recorded = np.zeros((64, 6))
        recorded[:, 1] = 2.5  # An absorbed brush, under the 3.0 N·m model floor.
        context = {**self.context('goto', force_n=8.), 'baseline': recorded, 'baseline_note': 'recorded baseline'}
        force_map, q, v = np.eye(3, 6) * 10., np.zeros(7), np.zeros(7)
        live = _LiveControl([1.] * 7)
        tau = self.GRAVITY + [0., 2.5, 0., 0., 0., 0.]
        trips = [live.update(10. + .02 * i, context, True, tau.copy(), self.GRAVITY, force_map, v, q)
                 for i in range(int(GRACE_S / .02) + 6)]
        self.assertEqual(live.readout['baseline'], 'recorded')
        fired = [i for i, trip in enumerate(trips) if trip is not None]
        self.assertTrue(fired)
        self.assertGreaterEqual(.02 * fired[0], GRACE_S)  # 25 N < 2 x 15 N during grace.
        self.assertIn('TCP force 25.0 N exceeds 15 N (model ceiling)', trips[fired[0]]['reason'])

    def test_only_forward_tape_steps_take_a_pass_recorder(self):
        force_map, q, v = np.zeros((3, 6)), np.zeros(7), np.zeros(7)
        for kind, direction, recorded in (('goto', 1, True), ('move', 1, True), ('nudge', 1, False), ('goto', -1, False),
                                          ('rewind', -1, False), ('backoff', 1, False)):
            with self.subTest(kind=kind, direction=direction):
                live = _LiveControl([1.] * 7)
                context = {**self.context(kind), 'direction': direction}
                live.update(10., context, True, self.GRAVITY.copy(), self.GRAVITY, force_map, v, q)
                self.assertEqual(live.recorder is not None, recorded)
                self.assertEqual(len(live.free), LIVE_PASS_POOL - recorded)
                live.update(10.1, None, False, self.GRAVITY.copy(), self.GRAVITY, force_map, v, q)
                self.assertEqual(len(live.done), int(recorded))

    def test_plain_jog_motion_is_guarded_with_the_default_force(self):
        force_map, q, v = np.eye(3, 6) * 10., np.zeros(7), np.zeros(7)
        live = _LiveControl([1.] * 7)
        live.update(10., None, False, self.GRAVITY.copy(), self.GRAVITY, force_map, v, q)
        self.assertIsNone(live.key)
        self.assertIsNone(live.readout['threshold_n'])  # At rest: rated ceiling only.
        live.update(10.02, None, True, self.GRAVITY.copy(), self.GRAVITY, force_map, v, q)
        self.assertEqual(live.key, 'jog')
        self.assertEqual(live.readout['threshold_n'], LIVE_DEFAULT_FORCE_N * GRACE_FACTOR)
        self.assertEqual(live.readout['baseline'], 'model')
        self.assertIsNone(live.recorder)

    def test_missing_gravity_trips_instead_of_moving_unguarded(self):
        live = _LiveControl([1.] * 7)
        trip = live.update(10., self.context('goto'), True, self.GRAVITY.copy(), None, None,
                           np.zeros(7), np.zeros(7))
        self.assertIn('force guard unavailable', trip['reason'])
        self.assertIn('no_backoff', trip)

if __name__ == '__main__':
    unittest.main()
