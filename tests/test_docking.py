"""Offline coupling FK, actuator effort and paired Wingman handoffs."""
import json
from copy import deepcopy
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from rebot_planner import docking
from rebot_planner.model import ROOT, RobotModel, coupling_transform
from rebot_planner.planning import (ForceMoveSchedule, ForceMoveStalled, _plan_sequence, plan_sequence,
                                    sample_plan_state, translation_target)
from rebot_planner.tool_loads import plan_tool_scene, tool_context
from tests.test_hardware import ClearMonitor
from tests import test_tool_teaching as fixtures

# Same W2 and nominal slot as the Dec 18 adapter run.
W2 = [.8083892525173724, 1.3991617825231515, .8961274624016369,
      -.9659769536519889, .0031446621869690716, -1.8391809426248074, 0.]
KP = np.array([150.]*3 + [100.]*3)
KD = np.array([8.3, 10., 10., 5., 5., 5.])
PRELOCK = json.loads((ROOT/'docs/hardware/wingman-prelock-2026-12-18.json').read_text())
REDOCK = json.loads((ROOT/'docs/hardware/wingman-redock-2026-12-18.json').read_text())


def line(y, z=0.):
    return dict(kind='dock_line', dock_line=True, frame='tool', delta_xyz=[0., y, z])


def change(scene):
    return dict(kind='tool_change', tool_context=tool_context('wingman', scene))


def clock_at_pause(log):
    """Fake-clock time of the last sample before the powered hold."""
    return 100. + [r['wall_time'] for r in log['samples'] if r['phase'] == 'motion'][-1]


def cycle(config='adapter'):
    loaded = fixtures.estimated_scene(config)
    loaded['dock']['q'] = list(W2)
    bare = dict(loaded, attachment='docked', loads={})
    model = RobotModel(tool='wingman', tool_scene=bare)
    w1 = model.ik_pose(translation_target(model, W2, np.zeros(3), [0., 0., -.025], 'tool'), W2)
    return dict(tool='wingman', tool_scene=bare, start=w1, inherit_tools=True,
                steps=[line(0., .025), change(loaded), line(-.012), line(-.058, -.003),
                       line(.058, .003), line(.012), change(bare), line(0., -.025)])


class DockTests(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.payload = cycle()
        cls.plan = plan_sequence(cls.payload)
        cls.moves = cls.plan['force_moves']

    def test_explicit_w2_geometry_and_w3_support_in_both_directions(self):
        p = self.plan
        self.assertEqual(p['dock_protocol'], 1)
        self.assertEqual([m['dock']['leg'] for m in self.moves],
                         ['normal', 'inner', 'outer', 'outer', 'inner', 'normal'])
        self.assertEqual([m['dock']['support'] for m in self.moves],
                         ['bare wrist'] * 2 + ['adapter'] * 2 + ['bare wrist'] * 2)
        events = docking.events(p, [1, 2])
        self.assertEqual([e['dock_move'] for e in events], list(range(6)))
        self.assertEqual([e['action'] for e in events],
                         ['geometry', 'support', 'arrival', 'support', 'geometry', 'arrival'])
        for c in p['tool_changes']:
            w3 = c['load_transfer']
            t = (c['start'] + w3['start']) / 2
            self.assertEqual(plan_tool_scene(p,t)['attachment'], 'attached')
            self.assertEqual(plan_tool_scene(p,t,support=True)['attachment'], 'docked')
            for event in (c,):
                for when in np.linspace(event['start'],event['end'],4):
                    q,v = sample_plan_state(p,when)
                    np.testing.assert_allclose(q,event['q'],atol=1e-8)
                    np.testing.assert_allclose(v,0.,atol=1e-8)
            # Both slides run through W3 at 20 mm/s; only the slot's slight incline changes there.
            self.assertTrue(w3['passing'])
            self.assertEqual(w3['start'], w3['end'])
            before, after = (sample_plan_state(p, w3['start'] + d) for d in (-1e-6, 1e-6))
            np.testing.assert_allclose(before[0], after[0], atol=1e-6)
            np.testing.assert_allclose(before[1], after[1], atol=.006)
            self.assertGreater(np.abs(before[1]).max(), .05)
        self.assertEqual(self.moves[-1]['kind'], 'guard')
        self.assertEqual(self.moves[-1]['stall_s'], 1.5)
        self.assertTrue(all(m['catch_up_rate'] == 1 for m in self.moves))
        self.assertEqual(self.moves[1]['dock']['limiter'], 'J4')
        self.assertAlmostEqual(self.moves[1]['dock']['available_n'], 47.6, delta=.2)
        self.assertAlmostEqual(self.moves[-2]['dock']['available_n'], 43., delta=.2)
        if self.plan['load_analysis']['ready']:
            self.assertEqual(len(self.plan['load_analysis']['report']['dock_availability']), 6)
        json.dumps(p, allow_nan=False)

    def test_dock_invariant_under_virtual_nozzle_change(self):
        loaded = cycle('pipette')['steps'][1]['tool_context']['tool_scene']
        payload = dict(tool='wingman', start=W2, inherit_tools=True, tool_scene=loaded, steps=[line(-.012)])
        a = plan_sequence(payload)
        b = plan_sequence(dict(payload, tool_scene=dict(loaded, tcp_m=[.1,.1,.05])))
        for key in ('jacobian', 'unit', 'progress_m', 'support_nm'):
            np.testing.assert_allclose(a['force_moves'][0][key], b['force_moves'][0][key], atol=1e-8)
        self.assertAlmostEqual(a['segments'][0]['dock']['available_n'], b['segments'][0]['dock']['available_n'], places=5)

    def test_dense_coupling_jacobian_against_independent_fk_and_speed(self):
        model = RobotModel(tool='wingman',kinematics_only=True)
        for m in self.moves:
            matrices = np.asarray(m['jacobian'])
            for i in range(48):
                t = m['start'] + (i+.5)/48 * (m['end'] - m['start'])
                q,v = sample_plan_state(self.plan,t)
                w = (i+.5)/2
                j = docking.DockControl.at(matrices, int(w), w-int(w))
                self.assertLessEqual(np.linalg.norm(j[:3]@v[:6]),.02001)
                # Independent central differences at the mating face.
                dq = np.r_[np.sin(np.arange(6)+i)*1.e-5,0.]
                a,b = [model.state(q+sign*dq).link_transforms['wingman_tcp'].matrix().copy() for sign in (1,-1)]
                dx = np.r_[a[:3,3]-b[:3,3], Rotation.from_matrix(a[:3,:3]@b[:3,:3].T).as_rotvec()]/2
                np.testing.assert_allclose(j@dq[:6], dx, atol=1.e-8)

    def test_long_lines_cruise_at_the_change_speed_and_holds_are_short(self):
        plan = plan_sequence(dict(self.payload, speed=30))  # Slow programs need longer ramps.
        for m in plan['force_moves']:
            length = m['progress_m'][-1]
            # A line that runs through W3 has a ramp only at its other end.
            ramps = 1 if m['dock']['leg'] == 'normal' else .5
            self.assertAlmostEqual(m['end'] - m['start'], length / .02 + .3 * ramps, delta=.01)
            speeds = [np.linalg.norm(np.asarray(coupling_transform(sample_plan_state(plan, t + 1e-4)[0]))[:3, 3]
                                     - np.asarray(coupling_transform(sample_plan_state(plan, t - 1e-4)[0]))[:3, 3]) / 2e-4
                      for t in np.linspace(m['start'] + .31, m['end'] - .31, 5)]
            np.testing.assert_allclose(speeds, .02, atol=1e-4)
        for c in plan['tool_changes']:
            self.assertAlmostEqual(c['end'] - c['start'], docking.HANDOFF_S)
            self.assertEqual(c['load_transfer']['start'], c['load_transfer']['end'])

    def test_lines_stop_at_w3_when_something_is_between_them_or_the_program_is_slow(self):
        steps = deepcopy(self.payload['steps'])
        i = next(n for n, s in enumerate(steps) if s.get('kind') == 'tool_change') + 2
        steps.insert(i, dict(kind='wait', seconds=.5))
        paused = plan_sequence(dict(self.payload, steps=steps))
        self.assertNotIn('passing', paused['tool_changes'][0]['load_transfer'])
        self.assertTrue(paused['tool_changes'][1]['load_transfer']['passing'])
        slow = plan_sequence(dict(self.payload, speed=.05, ramp=.1))
        for plan, changes in ((paused, paused['tool_changes'][:1]), (slow, slow['tool_changes'])):
            for c in changes:
                w3 = c['load_transfer']
                self.assertNotIn('passing', w3)
                self.assertAlmostEqual(w3['end'] - w3['start'], docking.HANDOFF_S)
                np.testing.assert_allclose(sample_plan_state(plan, w3['start'])[1], 0., atol=1e-8)

    def test_malformed_or_ambiguous_lines_cannot_become_ordinary_pushes(self):
        for patch_step in (dict(force_n=5), dict(torque_nm=1), dict(dock_line=False), dict(kind='delta_xyz')):
            with self.assertRaisesRegex(ValueError,'Dock line'):
                docking.dock_roles([{**line(.01), **patch_step}], 'wingman')
        with self.assertRaisesRegex(ValueError,'Wingman'):
            docking.dock_roles([line(.01)], 'gripper')
        with self.assertRaisesRegex(ValueError,'three distinct'):
            docking.dock_roles(deepcopy(self.payload['steps'][:3]),'wingman')
        for i, bad, text in ((2, line(-.011), '12 mm'), (2, line(-.012, .001), '12 mm'),
                             (3, line(-.057), '70 mm'), (0, line(.0001, .025), 'W1')):
            p = deepcopy(self.payload)
            p['steps'][i] = bad
            with self.assertRaisesRegex(ValueError,text):
                plan_sequence(p)

    def test_explicit_seat_tilt_and_push_hold_through_the_slot(self):
        from scipy.optimize import least_squares
        tilt, push = -.01, .0003
        p = deepcopy(self.payload)
        datum = coupling_transform(W2)
        # Positive tilt moves the holder-side (+Y, inward here) edge along tool +Z.
        seat = docking.seat_transform(p['tool_scene'], dict(tilt=tilt, push=push, sign=-1,
                                                           delta=[0., .012, push], frame='tool'))
        edge = datum[:3, :3].T @ seat[:3, :3] @ [0., .01, 0.]
        self.assertLess(edge[2], 0)
        np.testing.assert_allclose(datum[:3, :3].T @ (seat[:3, 3] - datum[:3, 3]), [0., 0., push], atol=1e-12)

        def solve(position, rotation, seed):
            def r(arm):
                t = coupling_transform(np.r_[arm, 0.])
                return np.r_[(t[:3, 3] - position) * 1e3,
                             Rotation.from_matrix(rotation.T @ t[:3, :3]).as_rotvec() * 1e3]
            return list(least_squares(r, seed[:6], xtol=1e-15, ftol=1e-15, gtol=1e-15).x) + [0.]
        w4 = solve(datum[:3, 3] + datum[:3, :3] @ [0., -.070, -.003], seat[:3, :3],
                   np.asarray(sample_plan_state(self.plan, self.moves[2]['end'])[0]))
        steps = p['steps']
        steps[4:4] = [dict(kind='move', q=w4)]
        steps[6] = {**line(.012, push), 'slot_tilt_rad': tilt, 'seat_push_m': push}
        steps[8] = line(0., -.025 - push)
        plan = plan_sequence(p)
        q = lambda t: sample_plan_state(plan, t)[0]
        moves = plan['force_moves']
        for k, t in ((3, moves[3]['start']), (4, moves[4]['start']), (4, moves[4]['end']), (5, moves[5]['end'])):
            got = coupling_transform(q(t))
            np.testing.assert_allclose(got[:3, :3], seat[:3, :3], atol=1e-7)
        np.testing.assert_allclose(coupling_transform(q(moves[4]['end'])), seat, atol=1e-7)
        w3 = coupling_transform(q(moves[4]['start']))
        np.testing.assert_allclose(datum[:3, :3].T @ (w3[:3, 3] - datum[:3, 3]), [0., -.012, 0.], atol=1e-7)
        w1 = coupling_transform(q(moves[5]['end']))
        np.testing.assert_allclose(datum[:3, :3].T @ (w1[:3, 3] - datum[:3, 3]), [0., 0., -.025], atol=1e-7)
        for patch, text in ((dict(seat_push_m=-.001), 'into the face'), (dict(seat_push_m=0.), 'meet the taught W2'),
                            (dict(slot_tilt_rad=-tilt), 'orientation')):
            bad = deepcopy(p)
            bad['steps'][6].update(patch)
            with self.assertRaisesRegex(ValueError, text):
                plan_sequence(bad)
        bad = deepcopy(p)
        bad['steps'][5]['slot_tilt_rad'] = tilt
        with self.assertRaisesRegex(ValueError, 'W2–W3'):
            plan_sequence(bad)

    def test_peak_effort_is_explicit_per_line_and_keeps_the_changer_limit(self):
        p = deepcopy(self.payload)
        p['steps'][5] = {**line(.012), 'peak_effort': True}
        moves = plan_sequence(p)['force_moves']
        self.assertTrue(moves[4]['dock']['peak'])
        np.testing.assert_array_equal(moves[4]['limits_nm'], [36.] * 3 + [14.] * 3)
        self.assertGreater(moves[4]['dock']['available_n'], self.moves[4]['dock']['available_n'] * 2)
        self.assertLessEqual(moves[4]['dock']['available_n'], docking.CHANGE_MAX_N)
        self.assertFalse(any(m['dock']['peak'] for k, m in enumerate(moves) if k != 4))
        self.assertEqual(docking.DockControl(moves[4], KP, KD, .001, .001, .01, .05).limit.tolist(),
                         [36.] * 3 + [14.] * 3)
        bad = deepcopy(self.payload)
        bad['steps'][5] = {**line(.012), 'peak_effort': 1}
        with self.assertRaisesRegex(ValueError, 'peak effort'):
            plan_sequence(bad)

    def test_overtravel_pushes_at_w2_without_moving_the_path(self):
        p = deepcopy(self.payload)
        p['steps'][5] = {**line(.012), 'peak_effort': True, 'seat_overtravel_m': .005}
        plan = plan_sequence(p)
        moves = plan['force_moves']
        self.assertEqual(moves[4]['dock']['overtravel_m'], .005)
        np.testing.assert_allclose(sample_plan_state(plan, moves[4]['end'])[0],
                                   sample_plan_state(self.plan, self.moves[4]['end'])[0], atol=1e-9)
        event = docking.events(plan, [1, 2])[4]
        self.assertEqual(event['action'], 'geometry')

        def seated(plan, move, k):
            s = ForceMoveSchedule(plan, kp=KP, kd=KD)
            g = np.array(move['support_nm'][k])
            t = move['times'][k]
            for _ in range(5):
                s.effort(t, np.zeros(6), np.zeros(6), g, .005, pd=np.zeros(6), gravity=g,
                         velocity_error=np.zeros(6), age=.005, dock_event=event if k == -1 else None,
                         arrived=k == -1)
            return s.dock_sample
        full = seated(plan, moves[4], -1)
        self.assertGreater(full['dock_delivered_n'], 60.)
        self.assertLessEqual(full['dock_delivered_n'], docking.CHANGE_MAX_N)
        self.assertEqual(seated(plan, moves[4], 0)['dock_delivered_n'], 0.)
        self.assertEqual(seated(self.plan, self.moves[4], -1)['dock_delivered_n'], 0.)
        for i, step in ((2, {**line(-.012), 'seat_overtravel_m': .005}),
                        (4, {**line(.058, .003), 'seat_overtravel_m': .005}),
                        (5, {**line(.012), 'seat_overtravel_m': -.001})):
            bad = deepcopy(self.payload)
            bad['steps'][i] = step
            with self.assertRaisesRegex(ValueError, '[Oo]vertravel'):
                plan_sequence(bad)

    def push_run(self, newtons, seats, past=0., tilt=.015, entry=None):
        """Real control loop, fake drives. The tool jams on the slide as on Dec 19
        (1.9 mm short, 1.3 mm sideways, tilted) and then stays there or seats under the push."""
        p = deepcopy(self.payload)
        p['steps'][5] = {**line(.012), 'seat_force_n': newtons}
        p['steps'].append(dict(kind='move', q=self.payload['start']))
        sequence = plan_sequence(p)
        if entry is not None:  # A pickup W2 taught slightly apart from the return W2.
            sequence['tool_changes'][0]['q'] = (np.array(sequence['tool_changes'][1]['q']) + entry).tolist()
        move = sequence['force_moves'][4]
        d, n = np.array(move['direction']), np.array(move['normal'])
        w2 = np.array(sequence['tool_changes'][1]['q'])
        offset = np.r_[-.0019*d + .0013*np.cross(d, n), .012*d]
        jammed = w2 + np.r_[np.linalg.solve(np.array(move['jacobian'][-1]), offset), 0.]
        seated = w2 + np.r_[np.linalg.solve(np.array(move['jacobian'][-1]), np.r_[past*d, tilt*d if past else np.zeros(3)]), 0.]
        hw = fixtures.ToolTeachingTests.make(self)
        hw.connect()
        for motor, value in zip(hw.motors, hw.to_motor(sequence['start'])):
            motor.pos = value
        hw.read()
        clock = SimpleNamespace(now=100.)
        clock.monotonic = lambda: clock.now
        class Monitor(ClearMonitor):
            def __init__(self, *args, **kw):
                self.latest = {}
                self.collision = self.gravity = SimpleNamespace(select_scene=lambda n: None)
            def coupling(self, q, since):
                return docking.waypoint(q)
            def gravity_effort(self, q):
                return np.asarray(move['support_nm'][-1])
        jam_from = move['end'] - .3
        def wait(abort, deadline, **kw):
            clock.now = max(clock.now, deadline)
            hw.last_heartbeat = clock.now
            pushed = hw.trace.metadata['force_moves']['strokes'][4].get('push_held_n', 0.) if hw.trace else 0.
            if (hw.phase == 'running' and jam_from <= hw.elapsed <= move['end'] + 1e-6
                    and not (seats and pushed)):
                for motor, value in zip(hw.motors, hw.to_motor(jammed)):
                    motor.pos = value
            if (past and seats and pushed and hw.phase == 'running'
                    and jam_from <= hw.elapsed <= move['end'] + 1e-6
                    and hw.trace.metadata['dock_waits'][-1].get('wait_seconds', 0.) <= docking.SEAT_PUSH_S + .03):
                for motor, value in zip(hw.motors, hw.to_motor(seated)):
                    motor.pos = value
            if hw.phase in ('support_hold', 'holding') or clock.now > 130. + sequence['duration']:
                hw.release()
        plan = hw.bind_tool_plan(sequence)
        plan['simulation_only'] = False  # Synthetic drives only.
        with patch('rebot_planner.hardware.CollisionMonitor', Monitor), \
             patch('rebot_planner.hardware.time', clock), \
             patch('rebot_planner.hardware.wait_control_deadline', wait):
            hw.execute(plan)
            hw.worker.join(30.)
            self.assertFalse(hw.worker.is_alive())
        return dict(hw.trace.snapshot(), plan_used=sequence, w2=w2,
                    tool_changes_start=sequence['tool_changes'][1]['start']), move, seated

    def test_seat_push_reaches_and_holds_the_set_force_on_a_jammed_tool(self):
        """If any other limit, pause or halt cuts the push short, this fails."""
        for newtons in (50., 65., 80.):
            with self.subTest(newtons=newtons):
                log, move, _ = self.push_run(newtons, seats=False)
                stats = log['force_moves']['strokes'][4]
                rows = [r for r in log['samples'] if r.get('dock_push_n') is not None]
                self.assertTrue(all(r['phase'] == 'motion' for r in rows))
                held = [r for r in rows if r['dock_push_n'] >= newtons*.99]
                self.assertGreaterEqual(held[-1]['wall_time'] - held[0]['wall_time'], docking.SEAT_HOLD_S - .1)
                self.assertAlmostEqual(stats['push_held_n'], newtons, delta=.5)
                self.assertAlmostEqual(stats['push_peak_n'], newtons, delta=.5)
                self.assertNotIn('limited_s', stats)
                # Independent of the controller's own report: actual drive commands,
                # through the coupling Jacobian, equal the set force plus gravity.
                r = held[len(held)//2]
                c = np.array(r['motor_commands'])
                torque = c[:, 2]*(c[:, 0]-np.array(r['raw_position'])) + c[:, 4]
                wrench = np.linalg.solve(np.array(move['jacobian'][-1]).T, torque - r['gravity_nm'])
                self.assertAlmostEqual(wrench[:3] @ move['direction'], newtons, delta=1.)
                self.assertTrue(np.all(abs(torque) <= docking.PEAK_NM))
                # Only after the push does the arrival check start and report the miss.
                wait = log['dock_waits'][4]
                self.assertGreater(wait['push_seconds'], docking.SEAT_PUSH_S - .1)
                self.assertGreater(wait['wait_seconds'] - wait['push_seconds'], 5.)
                self.assertIn(f'seat push set {newtons:.0f} N, held {newtons:.0f} N', log['support_pause']['reason'])

    def seats_and_lifts(self, past, tilt, entry):
        log, _, seated = self.push_run(50., seats=True, past=past, tilt=tilt, entry=entry)
        self.assertLessEqual({w['status'] for w in log['dock_waits']}, {'settled', 'passed'})
        self.assertNotIn('support_pause', log)
        self.assertEqual(log['force_moves']['strokes'][5]['result'], 'completed')
        # The arm returns to the pose it entered the holder with, lifts from exactly
        # there, then blends back onto the plan without a jump.
        lift = log['force_moves']['planned'][5]
        rows = [r for r in log['samples'] if r['trajectory_time'] >= log['tool_changes_start'] - 1e-6]
        target = lambda r: np.array(r['desired_position'])
        for t in np.linspace(lift['start'], lift['end'], 6):
            r = min(rows, key=lambda r: abs(r['trajectory_time'] - t))
            plan = sample_plan_state(log['plan_used'], r['trajectory_time'])[0]
            np.testing.assert_allclose(target(r) - plan, entry, atol=2e-4)
        np.testing.assert_allclose(target(rows[-1]), self.payload['start'], atol=1e-6)
        # No jump in the target, except to follow the fake arm where it is snapped into the seat.
        steps = np.abs(np.diff([target(r) for r in rows], axis=0)).max(axis=1)
        snap = np.abs(np.diff([r['actual_position'] for r in rows], axis=0)).max(axis=1) > .003
        self.assertLessEqual(snap.sum(), 1)
        self.assertLess(steps[~(snap | np.r_[False, snap[:-1]])].max(), .003)
        # Nothing shoves the tool back in once the push has faded.
        after = [r['dock_delivered_n'] or 0. for r in rows if r.get('dock_push_n') is None
                 and r['trajectory_time'] <= log['tool_changes_start'] + 1e-6]
        self.assertGreater(len(after), 25)
        self.assertLess(max(after), 5.)
        # The push hands over to the return with no jump in drive torque.
        end = next(i for i, r in enumerate(rows) if r.get('dock_push_n') is None and i > 50)
        self.assertLess(np.abs(np.diff([r['motor_commands'] and [
            c[2]*(c[0]-x) + c[4] for c, x in zip(r['motor_commands'], r['raw_position'])]
            for r in rows[end-3:end+3]], axis=0)).max(), 1.)
        if past:  # The return starts where the arm rests, so it is a slow move.
            self.assertLess(min(np.abs(target(r) - seated).max() for r in rows), .002)

    def pushed_twist(self, plan, event, move, follow, resistance=4500., rail=None):
        """Rest pose of the drives' springs plus the push against a holder that only
        resists along the slot, or that also guides the tool along a `rail` beside W2 (m across
        the slot). Returns mm past W2, degrees off W2's orientation and the holder's side force."""
        s = ForceMoveSchedule(plan, kp=KP, kd=KD)
        dock, w2, g = s.moves[4]['dock'], np.array(event['q'], dtype=float), np.array(move['support_nm'][-1])
        jac, dt, q = np.array(move['jacobian'][-1]), .005, np.array(event['q'], dtype=float)
        for i in range(400):
            shift = s.seat_shift(event, q, plan['duration'])
            target = w2 + (shift.at(event['start'])[0] if follow else 0.)
            error = target - q
            pd = KP[:6] * error[:6]
            tau = s.effort(move['end'], q, target, g, dt, pd=pd, gravity=g, velocity_error=np.zeros(6),
                           age=.005, dock_event=event)
            depth = float(dock.j[-1, 0] @ (q - w2)[:6])
            back = jac[:3].T @ np.array(move['direction']) * resistance * max(0., depth)
            side = np.zeros(2)
            if rail is not None:
                side = 9000. * (dock.j[-1, 1:3] @ (q - w2)[:6] - rail)
                back = back + dock.j[-1, 1:3].T @ side
            q[:6] += dt * (pd + tau - back) / KD[:6]
        self.assertAlmostEqual(dock.push_total, 50., delta=.5)
        return depth * 1e3, float(np.degrees(np.linalg.norm(jac[3:] @ (q - w2)[:6]))), float(np.hypot(*side))

    def test_seat_push_goes_straight_along_the_slot(self):
        p = deepcopy(self.payload)
        p['steps'][5] = {**line(.012), 'seat_force_n': 50.}
        plan = plan_sequence(p)
        event, move = docking.events(plan, [1, 2])[4], plan['force_moves'][4]
        self.assertEqual(event['action'], 'geometry')
        depth, twist, _ = self.pushed_twist(plan, event, move, follow=True)
        fixed_depth, fixed, _ = self.pushed_twist(plan, event, move, follow=False)
        self.assertAlmostEqual(depth, fixed_depth, delta=.5)  # Same force, same depth.
        self.assertGreater(depth, 10.)
        self.assertGreater(fixed, 1.)
        self.assertLess(twist, .1)

    def test_seat_push_lets_the_holder_guide_the_tool_sideways(self):
        p = deepcopy(self.payload)
        p['steps'][5] = {**line(.012), 'seat_force_n': 50.}
        plan = plan_sequence(p)
        event, move = docking.events(plan, [1, 2])[4], plan['force_moves'][4]
        rail = np.array([.001, .002])
        with patch.object(docking, 'SEAT_SIDE_FOLLOW', 0.):
            stiff = self.pushed_twist(plan, event, move, follow=True, rail=rail)
        soft = self.pushed_twist(plan, event, move, follow=True, rail=rail)
        self.assertAlmostEqual(soft[0], stiff[0], delta=.5)  # Same depth.
        self.assertLess(soft[2], .45 * stiff[2])
        self.assertLessEqual(soft[1], stiff[1] + .05)

    def test_side_following_builds_up_with_the_push(self):
        p = deepcopy(self.payload)
        p['steps'][5] = {**line(.012), 'seat_force_n': 50.}
        dock = docking.DockControl(plan_sequence(p)['force_moves'][4], KP, KD, .001, .001, .01, .05)
        offset = dock.slide @ np.array([-.0005, .001, .002])
        np.testing.assert_allclose(dock.push_target(offset), 0., atol=1e-12)
        for elapsed, share in ((docking.SEAT_RISE_S / 2, .5), (docking.SEAT_RISE_S * 2, 1.)):
            dock.push_s = elapsed
            target = dock.j[-1] @ dock.push_target(offset)
            np.testing.assert_allclose(target, np.r_[0., np.array([.001, .002]) * share * docking.SEAT_SIDE_FOLLOW,
                                                     np.zeros(3)], atol=1e-9)

    ENTRY = np.array([0., 0., 0., .003, -.003, .002, 0.])

    def test_seat_push_that_seats_continues_to_the_lift(self):
        self.seats_and_lifts(0., 0., self.ENTRY)

    def test_seat_push_past_w2_returns_to_the_entry_pose(self):
        """12 mm past W2 and 2 degrees tilted, as in the jammed lift of 2026-12-26."""
        self.seats_and_lifts(.012, .035, self.ENTRY)

    def test_seat_push_without_a_pickup_offset_returns_to_w2(self):
        self.seats_and_lifts(.0054, .015, np.zeros(7))

    # J6 torque past W2, every 10 ms: the run of 2026-12-26 16:18, and the unseated 2026-12-19 run.
    SEATING = (0., .1, .1, .2, .1, .2, 1.1, 1.1, 1., 1., 1., -.6, -.5, -.4, -.5, -.4, -.5, -.4)
    # Straight push of 2026-12-27: J6 relaxes without reversing.
    STRAIGHT = (.4, .43, .46, .63, .85, .97, 1.15, 1.32, 1.43, 1.47, 1.46, .03, -.14, .18, .11, -.17, .09, .1)
    UNSEATED = (.1, .2, .3, .2, .1, .1, .2, .3, .2, .1, .1, .2, .1, .1, .2, .1, .1, .2)

    def seat_watch(self, move, wrist, past=.005):
        dock = docking.DockControl(move, KP, KD, .001, .001, .01, .05)
        dock.push_s, dock.goal, stats = .8, 45., {}
        for nm in wrist:
            dock.watch_seat(past, nm, stats)
        return dock, stats

    def test_seating_is_seen_in_the_wrist_torque_only_past_w2(self):
        p = deepcopy(self.payload)
        p['steps'][5] = {**line(.012), 'seat_force_n': 50.}
        move = plan_sequence(p)['force_moves'][4]
        for sign, wrist in ((sign, wrist) for sign in (1., -1.) for wrist in (self.SEATING, self.STRAIGHT)):
            dock, stats = self.seat_watch(move, [sign * nm for nm in wrist])
            self.assertEqual((dock.push_s, stats['seated_push_n']), (docking.SEAT_RISE_S + docking.SEAT_HOLD_S, 45.))
        for wrist, past in ((self.UNSEATED, .005), (self.SEATING, 0.), ((.6,)*9, .005), ((-.5,)*9, .005)):
            dock, stats = self.seat_watch(move, wrist, past)
            self.assertEqual((dock.push_s, stats), (.8, {}))

    def test_push_ends_when_the_tool_seats_and_the_lift_follows(self):
        watch = docking.DockControl.watch_seat
        def seating(dock, past_m, wrist_nm, stats):
            n = int((dock.push_s - 1.1) / .01)
            watch(dock, past_m, self.SEATING[min(n, 17)] if n >= 0 else 0., stats)
        # Synthetic drives report no torque, so stand in for the reading only.
        schedule = ForceMoveSchedule.watch_seat
        with patch.object(docking.DockControl, 'watch_seat', seating), \
             patch.object(ForceMoveSchedule, 'watch_seat',
                          lambda s, event, q, nm: schedule(s, event, q, [0.] * 6)):
            log, _, _ = self.push_run(50., seats=True, past=.009, tilt=.02, entry=self.ENTRY)
        stats = log['force_moves']['strokes'][4]
        self.assertNotIn('support_pause', log)
        self.assertEqual(log['force_moves']['strokes'][5]['result'], 'completed')
        self.assertLess(log['dock_waits'][4]['push_seconds'], 2.)
        self.assertAlmostEqual(stats['seated_push_n'], 50.)
        self.assertAlmostEqual(stats['seated_past_w2_m'], .009, delta=5e-4)
        push = [r['dock_push_n'] for r in log['samples'] if r.get('dock_push_n') is not None]
        after = push[int(np.argmax(push)):]
        self.assertLess(max(np.diff(after)), .5)  # Only fades once seated.

    def test_seat_push_fields(self):
        for i, value in ((5, 0), (5, 101.), (5, True), (4, 50.), (2, 50.)):
            bad = deepcopy(self.payload)
            bad['steps'][i]['seat_force_n'] = value
            with self.assertRaisesRegex(ValueError, '[Pp]ush force'):
                plan_sequence(bad)

    def test_asynchronous_feedback_matches_only_already_sent_commands(self):
        history = [(np.arange(6)*.0001+t,np.full(6,t),np.full(6,-t)) for t in (1.,2.,3.)]
        pos, speed = docking.sent_reference(history,[1.5,2.,2.5,2.9,3.,3.5])
        np.testing.assert_equal(pos,[1,1,2,2,2,3])
        np.testing.assert_equal(speed,-pos)

    def test_signed_limits_saturation_recovery_guard_and_jam(self):
        r = docking.RATED_NM
        unit = np.array([0.,-1.,1.,0.,0.,0.])
        self.assertEqual(docking.capacity(r,np.array([11.,8.,0.,0.,0.,0.]),unit),(11.,2))
        self.assertEqual(docking.capacity(r,np.array([12.,0.,0.,0.,0.,0.]),unit),(0.,0))
        amount, reason = docking.allocate(r,np.zeros(6),np.zeros(6),unit/100,100.,np.array([60.,0.,0.]),np.array([0.,1.,0.]))
        self.assertEqual((amount,reason),(80.,'flange'))
        for m in (self.moves[1],self.moves[4],self.moves[-1]):
            s = ForceMoveSchedule(dict(force_moves=[m]),kp=KP,kd=KD)
            t = np.mean([m['start'], m['end']])
            j = np.asarray(m['jacobian'][12])
            err = np.linalg.solve(j,np.r_[np.asarray(m['direction'])*.0035,np.zeros(3)])
            g = np.array(m['support_nm'][12])
            def effort(dq, ff=g):
                return s.effort(t,np.zeros(6),dq,ff,.005,pd=KP*dq,gravity=g,velocity_error=np.zeros(6),age=.01)
            if m['dock']['guard']:
                self.assertIsNone(effort(err))
            else:
                for _ in range(300):
                    tau = effort(err)
                self.assertGreater(s.dock_sample['dock_delivered_n'], 30.)
                self.assertNotEqual(s.dock_sample['dock_limiter'], 0)
                self.assertAlmostEqual(max(abs(g + tau + KP*err)/r), 1., places=8)
                self.assertTrue(np.all(abs(g + tau) <= r+1e-10))
                np.testing.assert_allclose(effort(-err),0.,atol=1e-9)
                self.assertGreater(np.linalg.norm(effort(err)),0.)
                self.assertFalse(s.dropped)
                for i in range(1,6):
                    displacement = np.eye(6)[i] * .0004
                    delta = np.linalg.solve(s.moves[0]['dock'].j[12],displacement)
                    self.assertGreater(effort(delta)@delta,0.)
                    self.assertLess(effort(-delta)@delta,0.)
            self.assertLessEqual(s.gate(t,.01,err,np.zeros(6))[1], 1.)
            with self.assertRaises(ForceMoveStalled):
                for _ in range(500):
                    s.gate(t,.01,np.zeros(6),err)

    def test_recorded_w3_error_uses_signed_headroom_until_release(self):
        r = PRELOCK
        plan = _plan_sequence(self.payload, pass_w3=False)
        event = docking.events(plan, [1, 2])[3]
        np.testing.assert_allclose(event['q'], r['desired_position'], atol=1e-9)
        self.assertEqual(event['action'], 'support')
        s = ForceMoveSchedule(plan, kp=KP, kd=KD)
        t = event['start']
        q = np.array(r['actual_position'])
        v = np.array(r['actual_velocity'][:6])
        ff = np.array(r['feedforward_nm'])
        pd = KP * (event['q'] - q)[:6] - KD*v
        drive = dict(feedforward=ff, dt=1/r['hz'], pd=pd, gravity=np.array(r['gravity_nm']),
                     velocity_error=-v, age=max(r['feedback_age']))
        np.testing.assert_equal(r['force_nm'], [0.] * 6)
        # Last moving tick and frozen plan time. No ramp down, even if a
        # clock subtraction would round to either side of the endpoint.
        s.effort(t-1e-6, q, event['q'], **drive)
        before = s.dock_sample['dock_delivered_n']
        self.assertGreater(before, 1.)
        for _ in range(r['hz']):
            tau = s.effort(t+1e-10, q, event['q'], dock_event=event, **drive)
            self.assertGreaterEqual(s.dock_sample['dock_delivered_n'], before)
            self.assertTrue(np.all(abs(ff+tau) <= docking.RATED_NM+1e-9))
            self.assertTrue(np.all(abs(ff+tau+pd) <= docking.RATED_NM+1e-9))
        sample = s.dock_sample
        # The vertical correction slightly unloads the limiting joint.
        self.assertAlmostEqual(sample['dock_delivered_n'], 33.298, delta=.01)
        self.assertEqual(sample['dock_delivered_n'], sample['dock_available_n'])
        self.assertAlmostEqual(max(abs(ff+tau+pd)/docking.RATED_NM),1., places=8)
        self.assertLessEqual(sample['dock_integral_n'], sample['dock_delivered_n'])
        # Firmware velocity once predicted crossing while the position was
        # stationary. A noisy projection alone must not erase the pressure.
        near = event['q'] - (event['q']-q)*.05
        closing = -np.array(event['q'][:6]-near[:6])*2*r['hz']
        s.effort(t, near, event['q'], dock_event=event, **dict(drive, velocity_error=closing))
        self.assertGreater(s.dock_sample['dock_integral_n'],0.)
        # A sub-bin step to zero retains pressure. A resolved breakaway
        # through zero must unload in one tick.
        s.effort(t, event['q'], event['q'], dock_event=event, **drive)
        self.assertGreater(s.dock_sample['dock_integral_n'], 0.)
        s.effort(t, q, event['q'], dock_event=event, **drive)
        tau = s.effort(t, event['q'], event['q'], dock_event=event, **drive)
        np.testing.assert_allclose(tau, 0., atol=1e-10)
        self.assertEqual(s.dock_sample['dock_integral_n'], 0.)
        self.assertIsNone(s.effort(t, q, event['q'], dock_event={'action':'both'}, **drive))
        self.assertIsNone(s.effort(t, q, event['q'], **drive))

    def test_force_carries_through_w3_when_the_slides_run_on(self):
        event = docking.events(self.plan, [1, 2])[3]
        self.assertTrue(event['passing'])
        s = ForceMoveSchedule(self.plan, kp=KP, kd=KD)
        q = event['q'].copy()
        # 0.5 mm behind along the slot, long enough to build pressure.
        q[:6] -= np.linalg.pinv(np.asarray(self.moves[3]['jacobian'][-1])) @ np.r_[
            .0005 * np.asarray(self.moves[3]['direction']), 0., 0., 0.]
        drive = dict(feedforward=np.zeros(6), dt=.005, pd=np.zeros(6), gravity=np.zeros(6),
                     velocity_error=np.zeros(6), age=.005)
        for _ in range(200):
            s.effort(event['start'] - 1e-6, q, event['q'], **drive)
        before = dict(s.dock_sample)
        self.assertGreater(before['dock_integral_n'], 2.)
        s.effort(event['start'] + 1e-6, q, event['q'], **drive)
        self.assertEqual(s.index, 4)
        self.assertAlmostEqual(s.dock_sample['dock_integral_n'], before['dock_integral_n'], delta=1.)
        self.assertAlmostEqual(s.dock_sample['dock_delivered_n'], before['dock_delivered_n'], delta=2.)

    def test_w2_recorded_crossing_and_persistent_side_load(self):
        event = docking.events(self.plan, [1, 2])[4]
        np.testing.assert_allclose(event['q'], REDOCK['target'], atol=1e-9)
        before, crossing, stuck = REDOCK['samples']
        self.assertEqual(crossing['dock_delivered_n'], 0.)
        s = ForceMoveSchedule(self.plan, kp=KP, kd=KD)
        dock = s.moves[4]['dock']
        # Start with the actual pressure memory one tick before the reset.
        dock.integral_n = before['dock_integral_n']
        def replay(row, arrived=False):
            q = np.array(row['actual_position'])
            v = np.array(row['actual_velocity'][:6])
            ff = np.array(row['feedforward_nm'])
            pd = KP * (event['q'] - q)[:6] - KD*v
            g = np.array(row['gravity_nm'])
            tau = s.effort(event['start'], q, event['q'], ff, 1/REDOCK['hz'], pd=pd,
                           gravity=g, velocity_error=-v, age=max(row['feedback_age']), dock_event=event,
                           arrived=arrived)
            peak = np.maximum(abs(ff+tau), abs(ff+pd+tau)) / docking.RATED_NM
            self.assertLessEqual(peak.max(), 1.+1e-10)
            self.assertLessEqual(np.linalg.norm(dock.maps[-1] @ (ff+pd+tau-g)), docking.CHANGE_MAX_N)
            self.assertEqual(s.dock_sample['dock_advance'], 0.)
            self.assertAlmostEqual(s.dock_sample['dock_integral_n'], before['dock_integral_n'])
            self.assertGreaterEqual(s.dock_sample['dock_delivered_n'], before['dock_integral_n']-1e-10)
            return peak
        replay(before)
        replay(crossing)
        first = s.dock_sample['dock_transverse_n']
        for _ in range(REDOCK['hz']*5):
            peak = replay(stuck)
        self.assertGreater(s.dock_sample['dock_transverse_n'], first)
        self.assertEqual(s.dock_sample['dock_limiter'], 4)
        self.assertAlmostEqual(peak[3], 1., places=9)
        # A momentary increase in drive damping torque cuts allocated side
        # force. Do not integrate behind the limit or forget the prior load.
        memory = dock.transverse_n.copy()
        full = s.dock_sample['dock_transverse_n']
        disturbed = deepcopy(stuck)
        disturbed['actual_velocity'][3] -= .05
        for i in range(10):
            replay(disturbed, arrived=i >= 5)
            self.assertLess(s.dock_sample['dock_transverse_n'], full)
            np.testing.assert_equal(dock.transverse_n, memory)
        replay(stuck)
        self.assertAlmostEqual(s.dock_sample['dock_transverse_n'], full)

    def test_reuse_signed_alignment_headroom_freed_by_thrust(self):
        s = ForceMoveSchedule(self.plan, kp=KP, kd=KD)
        dock = s.moves[4]['dock']
        # J1 receives side minus thrust. J2 receives thrust alone. The
        # initial 1 N preload permits 12 N lateral, the full 3 N permits 14.
        j = np.eye(6)
        j[:2, :2] = [[-1., 1.], [1., 0.]]
        z = np.zeros(6)
        force, available, _, scale, limit = dock._translation(
            j, z, z, np.zeros(3), np.array([20., 0.]), 1., 3.)
        self.assertEqual(limit, 'J1')
        self.assertAlmostEqual(force, 3.)
        self.assertAlmostEqual(available, 11.)
        self.assertAlmostEqual(scale*20., 14.)
        # The automatic changer constraint must also cover the combined
        # vector, even when none of the drives is close to rated effort.
        force, _, _, scale, limit = dock._translation(
            j*.01, z, z, np.zeros(3), np.array([100., 0.]), 60., 60.)
        self.assertEqual(limit, 'flange')
        self.assertAlmostEqual(force, 60.)
        self.assertAlmostEqual(scale*100., 80.)

    def test_transverse_authority_reversal_stall_and_transfer(self):
        move = self.moves[4]
        t = (move['start'] + move['end'])/2
        g = np.array(move['support_nm'][12])
        for axis in (1, 2):
            for sign in (-1, 1):
                s = ForceMoveSchedule(dict(force_moves=[move]), kp=KP, kd=KD)
                dock = s.moves[0]['dock']
                j = dock.j[12]
                err = np.linalg.solve(j, np.eye(6)[axis]*sign*.002)
                def command(dq, arrived=False):
                    return s.effort(t, -dq, np.zeros(6), g, .01, pd=KP*dq, gravity=g,
                                    velocity_error=np.zeros(6), age=.01, arrived=arrived)
                command(err)
                self.assertEqual(s.gate(t, .01, -err, np.zeros(6))[1], 0.)
                held = dock.transverse_n.copy()
                command(err*.4, arrived=True)
                np.testing.assert_equal(dock.transverse_n, held)
                command(err, arrived=True)
                self.assertGreater(np.linalg.norm(dock.transverse_n), np.linalg.norm(held))
                for _ in range(1000):
                    tau = command(err)
                    if s.dock_sample['dock_limiter']:
                        break
                peak = np.maximum(abs(g+tau), abs(g+tau+KP*err)) / docking.RATED_NM
                self.assertAlmostEqual(peak.max(), 1., places=8)
                self.assertGreater(tau @ err, 0.)
                self.assertLess(command(-err) @ err, 0.)
                self.assertLessEqual(np.linalg.norm(dock.transverse_n), np.linalg.norm(held)+1e-10)
                np.testing.assert_allclose(command(np.zeros(6)), 0., atol=1e-10)
                self.assertEqual(s.gate(t, .01, np.zeros(6), np.zeros(6))[1], 1.)
                command(err)
                with self.assertRaises(ForceMoveStalled):
                    for _ in range(500):
                        s.gate(t, .01, -err, np.zeros(6))

    def test_small_stuck_error_builds_pressure_without_windup_or_handoff_growth(self):
        event = docking.events(self.plan, [1, 2])[3]
        move = self.moves[3]
        j = np.array(move['jacobian'][-1])
        lag = np.linalg.solve(j, np.r_[np.array(move['direction'])*.00055, np.zeros(3)])
        for rate in (50, 100, 200, 400):
            s = ForceMoveSchedule(self.plan, kp=KP, kd=KD)
            t = move['end']
            g = np.array(move['support_nm'][-1])
            def push(dq, arrived=False):
                s.effort(t, -dq, np.zeros(6), g, 1/rate, pd=KP*dq, gravity=g,
                         velocity_error=np.zeros(6), age=1/rate, dock_event=event, arrived=arrived)
                return s.dock_sample
            initial = push(lag)
            for _ in range(rate*4):
                full = push(lag)
            self.assertGreater(full['dock_delivered_n'], initial['dock_delivered_n'])
            self.assertEqual(full['dock_delivered_n'], full['dock_available_n'])
            self.assertEqual(push(-lag)['dock_delivered_n'],0.)
            for _ in range(rate):
                noise = push(lag*.1)
            self.assertEqual(noise['dock_integral_n'], 0.)
            fresh = push(lag)
            self.assertEqual(fresh,initial)
            held = push(lag, arrived=True)
            self.assertEqual(held['dock_integral_n'],fresh['dock_integral_n'])
            self.assertGreater(held['dock_delivered_n'], 0.)

    def test_fake_drive_worker_roundtrip_and_interrupted_handoff(self):
        stopping = _plan_sequence(self.payload, pass_w3=False)
        for scenario in ('passing', 'passing_lost_load', 'passing_stuck',
                         'roundtrip', 'slow_load', 'lost_load', 'stop_ramp', 'stuck', 'stop_pressure', 'resisted'):
            with self.subTest(scenario=scenario):
                base = self.plan if scenario.startswith('passing') else stopping
                hw = fixtures.ToolTeachingTests.make(self)
                hw.connect()
                for motor,value in zip(hw.motors,hw.to_motor(base['start'])):
                    motor.pos = value
                hw.read()
                selected = []
                clock = SimpleNamespace(now=100.)
                clock.monotonic = lambda: clock.now
                class Monitor(ClearMonitor):
                    def __init__(self,*args,**kw):
                        self.scenes = kw['tool_scenes']
                        self.latest = {}
                        self.load = 0.
                        self.collision = SimpleNamespace(select_scene=lambda n: selected.append('geometry'))
                        self.gravity = SimpleNamespace(select_scene=self.weight)
                    def weight(self,n):
                        self.load = .5 if self.scenes[n]['attachment']=='attached' else 0.
                        selected.append('support')
                    def coupling(self,q,since):
                        return docking.waypoint(q)
                    def gravity_effort(self,q):
                        # A load report that settles late, or never, after the W3 switch.
                        late = {'slow_load': .6, 'lost_load': 99., 'passing_lost_load': 99.}.get(scenario, 0.)
                        if len(selected) == 2 and late:
                            switched.append(clock.now)
                            if clock.now - switched[0] < late:
                                return np.full(6, self.load + (.1 if len(switched) % 2 else -.1))
                        return np.full(6,self.load)
                switched = []
                interrupted = []
                w3 = base['tool_changes'][1]['load_transfer']
                missed = np.array(PRELOCK['actual_position'])
                start = np.array(w3['q'])
                blocked_at = None
                def wait(abort,deadline,**kw):
                    nonlocal blocked_at
                    clock.now = max(clock.now, deadline)
                    hw.last_heartbeat = clock.now
                    if scenario=='stop_ramp' and len(selected)==2 and not interrupted:
                        interrupted.append(deepcopy(hw.hold_commands))
                        hw.stop()
                    if scenario=='passing_stuck' and blocked_at is None and hw.phase=='running' and hw.elapsed >= w3['start']-.05:
                        blocked_at = hw.to_motor(sample_plan_state(base, w3['start']-.05)[0])
                    if scenario=='passing_stuck' and blocked_at is not None:
                        for motor, value in zip(hw.motors, blocked_at):
                            motor.pos = value
                    if (scenario in ('stuck', 'stop_pressure', 'resisted') and hw.phase=='running'
                            and w3['start']-.05 <= hw.elapsed < w3['end']):
                        if blocked_at is None:
                            blocked_at = clock.now
                        duration = clock.now - blocked_at
                        # The encoder stops at the measured Dec 18 pose, then
                        # either stays there or moves inside tolerance under load.
                        q = start + .2*(missed-start) if scenario=='resisted' and duration>2. else missed
                        for motor, value in zip(hw.motors,hw.to_motor(q)):
                            motor.pos = value
                        if scenario=='stop_pressure' and duration > 2. and not interrupted:
                            interrupted.append(deepcopy(hw.hold_commands))
                            hw.stop()
                    if hw.phase in ('support_hold','holding') or clock.now > 115.+base['duration']:
                        hw.release()
                plan = hw.bind_tool_plan(deepcopy(base))
                plan['simulation_only'] = False  # Synthetic drives only.
                with patch('rebot_planner.hardware.CollisionMonitor',Monitor), \
                     patch('rebot_planner.hardware.time',clock), \
                     patch('rebot_planner.hardware.wait_control_deadline',wait):
                    hw.execute(plan)
                    hw.worker.join(10.)
                    self.assertFalse(hw.worker.is_alive())
                log = hw.trace.snapshot()
                if scenario=='passing_stuck':
                    self.assertIn('stalled', log['support_pause']['reason'])
                    continue
                if scenario in ('stuck','stop_pressure','resisted'):
                    record = log['dock_waits'][3]
                    rows = [r for r in log['samples'] if r['phase']=='motion'
                            and abs(r['trajectory_time']-w3['start']) < 1e-6]
                    self.assertTrue(rows)
                    self.assertTrue(all(r['dock_delivered_n'] > 0 for r in rows))
                    self.assertTrue(any(r['dock_limiter'] for r in rows))
                    self.assertTrue(all(r['support_index']==1 for r in rows[:-1]))
                    if scenario=='resisted':
                        ramp = [r for r in log['samples'] if w3['start']+.05 < r['trajectory_time'] < w3['end']-.05]
                        self.assertTrue(ramp)
                        self.assertTrue(all(r['dock_delivered_n']>0 and r['support_index']==2 for r in ramp))
                    else:
                        self.assertEqual(selected, ['geometry','support'])
                        hold = next(r for r in log['samples'] if r['phase']=='support_hold')
                        np.testing.assert_allclose([c[4] for c in hold['motor_commands']], hold['gravity_nm'])
                        self.assertNotIn('dock_delivered_n',hold)
                        if scenario=='stuck':
                            self.assertEqual(record['status'],'timed_out')
                            self.assertAlmostEqual(record['wait_seconds'], 5., delta=.03)
                            self.assertIn('did not settle',log['support_pause']['reason'])
                        else:
                            self.assertTrue(interrupted)
                        continue
                if scenario=='passing_lost_load':
                    self.assertEqual(selected, ['geometry','support'])
                    self.assertIn('did not settle after W3', log['support_pause']['reason'])
                    self.assertAlmostEqual(clock_at_pause(log) - switched[0], docking.HANDOFF_READY_S, delta=.05)
                elif scenario=='lost_load':
                    self.assertEqual(selected, ['geometry','support'])
                    self.assertIn('did not settle before departure', log['support_pause']['reason'])
                    self.assertAlmostEqual(clock_at_pause(log) - switched[0], docking.HANDOFF_READY_S, delta=.05)
                elif scenario=='stop_ramp':
                    self.assertEqual(selected, ['geometry','support'],log.get('support_pause'))
                    np.testing.assert_allclose(log['support_pause']['gravity_nm'],[c[4] for c in interrupted[0]])
                else:
                    self.assertNotIn('support_pause',log, str(log.get('support_pause')))
                    w3_status = 'passed' if scenario=='passing' else 'settled'
                    self.assertEqual(selected, ['geometry','support','support','geometry'])
                    self.assertEqual(len(log['dock_waits']),6)
                    if scenario=='slow_load':
                        w3 = base['tool_changes'][0]['load_transfer']
                        held = [r['wall_time'] for r in log['samples']
                                if w3['start']-1e-6 <= r['trajectory_time'] <= w3['end']+1e-6]
                        self.assertGreater(held[-1]-held[0], .55)
                        self.assertLess(held[-1]-held[0], .8)
                    self.assertEqual([w['status'] for w in log['dock_waits']],
                                     ['settled', w3_status, 'settled', w3_status, 'settled', 'settled'])
                    # W4 and W1 switch nothing, so the arm checks them without resting there.
                    passed = [w['wait_seconds'] for w in log['dock_waits'] if w['action']=='arrival']
                    self.assertEqual(len(passed), 2)
                    self.assertLess(max(passed), .1)
                    self.assertTrue(any(row.get('support_index')!=row.get('tool_index') for row in log['samples']))
                    self.assertTrue(any('dock_cross_m' in row for row in log['samples']))
