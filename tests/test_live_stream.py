"""Live queue planning and execution in the jog stream (no hardware, fake planners)."""
import threading
import time
import unittest
from collections import deque

import numpy as np

from rebot_planner.jog import (plan_jog, sample_piece, extrema, live_limits, backoff_target,
                               LiveMoveRejected, LIVE_DEVIATION_M, JOG_LIMITS, BACKOFF_LIMITS,
                               BACKOFF_BODY_M, BACKOFF_TCP_RATE, PEAKS)
from rebot_planner.jog_stream import JogStream, INPUT_TIMEOUT, live_items
from rebot_planner.model import HOME, RobotModel
from rebot_planner.planning_worker import PlanningWorker
from tests.test_hardware import ClearModel


def rest(q):
    return [list(q), [0.] * 7, [0.] * 7, [0.] * 7]


def live_payload(live, q=HOME, tool='gripper'):
    return {'jog_stream': True, 'tool': tool, 'obstacles': [], 'state': rest(q), 'direction': {},
            'jog_speed': 1., 'live': live}


def target(*delta):
    q = np.array(HOME, dtype=float)
    q[:len(delta)] += delta
    return q.tolist()


def pieces_of(move):
    return [segment['piece'] for segment in move['segments']]


class LivePlanner:
    """In-process stand-in for PlanningWorker (same plan_jog code)."""
    def __init__(self, model, tool='gripper'):
        self.model = model
        self.model.tool = tool
        self.reject = set()
        self.calls = []

    def plan(self, data, measured, **kwargs):
        if kwargs.get('check_state'):
            kwargs['check_state']()
        if 'live' in data:
            self.calls.append(data['live']['kind'])
            if data['live']['kind'] in self.reject:
                raise LiveMoveRejected('Test rejection')
        return plan_jog(data, self.model)

    def close(self):
        pass


class RealModel:
    model = None

    @classmethod
    def get(cls):
        if cls.model is None:
            cls.model = RobotModel()
        return cls.model


def sample_move(move, t):
    for piece in pieces_of(move):
        if t <= piece['start'] + piece['span'] + 1e-12:
            return sample_piece(piece, t - piece['start'])[0]
    return np.asarray(move['end'], dtype=float)


def check_move(test, move, limits, start, end):
    pieces = pieces_of(move)
    for i, piece in enumerate(pieces):
        for order, limit in enumerate(limits, 1):
            test.assertTrue(np.all(np.abs(extrema(piece, order)) <= limit * (1 + 1e-9) + 1e-12), (i, order))
        if i:
            previous = pieces[i - 1]
            np.testing.assert_allclose(sample_piece(previous, previous['span']), sample_piece(piece, 0), atol=1e-8)
    np.testing.assert_allclose(sample_piece(pieces[0], 0)[0], start, atol=1e-12)
    np.testing.assert_allclose(np.asarray(sample_piece(pieces[0], 0)[1:]), 0, atol=1e-12)
    final = sample_piece(pieces[-1], pieces[-1]['span'])
    np.testing.assert_allclose(final[0], end, atol=1e-9)
    np.testing.assert_allclose(np.asarray(final[1:]), 0, atol=1e-8)
    test.assertAlmostEqual(move['duration'], sum(p['span'] for p in pieces))


class LivePlanningTests(unittest.TestCase):
    def test_joint_goto_is_one_bounded_septic_ending_exactly_at_rest(self):
        goal = target(.4, -.3, .2, .1, -.2, .3)
        goal[6] = .01
        for speed in (1., .3, .05):
            move = plan_jog(live_payload({'kind': 'goto', 'q': goal, 'mode': 'joint', 'speed': speed}), ClearModel())
            expected = list(goal)
            expected[6] = HOME[6]  # Gripper fingers keep their commanded travel.
            check_move(self, move, live_limits(speed), HOME, expected)
            self.assertGreaterEqual(move['duration'], .25)
            self.assertEqual(move['end'], expected)
        wingman = plan_jog(live_payload({'kind': 'goto', 'q': goal, 'mode': 'joint', 'speed': 1.},
                                        q=target(), tool='wingman'), ClearModel())
        self.assertEqual(wingman['end'][6], 0.)
        self.assertEqual(wingman['start'][6], 0.)
        tiny = plan_jog(live_payload({'kind': 'goto', 'q': target(1e-5), 'mode': 'joint', 'speed': 1.}), ClearModel())
        self.assertAlmostEqual(tiny['duration'], .25, places=6)
        # Velocity-limited (long) moves take 1/s as long; shorter ones at most that.
        slow = plan_jog(live_payload({'kind': 'goto', 'q': target(1.), 'mode': 'joint', 'speed': .5}), ClearModel())
        fast = plan_jog(live_payload({'kind': 'goto', 'q': target(1.), 'mode': 'joint', 'speed': 1.}), ClearModel())
        self.assertAlmostEqual(fast['duration'], PEAKS[0] * 1. / JOG_LIMITS[0][0], places=6)
        self.assertAlmostEqual(slow['duration'], 2 * fast['duration'], places=6)
        slow = plan_jog(live_payload({'kind': 'goto', 'q': target(.4), 'mode': 'joint', 'speed': .5}), ClearModel())
        fast = plan_jog(live_payload({'kind': 'goto', 'q': target(.4), 'mode': 'joint', 'speed': 1.}), ClearModel())
        self.assertLess(fast['duration'], slow['duration'])
        self.assertLessEqual(slow['duration'], 2 * fast['duration'] + 1e-9)

    def test_live_limits_scale_velocity_acceleration_and_jerk_linearly(self):
        for speed in (1., .5, .3, .05):
            for limit, cap in zip(live_limits(speed), JOG_LIMITS):
                np.testing.assert_allclose(limit, cap * speed, rtol=1e-15)
                self.assertTrue(np.all(limit <= cap))
        np.testing.assert_allclose(BACKOFF_LIMITS, [.5 * cap for cap in JOG_LIMITS], rtol=1e-15)

    def test_invalid_goto_raises_preserved_rejection(self):
        for live in ({'kind': 'goto', 'q': [5.] * 7, 'mode': 'joint', 'speed': 1.},
                     {'kind': 'goto', 'q': target(.1), 'mode': 'curve', 'speed': 1.},
                     {'kind': 'goto', 'q': target(.1), 'mode': 'joint', 'speed': 2.},
                     {'kind': 'nudge', 'delta_m': [.03, 0, 0], 'speed': 1.},
                     {'kind': 'move', 'delta_m': [1.01, 0, 0], 'speed': 1.},
                     {'kind': 'move', 'delta_m': [0, 0, 0], 'speed': 1.}):
            with self.assertRaises(LiveMoveRejected):
                plan_jog(live_payload(live), ClearModel())
        moving = live_payload({'kind': 'goto', 'q': target(.1), 'mode': 'joint', 'speed': 1.})
        moving['state'][1][0] = .1
        with self.assertRaisesRegex(LiveMoveRejected, 'rest'):
            plan_jog(moving, ClearModel())

    def test_item_validation(self):
        good = {'kind': 'goto', 'id': 'a', 'q': target(.1), 'mode': 'joint', 'speed': .5, 'force_n': 10,
                'dwell_s': 1, 'baseline': None}
        # A bare rewind takes the retraced move's own force later; an explicit one is validated.
        self.assertIsNone(live_items([good, {'kind': 'rewind'}], 'gripper')[1]['force_n'])
        self.assertEqual(live_items([{'kind': 'rewind', 'force_n': 7}], 'gripper')[0]['force_n'], 7.)
        self.assertEqual(live_items([{**good, 'force_n': 10}], 'gripper')[0]['force_n'], 10.)
        with self.assertRaises(ValueError):
            live_items([{'kind': 'rewind', 'force_n': 2}], 'gripper')
        for bad in ([], [good] * 61, [{**good, 'id': ''}], [{**good, 'id': 'x' * 65}], [{**good, 'speed': .01}],
                    [{**good, 'force_n': 101}], [{**good, 'dwell_s': 31}], [{**good, 'q': [0] * 6}],
                    [{**good, 'q': [5.] * 7}], [{**good, 'speed': True}], [{**good, 'baseline': []}],
                    [{'kind': 'nudge', 'id': 'n', 'delta_m': [.021, 0, 0], 'speed': .5}], [{'kind': 'jump'}],
                    [{'kind': 'move', 'id': 'm', 'delta_m': [1.001, 0, 0], 'speed': .5}],
                    [{'kind': 'move', 'id': 'm', 'delta_m': [0, 0, 0], 'speed': .5}],
                    [{'kind': 'move', 'id': 'm', 'delta_m': [.1, 0], 'speed': .5}],
                    [{'kind': 'move', 'id': 'm', 'delta_m': [.1, 0, 0], 'speed': .5, 'baseline': []}]):
            with self.assertRaises(ValueError):
                live_items(bad, 'gripper')


class LiveGeometryTests(unittest.TestCase):
    """Line, nudge and back-off use FK/IK from the real model (no collision queries)."""

    @classmethod
    def setUpClass(cls):
        cls.model = RealModel.get()

    def xyz(self, q):
        return np.asarray(self.model.tcp_pose(q)['xyz'])

    def test_line_goto_follows_straight_tcp_line_without_collision_queries(self):
        from unittest.mock import patch
        goal = target(.3, -.2, -.3, .2, .1, -.4)
        with patch.object(self.model, 'collision', side_effect=AssertionError('No collision query')):
            move = plan_jog(live_payload({'kind': 'goto', 'q': goal, 'mode': 'line', 'speed': .5}), self.model)
        expected = list(goal)
        expected[6] = HOME[6]
        check_move(self, move, live_limits(.5), HOME, expected)
        self.assertLessEqual(max(p['span'] for p in pieces_of(move)), .04 + 1e-9)
        p0, p1 = self.xyz(HOME), self.xyz(expected)
        axis = (p1 - p0) / np.linalg.norm(p1 - p0)
        pieces = pieces_of(move)
        worst, fastest, previous = 0., 0., None
        for piece in pieces:
            for t in np.linspace(0, piece['span'], 5):
                q = sample_piece(piece, t)[0]
                x = self.xyz(q)
                worst = max(worst, np.linalg.norm((x - p0) - np.dot(x - p0, axis) * axis))
        self.assertLessEqual(worst, LIVE_DEVIATION_M)
        for t in np.linspace(0, move['duration'], 400):
            index = min(len(pieces) - 1, int(t / pieces[0]['span']))
            x = self.xyz(sample_piece(pieces[index], t - pieces[index]['start'])[0])
            if previous is not None:
                fastest = max(fastest, np.linalg.norm(x - previous[1]) / (t - previous[0]))
            previous = (t, x)
        self.assertLessEqual(fastest, .1 * .5 * 1.05)

    def test_line_rejects_joint_jumps_and_other_configurations(self):
        from unittest.mock import patch
        real = self.model.ik_pose
        goal = target(.1, -.05, -.05)

        def jump(target_pose, seed, *args, **kwargs):
            self.assertFalse(kwargs['check_collision'])
            q = real(target_pose, seed, *args, **kwargs)
            q[0] += .15 if np.allclose(seed, HOME) else 0  # A branch change on the first step.
            return q

        def stay(target_pose, seed, *args, **kwargs):
            q = real(target_pose, seed, *args, **kwargs)
            return q if not np.allclose(target_pose['xyz'], self.xyz(goal)) else [*np.asarray(q[:6]) + .05, q[6]]

        for fake, message in ((jump, 'joint jump.*joint move'), (stay, 'different arm configuration.*joint move')):
            with patch.object(self.model, 'ik_pose', side_effect=fake):
                with self.assertRaisesRegex(LiveMoveRejected, message):
                    plan_jog(live_payload({'kind': 'goto', 'q': goal, 'mode': 'line', 'speed': 1.}), self.model)
        line = plan_jog(live_payload({'kind': 'goto', 'q': goal, 'mode': 'line', 'speed': 1.}), self.model)
        self.assertEqual(line['end'], [*goal[:6], HOME[6]])

    def test_nudge_moves_commanded_tcp_by_delta_with_orientation_held(self):
        from scipy.spatial.transform import Rotation
        start = target(.2, -.1, .1)
        origin = self.model.tcp_pose(start)
        for delta in ([.0001, 0, 0], [0, .001, 0], [0, 0, -.005], [.012, -.01, .015]):
            move = plan_jog(live_payload({'kind': 'nudge', 'delta_m': delta, 'speed': 1.}, q=start), self.model)
            check_move(self, move, live_limits(1.), start, move['end'])
            end = self.model.tcp_pose(move['end'])
            self.assertLess(np.linalg.norm(np.asarray(end['xyz']) - origin['xyz'] - delta), 5e-5, delta)
            turn = Rotation.from_quat(end['quaternion']) * Rotation.from_quat(origin['quaternion']).inv()
            self.assertLess(turn.magnitude(), 1e-3)
            self.assertGreaterEqual(move['duration'], .25)
            self.assertEqual(move['end'][6], start[6])

    def test_move_is_relative_to_wherever_the_arm_rests(self):
        # A taught move (unlike a goto) has no stored pose: the same item from two
        # different rest poses translates each by delta, orientation held.
        from scipy.spatial.transform import Rotation
        delta = [0., .03, -.06]  # Longer than a nudge may be.
        ends = []
        for start in (target(.2, -.1, .1), target(-.15, .05, .15, .1)):
            origin = self.model.tcp_pose(start)
            move = plan_jog(live_payload({'kind': 'move', 'delta_m': delta, 'speed': .5}, q=start), self.model)
            self.assertEqual(move['live']['kind'], 'move')
            check_move(self, move, live_limits(.5), start, move['end'])
            end = self.model.tcp_pose(move['end'])
            self.assertLess(np.linalg.norm(np.asarray(end['xyz']) - origin['xyz'] - delta), 5e-5)
            turn = Rotation.from_quat(end['quaternion']) * Rotation.from_quat(origin['quaternion']).inv()
            self.assertLess(turn.magnitude(), 1e-3)
            ends.append(np.asarray(end['xyz']))
        self.assertGreater(np.linalg.norm(ends[0] - ends[1]), .05)
        self.assertEqual(live_items([{'kind': 'move', 'id': 'm', 'delta_m': delta, 'speed': .5}], 'gripper')[0]
                         ['mode'], 'line')

    def pose(self, q):
        from scipy.spatial.transform import Rotation
        pose = self.model.tcp_pose(q)
        return np.asarray(pose['xyz']), Rotation.from_quat(pose['quaternion'])

    def travel(self, a, b):
        """Tool travel: TCP travel + 50 mm x rotation angle."""
        (pa, ra), (pb, rb) = self.pose(a), self.pose(b)
        return np.linalg.norm(pb - pa) + BACKOFF_BODY_M * (ra.inv() * rb).magnitude()

    def arc_of(self, path):
        return np.r_[0, np.cumsum([self.travel(a, b) for a, b in zip(path, path[1:])])]

    @staticmethod
    def at(path, arc, s):
        index = min(len(path) - 2, int(np.searchsorted(arc, s, side='right')) - 1)
        fraction = (s - arc[index]) / (arc[index + 1] - arc[index])
        return path[index] + fraction * (path[index + 1] - path[index])

    def test_backoff_target_shifts_the_hold_back_along_the_path_by_tool_travel(self):
        path = [np.array(HOME) + s * np.r_[.3, -.2, -.3, .2, .1, -.4, 0] for s in np.linspace(0, .3, 61)]
        arc = self.arc_of(path)
        measured = path[40] + np.r_[.001, -.001, 0, 0, 0, 0, 0]
        goal, info = backoff_target(self.model, [q.tolist() for q in path], measured, .005)
        self.assertAlmostEqual(info['nearest_m'] - info['target_arc_m'], .005, places=9)
        self.assertLess(abs(info['nearest_m'] - arc[40]), .002)
        self.assertAlmostEqual(info['path_m'], arc[-1], places=9)
        # The hold moves by the path's own joint step: deflection at the contact is kept.
        expected = measured + self.at(path, arc, info['target_arc_m']) - self.at(path, arc, info['nearest_m'])
        np.testing.assert_allclose(goal, expected, atol=1e-12)
        self.assertAlmostEqual(self.travel(measured, goal), .005, delta=.0003)
        # The TCP retreats against the local path direction.
        direction = self.xyz(path[41]) - self.xyz(path[39])
        direction /= np.linalg.norm(direction)
        shift = self.xyz(goal) - self.xyz(measured)
        self.assertLess(np.dot(shift, direction), -.8 * np.linalg.norm(shift))
        start, _ = backoff_target(self.model, [q.tolist() for q in path], path[1], .02)
        np.testing.assert_allclose(start, path[0], atol=1e-12)  # Capped at the recorded start.
        with self.assertRaisesRegex(LiveMoveRejected, 'behind the hold'):
            backoff_target(self.model, [q.tolist() for q in path], path[0], .005)
        with self.assertRaisesRegex(LiveMoveRejected, 'did not move'):
            backoff_target(self.model, [path[5].tolist()] * 30, path[5], .005)

    def test_backoff_keeps_lateral_servo_deflection_instead_of_pushing_back_to_the_path(self):
        # A straight commanded line; the measured TCP sits 8 mm off it (servo deflection
        # at an oblique contact). Undoing that offset would press back into the surface.
        start = target(.2, -.1, .1)
        line = plan_jog(live_payload({'kind': 'nudge', 'delta_m': [.02, 0, 0], 'speed': 1.}, q=start), self.model)
        path = [sample_move(line, t) for t in np.linspace(0, line['duration'], 81)]
        on_path = path[60]
        lateral = np.array(self.model.ik_pose({'xyz': (self.xyz(on_path) + [0, 0, -.008]).tolist(),
                                               'quaternion': self.model.tcp_pose(on_path)['quaternion']},
                                              on_path, position_tolerance=1e-6, angular_tolerance=1e-5,
                                              check_collision=False), dtype=float)
        goal, _ = backoff_target(self.model, [q.tolist() for q in path], lateral, .005)
        shift = self.xyz(goal) - self.xyz(lateral)
        self.assertLess(shift[0], -.004)          # Backs off along -X, the reversed path...
        self.assertLess(abs(shift[2]), .0003)      # ...without pulling up toward the commanded line.
        self.assertLess(abs(shift[1]), .0003)

    def test_backoff_never_walks_forward_over_a_reversal(self):
        # Out along +J1 and back over the same joint path within the window; the trip happens
        # on the return leg. The target must never lie further along the tripping direction.
        out = [np.array(target(s)) for s in np.linspace(0, .2, 41)]
        path = out + out[-2::-1][:30]
        final = self.xyz(path[-1]) - self.xyz(path[-2])
        final /= np.linalg.norm(final)
        rng = np.random.default_rng(3)
        for index in range(45, len(path)):
            measured = path[index] + np.r_[0, rng.normal(0, 2e-4, 2), 0, 0, 0, 0]
            goal, info = backoff_target(self.model, [q.tolist() for q in path[:index + 1]], measured, .005)
            self.assertLessEqual(np.dot(self.xyz(goal) - self.xyz(measured), final), 1e-7, index)
            self.assertEqual(info['path_first_index'], 40)  # Cut at the turnaround.
        # Less than 5 mm of travel after the turnaround: backs off only to the turnaround.
        goal, info = backoff_target(self.model, [q.tolist() for q in path[:43]], path[42], .005)
        self.assertAlmostEqual(goal[0], out[-1][0], places=9)

    def test_wrist_rotation_backs_off_by_tool_travel(self):
        turn = [np.array(target(0, 0, 0, 0, 0, s)) for s in np.linspace(0, 1.2, 121)]
        self.assertLess(np.linalg.norm(self.xyz(turn[0]) - self.xyz(turn[-1])), 1e-9)  # TCP on the J6 axis.
        goal, _ = backoff_target(self.model, [q.tolist() for q in turn], turn[-1], .005)
        self.assertAlmostEqual(goal[5] - turn[-1][5], -.005 / BACKOFF_BODY_M, places=6)
        np.testing.assert_allclose(goal[:5], turn[-1][:5], atol=1e-12)
        # A small TCP lever arm: still a bounded back-off, not the whole 4 s window.
        lever = [np.array(target(0, 0, 0, 0, s * .01 / 1.2, s)) for s in np.linspace(0, 1.2, 121)]
        goal, _ = backoff_target(self.model, [q.tolist() for q in lever], lever[-1], .005)
        self.assertLess(abs(goal[5] - lever[-1][5]), .11)
        self.assertGreater(abs(goal[5] - lever[-1][5]), .05)
        self.assertAlmostEqual(self.travel(lever[-1], goal), .005, delta=.0003)

    def test_backoff_move_is_short_and_slow(self):
        path = [np.array(target(s)) for s in np.linspace(0, .3, 61)]
        measured = path[40]
        for millimeters in (1, 5, 20):
            move = plan_jog(live_payload({'kind': 'backoff', 'path': [q.tolist() for q in path],
                                          'measured': measured.tolist(), 'backoff_m': millimeters / 1000},
                                         q=measured), self.model)
            expected = backoff_target(self.model, [q.tolist() for q in path], measured, millimeters / 1000)[0]
            expected[6] = measured[6]
            check_move(self, move, BACKOFF_LIMITS, measured, expected)
            self.assertGreaterEqual(move['duration'], .25)
            if millimeters == 5:
                self.assertLess(move['duration'], .8)  # Well under a second.
            self.assertLess(move['duration'], 3.)
            piece = pieces_of(move)[0]
            times = np.linspace(0, move['duration'], 201)
            positions = np.array([self.xyz(sample_piece(piece, t)[0]) for t in times])
            speed = np.linalg.norm(np.diff(positions, axis=0), axis=1) / np.diff(times)
            self.assertLessEqual(speed.max(), BACKOFF_TCP_RATE * 1.01)
        move = plan_jog(live_payload({'kind': 'backoff', 'path': [q.tolist() for q in path],
                                      'measured': measured.tolist(), 'backoff_m': .005}, q=measured), self.model)
        self.assertEqual(move['live']['kind'], 'backoff')


class StreamHelpers:
    def setUp(self):
        self.sequence = 0

    def make(self, model=None, tool='gripper', start=HOME):
        planner = LivePlanner(model or ClearModel(), tool)
        stream = JogStream(start, tool, [], planner=planner)
        self.addCleanup(stream.close)
        return stream, planner

    def next(self):
        self.sequence += 1
        return self.sequence

    def run_stream(self, stream, until, timeout=10., on_tick=None, keepalive=True):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if keepalive:
                stream.update({}, 1., self.next())
            now = time.monotonic()
            state, stopped = stream.sample(now)
            if on_tick:
                on_tick(now, state, stopped)
            if until():
                return
            time.sleep(.01)
        self.fail(f'Timed out: {stream.live_status()} {stream.status()}')

    def idle(self, stream):
        status = stream.live_status()
        return status['queue']['item_id'] is None and status['mode'] in ('hold', 'halted') and stream.status()['stopped']

    def goto(self, name, q, speed=1., mode='joint', **extra):
        return {'kind': 'goto', 'id': name, 'q': q, 'mode': mode, 'speed': speed, 'force_n': 12., **extra}



class LiveStreamTests(StreamHelpers, unittest.TestCase):
    def test_queue_runs_back_to_back_with_dwell_and_records_each_move(self):
        stream, planner = self.make()
        a, b = target(.15, -.1), target(.15, -.1, .2)
        ticks = []
        self.assertTrue(stream.live_run([self.goto('a', a, dwell_s=.3), self.goto('b', b)], 1., self.next()))
        self.run_stream(stream, lambda: stream.live_status()['queue']['index'] == 2 and self.idle(stream),
                        on_tick=lambda now, state, stopped: ticks.append((now, state[0].copy(), stopped)))
        final = stream.sample(time.monotonic())[0]
        np.testing.assert_allclose(final[0], b, atol=1e-9)
        np.testing.assert_allclose(np.asarray(final[1:]), 0, atol=1e-12)
        self.assertEqual(len(stream.history), 2)
        self.assertEqual(stream.history_cursor, 2)
        events = stream.pop_completed()
        self.assertEqual([(e['item_id'], e['kind'], e['clean'], e['key']['direction']) for e in events],
                         [('a', 'goto', True, 1), ('b', 'goto', True, 1)])
        np.testing.assert_allclose(events[1]['key']['q1'], b, atol=0)
        self.assertEqual(stream.pop_completed(), [])
        self.assertEqual(stream.live_status()['completed_ids'], ['a', 'b'])
        # Dwell: the arm rests at a for at least 0.3 s before moving to b.
        at_a = [t for t, q, _ in ticks if np.allclose(q, a, atol=1e-9)]
        self.assertGreaterEqual(at_a[-1] - at_a[0], .28)
        for (_, p, _), (_, q, _) in zip(ticks, ticks[1:]):
            self.assertLess(np.max(np.abs(q - p)), .05)  # No jumps.
        self.assertEqual(planner.calls, ['goto', 'goto'])

    def test_completions_count_every_clean_goto_including_repeats(self):
        stream, _ = self.make()
        a, b = target(.1), target(.1, .1)
        stream.live_run([self.goto('a', a), self.goto('b', b)], 1., self.next())
        self.run_stream(stream, lambda: stream.live_status()['queue']['index'] == 2 and self.idle(stream))
        self.assertEqual(stream.live_status()['undo_count'], 2)
        # The same item again (a retry from the UI): completed_ids keeps one entry per id,
        # completions record it twice with a new, larger serial.
        stream.live_run([self.goto('a', a)], 1., self.next())
        self.run_stream(stream, lambda: stream.live_status()['queue']['index'] == 1 and self.idle(stream))
        status = stream.live_status()
        self.assertEqual(status['completed_ids'], ['b', 'a'])
        self.assertEqual([(c['item_id'], c['kind']) for c in status['completions']],
                         [('a', 'goto'), ('b', 'goto'), ('a', 'goto')])
        serials = [c['serial'] for c in status['completions']]
        self.assertTrue(all(y > x for x, y in zip(serials, serials[1:])), serials)
        self.assertEqual(status['undo_count'], stream.history_cursor)
        self.assertEqual(status['undo_count'], 3)

    def test_refuses_while_moving_and_rewind_without_history(self):
        stream, _ = self.make()
        with self.assertRaisesRegex(ValueError, 'No recorded movement'):
            stream.live_run([{'kind': 'rewind'}], 1., self.next())
        stream.live_run([self.goto('a', target(.5))], 1., self.next())
        self.run_stream(stream, lambda: not stream.status()['stopped'])
        with self.assertRaisesRegex(ValueError, 'Wait for the arm'):
            stream.live_run([self.goto('b', target(.1))], 1., self.next())
        with self.assertRaisesRegex(ValueError, 'live run'):
            stream.retrace('rewind', 1., self.next())
        self.assertFalse(stream.live_run([self.goto('b', target(.1))], 1., 0))  # Stale sequence.

    def test_rewind_item_retraces_last_move_exactly(self):
        stream, _ = self.make()
        a = target(.2, .1, -.1, .1)
        contexts = []
        stream.live_run([self.goto('a', a, dwell_s=.1), {'kind': 'rewind', 'id': 'back'}], 1., self.next())
        self.run_stream(stream, lambda: stream.live_status()['queue']['index'] == 2 and self.idle(stream),
                        on_tick=lambda now, *_: contexts.append(stream.live_context(now)))
        final = stream.sample(time.monotonic())[0]
        np.testing.assert_allclose(final[0], HOME, atol=1e-9)
        np.testing.assert_allclose(np.asarray(final[1:]), 0, atol=1e-12)
        self.assertEqual(stream.history_cursor, 0)
        self.assertEqual(len(stream.history), 1)  # Redo remains available.
        forward = [c for c in contexts if c and c['kind'] == 'goto']
        backward = [c for c in contexts if c and c['kind'] == 'rewind']
        self.assertTrue(forward and backward)
        self.assertTrue(all(c['direction'] == 1 for c in forward))
        self.assertTrue(all(c['direction'] == -1 for c in backward))
        self.assertEqual(backward[0]['q0'], forward[0]['q0'])
        self.assertEqual(backward[0]['q1'], forward[0]['q1'])
        for series, sign in ((forward, 1), (backward, -1)):
            progress = [c['progress'] for c in series]
            self.assertTrue(all(sign * (b - a) >= -1e-9 for a, b in zip(progress, progress[1:])), progress)
            self.assertGreater(max(progress) - min(progress), .8)
            self.assertEqual(len({c['move_id'] for c in series}), 1)
        self.assertNotEqual(forward[0]['move_id'], backward[0]['move_id'])
        events = stream.pop_completed()
        self.assertEqual([(e['kind'], e['clean'], e['key']['direction']) for e in events],
                         [('goto', True, 1), ('rewind', True, -1)])

    def test_halt_holds_commanded_pose_immediately_and_discards_queue(self):
        stream, _ = self.make()
        stream.live_run([self.goto('a', target(.6)), self.goto('b', HOME)], 1., self.next())
        self.run_stream(stream, lambda: stream.sample(time.monotonic())[0][1][0] > .2)
        now = time.monotonic()
        expected = stream._sample(now)[0][0]
        stream.halt(self.next())
        state, stopped = stream.sample(time.monotonic())
        self.assertTrue(stopped)
        self.assertLess(np.max(np.abs(state[0] - expected)), .02)
        np.testing.assert_allclose(np.asarray(state[1:]), 0)
        held = state[0].copy()
        self.run_stream(stream, lambda: stream.freeze_handled and stream.live_status()['mode'] == 'halted')
        time.sleep(.3)
        for _ in range(10):
            state, stopped = stream.sample(time.monotonic())
            np.testing.assert_allclose(state[0], held, atol=0)
            self.assertTrue(stopped)
        status = stream.live_status()
        self.assertEqual(status['queue']['item_id'], None)
        self.assertIsNone(status['trip'])
        self.assertEqual([(e['item_id'], e['clean']) for e in stream.pop_completed()], [('a', False)])
        self.assertEqual(stream.history, [])
        # A new run starts from the halted pose.
        stream.live_run([self.goto('c', HOME)], 1., self.next())
        self.run_stream(stream, lambda: self.idle(stream) and stream.live_status()['mode'] == 'hold')
        np.testing.assert_allclose(stream.sample(time.monotonic())[0][0], HOME, atol=1e-9)

    def test_freeze_is_lock_free_and_switches_sample_immediately(self):
        stream, _ = self.make()
        stream.live_run([self.goto('a', target(.6))], 1., self.next())
        self.run_stream(stream, lambda: stream.live_context(time.monotonic()) is not None
                        and stream.sample(time.monotonic())[0][1][0] > .1)
        measured = stream._sample(time.monotonic())[0][0] - np.r_[.003, 0, 0, 0, 0, 0, 0]
        locked, release, done = threading.Event(), threading.Event(), threading.Event()
        results = []

        def hold_lock():
            with stream.lock:
                locked.set()
                release.wait(2)

        def can_thread():
            now = time.monotonic()
            stream.freeze(now, measured)  # No trip: hold only.
            results.append(stream.sample(now))
            results.append(stream.live_context(now))
            done.set()

        holder = threading.Thread(target=hold_lock)
        holder.start()
        try:
            self.assertTrue(locked.wait(1))
            threading.Thread(target=can_thread).start()
            self.assertTrue(done.wait(.2), 'freeze/sample/live_context waited for the stream lock')
        finally:
            release.set()
            holder.join(2)
        (q, v, a, j), stopped = results[0]
        self.assertTrue(stopped)
        np.testing.assert_allclose(q, measured, atol=0)
        np.testing.assert_allclose(np.array([v, a, j]), 0)
        self.assertIsNone(results[1])
        self.run_stream(stream, lambda: stream._pending_freeze() is None)
        time.sleep(.2)
        state, stopped = stream.sample(time.monotonic())
        self.assertTrue(stopped)
        np.testing.assert_allclose(state[0], measured, atol=0)
        self.assertEqual(stream.live_status()['mode'], 'hold')
        self.assertIsNone(stream.live_status()['trip'])
        self.assertEqual([e['clean'] for e in stream.pop_completed()], [False])

    def test_trip_latch_survives_keepalives_and_live_run_clears_it(self):
        stream, _ = self.make()
        stream.live_run([self.goto('a', target(.6))], 1., self.next())
        self.run_stream(stream, lambda: stream.sample(time.monotonic())[0][1][0] > .1)
        q = stream._sample(time.monotonic())[0][0]
        stream.freeze(time.monotonic(), q, {'item_id': 'a', 'reason': 'force', 'force_n': 20., 'backoff_mm': 50})
        self.run_stream(stream, lambda: (stream.live_status()['trip'] or {}).get('backoff_done'))
        trip = stream.live_status()['trip']
        self.assertEqual(trip['backoff_mm'], 20.)  # Clamped to 1-20 mm.
        self.assertEqual(trip['reason'], 'force')
        self.assertEqual(trip['item_id'], 'a')
        np.testing.assert_allclose(trip['at_q'], q)
        # ClearModel has no FK, so this back-off is rejected and the arm stays put.
        self.assertIn('failed', trip['backoff_result'])
        for _ in range(20):
            stream.update({}, 1., self.next())
            stream.update({}, .4, self.next())
        self.assertIsNotNone(stream.live_status()['trip'])
        np.testing.assert_allclose(stream.sample(time.monotonic())[0][0], q, atol=0)
        stream.live_run([self.goto('b', HOME)], 1., self.next())
        self.assertIsNone(stream.live_status()['trip'])
        self.run_stream(stream, lambda: self.idle(stream))
        stream.freeze(time.monotonic(), stream._sample(time.monotonic())[0][0], {'reason': 'x'})
        self.run_stream(stream, lambda: stream.live_status()['trip'] is not None)
        stream.update({'j1': .5}, 1., self.next())  # An explicit jog direction acknowledges it too.
        self.assertIsNone(stream.live_status()['trip'])

    def test_input_timeout_stops_queue_with_bounded_stop(self):
        stream, _ = self.make()
        stream.live_run([self.goto('a', target(.8)), self.goto('b', HOME)], 1., self.next())
        self.run_stream(stream, lambda: stream.sample(time.monotonic())[0][1][0] > .2)
        self.run_stream(stream, lambda: stream.status()['error'], keepalive=False, timeout=2)
        self.assertIn('Controller input stopped', stream.status()['error'])
        self.assertIn('Controller input stopped', stream.live_status()['error'])
        self.assertIsNone(stream.live_status()['queue']['item_id'])
        state, stopped = stream._sample(time.monotonic() + 5)  # Committed curve only; records nothing.
        self.assertTrue(stopped)
        np.testing.assert_allclose(np.asarray(state[1:]), 0, atol=1e-9)
        self.assertLess(state[0][0], target(.8)[0] - .01)  # Never finished the goto.
        self.run_stream(stream, lambda: self.idle(stream) and stream.recording is None)
        self.assertEqual([(e['item_id'], e['clean']) for e in stream.pop_completed()], [('a', False)])
        # The interrupted goto keeps its recorded path and stop: rewind works.
        self.assertEqual(stream.history_cursor, 1)
        stream.live_run([{'kind': 'rewind'}], 1., self.next())
        self.run_stream(stream, lambda: stream.live_status()['queue']['index'] == 1 and self.idle(stream))
        np.testing.assert_allclose(stream.sample(time.monotonic())[0][0], HOME, atol=1e-8)

    def test_planner_rejection_stops_queue_and_stream_keeps_working(self):
        stream, planner = self.make()
        planner.reject = {'nudge'}
        stream.live_run([{'kind': 'nudge', 'id': 'n', 'delta_m': [.001, 0, 0], 'speed': .5},
                         self.goto('a', target(.1))], 1., self.next())
        self.run_stream(stream, lambda: stream.live_status()['error'])
        self.assertIn('Test rejection', stream.live_status()['error'])
        self.assertEqual(planner.calls, ['nudge'])
        np.testing.assert_allclose(stream.sample(time.monotonic())[0][0], HOME, atol=0)
        stream.live_run([self.goto('a', target(.1))], 1., self.next())
        self.assertEqual(stream.live_status()['error'], '')
        self.run_stream(stream, lambda: self.idle(stream) and stream.live_status()['queue']['index'] == 1)
        np.testing.assert_allclose(stream.sample(time.monotonic())[0][0], target(.1), atol=1e-9)

    def test_reanchor_requires_rest_and_clears_history(self):
        stream, _ = self.make()
        stream.live_run([self.goto('a', target(.1))], 1., self.next())
        self.run_stream(stream, lambda: not stream.status()['stopped'])
        with self.assertRaises(ValueError):
            stream.reanchor(target(.2))
        self.run_stream(stream, lambda: self.idle(stream) and stream.live_status()['queue']['index'] == 1)
        self.assertEqual(len(stream.history), 1)
        stream.reanchor(target(.3))
        self.assertEqual(stream.history, [])
        state, stopped = stream.sample(time.monotonic())
        self.assertTrue(stopped)
        np.testing.assert_allclose(state[0], target(.3), atol=0)


class LiveStreamFixTests(StreamHelpers, unittest.TestCase):
    def test_interrupted_live_move_keeps_its_guard_context_while_stopping(self):
        stream, _ = self.make()
        stream.live_run([self.goto('a', target(.8), force_n=3.)], 1., self.next())
        self.run_stream(stream, lambda: stream.sample(time.monotonic())[0][1][0] > .3)
        ticks = []
        # Keepalives stop: the deadman interrupts the goto, and a stop is spliced.
        self.run_stream(stream, lambda: bool(ticks) and ticks[-1][2] and stream.replay is None, keepalive=False,
                        on_tick=lambda now, state, stopped: ticks.append(
                            (stream.live_context(now), stream.replay is None, stopped)))
        self.assertIn('Controller input stopped', stream.status()['error'])
        moving = [(context, interrupted) for context, interrupted, stopped in ticks if not stopped]
        self.assertGreater(sum(interrupted for _, interrupted in moving), 5)
        self.assertTrue(all(context is not None for context, _ in moving), [c for c, _ in moving])
        self.assertEqual({(c['move_id'], c['kind'], c['force_n']) for c, _ in moving},
                         {(moving[0][0]['move_id'], 'goto', 3.)})
        progress = [c['progress'] for c, _ in moving]
        self.assertTrue(all(b >= a - 1e-12 for a, b in zip(progress, progress[1:])), progress)
        self.assertLess(progress[-1], 1.)

    def install_append_hook(self, stream, hook):
        class Approved(deque):
            def append(self, entry):
                super().append(entry)
                hook(entry)
        stream.approved = Approved(stream.approved, maxlen=stream.approved.maxlen)

    def test_halt_drops_a_first_chunk_spliced_ahead_of_time(self):
        stream, _ = self.make()
        a = target(.2)
        stream.live_run([self.goto('a', a)], 1., self.next())
        self.run_stream(stream, lambda: self.idle(stream) and stream.live_status()['queue']['index'] == 1
                        and stream.recording is None)
        self.assertEqual(len(stream.history), 1)
        halted = []

        def halt_on_first_chunk(entry):
            # Runs in the worker under the stream lock right after the at-rest splice
            # (join = now + 20 ms): exactly where a racing halt request waits for the lock.
            if not halted and entry[0] > time.monotonic():
                halted.append(entry[0])
                stream.halt(10**6)
        self.install_append_hook(stream, halt_on_first_chunk)
        stream.live_run([self.goto('b', target(.5))], 1., self.next())
        self.run_stream(stream, lambda: halted and stream.live_status()['mode'] == 'halted')
        self.assertEqual(len(halted), 1)
        now = time.monotonic()
        self.assertFalse([at for at, _ in stream.timeline if at > now])
        self.assertIsNone(stream.frozen)  # Nothing had started: nothing to freeze.
        deadline = time.monotonic() + .3
        while time.monotonic() < deadline:
            state, stopped = stream.sample(time.monotonic())
            np.testing.assert_allclose(state[0], a, atol=0)
            time.sleep(.01)
        self.assertEqual((len(stream.history), stream.history_cursor), (1, 1))
        self.assertEqual([(e['item_id'], e['clean']) for e in stream.pop_completed()], [('a', True), ('b', False)])
        # History still ends where the arm is: rewinding works.
        self.sequence = 10**6
        stream.live_run([{'kind': 'rewind'}], 1., self.next())
        self.run_stream(stream, lambda: stream.live_status()['queue']['index'] == 1 and self.idle(stream))
        self.assertEqual(stream.live_status()['error'], '')
        np.testing.assert_allclose(stream.sample(time.monotonic())[0][0], HOME, atol=1e-9)

    def test_halt_supersedes_a_trip_published_inside_its_window(self):
        stream, planner = self.make()
        stream.live_run([self.goto('a', target(.2))], 1., self.next())
        self.run_stream(stream, lambda: self.idle(stream) and stream.live_status()['queue']['index'] == 1)
        measured = stream._sample(time.monotonic())[0][0] - np.r_[.001, 0, 0, 0, 0, 0, 0]
        original = stream._sample

        def racing(now):
            if threading.current_thread() is threading.main_thread():
                del stream._sample  # Once: the CAN thread publishes a trip mid-halt.
                stream.freeze(now, measured, {'item_id': 'a', 'reason': 'force'})
            return original(now)
        stream._sample = racing
        stream.halt(self.next())
        self.run_stream(stream, lambda: stream._pending_freeze() is None)
        time.sleep(.2)
        status = stream.live_status()
        self.assertEqual(status['mode'], 'halted')
        self.assertIsNone(status['trip'])
        self.assertIsNone(stream.backoff_job)
        self.assertEqual(stream.frozen[4], 'halt')
        self.assertEqual(planner.calls, ['goto'])
        np.testing.assert_allclose(stream.sample(time.monotonic())[0][0], measured, atol=0)

    def test_final_chunk_cut_short_by_a_worker_stall_is_not_a_clean_completion(self):
        stream, planner = self.make()
        armed, stalled = [], []

        class Stall(threading.Event):
            def wait(event, timeout=None):
                if armed and not stalled and threading.current_thread().name == 'rebot-jog-planning':
                    stalled.append(time.monotonic())
                    time.sleep(.3)  # A residual GIL/scheduling stall of the jog worker only.
                return super().wait(timeout)
        stream.closed = Stall()

        def arm(entry):
            replay = stream.replay
            if replay is not None and not replay['complete'] and replay['ends'] - entry[0] < .15:
                armed.append(entry[0])
        self.install_append_hook(stream, arm)
        stream.live_run([self.goto('a', target(.3)), self.goto('b', HOME)], 1., self.next())
        self.run_stream(stream, lambda: stalled and self.idle(stream) and stream.recording is None)
        self.assertIn('stopped short', stream.live_status()['error'])
        self.assertEqual([(e['item_id'], e['clean']) for e in stream.pop_completed()], [('a', False)])
        self.assertEqual(stream.live_status()['completed_ids'], [])
        self.assertEqual(planner.calls, ['goto'])  # The queue did not advance to 'b'.
        self.assertEqual(len(stream.history), 1)  # The executed path stays retraceable.

    def test_rewind_is_guarded_at_the_retraced_moves_force(self):
        stream, _ = self.make()
        for force, rewind, expected in ((40., {'kind': 'rewind'}, 40.), (40., {'kind': 'rewind', 'force_n': 5}, 5.)):
            contexts = []
            stream.live_run([self.goto('a', target(.2), force_n=force, dwell_s=.05), rewind], 1., self.next())
            self.run_stream(stream, lambda: stream.live_status()['queue']['index'] == 2 and self.idle(stream),
                            on_tick=lambda now, *_: contexts.append(stream.live_context(now)))
            self.assertEqual({(c['kind'], c['force_n']) for c in contexts if c},
                             {('goto', force), ('rewind', expected)})


class LiveBackoffTests(StreamHelpers, unittest.TestCase):
    """Back-off along the recorded commanded path (real FK, in-process planner)."""

    @classmethod
    def setUpClass(cls):
        cls.model = RealModel.get()

    def test_trip_backs_off_along_recorded_path_then_holds(self):
        stream, planner = self.make(self.model)
        goal = target(.3, -.2, -.3, .2, .1, -.4)
        goal[6] = HOME[6]
        contexts, ticks = [], []
        stream.live_run([self.goto('a', goal, speed=.5, mode='line', force_n=9.), self.goto('b', HOME)],
                        1., self.next())
        self.run_stream(stream, lambda: stream._sample(time.monotonic())[0][0][0] > .12,
                        on_tick=lambda now, state, stopped: ticks.append(state[0].copy()))
        commanded = stream._sample(time.monotonic())[0][0]
        measured = commanded - np.r_[.004, 0, .002, 0, 0, 0, 0]
        unlocked = []
        sample_path = stream._sample_path

        def probe(segments, times):
            # The executed path is sampled outside the stream lock (never stalls CAN through it).
            def try_lock():
                if stream.lock.acquire(blocking=False):
                    stream.lock.release()
                    unlocked.append(True)
                else:
                    unlocked.append(False)
            checker = threading.Thread(target=try_lock)
            checker.start()
            checker.join(1)
            return sample_path(segments, times)
        stream._sample_path = probe
        stream.freeze(time.monotonic(), measured, {'item_id': 'a', 'reason': 'force', 'force_n': 18.,
                                                   'backoff_mm': 5})
        self.assertTrue(stream.sample(time.monotonic())[1])
        self.run_stream(stream, lambda: (stream.live_status()['trip'] or {}).get('backoff_done')
                        and stream.status()['stopped'],
                        on_tick=lambda now, *_: contexts.append(stream.live_context(now)))
        trip = stream.live_status()['trip']
        self.assertEqual(trip['backoff_result'], 'done')
        # The tool travel the back-off planned (its reach), rounded to 0.1 mm for the UI.
        self.assertAlmostEqual(trip['backoff_moved_mm'], 5., delta=.5)
        self.assertEqual(trip['backoff_moved_mm'], round(trip['backoff_moved_mm'], 1))
        self.assertEqual(stream.live_status()['mode'], 'hold')
        self.assertEqual(planner.calls, ['goto', 'backoff'])  # Never resumes 'b'.
        state, stopped = stream.sample(time.monotonic())
        self.assertTrue(stopped)
        np.testing.assert_allclose(np.asarray(state[1:]), 0, atol=1e-12)
        final = state[0]
        self.assertEqual(unlocked, [True])
        # The hold moved back from the measured point along the executed straight line by
        # 5 mm of tool travel (TCP share of it; the line also turns the tool).
        from scipy.spatial.transform import Rotation
        xyz = lambda q: np.asarray(self.model.tcp_pose(q)['xyz'])
        turn = lambda q: Rotation.from_quat(self.model.tcp_pose(q)['quaternion'])
        p0, p1 = xyz(HOME), xyz(goal)
        length = np.linalg.norm(p1 - p0)
        axis = (p1 - p0) / length
        angle = (turn(HOME).inv() * turn(goal)).magnitude()
        shift = xyz(final) - xyz(measured)
        self.assertAlmostEqual(-np.dot(shift, axis), .005 * length / (length + BACKOFF_BODY_M * angle), delta=.0005)
        self.assertLess(np.linalg.norm(shift - np.dot(shift, axis) * axis), .0005)
        backoff = [c for c in contexts if c and c['kind'] == 'backoff']
        self.assertTrue(backoff)
        self.assertTrue(all(c['direction'] == 1 and c['item_id'] == 'a' and c['force_n'] == 9. for c in backoff))
        progress = [c['progress'] for c in backoff]
        self.assertTrue(all(b >= a - 1e-9 for a, b in zip(progress, progress[1:])))
        events = stream.pop_completed()
        self.assertEqual([(e['kind'], e['clean']) for e in events], [('goto', False), ('backoff', True)])
        self.assertEqual(stream.history, [])  # The hold is off the retained curves.
        time.sleep(.3)
        np.testing.assert_allclose(stream.sample(time.monotonic())[0][0], final, atol=0)

    def test_freeze_during_backoff_ends_motion_without_another_backoff(self):
        stream, planner = self.make(self.model)
        stream.live_run([self.goto('a', target(.3, -.2), speed=1.)], 1., self.next())
        self.run_stream(stream, lambda: stream._sample(time.monotonic())[0][0][0] > .15)
        q = stream._sample(time.monotonic())[0][0]
        stream.freeze(time.monotonic(), q, {'item_id': 'a', 'reason': 'force', 'backoff_mm': 10})
        self.run_stream(stream, lambda: stream.live_context(time.monotonic()) is not None
                        and stream.live_context(time.monotonic())['kind'] == 'backoff')
        again = stream._sample(time.monotonic())[0][0]
        stream.freeze(time.monotonic(), again, {'item_id': 'a', 'reason': 'force during back-off'})
        self.run_stream(stream, lambda: stream._pending_freeze() is None and stream.status()['stopped'])
        time.sleep(.2)
        np.testing.assert_allclose(stream.sample(time.monotonic())[0][0], again, atol=0)
        trip = stream.live_status()['trip']
        self.assertEqual(trip['reason'], 'force during back-off')
        self.assertTrue(trip['backoff_done'])
        self.assertIn('skipped', trip['backoff_result'])
        self.assertEqual(planner.calls, ['goto', 'backoff'])
        self.assertEqual([(e['kind'], e['clean']) for e in stream.pop_completed()],
                         [('goto', False), ('backoff', False)])


    def test_direction_held_through_a_trip_must_be_released_before_jogging_again(self):
        stream, planner = self.make(self.model)
        held, refused = {'j1': 1.}, []

        def renew():
            try:
                stream.update(held, .5, self.next())
            except ValueError as exc:
                refused.append(str(exc))
        stream.update(held, .5, self.next())
        deadline = time.monotonic() + 5
        while stream.sample(time.monotonic())[0][1][0] < .1:
            self.assertLess(time.monotonic(), deadline)
            renew()
            time.sleep(.01)
        q = stream._sample(time.monotonic())[0][0]
        stream.freeze(time.monotonic(), q, {'reason': 'force', 'backoff_mm': 5})
        positions = []
        deadline = time.monotonic() + 5
        while not ((stream.live_status()['trip'] or {}).get('backoff_done') and stream.status()['stopped']):
            self.assertLess(time.monotonic(), deadline, stream.live_status())
            renew()  # The operator keeps holding +J1 at 10 Hz+.
            positions.append(stream.sample(time.monotonic())[0][0][0])
            time.sleep(.01)
        trip = stream.live_status()['trip']
        self.assertEqual(trip['backoff_result'], 'done')
        self.assertTrue(refused and all('tripped while jogging' in text for text in refused), refused)
        self.assertLessEqual(max(positions), q[0] + 1e-12)
        self.assertLess(stream.sample(time.monotonic())[0][0][0], q[0] - 1e-3)  # Backed off.
        self.assertEqual(planner.calls, ['backoff'])
        stream.update({}, .5, self.next())  # Release.
        self.assertFalse(stream.status()['neutral_required'])
        self.assertIsNotNone(stream.live_status()['trip'])
        stream.update(held, .5, self.next())  # A fresh press acknowledges the trip.
        self.assertIsNone(stream.live_status()['trip'])
        stream.update({}, .5, self.next())

    def slow_backoff(self, planner):
        entered, release = threading.Event(), threading.Event()
        plan = planner.plan

        def slow(data, measured, **kwargs):
            if data.get('live', {}).get('kind') == 'backoff':
                entered.set()
                release.wait(3)
            return plan(data, measured, **kwargs)
        planner.plan = slow
        return entered, release

    def test_cancel_or_jog_during_backoff_planning_stops_the_backoff(self):
        for action in ('cancel', 'jog'):
            with self.subTest(action=action):
                stream, planner = self.make(self.model)
                entered, release = self.slow_backoff(planner)
                stream.live_run([self.goto('a', target(.3, -.2))], 1., self.next())
                self.run_stream(stream, lambda: stream._sample(time.monotonic())[0][0][0] > .12)
                q = stream._sample(time.monotonic())[0][0]
                stream.freeze(time.monotonic(), q, {'item_id': 'a', 'reason': 'force'})
                self.run_stream(stream, entered.is_set)
                if action == 'cancel':
                    stream.update({}, 1., self.next(), cancel=True)
                else:
                    stream.update({'j2': .5}, 1., self.next())
                    stream.update({}, 1., self.next())
                release.set()
                self.run_stream(stream, lambda: not stream.planning and stream.status()['stopped']
                                and stream.recording is None)
                time.sleep(.2)
                status = stream.live_status()
                self.assertEqual(status['mode'], 'hold')
                if action == 'cancel':
                    self.assertTrue(status['trip']['backoff_result'].startswith('interrupted'), status['trip'])
                    np.testing.assert_allclose(stream.sample(time.monotonic())[0][0], q, atol=0)
                else:
                    self.assertIsNone(status['trip'])  # The fresh press acknowledged it.
                self.assertNotIn('backoff', [e['kind'] for e in stream.pop_completed()])
                self.assertTrue(stream.live_run([self.goto('b', target(.1))], 1., self.next()))

    # -- Back-off along the approach history (nudges), rewinds and closed streams ------

    def xyz(self, q):
        return np.asarray(self.model.tcp_pose(q)['xyz'])

    @staticmethod
    def nudge(name, dx_mm):
        return {'kind': 'nudge', 'id': name, 'delta_m': [dx_mm / 1000, 0., 0.], 'speed': .3, 'force_n': 15.}

    def nudges_then_trip(self, steps, executed_mm):
        """Run 1 mm-class nudges as separate live runs (arrow keys), then trip once the last
        one has executed `executed_mm` (0: on its first executed tick). Returns positions."""
        stream, planner = self.make(self.model)
        start = self.xyz(stream._sample(time.monotonic())[0][0])
        for i, dx in enumerate(steps[:-1]):
            name = f'n{i}'
            stream.live_run([self.nudge(name, dx)], 1., self.next())
            self.run_stream(stream, lambda: self.idle(stream) and name in stream.live_status()['completed_ids'])
        self.assertEqual(stream.history_cursor, len(steps) - 1)  # Each nudge is its own history move.
        before = self.xyz(stream._sample(time.monotonic())[0][0])
        stream.live_run([self.nudge('last', steps[-1])], 1., self.next())
        if executed_mm:
            self.run_stream(stream, lambda: np.linalg.norm(
                self.xyz(stream._sample(time.monotonic())[0][0]) - before) > executed_mm / 1000)
        else:
            self.run_stream(stream, lambda: (c := stream.live_context(time.monotonic())) is not None
                            and c['kind'] == 'nudge')
        q = stream._sample(time.monotonic())[0][0].copy()
        stream.freeze(time.monotonic(), q, {'item_id': 'last', 'reason': 'force', 'backoff_mm': 5})
        self.run_stream(stream, lambda: (stream.live_status()['trip'] or {}).get('backoff_done')
                        and stream.status()['stopped'])
        final = stream.sample(time.monotonic())[0][0]
        self.assertEqual(planner.calls[-1], 'backoff')
        return stream.live_status()['trip'], start, before, self.xyz(q), self.xyz(final)

    def test_trip_mid_nudge_backs_off_along_the_earlier_nudges(self):
        trip, start, _, at, final = self.nudges_then_trip([1., 1., 1.], .5)
        self.assertEqual(trip['backoff_result'], 'done')
        approach = np.linalg.norm(at - start)  # About 2.5 mm, less than the 5 mm setting.
        self.assertGreater(approach, .002)
        # Capped at the start of the retained history, not at the start of the last nudge.
        self.assertAlmostEqual(np.linalg.norm(final - at), approach, delta=2e-4)
        self.assertLess(np.linalg.norm(final - start), 2e-4)
        self.assertAlmostEqual(trip['backoff_moved_mm'], approach * 1000, delta=.2)

    def test_trip_on_the_first_tick_of_a_nudge_backs_off_the_full_distance(self):
        trip, start, before, at, final = self.nudges_then_trip([1.] * 6, 0)
        self.assertEqual(trip['backoff_result'], 'done')
        self.assertLess(np.linalg.norm(at - before), 2e-4)  # Almost nothing of this nudge executed.
        self.assertAlmostEqual(np.linalg.norm(final - at), .005, delta=3e-4)
        self.assertLess(final[0], at[0])  # Back along -X, the way the nudges came.
        self.assertAlmostEqual(trip['backoff_moved_mm'], 5., delta=.3)

    def test_nudge_backoff_stops_at_the_turnaround(self):
        trip, _, before, at, final = self.nudges_then_trip([1., 1., -1.], .5)
        self.assertEqual(trip['backoff_result'], 'done')
        # Retreats along the -X nudge only (toward +X), never past where X turned around.
        self.assertGreater(final[0], at[0] + 1e-4)
        self.assertLessEqual(final[0], before[0] + 2e-5)
        self.assertLess(np.linalg.norm(final - at), np.linalg.norm(before - at) + 2e-5)

    def _trip_during_rewind(self, via_retrace):
        stream, planner = self.make(self.model)
        a = target(.3, -.2)
        if via_retrace:
            stream.live_run([self.goto('a', a)], 1., self.next())
            self.run_stream(stream, lambda: stream.live_status()['queue']['index'] == 1 and self.idle(stream))
            stream.retrace('rewind', 1., self.next())
            moving_back = lambda: (stream.replay is not None and stream.replay['action'] == 'rewind'
                                   and stream._sample(time.monotonic())[0][0][0] < HOME[0] + .2)
        else:
            stream.live_run([self.goto('a', a), {'kind': 'rewind'}], 1., self.next())
            moving_back = lambda: ((c := stream.live_context(time.monotonic())) is not None
                                   and c['kind'] == 'rewind' and c['progress'] < .7)
        self.run_stream(stream, moving_back)
        state = stream._sample(time.monotonic())[0]
        q = state[0].copy()
        self.assertLess(state[1][0], 0)  # Rewinding: J1 is decreasing.
        stream.freeze(time.monotonic(), q, {'item_id': 'a', 'reason': 'force', 'backoff_mm': 5})
        self.run_stream(stream, lambda: (stream.live_status()['trip'] or {}).get('backoff_done')
                        and stream.status()['stopped'])
        trip = stream.live_status()['trip']
        final = stream.sample(time.monotonic())[0][0]
        self.assertEqual(trip['backoff_result'], 'done')
        self.assertGreater(final[0], q[0] + 1e-4)  # Forward along the original goto, away from the obstacle.
        self.assertLessEqual(final[0], a[0] + 1e-9)
        self.assertAlmostEqual(trip['backoff_moved_mm'], 5., delta=.5)
        self.assertEqual(planner.calls, ['goto', 'backoff'])

    def test_trip_during_rewind_item_backs_off_along_the_original_direction(self):
        self._trip_during_rewind(False)

    def test_trip_during_operator_back_backs_off_along_the_original_direction(self):
        self._trip_during_rewind(True)

    def test_closing_the_stream_interrupts_a_backoff_or_live_move(self):
        """A powered hold closes the stream: its virtual timeline must not report a back-off
        'done' or a clean completion the arm did not execute."""
        stream, planner = self.make(self.model)
        stream.live_run([self.goto('a', target(.3, -.2))], 1., self.next())
        self.run_stream(stream, lambda: stream._sample(time.monotonic())[0][0][0] > .12)
        q = stream._sample(time.monotonic())[0][0]
        stream.freeze(time.monotonic(), q, {'item_id': 'a', 'reason': 'force', 'backoff_mm': 10})
        self.run_stream(stream, lambda: (c := stream.live_context(time.monotonic())) is not None
                        and c['kind'] == 'backoff')
        stream.close(wait=False, reason='Stopped by operator')
        stream.thread.join(3)
        self.assertFalse(stream.thread.is_alive())
        time.sleep(.8)  # Past the virtual back-off's end.
        trip = stream.live_status()['trip']
        self.assertEqual(trip['backoff_result'], 'interrupted: Stopped by operator')
        self.assertTrue(trip['backoff_done'])
        self.assertNotIn('backoff_moved_mm', trip)
        self.assertEqual(stream.live_status()['mode'], 'hold')
        self.assertEqual([(e['kind'], e['clean']) for e in stream.pop_completed()],
                         [('goto', False), ('backoff', False)])

        stream, planner = self.make(self.model)
        stream.live_run([self.goto('a', target(.3, -.2)), self.goto('b', HOME)], 1., self.next())
        self.run_stream(stream, lambda: stream._sample(time.monotonic())[0][0][0] > .05)
        stream.close(wait=False, reason='Stopped by operator')
        stream.thread.join(3)
        time.sleep(.8)
        status = stream.live_status()
        self.assertEqual(status['completed_ids'], [])
        self.assertEqual(status['completions'], [])
        self.assertEqual(status['error'], 'Stopped by operator')
        self.assertEqual((status['mode'], status['queue']['item_id']), ('hold', None))
        self.assertEqual([(e['item_id'], e['clean']) for e in stream.pop_completed()], [('a', False)])
        self.assertEqual(planner.calls, ['goto'])


class LiveDwellTests(StreamHelpers, unittest.TestCase):
    def test_a_finished_step_reports_dwell_not_moving(self):
        stream, _ = self.make()
        a, b = target(.1), target(.1, .1)
        seen = []
        stream.live_run([self.goto('a', a, dwell_s=.4), self.goto('b', b)], 1., self.next())
        self.run_stream(stream, lambda: stream.live_status()['queue']['index'] == 2 and self.idle(stream),
                        on_tick=lambda *_: seen.append(stream.live_status()))
        after_a = [(s['mode'], s['queue']['item_id']) for s in seen
                   if 'a' in s['completed_ids'] and 'b' not in s['completed_ids']]
        self.assertIn(('dwell', 'a'), after_a)
        # The completion of 'a' is never reported with 'moving' until 'b' starts.
        first_b = next(i for i, (_, item) in enumerate(after_a) if item == 'b')
        self.assertTrue(all(mode == 'dwell' for mode, _ in after_a[:first_b]), after_a)
        self.assertEqual(after_a[first_b][0], 'moving')
        # A last step with a dwell: 'dwell', then 'hold' with the queue dropped.
        seen.clear()
        stream.live_run([self.goto('c', a, dwell_s=.3)], 1., self.next())
        self.run_stream(stream, lambda: stream.live_status()['queue']['index'] == 1 and self.idle(stream),
                        on_tick=lambda *_: seen.append(stream.live_status()))
        after_c = [s['mode'] for s in seen if 'c' in s['completed_ids']]
        self.assertEqual(after_c[0], 'dwell')
        self.assertNotIn('moving', after_c)
        self.assertEqual(after_c[-1], 'hold')
        self.assertEqual(stream.live_mode, 'hold')


class LiveWorkerTests(unittest.TestCase):
    def test_rejected_live_move_keeps_the_warm_worker(self):
        worker = PlanningWorker()
        self.addCleanup(worker.close)
        good = live_payload({'kind': 'goto', 'q': target(.1), 'mode': 'joint', 'speed': 1.})
        first = worker.plan(good, HOME, timeout=20)
        self.assertEqual(first['end'][:6], target(.1)[:6])
        process = worker.process
        for live in ({'kind': 'goto', 'q': [5.] * 7, 'mode': 'joint', 'speed': 1.},
                     {'kind': 'nudge', 'delta_m': [0, 0, .5], 'speed': 1.}):
            with self.assertRaises(LiveMoveRejected):
                worker.plan(live_payload(live), HOME, timeout=20)
            self.assertIs(worker.process, process)
            self.assertTrue(process.is_alive())
        nudge = worker.plan(live_payload({'kind': 'nudge', 'delta_m': [0, 0, .002], 'speed': 1.}), HOME, timeout=20)
        self.assertIs(worker.process, process)
        self.assertGreater(nudge['duration'], .2)


if __name__ == '__main__':
    unittest.main()
