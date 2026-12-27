import time
import unittest
import numpy as np
from rebot_planner.collision_monitor import CollisionMonitor, CollisionMonitorError, _ModelWorker
from rebot_planner.collision_monitor import GravityPoseLag, pose_lag
from rebot_planner.model import HOME


class CollisionMonitorTests(unittest.TestCase):
    def test_wingman_worker_tolerates_shallow_contact_but_blocks_deeper_contact(self):
        q = [0.036389431450515985, -0.007925568672362715, -0.010482193101779558,
             0.0008436493517365307, -0.012578641122672707, -2.670624751597643, 0.0]
        monitor = CollisionMonitor([], lambda: None, tool="wingman")
        try:
            monitor.initial(q, lambda: None)  # About 0.045 mm modeled overlap.
            q[4] -= .02
            monitor.check(q)  # About 0.305 mm; same tolerance during live checks.
            monitor.collision._wait(5, lambda: None)
            monitor.collision.pending_since = None
            q[4] -= .08
            monitor.check(q)  # About 1.205 mm; retained pair must still block.
            with self.assertRaisesRegex(CollisionMonitorError, "link2 / link5") as caught:
                monitor.collision._wait(5, lambda: None)
            self.assertEqual(caught.exception.pose, q)
        finally:
            monitor.close()

    def test_recorded_restart_pose_is_clear_with_corrected_geometry(self):
        q = [0.01840776950120926, -0.0023009711876511574, -0.00882038939744234,
             0.04065198823809624, -0.023777451366186142, -0.0003834952076431364,
             0.0017249143525222496]
        monitor = CollisionMonitor([], lambda: None)
        try:
            monitor.initial(q, lambda: None)
        finally:
            monitor.close()

    def test_folded_reference_passes_but_intersection_fault_keeps_checked_pose(self):
        q = [-0.1901284, 0.0036645, 0.0112918, -0.0192898, -0.175334, 0.0864015, 0.0000578]
        monitor = CollisionMonitor([], lambda: None)
        try:
            monitor.initial(q, lambda: None)
            q[4] = -0.4
            monitor.check(q)
            with self.assertRaisesRegex(CollisionMonitorError, "Live pose collision") as caught:
                monitor.collision._wait(5, lambda: None)
            self.assertEqual(caught.exception.pose, q)
        finally:
            monitor.close()

    def test_real_child_ignores_visual_box_but_detects_dead_worker(self):
        box = {"center": [.383, 0, .634], "size": [.1] * 3}
        monitor = CollisionMonitor([box], lambda: None)
        try:
            monitor.initial(HOME, lambda: None)
            monitor.check(HOME)
            self.assertIsNotNone(monitor.collision.pending_since)
            monitor.collision.process.terminate()
            monitor.collision.process.join(1)
            with self.assertRaisesRegex(RuntimeError, "stopped"):
                monitor.check(HOME)
        finally:
            monitor.close()

    def test_unresponsive_child_blocks_commands_after_deadline(self):
        class Process:
            def is_alive(self):
                return True

        class Pipe:
            def poll(self):
                return False

        monitor = _ModelWorker.__new__(_ModelWorker)
        monitor.process, monitor.pipe = Process(), Pipe()
        monitor.pending_since = time.monotonic() - 0.3
        with self.assertRaisesRegex(RuntimeError, "250 ms"):
            monitor.check(HOME)

    def test_jog_without_gravity_does_not_start_collision_worker(self):
        monitor=CollisionMonitor([],lambda:None,check_collisions=False)
        self.addCleanup(monitor.close)
        self.assertEqual(monitor.workers, [])
        monitor.initial(HOME,lambda:None)
        monitor.check(HOME)


class IndependentGravityWorkerTests(unittest.TestCase):
    """Deterministic 50 Hz replay with a slower collision lane; no CAN or sleeps."""

    def make_monitor(self):
        from types import SimpleNamespace
        from unittest.mock import Mock, patch
        clock = SimpleNamespace(now=100.)
        worker_type = _ModelWorker

        class Pipe:
            def __init__(self, delay, gravity):
                self.delay, self.gravity = delay, gravity
                self.pending = None
                self.sent = []
                self.stalled = False
                self.collision = None

            def send(self, request):
                if request is None:
                    return
                assert self.pending is None, 'Old poses must never accumulate'
                self.sent.append(request)
                q = request['q'] if isinstance(request, dict) else request
                index = request['tool_index'] if isinstance(request, dict) else 0
                result = {'q': list(q), 'tool_index': index, 'collision': self.collision}
                if self.gravity:
                    result['gravity_nm'] = [float(index)] * 6
                self.pending = (clock.now + self.delay, result)

            def poll(self, timeout=0):
                return (not self.stalled and self.pending is not None
                        and clock.now >= self.pending[0] - 1e-9)

            def recv(self):
                assert self.poll()
                result = self.pending[1]
                self.pending = None
                return result

            def close(self):
                pass

        def create(*args, gravity_profile=None, **kwargs):
            worker = worker_type.__new__(worker_type)
            worker.wait_ready = Mock()
            worker.tool_index, worker.tool_count = 0, 2
            worker.process = Mock()
            worker.process.is_alive.return_value = True
            worker.pipe = Pipe(.001 if gravity_profile is not None else .060,
                               gravity_profile is not None)
            worker.pending_since = None
            worker.latest = {'q': [0.] * 7, 'tool_index': 0, 'gravity_nm': [0.] * 6}
            worker.latest_at = clock.now
            return worker

        self.enterContext(patch('rebot_planner.collision_monitor.time.monotonic', lambda: clock.now))
        with patch('rebot_planner.collision_monitor._ModelWorker', side_effect=create):
            monitor = CollisionMonitor([], lambda: None, gravity_profile={}, tool_scenes=[{}, {}])
        self.addCleanup(monitor.close)
        return monitor, clock

    def test_gravity_tracks_motion_while_collision_checks_take_three_ticks(self):
        monitor, clock = self.make_monitor()
        for tick in range(16):
            clock.now = 100. + tick * .02
            q = [0., tick * .012, 0., 0., 0., 0., 0.]  # 0.6 rad/s
            monitor.check(q)
            self.assertEqual(monitor.gravity_effort(q).tolist(), [0.] * 6)
        self.assertGreater(len(monitor.gravity.pipe.sent), len(monitor.collision.pipe.sent) * 2)
        self.assertGreater(monitor.gravity.latest_at, monitor.collision.latest_at)

    def test_fresh_gravity_cannot_hide_collision_timeout_death_or_contact(self):
        for failure in ('timeout', 'death', 'contact'):
            with self.subTest(failure=failure):
                monitor, clock = self.make_monitor()
                if failure == 'timeout': monitor.collision.pipe.stalled = True
                if failure == 'contact': monitor.collision.pipe.collision = 'link2 / link5'
                monitor.check([0.] * 7)
                clock.now += .02
                monitor.check([0.] * 7)
                self.assertEqual(monitor.gravity_effort([0.] * 7).tolist(), [0.] * 6)
                if failure == 'death': monitor.collision.process.is_alive.return_value = False
                clock.now += .26 if failure == 'timeout' else .04
                with self.assertRaisesRegex(RuntimeError, {'timeout': '250 ms', 'death': 'stopped',
                                                          'contact': 'link2 / link5'}[failure]):
                    monitor.check([0.] * 7)

    def test_gravity_stall_still_enforces_pose_lag_and_deadline(self):
        monitor, clock = self.make_monitor()
        monitor.gravity.pipe.stalled = True
        monitor.check([0.] * 7)
        clock.now += .06
        q = [0., .036, 0., 0., 0., 0., 0.]
        monitor.check(q)
        with self.assertRaisesRegex(RuntimeError, 'fell behind.*J2'):
            monitor.gravity_effort(q)
        clock.now += .20
        with self.assertRaisesRegex(RuntimeError, '250 ms'):
            monitor.check(q)

    def test_pose_lag_grows_with_commanded_speed_but_a_stall_still_stops(self):
        # 2026-12-27: one late reading at 187 deg/s left J4 1.85 deg from its gravity pose.
        monitor, clock = self.make_monitor()
        still = [0.] * 7
        monitor.check(still)
        clock.now += .02
        monitor.check(still)
        moved = [0., 0., 0., np.radians(1.85), 0., 0., 0.]
        with self.assertRaisesRegex(GravityPoseLag, 'fell behind.*J4'):
            monitor.gravity_effort(moved)
        speed = np.radians([0., 0., 0., -187., 0., 0., 0.])
        monitor.pose_lag = pose_lag(speed, .005)
        np.testing.assert_allclose(np.degrees(monitor.pose_lag[[0, 3]]), [1.719, 3.589], atol=1e-3)
        monitor.gravity_effort(moved)
        monitor.gravity_effort([0., 0., 0., np.radians(3.5), 0., 0., 0.])
        for q, joint in (([0., 0., 0., np.radians(3.7), 0., 0., 0.], 'J4'),
                         ([0., np.radians(1.85), 0., np.radians(3.), 0., 0., 0.], 'J2')):
            with self.assertRaisesRegex(GravityPoseLag, 'fell behind.*' + joint):
                monitor.gravity_effort(q)
        clock.now = monitor.gravity.latest_at + .251
        with self.assertRaisesRegex(RuntimeError, 'stale or missing'):
            monitor.gravity_effort(moved)

    def test_scene_switch_waits_for_both_lanes_and_discards_inflight_old_load(self):
        monitor, clock = self.make_monitor()
        q = [0.] * 7
        monitor.check(q)  # Both lanes have an old-scene request in flight.
        monitor.select_scene(1)
        self.assertIsNone(monitor.latest)
        clock.now += .02
        monitor.check(q)
        with self.assertRaisesRegex(RuntimeError, 'stale or missing'):
            monitor.gravity_effort(q)
        clock.now += .02
        monitor.check(q)
        self.assertEqual(monitor.gravity_effort(q).tolist(), [1.] * 6)
        self.assertIsNone(monitor.latest)  # New gravity alone cannot release transfer.
        clock.now += .02
        monitor.check(q)  # Discard old collision reply; send new-scene pose.
        self.assertIsNone(monitor.latest)
        clock.now += .06
        monitor.check(q)
        self.assertEqual(monitor.latest['tool_index'], 1)

    def test_startup_failure_closes_every_launched_worker(self):
        from unittest.mock import Mock, patch
        for launched in (1, 2):
            collision, gravity = Mock(), Mock()
            failure = RuntimeError('startup failed')
            collision.wait_ready.side_effect = failure
            with patch('rebot_planner.collision_monitor._ModelWorker',
                       side_effect=[collision, gravity if launched == 2 else failure]):
                with self.assertRaisesRegex(RuntimeError, 'startup failed'):
                    CollisionMonitor([], lambda: None, gravity_profile={})
            collision.close.assert_called_once()
            self.assertEqual(gravity.close.call_count, launched - 1)

    def test_force_map_shares_gravity_freshness_pose_lag_and_request(self):
        monitor, clock = self.make_monitor()
        q = [0.] * 7
        monitor.check(q)
        clock.now += .02
        monitor.check(q)
        effort, force_map = monitor.gravity_and_force_map(q)
        np.testing.assert_array_equal(effort, monitor.gravity_effort(q))
        self.assertIsNone(force_map)  # These fake results carry no force map.
        expected = np.arange(18.).reshape(3, 6) / 100
        monitor.gravity.latest = {**monitor.gravity.latest, 'force_map': expected.tolist()}
        sent = len(monitor.gravity.pipe.sent)
        for _ in range(5):
            np.testing.assert_array_equal(monitor.gravity_and_force_map(q)[1], expected)
        self.assertEqual(len(monitor.gravity.pipe.sent), sent)  # No extra request per read.
        for bad in ([[0.] * 6] * 2, [[float('nan')] * 6] * 3, [[0.] * 6, [0.] * 5, [0.] * 6], 'x'):
            with self.subTest(bad=bad):
                monitor.gravity.latest = {**monitor.gravity.latest, 'force_map': bad}
                result = monitor.gravity_and_force_map(q)  # A bad map never interrupts support.
                self.assertIsNone(result[1])
                np.testing.assert_array_equal(result[0], effort)
        monitor.gravity.latest = {**monitor.gravity.latest, 'force_map': expected.tolist()}
        near, lagged = [0., .029, 0., 0., 0., 0., 0.], [0., .031, 0., 0., 0., 0., 0.]
        np.testing.assert_array_equal(monitor.gravity_and_force_map(near)[1], expected)
        for read in (monitor.gravity_effort, monitor.gravity_and_force_map):
            with self.subTest(read=read.__name__):
                with self.assertRaisesRegex(GravityPoseLag, 'fell behind.*J2'):
                    read(lagged)
                clock.now = monitor.gravity.latest_at + .25
                read(q)
                clock.now = monitor.gravity.latest_at + .251
                with self.assertRaisesRegex(RuntimeError, 'stale or missing'):
                    read(q)
                clock.now = monitor.gravity.latest_at
        monitor.select_scene(1)
        with self.assertRaisesRegex(RuntimeError, 'stale or missing'):
            monitor.gravity_and_force_map(q)
        empty = CollisionMonitor([], lambda: None, check_collisions=False)
        self.addCleanup(empty.close)
        with self.assertRaisesRegex(RuntimeError, 'stale or missing'):
            empty.gravity_and_force_map(q)

    def test_real_gravity_lane_returns_rigid_gravity_and_force_map_of_one_pose(self):
        from rebot_planner.gravity import GravityModel
        from rebot_planner.model import RobotModel
        from tests.test_gravity import profile
        from unittest.mock import patch
        q = [.81, 1.416, .9175, -1.0086, .007, -1.8304, 0.]
        gravity = GravityModel(RobotModel(tool='wingman'), profile())
        effort, _, jacobian = gravity.evaluate_with_jacobian(q)
        monitor = CollisionMonitor([], lambda: None, tool='wingman', gravity_profile=profile(),
                                   check_collisions=False)
        self.addCleanup(monitor.close)
        monitor.initial(q, lambda: None)
        with patch('rebot_planner.collision_monitor.time.monotonic', return_value=monitor.gravity.latest_at + .01):
            rigid, force_map = monitor.gravity_and_force_map(q)
        np.testing.assert_allclose(rigid, effort, atol=1e-12)
        np.testing.assert_allclose(force_map, GravityModel.force_map(jacobian), atol=1e-12)
        self.assertEqual(monitor.gravity.latest['gravity_nm'], effort)  # Rigid: no measured bias.
