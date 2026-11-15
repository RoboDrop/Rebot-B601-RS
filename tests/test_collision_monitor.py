import time
import unittest
from rebot_planner.collision_monitor import CollisionMonitor, CollisionMonitorError
from rebot_planner.model import HOME


class CollisionMonitorTests(unittest.TestCase):
    def test_folded_housing_check_and_fault_preserve_exact_checked_pose(self):
        q = [-0.09395932406187057, 0.0019174760673195124, 0.0004,
             -0.00767, -0.02723, 0.08705640584230423, 0.000006873200147268373]
        monitor = CollisionMonitor([], lambda: None)
        try:
            monitor.initial(q, lambda: None)
            q[4] = -0.03
            monitor.check(q)
            with self.assertRaisesRegex(CollisionMonitorError, "Live pose collision") as caught:
                monitor._wait(5, lambda: None)
            self.assertEqual(caught.exception.pose, q)
        finally:
            monitor.close()

    def test_real_child_validates_initial_pose_and_reports_obstacle(self):
        monitor = CollisionMonitor([], lambda: None)
        try:
            monitor.initial(HOME, lambda: None)
            monitor.check(HOME)
            self.assertIsNotNone(monitor.pending_since)
            monitor.process.terminate()
            monitor.process.join(1)
            with self.assertRaisesRegex(RuntimeError, "stopped"):
                monitor.check(HOME)
        finally:
            monitor.close()
        obstacle = {"center": [0.383, 0, 0.634], "size": [0.1, 0.1, 0.1]}
        monitor = CollisionMonitor([obstacle], lambda: None)
        try:
            with self.assertRaisesRegex(RuntimeError, "collision"):
                monitor.initial(HOME, lambda: None)
        finally:
            monitor.close()

    def test_unresponsive_child_blocks_commands_after_deadline(self):
        class Process:
            def is_alive(self):
                return True

        class Pipe:
            def poll(self):
                return False

        monitor = CollisionMonitor.__new__(CollisionMonitor)
        monitor.process, monitor.pipe = Process(), Pipe()
        monitor.pending_since = time.monotonic() - 0.3
        with self.assertRaisesRegex(RuntimeError, "250 ms"):
            monitor.check(HOME)
