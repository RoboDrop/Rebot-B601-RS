import time
import unittest
from rebot_planner.collision_monitor import CollisionMonitor, CollisionMonitorError
from rebot_planner.model import HOME


class CollisionMonitorTests(unittest.TestCase):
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
