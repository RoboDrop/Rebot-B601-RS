"""Parallel collision checks must match serial RobotModel.collision exactly."""
import time
import unittest

import numpy as np

from rebot_planner.model import HOME as HOME_POSE, RobotModel
from rebot_planner.planning import UNCHECKED, check_samples, plan_sequence
from rebot_planner.planning_worker import CollisionPool

HOME = np.array(HOME_POSE, dtype=float)


class CollisionPoolTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.obstacles = [{"center": [0.38, 0, 0.63], "size": [0.06, 0.07, 0.1]}]
        cls.model = RobotModel(cls.obstacles)
        cls.pool = CollisionPool(2)

    @classmethod
    def tearDownClass(cls):
        cls.pool.close()

    def sweep(self):
        # J1 sweep through the box: clear, then blocked, then clear again.
        return [HOME + np.r_[angle, 0, 0, 0, 0, 0, 0] for angle in np.linspace(-1.2, 1.2, 160)]

    def test_parallel_hits_match_serial_up_to_the_first_collision(self):
        samples = self.sweep()
        serial = [self.model.collision(q) for q in samples]
        first = next(i for i, hit in enumerate(serial) if hit)
        self.assertGreater(first, 2 * CollisionPool.CHUNK)  # helpers took part
        parallel = check_samples(self.model, self.obstacles, samples, pool=self.pool)
        self.assertEqual(parallel[:first + 1], serial[:first + 1])
        self.assertEqual(check_samples(self.model, self.obstacles, samples)[:first + 1], serial[:first + 1])

    def test_plan_is_identical_with_and_without_the_pool(self):
        model = RobotModel()
        payload = {"start": HOME.tolist(), "speed": .5, "steps": [
            {"kind": "move", "q": (HOME + np.r_[.6, -.2, .2, .3, 0, .4, 0]).tolist()},
            {"kind": "move", "q": HOME.tolist()}]}
        serial, parallel = plan_sequence(payload, model), plan_sequence(payload, model, collision_pool=self.pool)
        for plan in (serial, parallel):
            plan.pop("id")
        self.assertEqual(serial, parallel)
        blocked = {**payload, "obstacles": self.obstacles,
                   "steps": [{"kind": "move", "q": (HOME + np.r_[1.2, 0, 0, 0, 0, 0, 0]).tolist()}]}
        for pool in (None, self.pool):
            with self.assertRaisesRegex(ValueError, "collision|collides|route"):
                plan_sequence(blocked, self.model, collision_pool=pool)

    def test_deadline_leaves_samples_unchecked_and_patched_models_stay_serial(self):
        samples = self.sweep()
        hits = self.pool.check(self.model, self.obstacles, samples, time.monotonic() - 1)
        self.assertTrue(all(hit is UNCHECKED for hit in hits))
        calls = []
        model = RobotModel(self.obstacles)
        model.collision = lambda q: calls.append(q)
        check_samples(model, self.obstacles, samples, pool=self.pool)
        self.assertEqual(len(calls), len(samples))

    def test_helpers_exit_when_closed(self):
        pool = CollisionPool(1)
        pool.check(self.model, self.obstacles, self.sweep())
        processes = [helper["process"] for helper in pool.helpers]
        self.assertTrue(processes)
        pool.close()
        for process in processes:
            self.assertIsNotNone(process.wait(timeout=5))


if __name__ == "__main__":
    unittest.main()
