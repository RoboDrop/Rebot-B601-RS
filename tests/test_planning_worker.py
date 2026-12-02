"""Real spawned-process checks; fake geometry and no hardware I/O."""
import ctypes
import os
import threading
import time
import unittest

from rebot_planner.planning_worker import PlanningWorker


def clear_planner_process(pipe):
    from rebot_planner.planning import plan_sequence
    from tests.test_hardware import ClearModel

    pipe.send({"ready": True})
    try:
        while True:
            job = pipe.recv()
            mode = job["payload"].get("test_mode")
            if mode == "crash":
                os._exit(17)
            if mode in ("native_delay", "timeout"):
                # PyDLL intentionally retains this process's GIL. A thread in
                # the CAN process would starve; an isolated process must not.
                ctypes.PyDLL(None).usleep(400_000 if mode == "native_delay" else 2_000_000)
            plan = plan_sequence(job["payload"], ClearModel())
            plan["worker_pid"] = os.getpid()
            plan["checked_measured"] = job["measured"]
            plan['remaining_deadline'] = job['deadline'] - time.monotonic()
            pipe.send({"id": job["id"], "plan": plan})
    except (EOFError, BrokenPipeError):
        pass
    finally:
        pipe.close()


class PlanningWorkerTests(unittest.TestCase):
    def setUp(self):
        self.worker = PlanningWorker(worker_target=clear_planner_process)
        self.addCleanup(self.worker.close)
        self.payload = {"start": [0, 1.2, 1.6, 0, 0, 0, .025],
                        "steps": [{"kind": "wait", "seconds": .05}], "obstacles": []}

    def test_native_gil_delay_runs_in_reused_child_while_parent_observer_progresses(self):
        first = self.worker.plan(self.payload, self.payload["start"], timeout=5)
        self.assertNotEqual(first["worker_pid"], os.getpid())
        samples = []
        done = threading.Event()

        def observer():
            while not done.wait(.01):
                samples.append(time.monotonic())

        thread = threading.Thread(target=observer)
        thread.start()
        try:
            second = self.worker.plan({**self.payload, "test_mode": "native_delay"},
                                      self.payload["start"], timeout=5)
        finally:
            done.set()
            thread.join(1)
        self.assertEqual(first["worker_pid"], second["worker_pid"])
        self.assertGreater(len(samples), 15)
        self.assertLess(max(b-a for a,b in zip(samples, samples[1:])), .15)

    def test_deadline_terminates_job_and_next_request_gets_clean_worker(self):
        first = self.worker.plan(self.payload, self.payload["start"], timeout=5)
        began = time.monotonic()
        with self.assertRaisesRegex(ValueError, "deadline"):
            self.worker.plan({**self.payload, "test_mode": "timeout"}, self.payload["start"], timeout=.15)
        self.assertLess(time.monotonic()-began, 1.2)
        self.assertIsNone(self.worker.process)
        following = self.worker.plan(self.payload, self.payload["start"], timeout=5)
        self.assertNotEqual(first["worker_pid"], following["worker_pid"])

    def test_sequence_budget_is_longer_but_queries_and_jogs_remain_bounded(self):
        result = self.worker.plan(self.payload, self.payload['start'])
        self.assertGreater(result['remaining_deadline'], 100)
        self.assertLess(result['remaining_deadline'], 120)
        for flag in ('_query', 'jog_stream'):
            result = self.worker.plan({**self.payload, flag: 'pose'}, self.payload['start'])
            self.assertGreater(result['remaining_deadline'], 40)
            self.assertLess(result['remaining_deadline'], 45)
            with self.assertRaisesRegex(ValueError, 'at most 45'):
                self.worker.plan({**self.payload, flag: 'pose'}, self.payload['start'], timeout=46)

    def test_real_worker_receives_changed_joint_limits_and_invalidates_its_cache(self):
        from rebot_planner.model import active_limits, configure_limits
        before = active_limits()
        worker = PlanningWorker()
        try:
            extended = active_limits()
            extended['lower'][0] = -3.
            configure_limits(extended)
            q = list(self.payload['start'])
            q[0] = -2.8
            payload = {**self.payload, 'start': q}
            plan = worker.plan(payload, q, timeout=15)
            self.assertEqual(plan['start'], q)
            configure_limits(before)
            with self.assertRaisesRegex(ValueError, 'joint limits'):
                worker.plan(payload, q, timeout=15)
        finally:
            worker.close()
            configure_limits(before)

    def test_crash_and_cancel_are_bounded_and_do_not_retain_a_job(self):
        self.worker.plan(self.payload, self.payload["start"], timeout=5)
        with self.assertRaisesRegex(RuntimeError, "disconnected|exited"):
            self.worker.plan({**self.payload, "test_mode": "crash"}, self.payload["start"], timeout=2)
        self.assertIsNone(self.worker.process)
        self.worker.plan(self.payload, self.payload["start"], timeout=5)
        checks = [0]

        def cancelled():
            checks[0] += 1
            if checks[0] >= 3:
                raise ValueError("held generation changed")

        with self.assertRaisesRegex(ValueError, "generation changed"):
            self.worker.plan({**self.payload, "test_mode": "native_delay"}, self.payload["start"],
                             timeout=2, check_state=cancelled)
        self.assertIsNone(self.worker.process)


if __name__ == "__main__":
    unittest.main()
