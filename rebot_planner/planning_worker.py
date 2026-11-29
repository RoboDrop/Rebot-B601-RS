"""Process-isolated planning: native geometry must never hold the CAN worker's GIL."""
from collections import OrderedDict
import json
import multiprocessing
import threading
import time


def _serve(pipe):
    from .model import RobotModel, configure_limits
    from .planning import plan_sequence

    models = OrderedDict()
    try:
        pipe.send({"ready": True})
        while True:
            job = pipe.recv()
            if job is None:
                return
            try:
                payload = job["payload"]
                configure_limits(job["joint_limits"])
                key = json.dumps([payload.get("obstacles", []), job["joint_limits"], payload.get("tool", "gripper")], sort_keys=True, allow_nan=False)
                if key not in models:
                    models[key] = RobotModel(payload.get("obstacles", []), tool=payload.get("tool", "gripper"))
                    if len(models) > 3:
                        models.popitem(last=False)
                models.move_to_end(key)
                model = models[key]
                # This check also belongs in the child: even one CAD call can
                # hold the GIL longer than the hardware control deadline.
                collision = model.collision(job["measured"])
                if collision:
                    raise ValueError("Live pose collision: " + collision)
                plan = plan_sequence(payload, model)
                pipe.send({"id": job["id"], "plan": plan})
            except Exception as exc:
                pipe.send({"id": job["id"], "error": str(exc)})
    except (EOFError, BrokenPipeError, OSError):
        pass
    finally:
        pipe.close()


class PlanningWorker:
    def __init__(self, worker_target=None):
        self.worker_target = worker_target or _serve
        self.process = None
        self.pipe = None
        self.lock = threading.Lock()
        self.job_id = 0

    def _receive(self, deadline, check_state):
        while time.monotonic() < deadline:
            if check_state is not None:
                check_state()
            if self.pipe.poll(min(.025, max(0, deadline - time.monotonic()))):
                try:
                    return self.pipe.recv()
                except (EOFError, OSError) as exc:
                    raise RuntimeError("Planning worker disconnected") from exc
            if not self.process.is_alive():
                raise RuntimeError(f"Planning worker exited (code {self.process.exitcode})")
        raise ValueError("Planning exceeded its wall-clock deadline")

    def plan(self, payload, measured, *, timeout=45, check_state=None):
        if not 0 < timeout <= 45:
            raise ValueError("Planning deadline must be positive and at most 45 seconds")
        if not self.lock.acquire(blocking=False):
            raise ValueError("Planning worker is busy")
        deadline = time.monotonic() + timeout
        try:
            if self.process is None or not self.process.is_alive():
                self.close()
                context = multiprocessing.get_context("spawn")
                self.pipe, child = context.Pipe()
                self.process = context.Process(target=self.worker_target, args=(child,),
                                               daemon=True, name="rebot-held-planner")
                self.process.start()
                child.close()
                if self._receive(deadline, check_state) != {"ready": True}:
                    raise RuntimeError("Planning worker did not initialize")
            self.job_id += 1
            from .model import active_limits
            self.pipe.send({"id": self.job_id, "payload": payload, "measured": measured,
                            "joint_limits": active_limits()})
            result = self._receive(deadline, check_state)
            if result.get("id") != self.job_id:
                raise RuntimeError("Planning worker returned a mismatched job")
            if check_state is not None:
                check_state()
            if "error" in result:
                raise ValueError(result["error"])
            return result["plan"]
        except BaseException:
            # A timed-out/native-stalled job cannot retain the planner or poison
            # the next request. The motor worker and its lease are untouched.
            self.close()
            raise
        finally:
            self.lock.release()

    def close(self):
        process, pipe = self.process, self.pipe
        self.process = self.pipe = None
        if process is not None:
            if process.is_alive():
                process.terminate()
            process.join(timeout=.5)
            if process.is_alive():
                process.kill()
                process.join(timeout=.5)
        if pipe is not None:
            pipe.close()
