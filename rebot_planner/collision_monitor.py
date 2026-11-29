"""Run CAD checks outside the CAN process so geometry cannot delay commands."""

import multiprocessing
import time
import numpy as np
from .model import RobotModel, active_limits, configure_limits


class CollisionMonitorError(RuntimeError):
    """Keep the exact checked pose, which may precede the latest telemetry."""

    def __init__(self, message, pose=None):
        super().__init__(message)
        self.pose = list(pose) if pose is not None else None


class GravityPoseLag(RuntimeError):
    """Healthy worker result no longer represents the moving arm closely enough."""


def _serve(pipe, obstacles, limits, tool="gripper", gravity_profile=None, check_collisions=True):
    q = None
    try:
        configure_limits(limits)
        model = RobotModel(obstacles, tool=tool)
        if gravity_profile is not None:
            from .gravity import GravityModel
            gravity = GravityModel(model, gravity_profile)
        else:
            gravity = None
        pipe.send({"ready": True})
        while True:
            q = pipe.recv()
            if q is None:
                break
            report = model.collision_report(q) if check_collisions else None
            result = {"collision": report["detail"] if report else None, "q": list(q)}
            if gravity is not None:
                result['gravity_nm'] = gravity.evaluate(q)[0]
            pipe.send(result)
    except EOFError:
        pass
    except Exception as exc:
        try:
            pipe.send({"error": str(exc), "q": list(q) if q is not None else None})
        except (EOFError, BrokenPipeError):
            pass
    finally:
        pipe.close()


class CollisionMonitor:
    def __init__(self, obstacles, check_abort, tool="gripper", gravity_profile=None, check_collisions=True):
        self.disabled = not check_collisions and gravity_profile is None
        if self.disabled:
            check_abort()
            return
        context = multiprocessing.get_context("spawn")
        self.pipe, child = context.Pipe()
        self.process = context.Process(
            target=_serve, args=(child, obstacles if check_collisions else [], active_limits(), tool, gravity_profile, check_collisions), daemon=True
        )
        self.pending_since = None
        self.latest = None
        self.latest_at = None
        self.process.start()
        child.close()
        try:
            self._wait(15, check_abort)
        except Exception:
            self.close()
            raise

    def _receive(self):
        result = self.pipe.recv()
        if result.get("error"):
            raise CollisionMonitorError("Collision monitor: " + result["error"], result.get("q"))
        if result.get("collision"):
            raise CollisionMonitorError("Live pose collision: " + result["collision"], result.get("q"))
        if 'q' in result:
            self.latest = result
            # Age starts at submission, not receipt of a potentially slow result.
            self.latest_at = self.pending_since
        return result

    def _wait(self, timeout, check_abort):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            check_abort()
            if self.pipe.poll(0.01):
                return self._receive()
            if not self.process.is_alive():
                raise RuntimeError("Collision monitor stopped")
        raise RuntimeError("Collision monitor timed out")

    def initial(self, q, check_abort):
        if self.disabled:
            check_abort()
            return
        self.pending_since = time.monotonic()
        self.pipe.send(list(q))
        self._wait(5, check_abort)
        self.pending_since = None

    def gravity_effort(self, q):
        result = self.latest or {}
        if (self.latest_at is None or time.monotonic() - self.latest_at > .25
                or 'gravity_nm' not in result):
            raise RuntimeError('Gravity result is stale or missing')
        effort = np.asarray(result['gravity_nm'], dtype=float)
        if effort.shape != (6,) or not np.isfinite(effort).all():
            raise RuntimeError('Invalid gravity result')
        if np.max(np.abs(np.asarray(q)[:6] - np.asarray(result['q'])[:6])) > .03:
            raise GravityPoseLag('Gravity calculation fell behind the measured pose')
        return effort

    def check(self, q):
        if self.disabled:
            return
        # Only one outstanding request. Always send the latest measured pose,
        # never build a backlog of old states. Deadline includes child CPU time.
        if not self.process.is_alive():
            raise RuntimeError("Collision monitor stopped")
        now = time.monotonic()
        if self.pending_since is not None:
            if self.pipe.poll():
                self._receive()
                self.pending_since = None
            elif now - self.pending_since > 0.25:
                raise RuntimeError("Live collision check exceeded 250 ms")
        if self.pending_since is None:
            self.pipe.send(list(q))
            self.pending_since = now

    def close(self):
        if self.disabled:
            return
        try:
            self.pipe.send(None)
            self.process.join(timeout=0.2)
        except (EOFError, BrokenPipeError, OSError):
            pass
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(timeout=1)
        self.pipe.close()
