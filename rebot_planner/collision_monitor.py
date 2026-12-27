"""Run CAD checks outside the CAN process so geometry cannot delay commands."""

import multiprocessing
import time
import numpy as np
from .model import RobotModel, active_limits, configure_limits


POSE_LAG_RAD = .03  # How far a joint may be from the pose its gravity was calculated at.


def pose_lag(velocity, period):
    """Per-joint limit: two late control cycles of commanded travel on top of the base."""
    return POSE_LAG_RAD + 2 * period * np.abs(np.asarray(velocity, dtype=float)[:6])


class CollisionMonitorError(RuntimeError):
    """Keep the exact checked pose, which may precede the latest telemetry."""

    def __init__(self, message, pose=None):
        super().__init__(message)
        self.pose = list(pose) if pose is not None else None


class GravityPoseLag(RuntimeError):
    """Healthy worker result no longer represents the moving arm closely enough."""


def _serve(pipe, limits, tool, gravity_profile, tool_scene, tool_scenes, dock=False):
    q = None
    try:
        configure_limits(limits)
        models = []
        for scene in tool_scenes or [tool_scene]:
            model = RobotModel(tool=tool, tool_scene=scene, kinematics_only=gravity_profile is not None)
            if gravity_profile is not None:
                from .gravity import GravityModel
                gravity = GravityModel(model, gravity_profile)
            else:
                gravity = None
            models.append((model, gravity))
        pipe.send({"ready": True})
        while True:
            q = pipe.recv()
            if q is None:
                break
            selected = 0
            if isinstance(q, dict):
                selected, q = q['tool_index'], q['q']
            model, gravity = models[selected]
            # The planner's fast query obtains a full signed report on hits.
            collision = model.collision(q) if gravity is None else None
            result = {"collision": collision, "q": list(q), 'tool_index': selected}
            if gravity is not None:
                # Rigid model gravity (no measured bias) and the TCP force map from
                # the same frames, returned together so both describe one pose.
                if dock:
                    result['coupling'] = {}
                    effort, _, jacobian = gravity.evaluate_with_jacobian(q, coupling=result['coupling'])
                else:
                    effort, _, jacobian = gravity.evaluate_with_jacobian(q)
                result['gravity_nm'] = effort
                result['force_map'] = gravity.force_map(jacobian).tolist()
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


class _ModelWorker:
    def __init__(self, *, tool, tool_scene, tool_scenes, gravity_profile=None, dock=False):
        self.tool_index = 0
        self.tool_count = len(tool_scenes) if tool_scenes else 1
        context = multiprocessing.get_context("spawn")
        self.pipe, child = context.Pipe()
        self.process = context.Process(
            target=_serve, args=(child, active_limits(), tool, gravity_profile, tool_scene, tool_scenes, dock), daemon=True
        )
        self.pending_since = None
        self.latest = None
        self.latest_at = None
        try:
            self.process.start()
        except Exception:
            self.pipe.close()
            raise
        finally:
            child.close()
        self.ready_deadline = time.monotonic() + 15

    def wait_ready(self, check_abort):
        self._wait(self.ready_deadline - time.monotonic(), check_abort)

    def _receive(self):
        result = self.pipe.recv()
        if result.get("error"):
            raise CollisionMonitorError("Collision monitor: " + result["error"], result.get("q"))
        if result.get("collision"):
            raise CollisionMonitorError("Live pose collision: " + result["collision"], result.get("q"))
        if 'q' in result and result.get('tool_index', 0) == self.tool_index:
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
        self.pending_since = time.monotonic()
        self._send(q)
        self._wait(5, check_abort)
        self.pending_since = None

    def gravity_effort(self, q, lag=POSE_LAG_RAD):
        return self._gravity_result(q, lag)[0]

    def gravity_and_force_map(self, q, lag=POSE_LAG_RAD):
        """Rigid gravity (6,) N·m and the force map (3, 6) 1/m, or None if absent/invalid.

        Freshness and pose-lag checks are exactly those of gravity_effort (both
        come from one worker result). A missing or malformed force map never
        raises, so it cannot interrupt gravity support.
        """
        effort, result = self._gravity_result(q, lag)
        force_map = result.get('force_map')
        if force_map is not None:
            try:
                force_map = np.asarray(force_map, dtype=float)
            except (TypeError, ValueError):
                force_map = None
            else:
                if force_map.shape != (3, 6) or not np.isfinite(force_map).all():
                    force_map = None
        return effort, force_map

    def _gravity_result(self, q, lag=POSE_LAG_RAD):
        result = self.latest or {}
        if (self.latest_at is None or time.monotonic() - self.latest_at > .25
                or 'gravity_nm' not in result):
            raise RuntimeError('Gravity result is stale or missing')
        effort = np.asarray(result['gravity_nm'], dtype=float)
        if effort.shape != (6,) or not np.isfinite(effort).all():
            raise RuntimeError('Invalid gravity result')
        delta = np.abs(np.asarray(q)[:6] - np.asarray(result['q'])[:6])
        joint = int(np.argmax(delta - lag))
        if delta[joint] > np.broadcast_to(lag, 6)[joint]:
            age_ms = (time.monotonic() - self.latest_at) * 1000
            raise GravityPoseLag('Gravity calculation fell behind the measured pose '
                f'(J{joint + 1}: {np.degrees(delta[joint]):.2f}°, result age {age_ms:.1f} ms)')
        return effort, result

    def select_scene(self, index):
        if not 0 <= index < self.tool_count:
            raise RuntimeError('Unknown planned tool model')
        if index != self.tool_index:
            self.tool_index = index
            self.latest = self.latest_at = None

    def _send(self, q):
        self.pipe.send({'q': list(q), 'tool_index': self.tool_index} if self.tool_count > 1 else list(q))

    def check(self, q):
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
            self._send(q)
            self.pending_since = now

    def close(self):
        try:
            self.pipe.send(None)
            self.process.join(timeout=0.2)
        except (EOFError, BrokenPipeError, OSError):
            pass
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(timeout=1)
        self.pipe.close()


class CollisionMonitor:
    """Independent collision and gravity lanes, both outside the CAN owner.

    Dense collision geometry can take several control ticks. It must retain its
    own checked poses and deadline without delaying gravity for newer feedback.
    Each lane has at most one outstanding request; neither queues old poses.
    """

    def __init__(self, obstacles, check_abort, tool="gripper", gravity_profile=None,
                 check_collisions=True, tool_scene=None, tool_scenes=None, dock=False):
        self.workers = []
        self.collision = self.gravity = None
        self.pose_lag = POSE_LAG_RAD  # The control loop widens this with commanded speed.
        options = dict(tool=tool, tool_scene=tool_scene, tool_scenes=tool_scenes)
        try:
            # The two independent processes can load the model concurrently.
            # Both must be ready before returning to hardware preflight.
            check_abort()
            if check_collisions:
                self.collision = _ModelWorker(**options)
                self.workers.append(self.collision)
            if gravity_profile is not None:
                check_abort()
                if dock:
                    options['dock'] = True
                self.gravity = _ModelWorker(gravity_profile=gravity_profile, **options)
                self.workers.append(self.gravity)
            for worker in self.workers:
                worker.wait_ready(check_abort)
        except Exception:
            self.close()
            raise

    @property
    def latest(self):
        # A tool transfer may depart only after BOTH lanes accept the new scene.
        if not self.workers or any(worker.latest is None for worker in self.workers):
            return None
        return (self.gravity or self.collision).latest

    def initial(self, q, check_abort):
        check_abort()
        for worker in self.workers:
            worker.initial(q, check_abort)

    def check(self, q):
        for worker in self.workers:
            worker.check(q)

    def gravity_effort(self, q):
        if self.gravity is None:
            raise RuntimeError('Gravity result is stale or missing')
        return self.gravity.gravity_effort(q, self.pose_lag)

    def gravity_and_force_map(self, q):
        """(rigid_gravity_nm (6,), force_map (3, 6) or None) from the latest gravity result.

        Same 0.25 s freshness and pose-lag checks as gravity_effort; no
        extra request or blocking (the lane keeps one outstanding request).
        """
        if self.gravity is None:
            raise RuntimeError('Gravity result is stale or missing')
        return self.gravity.gravity_and_force_map(q, self.pose_lag)

    def coupling(self, measured, since):
        _, result = self.gravity._gravity_result(measured, self.pose_lag)
        if self.gravity.latest_at < since:
            return None
        return result['coupling']

    def select_scene(self, index):
        for worker in self.workers:
            worker.select_scene(index)

    def close(self):
        for worker in self.workers:
            worker.close()
        self.workers.clear()
