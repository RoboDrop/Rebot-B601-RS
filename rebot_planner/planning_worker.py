"""Process-isolated planning: native geometry must never hold the CAN worker's GIL."""
from collections import OrderedDict
import atexit
import json
import multiprocessing
import os
import pickle
import selectors
import subprocess
import sys
import threading
import time

from .planning import SEQUENCE_TIMEOUT_S, UNCHECKED


def _serve(pipe):
    from .model import RobotModel, configure_limits, tool_pose
    from .planning import plan_sequence
    from .jog import plan_jog, JogTransitionUnavailable, JogDirectionBlocked, LiveMoveRejected

    models = OrderedDict()
    pool = shared_collision_pool()
    try:
        pipe.send({"ready": True})
        while True:
            job = pipe.recv()
            if job is None:
                return
            try:
                payload = job["payload"]
                configure_limits(job["joint_limits"])

                def geometry(obstacles, tool, scene, limits=job["joint_limits"]):
                    # Tool transfers revisit the same scenes; reuse warm geometry.
                    key = json.dumps([obstacles, limits, tool, scene], sort_keys=True, allow_nan=False)
                    if key not in models:
                        models[key] = RobotModel(obstacles, tool=tool, tool_scene=scene)
                        if len(models) > 3:
                            models.popitem(last=False)
                    models.move_to_end(key)
                    return models[key]

                model = geometry(payload.get("obstacles", []), payload.get("tool", "gripper"), payload.get('tool_scene'))
                query = payload.get('_query')
                if query:
                    # Rendering preserves saved dock evidence even outside the
                    # active travel limits; motion/IK still enforce those limits.
                    if query != 'tool-model':
                        q = tool_pose(payload.get('q', payload.get('seed')), model.tool)
                    if query == 'pose':
                        answer = {'tcp': model.tcp(q), 'pose': model.tcp_pose(q, payload.get('tool_offset')), 'collision': model.collision(q)}
                    elif query == 'ik':
                        answer = {'q': model.ik(payload.get('target'), q)}
                    elif query == 'ik-pose':
                        answer = {'q': model.ik_pose(payload.get('target'), q, payload.get('tool_offset'))}
                    elif query == 'tool-model':
                        import xml.etree.ElementTree as ET
                        from .model import robot_root, coupling_transform
                        from .tool_loads import identity
                        scene = model.tool_scene
                        answer = {'tool_scene': scene, 'identity': identity(scene),
                                  'dock_transform': coupling_transform(scene['dock']['q']).tolist(),
                                  'urdf': ET.tostring(robot_root(model.tool, scene), encoding='unicode')}
                    else:
                        raise ValueError('Unknown geometry query')
                    pipe.send({'id': job['id'], 'plan': answer})
                    continue
                # This check also belongs in the child: even one CAD call can
                # hold the GIL longer than the hardware control deadline.
                collision = None if payload.get('jog_stream') else model.collision(job["measured"])
                if collision:
                    raise ValueError("Live pose collision: " + collision)
                plan = (plan_jog(payload, model) if payload.get('jog_stream') else
                        plan_sequence(payload, model, deadline=job['deadline'], collision_pool=pool,
                                      geometry=geometry))
                pipe.send({"id": job["id"], "plan": plan})
            except Exception as exc:
                pipe.send({"id": job["id"], "error": str(exc),
                           "jog_transition_unavailable": isinstance(exc, JogTransitionUnavailable),
                           "jog_direction_blocked": isinstance(exc, JogDirectionBlocked),
                           # A rejected live goto/nudge/back-off leaves the child healthy.
                           "live_move_rejected": isinstance(exc, LiveMoveRejected)})
    except (EOFError, BrokenPipeError, OSError):
        pass
    finally:
        pool.close()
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

    def plan(self, payload, measured, *, timeout=None, check_state=None):
        from .jog import JogTransitionUnavailable, JogDirectionBlocked, LiveMoveRejected
        maximum = 45 if payload.get('_query') or payload.get('jog_stream') else SEQUENCE_TIMEOUT_S
        timeout = maximum if timeout is None else timeout
        if not 0 < timeout <= maximum:
            raise ValueError(f"Planning deadline must be positive and at most {maximum} seconds")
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
                            "joint_limits": active_limits(),
                            # Leave a short delivery window for contextual errors;
                            # the parent still kills native stalls at the hard deadline.
                            "deadline": deadline - min(.1, timeout / 10)})
            result = self._receive(deadline, check_state)
            if result.get("id") != self.job_id:
                raise RuntimeError("Planning worker returned a mismatched job")
            if check_state is not None:
                check_state()
            if "error" in result:
                if result.get('jog_transition_unavailable'):
                    raise JogTransitionUnavailable(result['error'])
                if result.get('jog_direction_blocked'):
                    raise JogDirectionBlocked(result['error'])
                if result.get('live_move_rejected'):
                    raise LiveMoveRejected(result['error'])
                raise ValueError(result["error"])
            return result["plan"]
        except (JogTransitionUnavailable, JogDirectionBlocked, LiveMoveRejected):
            # The current checked jog trajectory remains valid. Preserve the
            # warm worker for a later blend from its advancing boundary state.
            raise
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


class CollisionPool:
    """Check trajectory samples in parallel with the unchanged RobotModel.collision.

    Helpers rebuild the caller's geometry from the same obstacles, tool, tool
    scene and limits, and must report the same geometry identity before they
    receive samples. Every sample is still checked; the caller reports the
    first collision in trajectory order. Unchecked samples (deadline) are
    returned as UNCHECKED so the caller can fail closed. Helpers exit when this
    process closes their stdin, including when it is killed.
    """

    CHUNK = 16

    def __init__(self, size=None):
        self.size = max(0, min(4, (os.cpu_count() or 2) // 2 - 1)) if size is None else size
        self.helpers = []
        self.batch = 0
        self.lock = threading.Lock()

    def _start(self):
        from .model import ROOT
        for helper in [h for h in self.helpers if h['process'].poll() is not None]:
            self._drop(helper, [])
        while len(self.helpers) < self.size:
            process = subprocess.Popen([sys.executable, '-m', 'rebot_planner.planning_worker'],
                                       stdin=subprocess.PIPE, stdout=subprocess.PIPE, cwd=ROOT)
            self.helpers.append({'process': process, 'buffer': b'', 'key': None, 'ready': False,
                                 'chunk': None, 'preparing': False})

    @staticmethod
    def _send(helper, message):
        data = pickle.dumps(message)
        helper['process'].stdin.write(len(data).to_bytes(4, 'big') + data)
        helper['process'].stdin.flush()

    @staticmethod
    def _receive(helper):
        data = os.read(helper['process'].stdout.fileno(), 1 << 20)
        if not data:
            raise EOFError
        helper['buffer'] += data
        messages = []
        while len(helper['buffer']) >= 4:
            size = int.from_bytes(helper['buffer'][:4], 'big')
            if len(helper['buffer']) < 4 + size:
                break
            messages.append(pickle.loads(helper['buffer'][4:4 + size]))
            helper['buffer'] = helper['buffer'][4 + size:]
        return messages

    def _drop(self, helper, chunks):
        if helper['chunk'] is not None:
            chunks.append(helper['chunk'])
        helper['chunk'] = None
        self.helpers.remove(helper)
        helper['process'].kill()
        helper['process'].wait()
        for stream in (helper['process'].stdin, helper['process'].stdout):
            try:
                stream.close()
            except OSError:
                pass

    def check(self, model, obstacles, samples, deadline=None):
        with self.lock:
            return self._check(model, obstacles, samples, deadline)

    def _check(self, model, obstacles, samples, deadline):
        from .model import active_limits
        from .tool_loads import identity
        expected = (model.tool, identity(model.tool_scene))
        key = json.dumps({'obstacles': obstacles, 'tool': model.tool, 'tool_scene': model.tool_scene,
                          'joint_limits': active_limits()}, sort_keys=True, allow_nan=False)
        self.batch += 1
        batch = self.batch
        hits = [UNCHECKED] * len(samples)
        chunks = [(i, min(i + self.CHUNK, len(samples))) for i in range(0, len(samples), self.CHUNK)]
        chunks.reverse()  # pop() takes the earliest remaining chunk
        first_hit = len(samples)
        self._start()
        for helper in list(self.helpers):
            if helper['key'] != key and not helper['preparing']:
                try:
                    self._send(helper, ('prepare', key))
                    helper.update(key=key, ready=False, preparing=True)
                except OSError:
                    self._drop(helper, chunks)

        def done():
            # Wait for every dispatched chunk so warm helpers stay in step.
            return (not any(c[0] < first_hit for c in chunks)
                    and all(h['chunk'] is None for h in self.helpers))

        def record(start, results):
            nonlocal first_hit
            for offset, hit in enumerate(results):
                hits[start + offset] = hit
                if hit is not None:
                    first_hit = min(first_hit, start + offset)

        selector = selectors.DefaultSelector()
        try:
            for helper in self.helpers:
                selector.register(helper['process'].stdout, selectors.EVENT_READ, helper)
            while not done():
                if deadline is not None and time.monotonic() >= deadline:
                    break
                for helper in self.helpers:
                    if helper['ready'] and helper['key'] == key and helper['chunk'] is None and chunks \
                            and chunks[-1][0] < first_hit:
                        chunk = chunks.pop()
                        try:
                            self._send(helper, ('check', batch, key, chunk[0],
                                                [samples[i].tolist() for i in range(*chunk)], deadline))
                            helper['chunk'] = chunk
                        except OSError:
                            chunks.append(chunk)
                local = chunks.pop() if chunks and chunks[-1][0] < first_hit else None
                if local is not None:
                    results = []
                    for i in range(*local):
                        if deadline is not None and time.monotonic() >= deadline:
                            break
                        results.append(model.collision(samples[i]))
                    record(local[0], results)
                for event, _ in selector.select(0 if local is not None or not self.helpers else .05):
                    helper = event.data
                    try:
                        messages = self._receive(helper)
                    except (EOFError, OSError):
                        selector.unregister(helper['process'].stdout)
                        self._drop(helper, chunks)
                        chunks.sort(reverse=True)
                        continue
                    for message in messages:
                        if message[0] == 'ready':
                            helper['preparing'] = False
                            helper['key'] = message[1]
                            if message[1] == key and tuple(message[2:]) != expected:
                                raise RuntimeError('Parallel collision geometry differs from the plan model')
                            helper['ready'] = True
                        elif message[0] == 'result':
                            if message[1] != batch:
                                raise RuntimeError('Parallel collision helper returned a stale batch')
                            helper['chunk'] = None
                            record(message[2], message[3])
                        else:
                            raise RuntimeError('Parallel collision check failed: ' + message[-1])
        except BaseException:
            # A helper may still be working on this batch; never reuse its state.
            self.close()
            raise
        finally:
            selector.close()
        for helper in list(self.helpers):
            if helper['chunk'] is not None:
                # Deadline reached with work outstanding: retire the busy helper.
                self._drop(helper, [])
        return hits

    def close(self):
        helpers, self.helpers = self.helpers, []
        for helper in helpers:
            try:
                helper['process'].stdin.close()
            except OSError:
                pass
        for helper in helpers:
            try:
                helper['process'].wait(timeout=.5)
            except subprocess.TimeoutExpired:
                helper['process'].kill()
                helper['process'].wait()
            helper['process'].stdout.close()


_shared_pool = None


def shared_collision_pool():
    """One pool per process, closed at exit; helpers also exit if it dies."""
    global _shared_pool
    if _shared_pool is None:
        _shared_pool = CollisionPool()
        atexit.register(_shared_pool.close)
    return _shared_pool


def _collision_helper():
    import numpy as np
    from .model import RobotModel, configure_limits
    from .tool_loads import identity
    # Native libraries may print; keep the binary reply channel separate.
    replies = os.fdopen(os.dup(1), 'wb', buffering=0)
    os.dup2(2, 1)
    requests = sys.stdin.buffer
    models = OrderedDict()

    def send(message):
        data = pickle.dumps(message)
        replies.write(len(data).to_bytes(4, 'big') + data)

    while True:
        header = requests.read(4)
        if len(header) < 4:
            return
        message = pickle.loads(requests.read(int.from_bytes(header, 'big')))
        try:
            if message[0] == 'prepare':
                key = message[1]
                if key not in models:
                    spec = json.loads(key)
                    configure_limits(spec['joint_limits'])
                    models[key] = RobotModel(spec['obstacles'], tool=spec['tool'], tool_scene=spec['tool_scene'])
                    if len(models) > 2:  # ~0.3 GB each; a tool change needs two.
                        models.popitem(last=False)
                models.move_to_end(key)
                model = models[key]
                send(('ready', key, model.tool, identity(model.tool_scene)))
            else:
                _, batch, key, start, samples, deadline = message
                model = models[key]
                results = []
                for q in samples:
                    if deadline is not None and time.monotonic() >= deadline:
                        break
                    results.append(model.collision(np.asarray(q, dtype=float)))
                send(('result', batch, start, results))
        except Exception as exc:
            send(('error', f'{type(exc).__name__}: {exc}'))


if __name__ == '__main__':
    _collision_helper()
