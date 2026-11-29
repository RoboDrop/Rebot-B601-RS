"""Look-ahead jog planning without native geometry or waits in the CAN loop."""
from collections import deque
import threading
import time
import numpy as np

from .jog import jog_command, sample_jog, JogTransitionUnavailable, JogDirectionBlocked
from .planning_worker import PlanningWorker

INPUT_TIMEOUT = .35
JOIN_LEAD = .04
REPLAN_INTERVAL = .02


class JogStream:
    def __init__(self, start, tool, obstacles, check_abort=lambda: None, *, idle_timeout=None, planner=None):
        self.tool, self.obstacles = tool, []  # Jogging intentionally ignores scene collisions.
        self.lock = threading.RLock()
        self.closed = threading.Event()
        self.worker = planner or PlanningWorker()
        self.timeline = [(0., {'duration': 0., 'end': list(start), 'pieces': []})]
        self.approved = deque(maxlen=128)
        self.measured = list(start)
        self.direction, self.speed = {}, .3
        self.sequence, self.generation = -1, 0
        self.input_at = time.monotonic()
        self.needs_neutral, self.error = False, ''
        self.blocked_direction, self.blocked_speed, self.blocked_reason = {}, .3, ''
        self.notice, self.last_issue, self.planning = '', '', False
        self.idle_timeout = idle_timeout
        self.accepted, self.missed, self.deferred = 0, 0, 0
        self.last_plan_seconds = 0.
        self.thread = None
        try:
            # Warm/validate the isolated planner BEFORE motor enable.
            self.worker.plan(self._payload([list(start), [0.]*7, [0.]*7, [0.]*7], {}, .3), start,
                             timeout=15, check_state=check_abort)
            self.thread = threading.Thread(target=self._work, daemon=True, name='rebot-jog-planning')
            self.thread.start()
        except BaseException:
            self.worker.close()
            raise

    def _payload(self, state, direction, speed):
        return {'jog_stream': True, 'tool': self.tool, 'obstacles': self.obstacles,
                'state': [list(x) for x in state], 'direction': direction, 'jog_speed': speed}

    def _sample(self, now):
        at, plan = next((entry for entry in reversed(self.timeline) if entry[0] <= now), self.timeline[0])
        return sample_jog(plan, now - at), now >= at + plan['duration']

    def _cancel(self, now, *, require_neutral=False):
        self.direction = {}
        self.generation += 1
        self.needs_neutral |= require_neutral
        # Keep the currently executing approved curve, including its stop.
        self.timeline = [entry for entry in self.timeline if entry[0] <= now]

    def _interrupt(self, now, reason):
        self._cancel(now, require_neutral=True)
        self.error = self.last_issue = reason

    @staticmethod
    def _signature(direction):
        return tuple(sorted((key, 1 if value > 0 else -1) for key, value in direction.items() if value))

    def update(self, direction, speed, sequence):
        jog_command(direction, speed, self.tool)
        if type(sequence) is not int or not 0 <= sequence <= 2**53-1:
            raise ValueError('Jog input sequence must be a nonnegative integer')
        with self.lock:
            if self.closed.is_set():
                raise ValueError('Jogging session has ended')
            if sequence <= self.sequence:
                return  # Reordered HTTP replies cannot replay or renew old input.
            now = time.monotonic()
            if self.direction and now - self.input_at > INPUT_TIMEOUT:
                self._interrupt(now, 'Controller input stopped arriving; movement has been paused.')
            direction = {k: v for k, v in direction.items() if v}
            self.sequence, self.input_at = sequence, now
            if not direction:
                if self.direction:
                    self._cancel(now)
                self.needs_neutral = False
                self.error = ''
                self.notice = ''
            elif self.needs_neutral:
                raise ValueError(self.error + ' Release both sticks and all direction buttons, then press Resume robot jogging.')
            if (direction and self.blocked_reason
                    and self._signature(direction) == self._signature(self.blocked_direction)
                    and speed >= self.blocked_speed
                    and max(map(abs, direction.values())) >= .8 * max(map(abs, self.blocked_direction.values()))):
                return  # Keep the reason visible; do not retry an unchanged blocked direction.
            self.blocked_direction, self.blocked_reason = {}, ''
            self.direction, self.speed = dict(direction), speed

    def sample(self, now, measured=None):
        with self.lock:
            if measured is not None:
                self.measured = list(measured)
            if self.direction and now - self.input_at > INPUT_TIMEOUT:
                self._interrupt(now, 'Controller input stopped arriving; movement has been paused.')
            return self._sample(now)

    def status(self):
        with self.lock:
            return {'sequence': self.sequence, 'neutral_required': self.needs_neutral,
                    'error': self.error, 'collision_checking': False, 'accepted': self.accepted, 'missed_deadlines': self.missed,
                    'deferred_blends': self.deferred,
                    'blocked_direction': dict(self.blocked_direction), 'blocked_reason': self.blocked_reason,
                    'notice': self.notice, 'last_issue': self.last_issue, 'planning': self.planning,
                    'planning_ms': round(self.last_plan_seconds * 1000, 1),
                    'stopped': self._sample(time.monotonic())[1]}

    def _work(self):
        zero_planned, last_submitted = 0, 0.
        try:
            while not self.closed.wait(.01):
                now = time.monotonic()
                with self.lock:
                    if self.idle_timeout and now - self.input_at > self.idle_timeout:
                        return
                    if self.direction and now - self.input_at > INPUT_TIMEOUT:
                        self._interrupt(now, 'Controller input stopped arriving; movement has been paused.')
                    direction, speed, generation = dict(self.direction), self.speed, self.generation
                    if (not direction and zero_planned == generation) or now - last_submitted < REPLAN_INTERVAL:
                        continue
                    # Release needs only a joint-space brake calculation, so
                    # splice it on the next control tick rather than retaining
                    # the longer lead used for XYZ kinematics.
                    join = now + (JOIN_LEAD if direction else .02)
                    state, _ = self._sample(join)
                    measured = list(self.measured)
                    self.planning = True
                last_submitted = now
                try:
                    candidate = self.worker.plan(self._payload(state, direction, speed), measured,
                        timeout=2, check_state=lambda: self._check_closed())
                    elapsed = time.monotonic() - now
                    # Compile once off the CAN thread; sampling is only Horner evaluation.
                    for piece in candidate['pieces']:
                        piece['coefficients'] = np.asarray(piece['coefficients'])
                    with self.lock:
                        self.last_plan_seconds = elapsed
                        current = time.monotonic()
                        if generation != self.generation or self.closed.is_set():
                            continue
                        if self.direction and current - self.input_at > INPUT_TIMEOUT:
                            self._interrupt(current, 'Controller input stopped arriving; movement has been paused.')
                            continue
                        current_state, stopped = self._sample(current)
                        if (stopped and np.array_equal(current_state[0], state[0])
                                and not np.any(np.asarray(state[1:]))
                                and direction == self.direction and speed == self.speed):
                            # At rest, the bounded boundary is still exact.
                            # Start as soon as validation finishes instead of
                            # waiting for (or missing) a moving splice deadline.
                            join = current + .02
                        elif current >= join - .005:
                            self.missed += 1
                            self.notice = self.last_issue = 'Updating the jog direction; slowing to a hold meanwhile.'
                            continue  # Retry from a new boundary; never splice a late moving curve.
                        # Retain the active curve and at most the short look-ahead.
                        active = max(i for i, entry in enumerate(self.timeline) if entry[0] <= current)
                        self.timeline = [entry for entry in self.timeline[active:] if entry[0] < join] + [(join, candidate)]
                        self.approved.append((join, candidate))
                        self.accepted += 1
                        self.notice = ''
                        if not direction:
                            zero_planned = generation
                except JogTransitionUnavailable:
                    # Reversing near a speed cap can require finishing more of
                    # the already bounded deceleration before a new blend fits.
                    # Advance along that curve and retry, without a hold gate or
                    # discontinuity. Never substitute an unbounded command.
                    with self.lock:
                        self.deferred += 1
                        self.last_plan_seconds = time.monotonic() - now
                except JogDirectionBlocked as exc:
                    with self.lock:
                        if generation != self.generation or self._signature(direction) != self._signature(self.direction) or speed != self.speed:
                            continue
                        self._cancel(time.monotonic())
                        self.blocked_direction, self.blocked_speed = dict(direction), speed
                        self.blocked_reason = self.last_issue = str(exc)
                        zero_planned = self.generation
                except Exception as exc:
                    if self.closed.is_set():
                        return
                    with self.lock:
                        if generation != self.generation:
                            continue
                        self._interrupt(time.monotonic(), str(exc))
                        # Do not keep retrying a rejected direction. The previous
                        # approved stopping suffix remains in force.
                        zero_planned = self.generation
                finally:
                    with self.lock:
                        self.planning = False
        finally:
            self.closed.set()
            self.worker.close()

    def _check_closed(self):
        if self.closed.is_set():
            raise ValueError('Jog session closed')

    def close(self):
        self.closed.set()
        if self.thread:
            self.thread.join(timeout=3)
