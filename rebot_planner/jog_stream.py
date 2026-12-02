"""Look-ahead jog planning without native geometry or waits in the CAN loop."""
from collections import deque
from copy import deepcopy
from bisect import bisect_right
import threading
import time
import numpy as np

from .jog import jog_command, sample_jog, PREFIX_SECONDS, JogTransitionUnavailable, JogDirectionBlocked
from .planning_worker import PlanningWorker

INPUT_TIMEOUT = .35
JOIN_LEAD = .04
REPLAN_INTERVAL = .02
HISTORY_MOVES = 32
HISTORY_PIECES = 12000


class JogStream:
    def __init__(self, start, tool, obstacles, check_abort=lambda: None, *, planner=None, tool_scene=None):
        self.tool, self.obstacles = tool, []  # Jogging intentionally ignores scene collisions.
        self.tool_scene = deepcopy(tool_scene)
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
        self.history, self.history_cursor = [], 0
        self.recording, self.recorded_at = None, time.monotonic()
        self.replay, self.history_request = None, None
        self.wait_for_hold = False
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
                'tool_scene': self.tool_scene,
                'state': [list(x) for x in state], 'direction': direction, 'jog_speed': speed}

    def _sample(self, now):
        # Writers replace the timeline; published curves are immutable. Capture
        # one reference so the CAN reader can also sample without taking a lock.
        timeline = self.timeline
        at, plan = next((entry for entry in reversed(timeline) if entry[0] <= now), timeline[0])
        return sample_jog(plan, now - at), now >= at + plan['duration']

    def _cancel(self, now, *, require_neutral=False):
        self._record(now)
        if self.replay or self.history_request:
            # An interrupted retrace has a different endpoint. Old undo/redo
            # entries must never jump from that new position to an old path.
            self.history, self.history_cursor = [], 0
            self.replay = self.history_request = None
            self.wait_for_hold = True
            self.notice = 'Retrace interrupted. New movement history starts after the arm stops.'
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

    def update(self, direction, speed, sequence, *, cancel=False):
        jog_command(direction, speed, self.tool)
        if type(sequence) is not int or not 0 <= sequence <= 2**53-1:
            raise ValueError('Jog input sequence must be a nonnegative integer')
        with self.lock:
            if self.closed.is_set():
                raise ValueError('Jogging session has ended')
            if sequence <= self.sequence:
                return  # Reordered HTTP replies cannot replay or renew old input.
            now = time.monotonic()
            direction = {k: v for k, v in direction.items() if v}
            if (not cancel and not self.needs_neutral and not self.replay and not self.history_request
                    and not self.error and not self.blocked_reason and not self.notice
                    and now - self.input_at <= INPUT_TIMEOUT
                    and direction == self.direction and speed == self.speed):
                # A held button is a lease renewal. History is already recorded
                # by sampling/planning; do not rebuild it on every HTTP poll.
                self.sequence, self.input_at = sequence, now
                return
            self._record(now)
            if (self.direction or self.replay) and now - self.input_at > INPUT_TIMEOUT:
                self._interrupt(now, 'Controller input stopped arriving; movement has been paused.')
            self.sequence, self.input_at = sequence, now
            if not direction:
                if self.direction or cancel and (self.replay or self.history_request):
                    self._cancel(now)
                self.needs_neutral = False
                self.error = ''
                self.notice = ''
            elif self.needs_neutral:
                raise ValueError(self.error + ' Release both sticks and all direction buttons, then press Resume robot jogging.')
            elif self.replay or self.history_request:
                self._cancel(now)
            if (direction and self.blocked_reason
                    and self._signature(direction) == self._signature(self.blocked_direction)
                    and speed >= self.blocked_speed
                    and max(map(abs, direction.values())) >= .8 * max(map(abs, self.blocked_direction.values()))):
                return  # Keep the reason visible; do not retry an unchanged blocked direction.
            self.blocked_direction, self.blocked_reason = {}, ''
            if direction and self.recording is None and not self.wait_for_hold:
                self._begin_recording(now, speed)
            elif self.recording is not None:
                self.recording['speed'] = max(self.recording['speed'], speed)
            self.direction, self.speed = dict(direction), speed

    def sample(self, now, measured=None):
        if not self.lock.acquire(blocking=False):
            # Input/history/planning must not stall CAN. The already approved
            # curve includes its bounded stop; never extrapolate or wait for a
            # new curve. The writer records history before pruning the timeline.
            return self._sample(now)
        try:
            if measured is not None:
                self.measured = list(measured)
            self._record(now)
            if (self.direction or self.replay) and now - self.input_at > INPUT_TIMEOUT:
                self._interrupt(now, 'Controller input stopped arriving; movement has been paused.')
            return self._sample(now)
        finally:
            self.lock.release()

    def status(self):
        with self.lock:
            now = time.monotonic()
            at, plan = next((entry for entry in reversed(self.timeline) if entry[0] <= now), self.timeline[0])
            return {'sequence': self.sequence, 'neutral_required': self.needs_neutral,
                    'error': self.error, 'collision_checking': False, 'accepted': self.accepted, 'missed_deadlines': self.missed,
                    'deferred_blends': self.deferred,
                    'blocked_direction': dict(self.blocked_direction), 'blocked_reason': self.blocked_reason,
                    'notice': self.notice, 'last_issue': self.last_issue, 'planning': self.planning,
                    'planning_ms': round(self.last_plan_seconds * 1000, 1),
                    'undo_count': self.history_cursor, 'redo_count': len(self.history) - self.history_cursor,
                    'replay': self.replay['action'] if self.replay else self.history_request,
                    'stopped': now >= at + plan['duration']}

    def retrace(self, action, speed, sequence):
        if action not in ('rewind', 'redo'):
            raise ValueError('Choose rewind or redo')
        jog_command({}, speed, self.tool)
        if type(sequence) is not int or not 0 <= sequence <= 2**53-1:
            raise ValueError('Invalid jog input sequence')
        with self.lock:
            if sequence <= self.sequence:
                return
            now = time.monotonic()
            self._record(now)
            if self.closed.is_set() or self.needs_neutral or not self._sample(now)[1]:
                raise ValueError('Wait for jogging to stop before rewinding or redoing')
            if self.replay or self.history_request:
                raise ValueError('A movement is already being retraced')
            index = self.history_cursor - 1 if action == 'rewind' else self.history_cursor
            if not 0 <= index < len(self.history):
                raise ValueError('No movement to ' + action)
            self.sequence, self.input_at, self.speed = sequence, now, speed
            self.direction, self.notice = {}, ''
            self.generation += 1
            self.history_request = action

    def _begin_recording(self, now, speed):
        if not self._sample(now)[1]:
            self.wait_for_hold = True
            return
        del self.history[self.history_cursor:]
        self.recording = {'segments': [], 'duration': 0., 'speed': speed, 'start': self._sample(now)[0][0].copy()}
        self.recorded_at = now

    def _record(self, now):
        """Retain executed polynomial spans, never proposed future movement."""
        move = self.recording
        if move is None or now <= self.recorded_at:
            return
        for i, (at, plan) in enumerate(self.timeline):
            until = min(now, self.timeline[i+1][0] if i+1 < len(self.timeline) else now)
            for piece in plan['pieces']:
                start = at + piece['start']
                lo, hi = max(start, self.recorded_at), min(start+piece['span'], until)
                if hi-lo <= 1e-9:
                    continue
                segments = move['segments']
                if segments and segments[-1]['piece'] is piece and abs(segments[-1]['offset']+segments[-1]['span']-(lo-start)) < 1e-7:
                    segments[-1]['span'] += hi-lo
                else:
                    segments.append({'start': move['duration'], 'span': hi-lo, 'offset': lo-start, 'piece': piece})
                move['duration'] += hi-lo
                if len(segments) > HISTORY_PIECES:
                    self.history, self.history_cursor, self.recording = [], 0, None
                    self.wait_for_hold = True
                    self.notice = 'This movement exceeds the rewind history capacity.'
                    return
        self.recorded_at = now
        if not self.direction and self._sample(now)[1]:
            self.recording = None
            if move['segments']:
                move['end'] = self._sample(now)[0][0].copy()
                move['starts'] = [p['start'] for p in move['segments']]
                self.history.append(move)
                while len(self.history) > HISTORY_MOVES or sum(len(m['segments']) for m in self.history) > HISTORY_PIECES:
                    self.history.pop(0)
                self.history_cursor = len(self.history)

    def _replay_payload(self, state, join):
        replay = self.replay
        move, rate = replay['move'], replay['rate']
        elapsed = max(0., (join-replay['began'])*rate)
        remaining = max(0., move['duration']-elapsed)
        complete = remaining <= PREFIX_SECONDS*rate + 1e-8
        take = min(remaining, PREFIX_SECONDS*rate)
        backward = replay['action'] == 'rewind'
        position = move['duration']-elapsed if backward else elapsed
        slices = []
        while take > 1e-9:
            index = max(0, bisect_right(move['starts'], position - (1e-9 if backward else 0))-1)
            entry = move['segments'][index]
            local = position-entry['start']
            span = min(take, local if backward else entry['span']-local)
            if span <= 1e-10:
                raise ValueError('Retained motion has a time gap')
            piece = entry['piece']
            slices.append({'piece': {'duration': piece['duration'], 'coefficients': np.asarray(piece['coefficients']).tolist()},
                           'offset': entry['offset']+local, 'span': span/rate, 'rate': -rate if backward else rate})
            position += -span if backward else span
            take -= span
        return {**self._payload(state, {}, self.speed), 'replay': slices, 'replay_complete': complete}

    def _work(self):
        zero_planned, last_submitted = 0, 0.
        try:
            while not self.closed.wait(.01):
                now = time.monotonic()
                with self.lock:
                    self._record(now)
                    if self.wait_for_hold:
                        if not self._sample(now)[1]:
                            continue
                        self.wait_for_hold = False
                        if self.direction:
                            self._begin_recording(now, self.speed)
                    if (self.direction or self.replay or self.history_request) and now - self.input_at > INPUT_TIMEOUT:
                        self._interrupt(now, 'Controller input stopped arriving; movement has been paused.')
                    if self.replay and now >= self.replay['ends'] and self._sample(now)[1]:
                        self.history_cursor += -1 if self.replay['action'] == 'rewind' else 1
                        self.replay = None
                        self.notice = 'Movement retraced. Ready to jog, rewind, or redo.'
                        zero_planned = self.generation
                    if self.history_request:
                        action = self.history_request
                        move = self.history[self.history_cursor-1 if action == 'rewind' else self.history_cursor]
                        rate = min(1., self.speed / move['speed'])
                        began = now + JOIN_LEAD
                        self.replay = {'move': move, 'rate': rate, 'began': began,
                                       'ends': began+move['duration']/rate, 'action': action}
                        self.history_request = None
                    direction, speed, generation = dict(self.direction), self.speed, self.generation
                    replay = self.replay
                    if (not direction and not replay and zero_planned == generation) or now - last_submitted < REPLAN_INTERVAL:
                        continue
                    # Release needs only a joint-space brake calculation, so
                    # splice it on the next control tick rather than retaining
                    # the longer lead used for XYZ kinematics.
                    join = now + (JOIN_LEAD if direction or replay else .02)
                    if replay and join >= replay['ends']-1e-8:
                        continue
                    state, _ = self._sample(join)
                    measured = list(self.measured)
                    try:
                        data = self._replay_payload(state, join) if replay else self._payload(state, direction, speed)
                    except Exception as exc:
                        self._interrupt(now, str(exc))
                        continue
                    self.planning = True
                last_submitted = now
                try:
                    candidate = self.worker.plan(data, measured,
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
                        if (self.direction or self.replay) and current - self.input_at > INPUT_TIMEOUT:
                            self._interrupt(current, 'Controller input stopped arriving; movement has been paused.')
                            continue
                        current_state, stopped = self._sample(current)
                        if (not replay and stopped and np.array_equal(current_state[0], state[0])
                                and not np.any(np.asarray(state[1:]))
                                and direction == self.direction and speed == self.speed):
                            # At rest, the bounded boundary is still exact.
                            # Start as soon as validation finishes instead of
                            # waiting for (or missing) a moving splice deadline.
                            join = current + .02
                        elif current >= join - .005:
                            self.missed += 1
                            self.notice = self.last_issue = 'Updating the jog direction; slowing to a hold meanwhile.'
                            if replay:
                                self._cancel(current)
                            continue  # Retry from a new boundary; never splice a late moving curve.
                        # Retain the active curve and at most the short look-ahead.
                        active = max(i for i, entry in enumerate(self.timeline) if entry[0] <= current)
                        self._record(current)
                        self.timeline = [entry for entry in self.timeline[max(0,active-1):] if entry[0] < join] + [(join, candidate)]
                        self.approved.append((join, candidate))
                        self.accepted += 1
                        self.notice = ''
                        if not direction and not replay:
                            zero_planned = generation
                except JogTransitionUnavailable:
                    # Reversing near a speed cap can require finishing more of
                    # the already bounded deceleration before a new blend fits.
                    # Advance along that curve and retry, without a hold gate or
                    # discontinuity. Never substitute an unbounded command.
                    with self.lock:
                        if generation != self.generation:
                            continue
                        if replay:
                            self._cancel(time.monotonic())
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

    def close(self, *, wait=True):
        self.closed.set()
        if wait and self.thread:
            self.thread.join(timeout=3)
