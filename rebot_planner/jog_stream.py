"""Look-ahead jog planning without native geometry or waits in the CAN loop."""
from collections import deque
from copy import deepcopy
from bisect import bisect_right
from itertools import count
import math
import threading
import time
import numpy as np

from .jog import (jog_command, sample_jog, sample_piece, PREFIX_SECONDS, JogTransitionUnavailable,
                  JogDirectionBlocked, LiveMoveRejected, BACKOFF_SPEED, NUDGE_LIMIT_M, MOVE_LIMIT_M)
from .model import tool_pose
from .planning_worker import PlanningWorker

INPUT_TIMEOUT = .35
JOIN_LEAD = .04
REPLAN_INTERVAL = .02
HISTORY_MOVES = 32
HISTORY_PIECES = 12000
# Live sessions (operator decisions 2026-12-03).
LIVE_ITEMS = 60
LIVE_PLAN_TIMEOUT = 20
LIVE_DEFAULT_FORCE_N = 15.
BACKOFF_DEFAULT_MM = 5.
BACKOFF_PATH_SECONDS = 4.
BACKOFF_PATH_STEP = .01
COMPLETED_IDS = 16


def _number(raw, low, high, label):
    if type(raw) not in (int, float) or not math.isfinite(raw) or not low <= raw <= high:
        raise ValueError(f'{label} must be between {low:g} and {high:g}')
    return float(raw)


def live_items(items, tool):
    """Validate a live queue (structure, ranges and joint limits); planning happens later."""
    if not isinstance(items, list) or not 1 <= len(items) <= LIVE_ITEMS:
        raise ValueError(f'A live run needs 1–{LIVE_ITEMS} items')
    checked = []
    for index, raw in enumerate(items, 1):
        if not isinstance(raw, dict) or raw.get('kind') not in ('goto', 'move', 'nudge', 'rewind'):
            raise ValueError(f'Live item {index} must be a goto, move, nudge or rewind')
        kind = raw['kind']
        identifier = raw.get('id')
        if identifier is not None or kind != 'rewind':
            if not isinstance(identifier, str) or not 1 <= len(identifier) <= 64:
                raise ValueError(f'Live item {index} needs an id of 1–64 characters')
        if kind == 'rewind' and raw.get('force_n') is None:
            force_n = None  # A rewind defaults to the retraced move's own force (_live_advance).
        else:
            force_n = _number(raw.get('force_n', LIVE_DEFAULT_FORCE_N), 3, 100, f'Item {index} force')
        item = {'kind': kind, 'id': identifier, 'force_n': force_n,
                'dwell_s': _number(raw.get('dwell_s', 0), 0, 30, f'Item {index} dwell')}
        if kind == 'goto':
            q = raw.get('q')
            if (not isinstance(q, (list, tuple)) or len(q) != 7
                    or any(type(v) not in (int, float) or not math.isfinite(v) for v in q)):
                raise ValueError(f'Live item {index} needs seven finite joint values')
            try:
                tool_pose(q, tool)
            except ValueError as exc:
                raise ValueError(f'Live item {index}: {exc}') from None
            if raw.get('mode') not in ('joint', 'line'):
                raise ValueError(f'Live item {index} mode must be joint or line')
            baseline = raw.get('baseline')
            if baseline is not None and not isinstance(baseline, dict):
                raise ValueError(f'Live item {index} baseline must be an object or null')
            item.update(q=[float(v) for v in q], mode=raw['mode'], baseline=baseline,
                        speed=_number(raw.get('speed'), .05, 1, f'Item {index} speed'))
        elif kind in ('move', 'nudge'):
            # Relative to wherever the arm rests when the item starts (never a stored pose).
            limit = NUDGE_LIMIT_M if kind == 'nudge' else MOVE_LIMIT_M
            delta = raw.get('delta_m')
            if (not isinstance(delta, (list, tuple)) or len(delta) != 3
                    or any(type(v) not in (int, float) or not math.isfinite(v) or abs(v) > limit
                           for v in delta) or not any(delta)):
                raise ValueError(f'Live item {index} {kind} needs three offsets of at most '
                                 f'{limit * 1000:g} mm, not all zero')
            baseline = raw.get('baseline') if kind == 'move' else None
            if baseline is not None and not isinstance(baseline, dict):
                raise ValueError(f'Live item {index} baseline must be an object or null')
            item.update(delta_m=[float(v) for v in delta], mode='line', baseline=baseline,
                        speed=_number(raw.get('speed'), .05, 1, f'Item {index} speed'))
        else:
            item.update(mode=None, baseline=None, speed=None)
        checked.append(item)
    return checked


class JogStream:
    def __init__(self, start, tool, obstacles, check_abort=lambda: None, *, planner=None, tool_scene=None):
        self.tool, self.obstacles = tool, []  # Jogging intentionally ignores scene collisions.
        self.tool_scene = deepcopy(tool_scene)
        self.lock = threading.RLock()
        self.closed = threading.Event()
        self.close_reason = None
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
        self.replay, self.history_request, self.history_meta = None, None, None
        self.wait_for_hold = False
        self.accepted, self.missed, self.deferred = 0, 0, 0
        self.last_plan_seconds = 0.
        # Live queue. `frozen` is the single lock-free attribute the CAN thread
        # publishes: (serial, time, q, trip, kind). It is honoured by _sample
        # until the jog worker has re-anchored the timeline at q.
        self.frozen, self.freeze_handled = None, 0
        self._freeze_serial = count(1)
        self._move_ids = count(1)
        self.live, self.live_mode, self.live_error = None, 'hold', ''
        self.live_progress = (0, 0)
        self.backoff_job, self.trip = None, None
        self.completed = deque(maxlen=64)
        self.completed_ids = deque(maxlen=COMPLETED_IDS)
        # Every clean goto/move/nudge completion, repeats included, with a monotonic serial
        # (the move id) so a client can count retries of the same item.
        self.completions = deque(maxlen=COMPLETED_IDS)
        # Optional (item, move) -> (residual (64, 6) or None, note) check of a goto's
        # recorded baseline. Runs in this worker thread after planning, never in CAN.
        self.baseline_validator = None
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

    def _pending_freeze(self):
        frozen = self.frozen
        return frozen if frozen is not None and frozen[0] != self.freeze_handled else None

    def _sample(self, now):
        frozen = self.frozen
        if frozen is not None and frozen[0] != self.freeze_handled:
            # A guard trip/halt holds immediately, before the worker reacts.
            return (frozen[2].copy(), np.zeros(7), np.zeros(7), np.zeros(7)), True
        # Writers replace the timeline; published curves are immutable. Capture
        # one reference so the CAN reader can also sample without taking a lock.
        timeline = self.timeline
        at, plan = next((entry for entry in reversed(timeline) if entry[0] <= now), timeline[0])
        # A plain bool: status() and the trace's jog_status are JSON. With a numpy
        # duration the comparison is numpy.bool_, which json cannot encode (2026-12-04:
        # status, heartbeat and release replies failed after a straight-line goto).
        return sample_jog(plan, now - at), bool(now >= at + plan['duration'])

    def _cancel(self, now, *, require_neutral=False, reason=''):
        self._record(now)
        replay = self.replay
        meta = replay.get('meta') if replay else None
        if self._live_busy() or meta is not None:
            self._live_stop(reason or 'Live run stopped.')
        if (replay and not replay.get('record')) or self.history_request:
            # An interrupted retrace has a different endpoint. Old undo/redo
            # entries must never jump from that new position to an old path.
            self.history, self.history_cursor = [], 0
            self.replay = self.history_request = self.history_meta = None
            self.wait_for_hold = True
            self.notice = ('Back-off interrupted; holding.' if meta and meta['kind'] == 'backoff' else
                           'Retrace interrupted. New movement history starts after the arm stops.')
        elif replay:
            # A live goto/nudge keeps recording its executed path and bounded
            # stop, so it remains retraceable once the arm is at rest.
            self.replay = None
        self.direction = {}
        self.generation += 1
        self.needs_neutral |= require_neutral
        # Keep the currently executing approved curve, including its stop.
        self.timeline = [entry for entry in self.timeline if entry[0] <= now]

    def _interrupt(self, now, reason):
        self._cancel(now, require_neutral=True, reason=reason)
        self.error = self.last_issue = reason

    @staticmethod
    def _signature(direction):
        return tuple(sorted((key, 1 if value > 0 else -1) for key, value in direction.items() if value))

    def _live_busy(self):
        # live_mode stays 'backoff' from the trip until the back-off ends, including while
        # its job is planned outside the lock (backoff_job and replay are both None then).
        return self.live is not None or self.backoff_job is not None or self.live_mode == 'backoff'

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
                # Live keepalives ({}) take this path too; they never clear a trip.
                self.sequence, self.input_at = sequence, now
                return
            self._record(now)
            if (self.direction or self.replay or self._live_busy()) and now - self.input_at > INPUT_TIMEOUT:
                self._interrupt(now, 'Controller input stopped arriving; movement has been paused.')
            self.sequence, self.input_at = sequence, now
            if not direction:
                if self.direction or cancel and (self.replay or self.history_request or self._live_busy()):
                    self._cancel(now)
                self.needs_neutral = False
                self.error = ''
                self.notice = ''
            elif self.needs_neutral:
                raise ValueError(self.error + ' Release both sticks and all direction buttons, then press Resume robot jogging.')
            elif self.replay or self.history_request or self._live_busy() or self._pending_freeze():
                self._cancel(now, reason='Live run stopped by jog input.')
            if direction:
                self.trip = None  # An explicit jog direction acknowledges a force trip.
                if self.live_mode == 'halted':
                    self.live_mode = 'hold'
            if (direction and self.blocked_reason
                    and self._signature(direction) == self._signature(self.blocked_direction)
                    and speed >= self.blocked_speed
                    and max(map(abs, direction.values())) >= .8 * max(map(abs, self.blocked_direction.values()))):
                return  # Keep the reason visible; do not retry an unchanged blocked direction.
            self.blocked_direction, self.blocked_reason = {}, ''
            if direction and self.recording is None and not self.wait_for_hold:
                self._begin_recording(now, speed)
            elif self.recording is not None and 'live' not in self.recording:
                # Live moves keep their planned speed; keepalives do not retime them.
                self.recording['speed'] = max(self.recording['speed'], speed)
            self.direction, self.speed = dict(direction), speed

    def sample(self, now, measured=None):
        if self._pending_freeze() is not None:
            return self._sample(now)
        if not self.lock.acquire(blocking=False):
            # Input/history/planning must not stall CAN. The already approved
            # curve includes its bounded stop; never extrapolate or wait for a
            # new curve. The writer records history before pruning the timeline.
            return self._sample(now)
        try:
            if measured is not None:
                self.measured = list(measured)
            self._record(now)
            if (self.direction or self.replay or self._live_busy()) and now - self.input_at > INPUT_TIMEOUT:
                self._interrupt(now, 'Controller input stopped arriving; movement has been paused.')
            return self._sample(now)
        finally:
            self.lock.release()

    def status(self):
        with self.lock:
            now = time.monotonic()
            return {'sequence': self.sequence, 'neutral_required': self.needs_neutral,
                    'error': self.error, 'collision_checking': False, 'accepted': self.accepted, 'missed_deadlines': self.missed,
                    'deferred_blends': self.deferred,
                    'blocked_direction': dict(self.blocked_direction), 'blocked_reason': self.blocked_reason,
                    'notice': self.notice, 'last_issue': self.last_issue, 'planning': self.planning,
                    'planning_ms': round(self.last_plan_seconds * 1000, 1),
                    'undo_count': self.history_cursor, 'redo_count': len(self.history) - self.history_cursor,
                    'replay': self.replay['action'] if self.replay else self.history_request,
                    'stopped': self._sample(now)[1]}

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
            if self._pending_freeze() or self._live_busy() or self.live_mode == 'backoff':
                raise ValueError('Wait for the live run or back-off to finish before rewinding or redoing')
            if self.closed.is_set() or self.needs_neutral or not self._sample(now)[1]:
                raise ValueError('Wait for jogging to stop before rewinding or redoing')
            if self.replay or self.history_request:
                raise ValueError('A movement is already being retraced')
            index = self.history_cursor - 1 if action == 'rewind' else self.history_cursor
            if not 0 <= index < len(self.history):
                raise ValueError('No movement to ' + action)
            self.sequence, self.input_at, self.speed = sequence, now, speed
            self.direction, self.notice = {}, ''
            self.trip, self.live_error = None, ''
            if self.live_mode == 'halted':
                self.live_mode = 'hold'
            self.generation += 1
            self.history_request, self.history_meta = action, None

    # ---- Live queue -------------------------------------------------------

    def live_run(self, items, speed, sequence):
        """Replace the live queue; items run back-to-back from rest. Returns False for stale input."""
        jog_command({}, speed, self.tool)
        if type(sequence) is not int or not 0 <= sequence <= 2**53-1:
            raise ValueError('Invalid live input sequence')
        items = live_items(items, self.tool)
        with self.lock:
            if self.closed.is_set():
                raise ValueError('Jogging session has ended')
            if sequence <= self.sequence:
                return False
            now = time.monotonic()
            self._record(now)
            if self._pending_freeze() or self.backoff_job is not None or self.live_mode == 'backoff':
                raise ValueError('Wait for the back-off to finish before starting a live run')
            if (self.replay or self.history_request or self.direction or self.wait_for_hold
                    or not self._sample(now)[1]):
                raise ValueError('Wait for the arm to stop before starting a live run')
            if self.needs_neutral:
                raise ValueError((self.error + ' ').lstrip() + 'Release all jog inputs before starting a live run.')
            available = self.history_cursor
            for item in items:
                if item['kind'] == 'rewind':
                    if available <= 0:
                        raise ValueError('No recorded movement to rewind')
                    available -= 1
                else:
                    available = min(available + 1, HISTORY_MOVES)
            self.sequence, self.input_at, self.speed = sequence, now, speed
            self.generation += 1  # Discards any plan in flight for a previous queue.
            self.live = {'items': items, 'index': 0, 'phase': 'next', 'until': 0.}
            self.live_progress = (0, len(items))
            self.live_mode, self.live_error, self.trip, self.notice = 'moving', '', None, ''
            return True

    def halt(self, sequence):
        """Abrupt hold at the current commanded pose; discard the queue, no back-off."""
        if type(sequence) is not int or not 0 <= sequence <= 2**53-1:
            raise ValueError('Invalid live input sequence')
        now = time.monotonic()
        pending = self._pending_freeze()
        state, stopped = self._sample(now)
        moving = not stopped or pending is not None
        if moving:
            # Lock-free and immediate; also supersedes a not-yet-handled trip.
            self.freeze(now, state[0], None, kind='halt')
        with self.lock:
            if not moving:
                # Re-check under the lock: the worker may have spliced an at-rest first chunk
                # (join = now + 20 ms), possibly while this call waited for the lock. Drop it
                # if it has not started (as _cancel does); hold if it has, or if a CAN trip
                # was published since the lock-free check (keep its measured unload; the
                # halt supersedes the trip, so no back-off follows).
                now = time.monotonic()
                self.timeline = [entry for entry in self.timeline if entry[0] <= now] or self.timeline[:1]
                pending = self._pending_freeze()
                state, stopped = self._sample(now)
                if pending is not None or not stopped:
                    self.freeze(now, pending[2] if pending is not None else state[0], None, kind='halt')
                    moving = True
            held = bool(self.direction)
            if sequence > self.sequence:
                self.sequence, self.input_at = sequence, now
            self._live_stop('')
            self.generation += 1
            self.replay = self.history_request = self.history_meta = None
            self.backoff_job, self.direction = None, {}
            if held:
                # A direction held through the halt is not a new instruction: release first.
                self.needs_neutral = True
                self.error = self.last_issue = 'Halted while a jog direction was held.'
            if moving:
                self.recording = None
                self.history, self.history_cursor = [], 0
            elif self.recording is not None and not self.recording['segments']:
                self.recording = None
            self.trip, self.live_error = None, ''
            self.live_mode = 'halted'
            self.notice = 'Halted at the commanded pose.'

    def acknowledge(self, sequence):
        """An explicit operator command outside the queue (e.g. guide on/off): renew the
        input lease and clear a trip latch / halted state. Returns False for stale input."""
        if type(sequence) is not int or not 0 <= sequence <= 2**53-1:
            raise ValueError('Invalid live input sequence')
        with self.lock:
            if self.closed.is_set():
                raise ValueError('Jogging session has ended')
            if sequence <= self.sequence:
                return False
            self.sequence, self.input_at = sequence, time.monotonic()
            self.trip, self.live_error, self.notice = None, '', ''
            if self.live_mode == 'halted':
                self.live_mode = 'hold'
            return True

    def freeze(self, now, q, trip=None, *, kind='trip'):
        """LOCK-FREE (CAN thread): hold at q immediately; the jog worker does the rest."""
        q = np.array(q, dtype=float)
        if q.shape != (7,) or not np.isfinite(q).all():
            raise ValueError('Freeze needs seven finite joint values')
        self.frozen = (next(self._freeze_serial), now, q, trip, kind)

    def reanchor(self, q):
        """Restart the timeline at rest at q (e.g. after hand guiding); clears history."""
        q = np.array(q, dtype=float)
        if q.shape != (7,) or not np.isfinite(q).all():
            raise ValueError('Re-anchor needs seven finite joint values')
        if self.tool == 'wingman':
            q[6] = 0.
        with self.lock:
            now = time.monotonic()
            if (self._pending_freeze() or self.replay or self.history_request or self._live_busy()
                    or self.direction or not self._sample(now)[1]):
                raise ValueError('Stop the arm before re-anchoring jogging')
            self.generation += 1
            self.recording, self.wait_for_hold = None, False
            self.history, self.history_cursor = [], 0
            self.timeline = [(now, {'duration': 0., 'end': q.tolist(), 'pieces': []})]

    def live_context(self, now):
        """LOCK-FREE (CAN thread): metadata of the live move being executed, or None."""
        if self._pending_freeze() is not None:
            return None
        timeline = self.timeline
        at, plan = next((entry for entry in reversed(timeline) if entry[0] <= now), timeline[0])
        context = plan.get('live')
        if context is None or now >= at + plan['duration']:
            return None
        position = context['source0'] + context['rate'] * min(max(now - at, 0.), context['motion'])
        result = dict(context['meta'])
        result['progress'] = min(1., max(0., position / context['move_duration']))
        return result

    def pop_completed(self):
        """LOCK-FREE drain of finished live moves: {move_id, item_id, kind, clean, key}."""
        events = []
        while True:
            try:
                events.append(self.completed.popleft())
            except IndexError:
                return events

    def live_status(self):
        with self.lock:
            live = self.live
            item = live['items'][live['index']] if live is not None and live['index'] < len(live['items']) else None
            index, length = self.live_progress if live is None else (live['index'], len(live['items']))
            return {'queue': {'index': index, 'length': length,
                              'item_id': item['id'] if item else None, 'kind': item['kind'] if item else None},
                    # A finished step resting through its dwell reports 'dwell' (its completion is
                    # already out): the queue stays, so internally the mode is still 'moving'.
                    'mode': ('dwell' if live is not None and live['phase'] == 'dwell' and self.live_mode == 'moving'
                             else self.live_mode),
                    'trip': deepcopy(self.trip),
                    'completed_ids': list(self.completed_ids), 'completions': list(self.completions),
                    'undo_count': self.history_cursor, 'error': self.live_error}

    def _emit(self, replay, clean):
        meta = replay.get('meta') if replay else None
        if meta is None or replay.get('reported'):
            return
        replay['reported'] = True
        self.completed.append({'move_id': meta['move_id'], 'item_id': meta['item_id'], 'kind': meta['kind'],
                               'clean': clean, 'key': {'q0': meta['q0'], 'q1': meta['q1'], 'mode': meta['mode'],
                                                       'speed': meta['speed'], 'direction': meta['direction']}})
        if clean and meta['kind'] in ('goto', 'move', 'nudge') and meta['item_id']:
            if meta['item_id'] in self.completed_ids:
                self.completed_ids.remove(meta['item_id'])
            self.completed_ids.append(meta['item_id'])
            self.completions.append({'serial': meta['move_id'], 'item_id': meta['item_id'], 'kind': meta['kind']})

    def _drop_queue(self):
        live = self.live
        if live is not None:
            self.live_progress = (live['index'], len(live['items']))
        self.live = None

    def _live_stop(self, reason):
        """Discard the queue/back-off. Committed motion keeps its bounded stop."""
        replay = self.replay
        if replay is not None:
            self._emit(replay, clean=False)
        backoff = self.backoff_job is not None or self.live_mode == 'backoff'
        if self.live is not None and reason:
            self.live_error = self.last_issue = reason
        self._drop_queue()
        self.backoff_job = None
        if backoff and self.trip is not None and not self.trip['backoff_done']:
            self.trip.update(backoff_done=True, backoff_result='interrupted: ' + (reason or 'stopped'))
        self.live_mode = 'hold'

    def _live_fail(self, reason, backoff=False):
        self.live_error = self.last_issue = reason
        self._drop_queue()
        if backoff and self.trip is not None:
            self.trip.update(backoff_done=True, backoff_result='failed: ' + reason)
        self.live_mode = 'hold'

    def _meta(self, kind, item_id, *, q0, q1, mode, speed, force_n, baseline=None, direction=1):
        return {'item_id': item_id, 'kind': kind, 'move_id': next(self._move_ids), 'direction': direction,
                'force_n': force_n, 'baseline': baseline, 'started_at': None,
                'q0': [float(v) for v in q0], 'q1': [float(v) for v in q1], 'mode': mode, 'speed': speed}

    def _live_advance(self, now):
        """Next live step at rest: start a rewind, or return a planning job."""
        live = self.live
        if live['phase'] == 'dwell':
            if now < live['until']:
                return None
            live['index'] += 1
            live['phase'] = 'next'
        if live['phase'] != 'next':
            return None
        if live['index'] >= len(live['items']):
            self._drop_queue()
            self.live_mode = 'hold'
            self.notice = 'Live run complete.'
            return None
        state, stopped = self._sample(now)
        if not stopped or self.wait_for_hold or self.recording is not None:
            return None
        item = live['items'][live['index']]
        if item['kind'] == 'rewind':
            if self.history_cursor <= 0:
                self._live_fail('No recorded movement to rewind')
                return None
            move = self.history[self.history_cursor - 1]
            source = move.get('live') or {}
            # Guard a rewind at the retraced move's own force unless the item sets one.
            force_n = item['force_n'] if item['force_n'] is not None else source.get('force_n', LIVE_DEFAULT_FORCE_N)
            self.history_request = 'rewind'
            self.history_meta = self._meta(
                'rewind', item['id'] or source.get('item_id'), q0=source.get('q0', move['start']),
                q1=source.get('q1', move['end']), mode=source.get('mode', 'jog'),
                speed=source.get('speed', move['speed']), force_n=force_n, direction=-1)
            live['phase'] = 'moving'
            return None
        spec = ({'kind': 'goto', 'q': item['q'], 'mode': item['mode'], 'speed': item['speed']}
                if item['kind'] == 'goto' else
                {'kind': item['kind'], 'delta_m': item['delta_m'], 'speed': item['speed']})
        live['phase'] = 'planning'
        return 'item', item, {**self._payload(state, {}, self.speed), 'live': spec}, state

    def _start_live(self, now, kind, item, move):
        began = now + JOIN_LEAD
        if kind == 'backoff':
            meta = self._meta('backoff', item['item_id'], q0=move['start'], q1=move['end'], mode='joint',
                              speed=BACKOFF_SPEED, force_n=item['force_n'])
        else:
            meta = self._meta(item['kind'], item['id'], q0=move['start'], q1=move['end'], mode=item['mode'],
                              speed=item['speed'], force_n=item['force_n'], baseline=item['baseline'])
            meta['baseline_note'] = item.get('baseline_note')
        meta['started_at'] = began
        self.replay = {'move': move, 'rate': 1., 'began': began, 'ends': began + move['duration'],
                       'action': 'play', 'meta': meta, 'record': kind != 'backoff', 'spliced': False}
        if kind == 'backoff':
            self.live_mode = 'backoff'
        else:
            self._begin_recording(now, item['speed'])
            self.recording['live'] = meta
            self.live['phase'] = 'moving'
        self.notice = ''

    def _live_finished(self, now, replay):
        meta = replay['meta']
        if replay.get('record'):
            self._record(now)  # Finalizes the executed move into history.
        self._emit(replay, clean=True)
        if meta['kind'] == 'backoff':
            self.live_mode = 'hold'
            if self.trip is not None:
                reach = (replay['move'].get('live') or {}).get('reach_m')
                self.trip.update(backoff_done=True, backoff_result='done')
                if reach is not None:
                    self.trip['backoff_moved_mm'] = round(float(reach) * 1000, 1)
            self.notice = 'Backed off along the executed path; holding.'
            return
        live = self.live
        if live is not None:
            live['phase'] = 'dwell'
            live['until'] = now + (live['items'][live['index']]['dwell_s'] or 0.)

    @staticmethod
    def _backoff_source(move, replay, at, history=()):
        """(segments, times) of the last <= 4 s executed, oldest -> newest, or None. Cheap:
        runs under the stream lock; _sample_path evaluates it later without the lock.

        A recording continues the retained history (history[:cursor], newest last, each move
        ending where the next starts), so a trip early in a short nudge still backs off along
        the earlier nudges/moves of the approach; backoff_target cuts at the newest reversal."""
        chain = [move] if move is not None and move['segments'] else []
        if move is not None and (chain or history):
            total = chain[0]['duration'] if chain else 0.
            for previous in reversed(history):  # Newest first: its end is the next one's start.
                if total >= BACKOFF_PATH_SECONDS:
                    break
                chain.insert(0, previous)
                total += previous['duration']
            offsets = np.r_[0., np.cumsum([entry['duration'] for entry in chain])]
            base = float(offsets[-1])
            first = max(0., base - BACKOFF_PATH_SECONDS)
            segments = []
            # Shallow copies of only the window's segments on one timeline, newest first
            # (a long jog may hold thousands): published pieces are immutable.
            for entry, offset in zip(reversed(chain), reversed(offsets[:-1])):
                for segment in reversed(entry['segments']):
                    if offset + segment['start'] + segment['span'] < first:
                        break
                    segments.append({**segment, 'start': offset + segment['start']})
            source = {'segments': segments[::-1]}
            times = np.r_[np.arange(first, base, BACKOFF_PATH_STEP), base]
        elif replay is not None and replay['began'] < at:
            source, rate = replay['move'], replay['rate']
            elapsed = min(source['duration'], (at - replay['began']) * rate)
            if replay['action'] == 'rewind':
                position = source['duration'] - elapsed
                first = min(source['duration'], position + BACKOFF_PATH_SECONDS * rate)
                times = np.r_[np.arange(first, position, -BACKOFF_PATH_STEP * rate), position]
            else:
                first = max(0., elapsed - BACKOFF_PATH_SECONDS * rate)
                times = np.r_[np.arange(first, elapsed, BACKOFF_PATH_STEP * rate), elapsed]
        else:
            return None
        return (source['segments'], times) if len(times) >= 2 else None

    @staticmethod
    def _sample_path(segments, times):
        """Commanded joint samples at `times`. Lock-free: after a freeze the segments are no
        longer owned by a recording or history, and published pieces are immutable."""
        starts = [segment['start'] for segment in segments]
        path = []
        for t in times:
            segment = segments[max(0, bisect_right(starts, t) - 1)]
            local = min(max(t - segment['start'], 0.), segment['span'])
            path.append(sample_piece(segment['piece'], segment['offset'] + local)[0].tolist())
        return path

    @staticmethod
    def _trim(move, excess):
        while excess > 1e-12 and move['segments']:
            segment = move['segments'][-1]
            cut = min(excess, segment['span'])
            segment['span'] -= cut
            move['duration'] -= cut
            excess -= cut
            if segment['span'] <= 1e-12:
                move['segments'].pop()

    def _handle_freeze(self, frozen):
        serial, at, q, trip, kind = frozen
        held = bool(self.direction)  # Also catches a renewal that arrived before this ran.
        move = self.recording
        if move is not None:
            self._record(at)
            if self.recorded_at > at:
                self._trim(move, self.recorded_at - at)
                self.recorded_at = at
        replay = self.replay
        meta = replay.get('meta') if replay else None
        was_backoff = self.live_mode == 'backoff' or self.backoff_job is not None
        source = (self._backoff_source(move, replay, at, self.history[:self.history_cursor])
                  if trip is not None and not was_backoff else None)
        if replay is not None:
            self._emit(replay, clean=False)
        self._drop_queue()
        self.generation += 1
        self.replay = self.history_request = self.history_meta = self.backoff_job = None
        self.recording, self.direction, self.wait_for_hold = None, {}, False
        # The hold is at a pose the retained curves do not start from (measured
        # pose, or a commanded pose reached with nonzero velocity): drop history.
        self.history, self.history_cursor = [], 0
        self.timeline = [(at, {'duration': 0., 'end': q.tolist(), 'pieces': []})]
        self.freeze_handled = serial
        if trip is None:
            self.live_mode = 'halted' if kind == 'halt' else 'hold'
            return
        try:
            millimeters = min(20., max(1., float(trip.get('backoff_mm', BACKOFF_DEFAULT_MM))))
            if not math.isfinite(millimeters):
                raise ValueError
        except (TypeError, ValueError, AttributeError):
            millimeters = BACKOFF_DEFAULT_MM
        trip = dict(trip) if isinstance(trip, dict) else {}
        no_backoff = trip.pop('no_backoff', False)
        self.trip = {**trip, 'backoff_mm': millimeters,
                     'at_q': q.tolist(), 'backoff_done': False, 'backoff_result': ''}
        self.notice = 'Force guard tripped; holding at the measured pose.'
        self.live_mode = 'hold'
        if held:
            # A direction held from before the trip is not a new instruction (operator
            # decision 2026-12-03): refuse it until all inputs are released; only a fresh
            # press then acknowledges the trip. Refused renewals still renew the lease,
            # so the back-off runs to completion.
            self.needs_neutral = True
            self.error = self.last_issue = 'Force guard tripped while jogging.'
        if no_backoff:
            # Rated torque at a hold or while hand guiding: no executed path to retreat along.
            self.trip.update(backoff_done=True, backoff_result='skipped: ' + str(no_backoff))
        elif was_backoff:
            self.trip.update(backoff_done=True, backoff_result='skipped: tripped during back-off')
        elif source is None:
            self.trip.update(backoff_done=True, backoff_result='skipped: no executed path to back off along')
        else:
            self.backoff_job = {'source': source, 'measured': q.tolist(), 'backoff_m': millimeters / 1000,
                                'force_n': meta['force_n'] if meta else LIVE_DEFAULT_FORCE_N,
                                'item_id': self.trip.get('item_id', meta['item_id'] if meta else None)}
            self.live_mode = 'backoff'

    def _plan_live(self, job, generation):
        kind, item, data, state = job
        began, error = time.monotonic(), None
        try:
            if kind == 'backoff':
                # Sampled here, outside the stream lock, so a trip never holds the lock
                # (and through transition_lock the CAN tick) for hundreds of evaluations.
                data['live']['path'] = self._sample_path(*item['source'])
            move = self.worker.plan(data, list(self.measured), timeout=LIVE_PLAN_TIMEOUT,
                                    check_state=self._check_closed)
            for segment in move['segments']:
                segment['piece']['coefficients'] = np.asarray(segment['piece']['coefficients'])
        except LiveMoveRejected as exc:
            error = str(exc)
        except Exception as exc:
            if self.closed.is_set():
                return
            error = str(exc)
        if not error and kind == 'item':
            # A recorded baseline applies only to the exact planned move; otherwise
            # the guard uses the model baseline. Checked here, never in CAN.
            residual, note = None, None
            if item.get('baseline') is not None:
                if self.baseline_validator is None:
                    note = 'model baseline: recorded baselines are unavailable in this session'
                else:
                    try:
                        residual, note = self.baseline_validator(item, move)
                    except Exception as exc:
                        residual, note = None, f'model baseline: {exc}'
            item = {**item, 'baseline': residual, 'baseline_note': note}
        with self.lock:
            self.planning = False
            self.last_plan_seconds = time.monotonic() - began
            if generation != self.generation or self.closed.is_set():
                return
            if error:
                self._live_fail(('Back-off not possible: ' if kind == 'backoff' else '') + error,
                                backoff=kind == 'backoff')
                return
            now = time.monotonic()
            current, stopped = self._sample(now)
            if self._pending_freeze() or not stopped or not np.array_equal(current[0], state[0]):
                self._live_fail('The arm moved while the live move was planned', backoff=kind == 'backoff')
                return
            self._start_live(now, kind, item, move)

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
        if move is None:
            return
        frozen = self._pending_freeze()
        if frozen is not None:
            now = min(now, frozen[1])  # Nothing after a freeze was executed.
        if now > self.recorded_at:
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
        if (frozen is None and not self.direction and not (self.replay and self.replay.get('record'))
                and self._sample(now)[1]):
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
        context = None if replay.get('meta') is None else {
            'meta': replay['meta'], 'source0': position, 'rate': -rate if backward else rate,
            'motion': take/rate, 'move_duration': move['duration']}
        slices = []
        while take > 1e-9:
            index = max(0, bisect_right(move['starts'], position - (1e-9 if backward else 0))-1)
            entry = move['segments'][index]
            local = position-entry['start']
            span = min(take, local if backward else entry['span']-local)
            if (span <= 1e-10 and not backward and index + 1 < len(move['segments'])
                    and move['starts'][index+1] - position <= 1e-9):
                position = move['starts'][index+1]  # Rounding at a piece boundary.
                continue
            if span <= 1e-10:
                raise ValueError('Retained motion has a time gap')
            piece = entry['piece']
            slices.append({'piece': {'duration': piece['duration'], 'coefficients': np.asarray(piece['coefficients']).tolist()},
                           'offset': entry['offset']+local, 'span': span/rate, 'rate': -rate if backward else rate})
            position += -span if backward else span
            take -= span
        return {**self._payload(state, {}, self.speed), 'replay': slices, 'replay_complete': complete}, context

    def _stop_context(self, join):
        """A stop spliced into an interrupted live move keeps that move's guard context
        (same move id, thresholds and baseline; progress frozen where the stop begins):
        no fresh grace or default-force re-arm while the arm still decelerates."""
        at, plan = next((entry for entry in reversed(self.timeline) if entry[0] <= join), self.timeline[0])
        source = plan.get('live')
        if source is None or join >= at + plan['duration']:
            return None
        position = source['source0'] + source['rate'] * min(max(join - at, 0.), source['motion'])
        return {**source, 'source0': position, 'rate': 0., 'motion': 0.}

    def _work(self):
        zero_planned, last_submitted = 0, 0.
        try:
            while not self.closed.wait(.01):
                now = time.monotonic()
                job = None
                with self.lock:
                    if self.closed.is_set():
                        break  # Closed during the wait: never finish work on the virtual timeline.
                    frozen = self._pending_freeze()
                    if frozen is not None:
                        self._handle_freeze(frozen)
                        zero_planned = self.generation
                        continue
                    self._record(now)
                    if self.wait_for_hold:
                        if not self._sample(now)[1]:
                            continue
                        self.wait_for_hold = False
                        if self.direction:
                            self._begin_recording(now, self.speed)
                    if ((self.direction or self.replay or self.history_request or self._live_busy())
                            and now - self.input_at > INPUT_TIMEOUT):
                        self._interrupt(now, 'Controller input stopped arriving; movement has been paused.')
                    if (self.replay and now >= self.replay['ends'] and self._sample(now)[1]
                            and not self.replay.get('complete')):
                        # The last approved chunk ended in its bounded stop before the move's
                        # end (the worker fell behind): an interrupted move, not a completion.
                        self._cancel(now, reason='Live move stopped short: planning fell behind; holding.')
                        zero_planned = self.generation
                    if self.replay and now >= self.replay['ends'] and self._sample(now)[1]:
                        replay = self.replay
                        if replay['action'] in ('rewind', 'redo'):
                            self.history_cursor += -1 if replay['action'] == 'rewind' else 1
                        self.replay = None
                        zero_planned = self.generation
                        if replay.get('meta') is None:
                            self.notice = 'Movement retraced. Ready to jog, rewind, or redo.'
                        else:
                            self._live_finished(now, replay)
                    if self.history_request:
                        action = self.history_request
                        move = self.history[self.history_cursor-1 if action == 'rewind' else self.history_cursor]
                        # A live rewind of a live move retraces it at its executed speed.
                        rate = (1. if self.history_meta is not None and 'live' in move
                                else min(1., self.speed / move['speed']))
                        began = now + JOIN_LEAD
                        self.replay = {'move': move, 'rate': rate, 'began': began,
                                       'ends': began+move['duration']/rate, 'action': action,
                                       'meta': self.history_meta, 'spliced': False}
                        if self.history_meta is not None:
                            self.history_meta['started_at'] = began
                        self.history_request = self.history_meta = None
                    if not self.replay and not self.direction:
                        if self.backoff_job is not None:
                            if self._sample(now)[1]:
                                backoff, self.backoff_job = self.backoff_job, None
                                state = self._sample(now)[0]
                                job = ('backoff', backoff, {**self._payload(state, {}, self.speed), 'live': {
                                    'kind': 'backoff', 'path': None, 'measured': backoff['measured'],
                                    'backoff_m': backoff['backoff_m']}}, state)
                        elif self.live is not None:
                            job = self._live_advance(now)
                            if self.history_request:
                                continue  # A live rewind starts on the next pass.
                    if job is not None:
                        generation = self.generation
                        self.planning = True
                    else:
                        direction, speed, generation = dict(self.direction), self.speed, self.generation
                        replay = self.replay
                        if ((not direction and not replay and (zero_planned == generation or self._live_busy()))
                                or now - last_submitted < REPLAN_INTERVAL):
                            continue
                        # Release needs only a joint-space brake calculation, so
                        # splice it on the next control tick rather than retaining
                        # the longer lead used for XYZ kinematics.
                        join = now + (JOIN_LEAD if direction or replay else .02)
                        if replay and not replay['spliced']:
                            # The first chunk starts exactly at the move's beginning, at rest.
                            replay['ends'] += join - replay['began']
                            replay['began'] = join
                            if replay.get('meta') is not None:
                                replay['meta']['started_at'] = join
                        if replay and join >= replay['ends']-1e-8:
                            continue
                        state, _ = self._sample(join)
                        measured = list(self.measured)
                        context = None
                        try:
                            if replay:
                                data, context = self._replay_payload(state, join)
                            else:
                                data = self._payload(state, direction, speed)
                                if not direction:
                                    context = self._stop_context(join)
                        except Exception as exc:
                            self._interrupt(now, str(exc))
                            continue
                        self.planning = True
                if job is not None:
                    # Live moves are planned whole, at rest; no splice deadline applies.
                    self._plan_live(job, generation)
                    continue
                last_submitted = now
                try:
                    candidate = self.worker.plan(data, measured,
                        timeout=2, check_state=lambda: self._check_closed())
                    elapsed = time.monotonic() - now
                    # Compile once off the CAN thread; sampling is only Horner evaluation.
                    for piece in candidate['pieces']:
                        piece['coefficients'] = np.asarray(piece['coefficients'])
                    if context is not None:
                        candidate['live'] = context
                    with self.lock:
                        self.last_plan_seconds = elapsed
                        current = time.monotonic()
                        if generation != self.generation or self.closed.is_set() or self._pending_freeze():
                            continue
                        if (self.direction or self.replay) and current - self.input_at > INPUT_TIMEOUT:
                            self._interrupt(current, 'Controller input stopped arriving; movement has been paused.')
                            continue
                        current_state, stopped = self._sample(current)
                        first = replay is not None and replay is self.replay and not replay['spliced']
                        if (stopped and np.array_equal(current_state[0], state[0])
                                and not np.any(np.asarray(state[1:]))
                                and (first or (not replay and direction == self.direction and speed == self.speed))):
                            # At rest, the bounded boundary is still exact.
                            # Start as soon as validation finishes instead of
                            # waiting for (or missing) a moving splice deadline.
                            # A retrace/live move's first chunk shifts its clock.
                            shifted = current + .02
                            if first:
                                replay['began'] += shifted - join
                                replay['ends'] += shifted - join
                                if replay.get('meta') is not None:
                                    replay['meta']['started_at'] = replay['began']
                            join = shifted
                        elif current >= join - .005:
                            self.missed += 1
                            self.notice = self.last_issue = 'Updating the jog direction; slowing to a hold meanwhile.'
                            if replay:
                                self._cancel(current, reason='Live move stopped: the planner missed its splice deadline.')
                            continue  # Retry from a new boundary; never splice a late moving curve.
                        if replay is not None:
                            replay['spliced'] = True
                            replay['complete'] = bool(data.get('replay_complete'))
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
                            self._cancel(time.monotonic(), reason='Live move stopped: its retained path changed.')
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
            with self.lock:
                # Closed with live work active (powered hold, Release, session end): the queue,
                # back-off or live retrace did not finish. Never let its virtual timeline report
                # a completion or a 'done' back-off the arm did not execute.
                if self._live_busy() or (self.replay is not None and self.replay.get('meta') is not None):
                    self._live_stop(self.close_reason or 'Stopped: the live session ended')
            self.closed.set()
            self.worker.close()

    def _check_closed(self):
        if self.closed.is_set():
            raise ValueError('Jog session closed')

    def close(self, *, wait=True, reason=None):
        """Stop the worker. Lock-free (CAN thread on a powered hold): the worker thread
        marks unfinished live work interrupted with `reason` before it exits."""
        if reason and not self.closed.is_set():
            self.close_reason = reason
        self.closed.set()
        if wait and self.thread:
            self.thread.join(timeout=3)
