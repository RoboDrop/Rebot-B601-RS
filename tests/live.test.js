import test from 'node:test';
import assert from 'node:assert/strict';
import {
  defaultLiveTape, validateLiveTape, validBaseline, newLiveStep, insertLiveStep, updateLiveStep, moveLiveStep,
  removeLiveStep, touchUpLiveStep, storeBaseline, baselineRequests, needsBaseline, gotoItem, nudgeItem,
  initialLiveTrack, advanceLiveTrack, liveUndoCount, nextQueue, runQueue, backQueue, retryQueue, liveQueues,
  liveKeyAction, LIVE_KEYS, liveStartProblem, liveCommandProblem, liveStatusText, liveTripSummary, nextLiveStepName,
  trackAfterDelete, liveCursorMissing, liveBackoffOutcome, liveBackoffFact, liveOwnedBy, liveHiddenHalt,
  baselineCurrent, liveBaselineIdentity, LIVE_HISTORY_MOVES, liveNudgeGate, liveAtMeasured,
  liveSources, liveSourceProblem, liveStepFromSource, insertLiveSteps, sourceItem,
  liveControllerDirection, liveControllerSpeed, LIVE_MAX_STEPS, liveImportSequence, strokeForce,
  newLiveMove, moveItem, stepItem, reachQueue, queueSummary, deltaText,
} from '../web/src/live.js';
import { defaultDocument, validateDocument, capturedRobotPose, HOME, LOW, HIGH } from '../web/src/document.js';

const q = (j1 = 0) => [j1, 1.2, 1.6, 0, 0, 0, 0];
function tape(n = 4) {
  return { ...defaultLiveTape(), steps: Array.from({ length: n }, (_, i) =>
    ({ ...newLiveStep(q(i / 10), { name: `S${i + 1}`, id: `s${i + 1}` }) })) };
}
function baseline(step, previous, extra = {}) {
  return { version: 1, bins: 64, source: 'recorded pass 2026-12-03T10:00:00Z',
    key: { q0: [...(previous?.q ?? q(-1))], q1: [...step.q], mode: step.mode, speed: step.speed,
      tool_identity: 'wingman:abc', gravity_sha: 'f00', direction: 'forward' },
    residual_nm: Array.from({ length: 64 }, (_, b) => Array(6).fill(.123456789 * (b % 3))),
    spread_nm: Array.from({ length: 64 }, () => Array(6).fill(.05)), ...extra };
}
const hw = (live, undo = 0, extra = {}) => ({ phase: 'holding', live: { mode: 'hold', trip: null, ...live },
  jog_stream: { undo_count: undo }, ...extra });
// status.live.completions for clean completions in order (serials 1, 2, ...).
const done = (...ids) => ids.map((item_id, i) => ({ serial: i + 1, item_id, kind: item_id.startsWith('nudge') ? 'nudge' : 'goto' }));

test('live tape validation fills defaults, bounds every field, regenerates ids and drops malformed baselines', () => {
  assert.deepEqual(validateLiveTape(undefined), { steps: [], backoff_mm: 5, nudge_mm: 1, speed: .3 });
  const t = tape(2);
  t.steps[1].baseline = baseline(t.steps[1], t.steps[0]);
  t.steps[0].baseline = { version: 1, bins: 64, key: {}, residual_nm: [] };
  let n = 0;
  const v = validateLiveTape(JSON.parse(JSON.stringify(t)), () => `new-${++n}`);
  assert.deepEqual(v.steps.map(s => s.id), ['new-1', 'new-2']);
  assert.equal(v.steps[0].baseline, null);
  assert.ok(validBaseline(v.steps[1].baseline));
  assert.equal(v.steps[1].baseline.residual_nm[1][0], .1235); // compacted to 0.1 mN·m
  assert.deepEqual(v.steps[1].baseline.key, t.steps[1].baseline.key); // key kept exact
  const sparse = validateLiveTape({ steps: [{ name: 'Old', q: q() }] });
  assert.deepEqual([sparse.steps[0].mode, sparse.steps[0].speed, sparse.steps[0].force_n, sparse.steps[0].dwell_s, sparse.steps[0].baseline],
    ['joint', .3, 15, 0, null]);
  const bad = [
    { steps: Array.from({ length: 61 }, (_, i) => ({ name: `${i}`, q: q() })) },
    { steps: [{ name: 'x'.repeat(81), q: q() }] }, { steps: [{ name: 'a', q: q().slice(0, 6) }] },
    { steps: [{ name: 'a', q: q(), mode: 'arc' }] }, { steps: [{ name: 'a', q: q(), speed: .04 }] },
    { steps: [{ name: 'a', q: q(), speed: 1.01 }] }, { steps: [{ name: 'a', q: q(), force_n: 2 }] },
    { steps: [{ name: 'a', q: q(), force_n: 101 }] }, { steps: [{ name: 'a', q: q(), dwell_s: 31 }] },
    { steps: [{ name: 'a', q: q(), dwell_s: -1 }] }, { backoff_mm: .5 }, { backoff_mm: 21 }, { nudge_mm: 0 },
    { speed: '0.3' }, { steps: 'none' }, [], 'tape',
  ];
  for (const live of bad) assert.throws(() => validateLiveTape(live), /Invalid live tape/, JSON.stringify(live).slice(0, 60));
});

test('doc.live round trips through validateDocument and survives export/import', () => {
  const d = defaultDocument();
  assert.deepEqual(d.live, defaultLiveTape());
  const t = tape(3);
  t.steps[2].baseline = baseline(t.steps[2], t.steps[1]);
  d.live = { ...t, backoff_mm: 8, nudge_mm: 5, speed: .5 };
  const loaded = validateDocument(JSON.parse(JSON.stringify(d)));
  assert.equal(loaded.live.steps.length, 3);
  assert.equal(loaded.live.backoff_mm, 8);
  assert.equal(loaded.live.nudge_mm, 5);
  assert.deepEqual(loaded.live.steps.map(s => s.name), ['S1', 'S2', 'S3']);
  assert.ok(loaded.live.steps.every((s, i) => s.id !== t.steps[i].id));
  assert.deepEqual(loaded.live.steps[2].q, t.steps[2].q);
  assert.ok(validBaseline(loaded.live.steps[2].baseline));
  const legacy = defaultDocument(); delete legacy.live;
  assert.deepEqual(validateDocument(legacy).live, defaultLiveTape());
  assert.throws(() => validateDocument({ ...d, live: { steps: [{ name: 'a', q: q(), force_n: 500 }] } }), /Invalid live tape/);
});

test('tape editing inserts after the cursor, reorders, and drops baselines when the recorded key changes', () => {
  let t = tape(3);
  t = insertLiveStep(t, newLiveStep(q(.9), { id: 'm', name: nextLiveStepName(t) }), 's1');
  assert.deepEqual(t.steps.map(s => s.id), ['s1', 'm', 's2', 's3']);
  assert.equal(t.steps[1].name, 'Step 4');
  t = insertLiveStep(t, newLiveStep(q(), { id: 'end' }), null);
  assert.equal(t.steps.at(-1).id, 'end');
  assert.throws(() => insertLiveStep({ ...t, steps: Array(60).fill(t.steps[0]) }, t.steps[0]), /limited to 60/);
  t = moveLiveStep(t, 'm', -1);
  assert.deepEqual(t.steps.slice(0, 2).map(s => s.id), ['m', 's1']);
  assert.equal(moveLiveStep(t, 'm', -1), t);
  t = removeLiveStep(t, 'end');
  const withBaseline = storeBaseline(t, 's2', baseline(t.steps[2], t.steps[1]));
  assert.ok(withBaseline.steps[2].baseline);
  assert.ok(updateLiveStep(withBaseline, 's2', { name: 'Renamed', force_n: 8, dwell_s: 2 }).steps[2].baseline);
  for (const change of [{ mode: 'line' }, { speed: .5 }, { q: q(.7) }])
    assert.equal(updateLiveStep(withBaseline, 's2', change).steps[2].baseline, null);
  const touched = touchUpLiveStep(withBaseline, 's2', q(.33));
  assert.equal(touched.steps[2].baseline, null);
  assert.deepEqual(touched.steps[2].q, q(.33));
});

test('recorded baselines are requested once missing or stale and stored only for the step target', () => {
  const t = tape(3);
  assert.deepEqual(baselineRequests(t, ['s2', 'nudge-1', 'gone', 's2']), ['s2']);
  const fresh = baseline(t.steps[1], t.steps[0]);
  const stored = storeBaseline(t, 's2', fresh);
  assert.equal(needsBaseline(stored, 's2'), false);
  assert.deepEqual(baselineRequests(stored, ['s2']), []);
  // A recording for an old target, mode or speed never lands on the step.
  assert.equal(storeBaseline(t, 's2', baseline({ ...t.steps[1], q: q(.4) }, t.steps[0])), t);
  assert.equal(storeBaseline(t, 's2', baseline({ ...t.steps[1], speed: .6 }, t.steps[0])), t);
  assert.equal(storeBaseline(t, 's2', { ...fresh, bins: 32 }), t);
  // Approached from elsewhere: requested again, but a non-canonical pass does
  // not replace a canonical one; it does fill a missing baseline.
  const offPath = baseline(t.steps[1], t.steps[2]);
  assert.equal(storeBaseline(stored, 's2', offPath), stored);
  assert.ok(storeBaseline(t, 's2', offPath).steps[1].baseline);
  assert.equal(needsBaseline(storeBaseline(t, 's2', offPath), 's2'), true);
  const goto = gotoItem(stored.steps[1]);
  assert.deepEqual(Object.keys(goto).sort(), ['baseline', 'dwell_s', 'force_n', 'id', 'kind', 'mode', 'q', 'speed']);
  assert.equal(goto.baseline.key.q1, stored.steps[1].baseline.key.q1);
  assert.equal(gotoItem(t.steps[0]).baseline, null);
});

test('nudge items are bounded straight base-frame deltas', () => {
  assert.deepEqual(nudgeItem('z', -1, 5, { speed: .4, force_n: 12, id: 'n1' }),
    { kind: 'nudge', id: 'n1', delta_m: [0, 0, -.005], speed: .4, force_n: 12 });
  assert.deepEqual(nudgeItem('x', 1, .1, { id: 'n' }).delta_m, [.0001, 0, 0]);
  assert.match(nudgeItem('y', 1, 1).id, /^nudge-/);
  for (const args of [['w', 1, 1], ['x', 2, 1], ['x', 1, 0], ['x', 1, 21]]) assert.throws(() => nudgeItem(...args));
});

test('session tracking follows completions, rewinds, nudges, trips and guiding', () => {
  const t = tape(4), ids = t.steps.map(s => s.id);
  let track = advanceLiveTrack(initialLiveTrack(), hw({}, 0), ids);
  assert.equal(track.undo, 0);
  assert.equal(track, advanceLiveTrack(track, hw({}, 0), ids)); // unchanged status keeps identity
  track = advanceLiveTrack(track, hw({ mode: 'moving', queue: { item_id: 's1' } }, 0), ids);
  assert.equal(track.at, false);
  track = advanceLiveTrack(track, hw({ completions: done('s1') }, 1), ids);
  assert.deepEqual([track.cursor, track.at], ['s1', true]);
  track = advanceLiveTrack(track, hw({ completions: done('s1', 's2') }, 2), ids);
  assert.deepEqual([track.cursor, track.at, track.stack.at(-1)], ['s2', true, { from: 's1', to: 's2' }]);
  // Back: confident rewind of the move into s2, then the tracker returns to s1.
  assert.deepEqual(backQueue(t, track, 2), [{ kind: 'rewind' }]);
  const rewound = advanceLiveTrack(track, hw({ completions: done('s1', 's2') }, 1), ids);
  assert.deepEqual([rewound.cursor, rewound.at], ['s1', true]);
  // Retry with history: rewind and go again (both inside one status interval).
  assert.deepEqual(retryQueue(t, track, 2).map(i => i.kind), ['rewind', 'goto']);
  const retried = advanceLiveTrack(track, hw({ completions: done('s1', 's2', 's2') }, 2), ids);
  assert.deepEqual([retried.cursor, retried.at], ['s2', true]);
  // Nudge leaves the step: Back returns to it with a goto, never a rewind.
  const nudged = advanceLiveTrack(track, hw({ completions: done('s1', 's2', 'nudge-1') }, 3), ids);
  assert.deepEqual([nudged.cursor, nudged.at], ['s2', false]);
  assert.deepEqual(backQueue(t, nudged, 3), [gotoItem(t.steps[1])]);
  // Trip on the way to s3: partial move recorded, arm off-step, retry targets s3 from s2.
  const trip = { item_id: 's3', force_n: 20, threshold_n: 15, baseline: 'model', backoff_mm: 5, backoff_done: true, at_q: q(.25) };
  const tripped = advanceLiveTrack(track, hw({ completions: done('s1', 's2'), trip }, 3), ids);
  assert.deepEqual([tripped.cursor, tripped.at], ['s2', false]);
  assert.deepEqual(retryQueue(t, tripped, 3, trip).map(i => i.id), ['s2', 's3']);
  assert.deepEqual(backQueue(t, tripped, 3), [gotoItem(t.steps[1])]);
  assert.deepEqual(nextQueue(t, tripped).map(i => i.id), ['s3']);
  // Several completions in one interval; then guiding clears history.
  const fast = advanceLiveTrack(track, hw({ completions: done('s1', 's2', 's3', 's4') }, 4), ids);
  assert.deepEqual([fast.cursor, fast.at, fast.stack.length], ['s4', true, 4]);
  const guided = advanceLiveTrack(fast, hw({ mode: 'guide', completions: done('s1', 's2', 's3', 's4') }, 0), ids);
  assert.deepEqual([guided.at, guided.stack], [false, []]);
  assert.deepEqual(backQueue(t, guided, 0), [gotoItem(t.steps[3])]);
  // History cleared by the server (e.g. interrupted retrace): no trusted position.
  const cleared = advanceLiveTrack(fast, hw({ mode: 'halted', completions: done('s1', 's2', 's3', 's4') }, 0), ids);
  assert.deepEqual([cleared.cursor, cleared.at], ['s4', false]);
});

test('queue builders: next, run to end, back without history, retry without history', () => {
  const t = tape(3);
  const idle = { ...initialLiveTrack(), undo: 0 };
  assert.deepEqual(nextQueue(t, idle).map(i => i.id), ['s1']);
  assert.deepEqual(runQueue(t, idle).map(i => i.id), ['s1', 's2', 's3']);
  assert.equal(backQueue(t, idle, 0), null);
  assert.equal(retryQueue(t, idle, 0), null);
  const t2 = { ...t, steps: t.steps.map((s, i) => i === 2 ? { ...s, dwell_s: 2.5 } : s) };
  const at2 = { ...idle, cursor: 's2', at: true };
  assert.deepEqual(runQueue(t2, at2).map(i => [i.id, i.dwell_s]), [['s3', 2.5]]);
  assert.deepEqual(backQueue(t2, at2, 0).map(i => i.id), ['s1']); // no history: previous step
  assert.deepEqual(retryQueue(t2, at2, 0).map(i => i.id), ['s1', 's2']);
  const at1 = { ...idle, cursor: 's1', at: true };
  assert.equal(backQueue(t, at1, 0), null);
  assert.deepEqual(retryQueue(t, at1, 0).map(i => i.id), ['s1']);
  const atEnd = { ...idle, cursor: 's3', at: true };
  assert.equal(nextQueue(t, atEnd), null);
  assert.equal(runQueue(t, atEnd), null);
  // History that ended somewhere else is never rewound.
  const mismatch = { ...at2, stack: [{ from: 's1', to: 's3' }] };
  assert.deepEqual(backQueue(t, mismatch, 1).map(i => i.kind), ['goto']);
  assert.deepEqual(backQueue(t, { ...at2, stack: [{ from: 's1', to: 's2' }] }, 0).map(i => i.kind), ['goto']);
  const queues = liveQueues(t, at2, hw({}, 0));
  assert.deepEqual(Object.keys(queues), ['next', 'run', 'back', 'retry']);
});

test('live key map avoids reserved keys and honours Shift only for Space', () => {
  const key = (k, extra = {}) => liveKeyAction({ key: k, ...extra });
  assert.deepEqual(key(' '), { action: 'next', session: true, repeat: false });
  assert.equal(key(' ', { shiftKey: true }).action, 'run');
  assert.equal(key('Backspace').action, 'back');
  assert.equal(key('r').action, 'retry');
  assert.equal(key('R', { shiftKey: true }), null);
  assert.deepEqual(key('m'), { action: 'mark', session: false, repeat: false });
  assert.deepEqual(key('u'), { action: 'touch_up', session: false, repeat: false });
  assert.equal(key('g').session, true);
  assert.deepEqual(key('ArrowLeft'), { action: 'nudge', axis: 'x', sign: -1, session: true, repeat: true });
  assert.deepEqual([key('ArrowUp').axis, key('ArrowUp').sign], ['y', 1]);
  assert.deepEqual([key('PageDown').axis, key('PageDown').sign], ['z', -1]);
  for (const k of ['c', 'e', 'l', '1', '2', '3', '?', 'Escape', 'z']) assert.equal(key(k), null, k);
  for (const modifier of ['metaKey', 'ctrlKey', 'altKey']) assert.equal(key(' ', { [modifier]: true }), null);
  assert.ok(LIVE_KEYS.every(k => !/^[CEL123?]$/.test(k.keys)));
});

test('start and command gating mirror the jog session preconditions', () => {
  const ready = { phase: 'ready', live_protocol: 1, calibrated: true, allowed: true, tool: 'wingman',
    gravity: { ready: true, active: false }, motor_count: 6, motor_states: Array(6).fill(0) };
  assert.equal(liveStartProblem(ready, 'wingman'), '');
  for (const [change, pattern] of [[{ phase: 'holding' }, /Finish/], [{ calibrated: false }, /joint setup/],
    [{ allowed: false }, /disabled/], [{ tool: 'gripper' }, /installed tool/], [{ live_protocol: undefined }, /updated/],
    [{ motor_states: [0, 0, 0, 0, 0, 2] }, /motors/], [{ motor_states: [] }, /motors/], [{ phase: 'disconnected' }, /Connect/]])
    assert.match(liveStartProblem({ ...ready, ...change }, 'wingman'), pattern);
  assert.match(liveStartProblem(ready, 'wingman', { online: false }), /offline/);
  assert.match(liveStartProblem(ready, 'wingman', { locked: true }), /Wait/);
  // The force guard needs the Wingman gravity model (the server refuses too).
  const support = 'Live sessions need Wingman gravity support: the force guard uses the gravity model.';
  assert.equal(liveStartProblem({ ...ready, tool: 'gripper' }, 'gripper'), support);
  for (const gravity of [{ ready: false }, {}, undefined, { ready: 'yes' }])
    assert.equal(liveStartProblem({ ...ready, gravity }, 'wingman'), support, JSON.stringify(gravity));
  assert.match(liveStartProblem({ ...ready, tool: 'gripper', gravity: { ready: false } }, 'wingman'), /installed tool/);
  const live = hw({});
  assert.equal(liveCommandProblem(live, { owned: true }), '');
  assert.match(liveCommandProblem(live, { owned: false }), /another browser tab/);
  assert.match(liveCommandProblem(hw({ mode: 'moving' }), { owned: true }), /Halt/);
  assert.match(liveCommandProblem(hw({ mode: 'guide' }), { owned: true }), /gravity mode/);
  assert.match(liveCommandProblem(hw({ trip: { backoff_done: false } }), { owned: true }), /Backing off/);
  assert.equal(liveCommandProblem(hw({ trip: { backoff_done: true } }), { owned: true }), '');
  assert.match(liveCommandProblem({ phase: 'holding', live: null }), /No live session/);
  assert.match(liveCommandProblem(hw({}, 0, { phase: 'support_hold' }), { owned: true }), /cannot resume/);
});

test('status text never claims motors are off while a live session is powered', () => {
  for (const mode of ['hold', 'moving', 'guide', 'guide_transition', 'backoff', 'halted', 'unknown'])
    assert.doesNotMatch(liveStatusText(hw({ mode, guide_remaining_s: 4.2 })), /disabled|motors off/i);
  assert.match(liveStatusText(hw({ mode: 'guide', guide_remaining_s: 4.2 })), /5 s left/);
  const trip = { item_id: 's2', force_n: 18.24, threshold_n: 15, baseline: 'recorded', backoff_mm: 5, backoff_done: true, backoff_result: 'done' };
  assert.match(liveTripSummary(trip, tape(2)), /Force trip on “S2”: 18.2 N \(limit 15.0 N, recorded baseline\)\. Backed off 5 mm/);
  assert.match(liveStatusText(hw({ trip: { ...trip, backoff_done: false } })), /backing off/);
});

test('live capture accepts only the server live_capture_ready flag with powered, fresh feedback', () => {
  const state = { phase: 'holding', jog: true, live: { mode: 'hold' }, live_capture_ready: true, hold_settled: true,
    continuation_pending: false, error: '', calibrated: true, tool: 'wingman', motor_count: 6, feedback_valid: true,
    feedback_ages_ms: Array(6).fill(20), motor_states: Array(6).fill(2), measured: [...HOME.slice(0, 6), 0],
    joint_limits: { lower: [...LOW], upper: [...HIGH] } };
  assert.deepEqual(capturedRobotPose(state, 'wingman'), state.measured);
  // Guide-mode capture-ready pause (phase reported by the backend) is accepted too.
  assert.deepEqual(capturedRobotPose({ ...state, phase: 'teaching', live: { mode: 'guide' } }, 'wingman'), state.measured);
  for (const change of [{ live_capture_ready: false }, { live_capture_ready: undefined },
    { feedback_ages_ms: Array(6).fill(101) }, { motor_states: Array(6).fill(0) }, { error: 'fault' }, { phase: 'fault' }])
    assert.throws(() => capturedRobotPose({ ...state, ...change }, 'wingman'), undefined, JSON.stringify(change));
  // The plain jog hold rule does not apply inside a live session.
  assert.throws(() => capturedRobotPose({ ...state, live_capture_ready: false }, 'wingman'), /live session/);
});

// ---- review fixes ---------------------------------------------------------
const sim = (t, start = initialLiveTrack()) => {
  const ids = t.steps.map(s => s.id);
  let undo = 0, serial = 0, events = [];
  let track = advanceLiveTrack(start, hw({ completions: [] }, 0), ids);
  const poll = (live = {}) => (track = advanceLiveTrack(track, hw({ completions: [...events], ...live }, undo), ids));
  return {
    get track() { return track; },
    // Each move reports "moving" (the live/run reply and keepalives) before it ends.
    goto(id, extra = {}) { poll({ mode: 'moving', queue: { item_id: id } }); undo = Math.min(undo + 1, LIVE_HISTORY_MOVES);
      events = [...events, { serial: ++serial, item_id: id, kind: 'goto' }].slice(-16); return poll(extra); },
    rewind(extra = {}) { poll({ mode: 'moving' }); undo -= 1; return poll(extra); },
    poll, set undo(n) { undo = n; }, get undo() { return undo; },
  };
};

test('deleting the current step never sends Next or Run back to step 1', () => {
  const t = tape(8);
  const at7 = { ...initialLiveTrack(), undo: 0, cursor: 's7', at: true };
  assert.deepEqual(nextQueue(t, at7).map(i => i.id), ['s8']);
  const without = removeLiveStep(t, 's7');
  assert.equal(liveCursorMissing(without, at7), true);
  assert.equal(nextQueue(without, at7), null);
  assert.equal(runQueue(without, at7), null);
  assert.equal(backQueue(without, at7, 0), null);
  assert.equal(retryQueue(without, at7, 0), null);
  // A null cursor (new session) still starts at the first step.
  const fresh = { ...initialLiveTrack(), undo: 0 };
  assert.deepEqual(nextQueue(without, fresh).map(i => i.id), ['s1']);
  assert.equal(runQueue(without, fresh).length, 7);
  // The delete action moves the cursor to the predecessor: Next = successor, Back = predecessor.
  const moved = trackAfterDelete(at7, t, 's7');
  assert.deepEqual([moved.cursor, moved.at], ['s6', false]);
  assert.deepEqual(nextQueue(without, moved).map(i => i.id), ['s8']);
  assert.deepEqual(backQueue(without, moved, 0).map(i => i.id), ['s6']);
  assert.deepEqual(trackAfterDelete({ ...at7, cursor: 's1' }, t, 's1').cursor, null);
  assert.equal(trackAfterDelete(at7, t, 's3'), at7);
});

test('Back retraces to the step the arm left, with moving snapshots between completions', () => {
  const t = tape(4), s = sim(t);
  s.goto('s1'); s.goto('s2'); s.goto('s3');
  assert.deepEqual([s.track.cursor, s.track.at], ['s3', true]);
  assert.deepEqual(backQueue(t, s.track, s.undo), [{ kind: 'rewind' }]);
  s.rewind();
  assert.deepEqual([s.track.cursor, s.track.at], ['s2', true]);
  assert.deepEqual(backQueue(t, s.track, s.undo), [{ kind: 'rewind' }]);
  s.rewind();
  assert.deepEqual([s.track.cursor, s.track.at], ['s1', true]);
  assert.deepEqual(nextQueue(t, s.track).map(i => i.id), ['s2']); // never skips a step
  // The first move started off the tape: no rewind toward that unknown pose.
  assert.equal(backQueue(t, s.track, s.undo), null);
});

test('Run to end then Back lands on the previous step; Next returns to the last', () => {
  const t = tape(5), s = sim(t);
  s.goto('s1'); for (const id of ['s2', 's3', 's4', 's5']) s.goto(id);
  assert.equal(nextQueue(t, s.track), null);
  s.rewind();
  assert.deepEqual([s.track.cursor, s.track.at], ['s4', true]);
  assert.deepEqual(nextQueue(t, s.track).map(i => i.id), ['s5']);
});

test('halted or tripped retraces and unknown history are not trusted', () => {
  const t = tape(4), s = sim(t);
  s.goto('s1'); s.goto('s2'); s.goto('s3');
  const before = s.track;
  s.poll({ mode: 'moving' }); s.undo = 2; s.poll({ mode: 'halted' });
  assert.deepEqual([s.track.cursor, s.track.at], ['s3', false]);
  assert.deepEqual(backQueue(t, s.track, 2), [gotoItem(t.steps[2])]); // labelled return to the step it left
  // Trip on the way to s4: history cleared, back-off; Back goes to s3, then to s2 (not a rewind toward the contact).
  const tripped = sim(t);
  tripped.goto('s1'); tripped.goto('s2'); tripped.goto('s3');
  tripped.poll({ mode: 'moving', queue: { item_id: 's4' } });
  tripped.undo = 0;
  const trip = { item_id: 's4', reason: 'TCP force', force_n: 20, at_q: q(.35), backoff_done: false, backoff_result: '' };
  tripped.poll({ mode: 'backoff', trip });
  tripped.poll({ mode: 'hold', trip: { ...trip, backoff_done: true, backoff_result: 'done' } });
  assert.deepEqual([tripped.track.cursor, tripped.track.at], ['s3', false]);
  assert.deepEqual(backQueue(t, tripped.track, 0).map(i => [i.kind, i.id]), [['goto', 's3']]);
  tripped.goto('s3');
  assert.deepEqual([tripped.track.cursor, tripped.track.at], ['s3', true]);
  assert.deepEqual(backQueue(t, tripped.track, tripped.undo).map(i => [i.kind, i.id]), [['goto', 's2']]);
  assert.deepEqual(retryQueue(t, tripped.track, tripped.undo).map(i => i.id), ['s2', 's3']);
  assert.notEqual(before, s.track);
});

test('repeated completions of the same step are seen through completion serials', () => {
  const t = tape(4), s = sim(t);
  s.goto('s1'); s.goto('s2'); s.goto('s3');
  // Retry: rewind then goto s3 again, with the polls a real session reports.
  assert.deepEqual(retryQueue(t, s.track, s.undo).map(i => i.kind), ['rewind', 'goto']);
  s.rewind({ mode: 'moving', queue: { item_id: 's3' } });
  s.goto('s3');
  assert.deepEqual([s.track.cursor, s.track.at, s.track.stack.at(-1)], ['s3', true, { from: 's2', to: 's3' }]);
  assert.deepEqual(nextQueue(t, s.track).map(i => i.id), ['s4']);
  // Going to the step already reached is seen too, and Back still reaches s2.
  s.goto('s3');
  assert.deepEqual([s.track.cursor, s.track.at], ['s3', true]);
  s.rewind(); s.rewind();
  assert.deepEqual([s.track.cursor, s.track.at], ['s2', true]);
  // A status without completion serials explains no move: a new history move
  // leaves the arm off the step, and Back returns to it with a labelled goto.
  const old = advanceLiveTrack({ ...initialLiveTrack(), undo: 1, serial: 0, cursor: 's2', at: true, origin: 's2',
    stack: [{ from: 's1', to: 's2' }] }, hw({ completed_ids: ['s2'] }, 2), t.steps.map(x => x.id));
  assert.deepEqual([old.cursor, old.at], ['s2', false]);
  assert.deepEqual(backQueue(t, old, 2).map(i => i.id), ['s2']);
});

test('the history depth read with the completions is preferred over the jog stream depth', () => {
  assert.equal(liveUndoCount(hw({ undo_count: 3 }, 1)), 3);
  assert.equal(liveUndoCount(hw({}, 2)), 2);
  assert.equal(liveUndoCount(hw({ undo_count: 0 }, 2)), 0);
  assert.equal(liveUndoCount({}), 0);
  const t = tape(3), ids = t.steps.map(x => x.id);
  let track = advanceLiveTrack(initialLiveTrack(), hw({ completions: [], undo_count: 0 }, 0), ids);
  // The separately read jog-stream depth lags one poll: the tracker follows live.undo_count.
  track = advanceLiveTrack(track, hw({ completions: done('s1'), undo_count: 1 }, 0), ids);
  track = advanceLiveTrack(track, hw({ completions: done('s1', 's2'), undo_count: 2 }, 1), ids);
  assert.deepEqual([track.cursor, track.at, track.undo, track.stack.at(-1)], ['s2', true, 2, { from: 's1', to: 's2' }]);
  const queues = liveQueues(t, track, hw({ undo_count: 2 }, 1));
  assert.deepEqual(queues.back, [{ kind: 'rewind' }]);
});

test('at the history cap each completion evicts the oldest move, and rewinds still land correctly', () => {
  const t = tape(40), s = sim(t);
  for (let k = 1; k <= 34; k++) s.goto(`s${k}`);
  assert.equal(s.undo, LIVE_HISTORY_MOVES);
  assert.equal(s.track.stack.length, LIVE_HISTORY_MOVES);
  assert.deepEqual(s.track.stack[0], { from: 's2', to: 's3' });
  assert.deepEqual([s.track.cursor, s.track.at], ['s34', true]);
  s.rewind();
  assert.deepEqual([s.track.cursor, s.track.at], ['s33', true]);
  assert.deepEqual(nextQueue(t, s.track).map(i => i.id), ['s34']);
  // A new stream (serials restart) resynchronises without trusting the old position.
  const reset = advanceLiveTrack(s.track, hw({ completions: [{ serial: 1, item_id: 's1' }] }, 1), t.steps.map(x => x.id));
  assert.deepEqual([reset.at, reset.stack, reset.serial], [false, [], 1]);
});

test('back-off text claims a retreat only when the server reports it done', () => {
  const base = { item_id: 's2', reason: 'TCP force', force_n: 18, threshold_n: 15, baseline: 'model', backoff_mm: 5, backoff_done: true };
  const done = { ...base, backoff_result: 'done' };
  assert.match(liveTripSummary(done, tape(2)), /Backed off 5 mm along the executed path; holding\./);
  assert.match(liveTripSummary({ ...done, backoff_moved_mm: 3.2 }, tape(2)), /Backed off 3\.2 mm along/);
  assert.equal(liveBackoffFact(liveBackoffOutcome({ ...done, backoff_moved_mm: 3.2 })), '3.2 mm done');
  assert.equal(liveBackoffFact(liveBackoffOutcome(done)), '5 mm done');
  assert.match(liveStatusText(hw({ trip: done })), /backed off and holding/);
  assert.equal(liveBackoffOutcome({ ...base, backoff_done: false }).state, 'pending');
  for (const result of ['skipped: rated torque exceeded at rest', 'skipped: tripped during back-off',
    'failed: Back-off target is outside the joint limits', 'interrupted: Controller input stopped arriving; movement has been paused.',
    undefined, '', 'weird']) {
    const trip = { ...base, backoff_result: result };
    const outcome = liveBackoffOutcome(trip);
    assert.equal(outcome.state, 'not_done', String(result));
    const summary = liveTripSummary(trip, tape(2)), status = liveStatusText(hw({ trip }));
    for (const text of [summary, status]) {
      assert.doesNotMatch(text, /Backed off|backed off|mm done/, `${result}: ${text}`);
      assert.match(text, /contact pose/, `${result}: ${text}`);
    }
  }
  assert.match(liveTripSummary({ ...base, backoff_result: 'interrupted: Input deadman' }, tape(2)), /Back-off interrupted: Input deadman/);
  // A failure still shows the server error first.
  assert.equal(liveStatusText(hw({ trip: { ...base, backoff_result: 'failed: x' }, error: 'Back-off failed: x' })), 'Back-off failed: x');
});

test('moving status names the armed force guard and its server note', () => {
  const moving = { mode: 'moving', queue: { index: 0, length: 1, item_id: 's1' }, guard: { baseline: 'model' } };
  const noMap = hw({ ...moving, guard: { baseline: 'model', note: 'no force map: joint floors only' } }, 0, { tool: 'wingman', gravity: { active: true, ready: true } });
  assert.match(liveStatusText(noMap), /force guard armed \(no force map: joint floors only\)/);
  assert.equal(liveStatusText(hw(moving, 0, { gravity: { active: true } })), 'Moving (1/1) · force guard armed. Esc halts.');
  assert.equal(liveStatusText(hw({ ...moving, guard: { baseline: 'recorded' } })), 'Moving (1/1) · force guard armed. Esc halts.');
  assert.doesNotMatch(liveStatusText(hw(moving)), /NO force guard|rated joint-torque ceilings? only/);
});

test('between steps (dwell or planning) the status never claims the force guard is armed', () => {
  // Server: live mode stays 'moving' through dwell and planning, but the guard
  // is disarmed (idle readout, baseline null): only the rated ceiling runs.
  const queue = { index: 0, length: 2, item_id: 's1' };
  for (const guard of [undefined, { baseline: null, force_n: null },
    { baseline: null, note: null, baseline_note: 'rated torque exceeded at rest: holding the commanded pose' }]) {
    const text = liveStatusText(hw({ mode: 'moving', queue, guard }, 0, { gravity: { active: true } }));
    assert.doesNotMatch(text, /force guard armed/, JSON.stringify(guard));
    assert.equal(text, 'Between steps (1/2) (dwell or planning) · rated joint-torque ceiling only. Esc halts.');
  }
});

test('a dwell reported by the server is shown as a dwell at the step, not as motion', () => {
  const queue = { index: 0, length: 2, item_id: 's1' };
  const text = liveStatusText(hw({ mode: 'dwell', queue }, 0, { gravity: { active: true } }));
  assert.equal(text, 'Dwelling (1/2) · holding at the step before the next one; rated joint-torque ceiling only. Esc halts.');
  assert.doesNotMatch(text, /force guard armed|motors on\.$/);
});

test('a held arrow key stays ignored after a trip until a fresh press, even once the trip is cleared', () => {
  // Simulates main.jsx liveKey: the trip effect arms the latch; each keydown runs the gate.
  let needsPress = false;
  const key = (repeat, trip = null) => { const g = liveNudgeGate(needsPress, repeat, trip); needsPress = g.needsPress; return !g.drop; };
  assert.equal(key(false), true); // press
  assert.equal(key(true), true);  // autorepeat nudges before any trip
  const trip = { item_id: 'nudge-1', backoff_done: true };
  assert.equal(key(true, trip), false); // trip latched: repeat dropped
  needsPress = true;                    // trip effect arms the latch
  // Acknowledge / Retry / Back / Guide clear the server latch: still held, still dropped.
  for (let i = 0; i < 5; i++) assert.equal(key(true, null), false);
  assert.equal(key(false, null), true); // released and pressed again: resumes
  assert.equal(key(true, null), true);
  // A repeat seen while the trip is set arms the latch even without the effect.
  needsPress = false;
  assert.equal(key(true, trip), false);
  assert.equal(key(true, null), false);
  // A fresh press during the trip itself clears the latch (the server still refuses motion while tripped).
  assert.equal(key(false, trip), true);
});

test('marking or touching up while hand-guiding never leaves the tracker at that step', () => {
  const t = tape(4), ids = t.steps.map(s => s.id);
  // Session start: empty history. Guide on.
  let track = advanceLiveTrack(initialLiveTrack(), hw({ completions: [] }, 0), ids);
  track = advanceLiveTrack(track, hw({ mode: 'guide_transition', completions: [] }, 0), ids);
  track = advanceLiveTrack(track, hw({ mode: 'guide', completions: [] }, 0), ids);
  // Mark S3 while guiding (main.jsx liveMark/liveTouchUp use liveAtMeasured).
  const guiding = hw({ mode: 'guide', completions: [] }, 0);
  assert.equal(liveAtMeasured(guiding), false);
  assert.equal(liveAtMeasured(hw({ mode: 'guide_transition' })), false);
  assert.equal(liveAtMeasured(hw({ mode: 'hold' })), true);
  assert.equal(liveAtMeasured({ phase: 'holding' }), false);
  // Even if a client had set at=true (old behaviour), ending guiding clears it.
  for (const end of ['hold', 'halted']) {
    let marked = { ...track, cursor: 's3', at: true };
    marked = advanceLiveTrack(marked, guiding, ids); // unchanged status
    const ended = advanceLiveTrack(marked, hw({ mode: end, completions: [] }, 0), ids);
    assert.deepEqual([ended.cursor, ended.at, ended.origin], ['s3', false, null], end);
    // Back returns to the marked step with a labelled goto, never toward the guide-end pose.
    assert.deepEqual(backQueue(t, ended, 0), [gotoItem(t.steps[2])]);
    // Next to S4 records an unknown start: Back is a goto to S3, not a rewind.
    let next = advanceLiveTrack(ended, hw({ mode: 'moving', queue: { item_id: 's4' }, completions: [] }, 0), ids);
    next = advanceLiveTrack(next, hw({ mode: 'hold', completions: done('s4') }, 1), ids);
    assert.deepEqual(next.stack, [{ from: null, to: 's4' }]);
    assert.deepEqual(backQueue(t, next, 1), [gotoItem(t.steps[2])]);
    assert.deepEqual(retryQueue(t, next, 1).map(i => i.kind), ['goto', 'goto']);
  }
});

test('a support hold ends live status: no stale moving, back-off or Esc text', () => {
  const stopped = extra => liveStatusText(hw(extra, 0, { phase: 'support_hold', gravity: { active: true } }));
  for (const live of [{ mode: 'moving' }, { mode: 'backoff' }, { trip: { backoff_done: false } }, { mode: 'hold', error: 'x' }]) {
    assert.match(stopped(live), /stopped/i);
    assert.doesNotMatch(stopped(live), /Moving|Esc halts|armed|backing off/i);
  }
});

test('Space on a focused control is left to that control', () => {
  const on = selector => ({ closest: s => s.split(', ').some(part => part === selector || part.startsWith(selector)) ? {} : null });
  assert.equal(liveKeyAction({ key: ' ', target: on('button') }), null);
  assert.equal(liveKeyAction({ key: ' ', shiftKey: true, target: on('summary') }), null);
  assert.deepEqual(liveKeyAction({ key: ' ', target: { closest: () => null } }), { action: 'next', session: true, repeat: false });
  assert.equal(liveKeyAction({ key: 'Backspace', target: on('button') }).action, 'back');
});

test('page-hidden halt never clears a trip latch; ownership follows the reported session', () => {
  const at = (live, extra = {}) => ({ phase: 'holding', plan_id: 'p1', live: { mode: 'hold', trip: null, ...live }, ...extra });
  assert.equal(liveHiddenHalt(at({ mode: 'moving' })), true);
  assert.equal(liveHiddenHalt(at({ mode: 'guide' })), true);
  for (const live of [{ mode: 'hold' }, { mode: 'halted' }, { mode: 'backoff' },
    { mode: 'moving', trip: { backoff_done: false } }, { mode: 'hold', trip: { backoff_done: true } }])
    assert.equal(liveHiddenHalt(at(live)), false, JSON.stringify(live));
  assert.equal(liveHiddenHalt({ live: null }), false);
  assert.equal(liveOwnedBy(at({}), 'lease', 'p1'), true);
  assert.equal(liveOwnedBy(at({}), 'lease', 'p0'), false); // another tab's later session
  assert.equal(liveOwnedBy(at({}), null, 'p1'), false);
  assert.equal(liveOwnedBy(at({}), 'lease', null), false);
  assert.equal(liveOwnedBy({ ...at({}), live: null }, 'lease', 'p1'), false);
});

test('stored baselines from another gravity profile, tool or hardware setup are replaced', () => {
  const t = tape(3);
  const identity = { tool_identity: 'wingman:abc', gravity_sha: 'f00', hardware_sha: 'h1' };
  const rec = (extra = {}) => { const b = baseline(t.steps[1], t.steps[0]); b.key = { ...b.key, hardware_sha: 'h1', ...extra }; return b; };
  const stored = storeBaseline(t, 's2', rec(), identity);
  assert.ok(stored.steps[1].baseline);
  assert.deepEqual(baselineRequests(stored, ['s2'], identity), []);
  assert.equal(liveBaselineIdentity({ live: { baseline_identity: identity } }), identity);
  assert.equal(liveBaselineIdentity({ live: null }), null);
  for (const change of [{ gravity_sha: 'OLD' }, { tool_identity: 'wingman:old' }, { hardware_sha: 'h0' }]) {
    const stale = storeBaseline(t, 's2', rec(change)); // stored without a known identity
    assert.equal(baselineCurrent(stale.steps[1].baseline, identity), false, JSON.stringify(change));
    assert.equal(needsBaseline(stale, 's2', identity), true);
    assert.deepEqual(baselineRequests(stale, ['s2'], identity), ['s2']);
    assert.equal(needsBaseline(stale, 's2'), false); // unknown identity: not called stale
    // A fresh recording replaces it; a stale recording never lands.
    assert.equal(storeBaseline(stale, 's2', rec(), identity).steps[1].baseline.key.gravity_sha, 'f00');
    assert.equal(storeBaseline(t, 's2', rec(change), identity), t);
  }
});

const t0 = () => ({ ...defaultLiveTape(), steps: [] });
test('poses are places and moves are relative: both come from the project', () => {
  const wingman = { tool: 'wingman', tool_scene: null };
  const doc = { poses: [{ id: 'p1', name: 'Above dock', q: [.1, 1.2, 1.6, 0, 0, 0, .02], tool_context: wingman },
      { id: 'p2', name: 'Gripper pick', q: q(.2), tool_context: { tool: 'gripper', tool_scene: null } },
      { id: 'bad', name: 'Broken', q: [1, 2] }],
    steps: [{ id: 'm1', kind: 'move', name: 'Seat', q: q(.3) }, { id: 'w', kind: 'wait', seconds: 1 },
      { id: 'L', kind: 'loop', count: 2, steps: [{ id: 'm2', kind: 'move', name: '', q: q(.4) },
        { id: 'd', kind: 'delta_xyz', delta_xyz: [0, 0, .01], tool_context: { tool: 'gripper', tool_scene: null } }] },
      { id: 'z', kind: 'delta_xyz', name: 'Unset', delta_xyz: [0, 0, 0] }] };
  const sources = liveSources(doc);
  assert.deepEqual(sources.map(s => [s.key, s.type, s.group, s.label]), [['pose:p1', 'pose', 'library', 'Above dock'],
    ['pose:p2', 'pose', 'library', 'Gripper pick'], ['step:m1', 'pose', 'sequence-pose', '1 · Seat'],
    ['step:m2', 'pose', 'sequence-pose', '3.1 · Sequence 3.1'], ['step:d', 'move', 'sequence-move', '3.2 · Sequence 3.2']]);
  // A move carries distances, never a pose; it fits any tool (orientation held).
  assert.equal(sources[4].q, undefined);
  assert.equal(liveSourceProblem(sources[4], 'wingman'), '');
  const move = liveStepFromSource(sources[4], { ...t0(), speed: .4 }, 'wingman');
  assert.deepEqual([move.kind, move.delta_m, move.q, move.force_n, move.speed], ['move', [0, 0, .01], undefined, 15, .4]);
  assert.equal(liveSourceProblem(sources[0], 'wingman'), '');
  assert.match(liveSourceProblem(sources[1], 'wingman'), /saved for the gripper/);
  assert.match(liveSourceProblem(null, 'wingman'), /Choose/);
  const t = tape(2);
  const step = liveStepFromSource(sources[0], { ...t, speed: .4 }, 'wingman');
  assert.deepEqual([step.kind, step.name, step.q, step.speed, step.baseline], ['pose', 'Above dock', [.1, 1.2, 1.6, 0, 0, 0, 0], .4, null]);
  assert.throws(() => liveStepFromSource(sources[1], t, 'wingman'), /gripper/);
  // Several insert in order after the anchor; too many change nothing.
  const a = newLiveStep(q(1), { id: 'a', name: 'A' }), b = newLiveStep(q(2), { id: 'b', name: 'B' });
  assert.deepEqual(insertLiveSteps(t, [a, b], 's1').steps.map(s => s.id), ['s1', 'a', 'b', 's2']);
  assert.deepEqual(insertLiveSteps(t, [a, b]).steps.map(s => s.id), ['s1', 's2', 'a', 'b']);
  assert.throws(() => insertLiveSteps(tape(LIVE_MAX_STEPS - 1), [a, b]), /limited to 60 steps \(1 free\)/);
  // Off-tape: a pose is a goto, a move runs relative to where the arm is.
  assert.deepEqual(sourceItem(sources[2], { ...t, speed: .5 }, 'wingman', 9),
    { kind: 'goto', id: 'go:step:m1', q: q(.3), mode: 'joint', speed: .5, force_n: 9, dwell_s: 0, baseline: null });
  assert.deepEqual(sourceItem(sources[4], { ...t, speed: .5 }, 'wingman', 9),
    { kind: 'move', id: 'go:step:d', delta_m: [0, 0, .01], speed: .5, force_n: 15, dwell_s: 0, baseline: null });
  assert.ok(sourceItem({ ...sources[0], key: `pose:${'x'.repeat(80)}` }, t, 'wingman').id.length <= 64);
  assert.throws(() => sourceItem(sources[1], t, 'wingman'), /gripper/);
  // An off-tape goto never moves the tracker cursor onto a step.
  let track = advanceLiveTrack(initialLiveTrack(), hw({ completions: [] }, 0), ['s1', 's2']);
  track = { ...track, cursor: 's1', at: true, origin: 's1' };
  track = advanceLiveTrack(track, hw({ completions: [{ serial: 1, item_id: 'go:step:m1', kind: 'goto' }] }, 1), ['s1', 's2']);
  assert.deepEqual([track.cursor, track.at], ['s1', false]);
});

test('move steps validate, edit and queue as relative moves', () => {
  assert.throws(() => newLiveMove([0, 0, 0]), /not all zero/);
  assert.throws(() => newLiveMove([0, 0, 1.001]), /at most 1000 mm/);
  assert.equal(newLiveMove([0, 0, -.035], { force_n: 140 }).force_n, 100);
  assert.equal(deltaText([0, -.0005, -.035]), 'Δ 0 / −0.5 / −35 mm');
  const pose = (id, j1) => newLiveStep(q(j1), { id, name: id.toUpperCase() });
  const mv = (id, delta) => newLiveMove(delta, { id, name: id });
  // A: pose, down/slide: moves, B: pose, up: move
  const t = { ...defaultLiveTape(), steps: [pose('a', 0), mv('down', [0, 0, -.035]), mv('slide', [0, .05, 0]),
    pose('b', .2), mv('up', [0, 0, .02])] };
  // Saved tapes round trip; old tapes (no kind) are poses; a zero move is refused.
  const loaded = validateLiveTape(JSON.parse(JSON.stringify(t)), () => 'x');
  assert.deepEqual(loaded.steps.map(s => [s.kind, s.q ? 'q' : s.delta_m.join()]),
    [['pose', 'q'], ['move', '0,0,-0.035'], ['move', '0,0.05,0'], ['pose', 'q'], ['move', '0,0,0.02']]);
  const { kind, ...old } = t.steps[0];
  assert.equal(validateLiveTape({ ...t, steps: [old] }).steps[0].kind, 'pose');
  assert.throws(() => validateLiveTape({ ...t, steps: [{ ...t.steps[1], delta_m: [0, 0, 0] }] }), /Invalid/);
  assert.throws(() => validateLiveTape({ ...t, steps: [{ ...t.steps[1], delta_m: [0, 0, 2] }] }), /Invalid/);
  // Items: a pose is a goto, a move carries only its distances.
  assert.deepEqual(stepItem(t.steps[1]), moveItem(t.steps[1]));
  assert.deepEqual(stepItem(t.steps[1]), { kind: 'move', id: 'down', delta_m: [0, 0, -.035], speed: .3, force_n: 15,
    dwell_s: 0, baseline: null });
  assert.equal(stepItem(t.steps[0]).kind, 'goto');
  // Next/Run send moves as moves, never as poses.
  const at = id => ({ ...initialLiveTrack(), cursor: id, at: true });
  assert.deepEqual(nextQueue(t, at('a')), [moveItem(t.steps[1])]);
  assert.deepEqual(runQueue(t, at('down')).map(i => i.kind), ['move', 'goto', 'move']);
  // Reaching a move's end: its nearest pose, then the moves after it.
  assert.deepEqual(reachQueue(t, 2).map(i => i.id), ['a', 'down', 'slide']);
  assert.deepEqual(reachQueue(t, 3).map(i => i.id), ['b']);
  assert.equal(reachQueue({ ...t, steps: t.steps.slice(1) }, 1), null);
  // Back at a move's end: the reverse move, named for the step it returns to.
  assert.deepEqual(backQueue(t, at('slide'), 0), [{ ...moveItem(t.steps[2]), id: 'down', delta_m: [-0, -.05, -0] }]);
  // Back at a pose after a move: through the nearest pose before it.
  assert.deepEqual(backQueue(t, at('b'), 0).map(i => i.id), ['a', 'down', 'slide']);
  // Off a move (nudged or tripped): back to its end through its pose.
  assert.deepEqual(backQueue(t, { ...at('slide'), at: false }, 0).map(i => i.id), ['a', 'down', 'slide']);
  // Retry repeats the approach from the nearest pose.
  assert.deepEqual(retryQueue(t, at('slide'), 0).map(i => i.id), ['a', 'down', 'slide']);
  assert.deepEqual(retryQueue(t, at('up'), 0).map(i => i.id), ['b', 'up']);
  // A move with no pose before it has no known start: no Retry, no Back past it.
  const loose = { ...t, steps: t.steps.slice(1, 3) };
  assert.equal(retryQueue(loose, at('down'), 0), null);
  assert.equal(retryQueue(loose, at('slide'), 0), null);
  assert.equal(backQueue(loose, { ...at('slide'), at: false }, 0), null);
  assert.equal(queueSummary(retryQueue(t, at('up'), 0), t), 'go to “B”, then move “up” Δ 0 / 0 / 20 mm');
  // Editing distances or speed drops the recorded baseline; touch-up never changes a move.
  const rec = { ...t, steps: t.steps.map(s => s.id === 'down' ? { ...s, baseline: { key: { mode: 'line', speed: .3 } } } : s) };
  assert.equal(updateLiveStep(rec, 'down', { name: 'Down' }).steps[1].baseline.key.mode, 'line');
  assert.equal(updateLiveStep(rec, 'down', { delta_m: [0, 0, -.03] }).steps[1].baseline, null);
  assert.equal(touchUpLiveStep(rec, 'down', q(.9)).steps[1].q, undefined);
});

test('controller sticks move the arm only while the live session is idle or jogging', () => {
  const stick = { z: .6 };
  assert.deepEqual(liveControllerDirection(stick, {}), { direction: { z: .6 }, ignored: '' });
  assert.deepEqual(liveControllerDirection({}, { commandProblem: 'Moving. Halt (Esc) to stop.' }), { direction: {}, ignored: '' });
  assert.deepEqual(liveControllerDirection(stick, { commandProblem: 'Moving. Halt (Esc) to stop.' }),
    { direction: {}, ignored: 'Stick ignored: Moving. Halt (Esc) to stop.' });
  assert.match(liveControllerDirection(stick, { commandProblem: 'Backing off after a force trip…' }).ignored, /Backing off/);
  assert.match(liveControllerDirection(stick, { commandProblem: 'Turn gravity mode off first.' }).ignored, /gravity mode/);
  assert.deepEqual(liveControllerDirection(stick, { visible: false }).direction, {});
  assert.deepEqual(liveControllerDirection(stick, { waiting: true }), { direction: {}, ignored: '' });
  assert.deepEqual(liveControllerDirection(null, {}), { direction: {}, ignored: '' });
  const held = { x: 1 };
  const sent = liveControllerDirection(held, {}).direction;
  sent.x = 0;
  assert.equal(held.x, 1); // never aliases the caller's object
  assert.deepEqual([.3, .04, 1.4, .25].map(liveControllerSpeed), [.3, .05, 1, .25]);
  assert.equal(liveControllerSpeed(NaN), .3);
});

test('a whole Sequence imports in planner order: poses as poses, moves as moves, waits as dwell', () => {
  const doc = { poses: [], steps: [
    { id: 'm1', kind: 'move', name: 'Above seat', q: q(.1), tool_context: { tool: 'wingman', tool_scene: null } },
    { id: 'd1', kind: 'delta_xyz', name: 'Down 35 mm', delta_xyz: [0, 0, -.035] },
    { id: 'w1', kind: 'wait', name: 'Settle', seconds: 1 },
    { id: 'w2', kind: 'wait', name: 'Settle more', seconds: 29.5 },
    { id: 'f1', kind: 'force_xyz', name: 'Pull out', delta_xyz: [.05, 0, 0], force_n: 35, press_force_n: 55 },
    { id: 'g', kind: 'gripper', name: 'Open', opening: .02 },
    { id: 'L', kind: 'loop', count: 2, steps: [{ id: 'u', kind: 'delta_xyz', name: 'Up', delta_xyz: [0, 0, .01] }] },
    { id: 'gp', kind: 'move', name: 'Gripper pose', q: q(.6), tool_context: { tool: 'gripper', tool_scene: null } }] };
  const { steps, waits, skipped, errors } = liveImportSequence(doc, { ...defaultLiveTape(), speed: .4 }, 'wingman');
  assert.deepEqual(steps.map(s => [s.name, s.kind, s.q?.[0] ?? s.delta_m.join(), s.force_n, s.dwell_s, s.speed]), [
    ['Above seat', 'pose', .1, 15, 0, .4], ['Down 35 mm', 'move', '0,0,-0.035', 15, 30, .4],
    ['Pull out', 'move', '0.05,0,0', 55, 0, .4], ['Up', 'move', '0,0,0.01', 15, 0, .4], ['Up (2)', 'move', '0,0,0.01', 15, 0, .4]]);
  assert.equal(new Set(steps.map(s => s.id)).size, 5);
  assert.equal(waits, 2);
  assert.deepEqual(skipped, ['Open']);
  assert.deepEqual(errors, ['8 · Gripper pose: “Gripper pose” was saved for the gripper; this project uses the wingman.']);
  assert.deepEqual([strokeForce({ kind: 'force_xyz', force_n: 35 }), strokeForce({ kind: 'force_xyz', force_n: 140 }),
    strokeForce({ kind: 'force_xyz', force_n: 1 }), strokeForce({ kind: 'delta_xyz' })], [35, 100, 3, 15]);
});
test('the Stiff flag rides from Sequence steps and tape steps onto live items, and drops a stale baseline', () => {
  const t = tape(2);
  const stiffTape = updateLiveStep(t, 's1', { stiff: true });
  assert.equal(stiffTape.steps[0].stiff, true);
  assert.equal(gotoItem(stiffTape.steps[0]).stiff, true);
  assert.equal('stiff' in gotoItem(t.steps[0]), false);  // unstiff items keep their old form
  const recorded = { ...t, steps: [{ ...t.steps[0], baseline: baseline(t.steps[0]) }, t.steps[1]] };
  assert.equal(updateLiveStep(recorded, 's1', { stiff: true }).steps[0].baseline, null);
  assert.equal(validateLiveTape(stiffTape).steps[0].stiff, true);
  assert.equal('stiff' in validateLiveTape(t).steps[0], false);
  assert.throws(() => validateLiveTape({ ...t, steps: [{ ...t.steps[0], stiff: 1 }] }));
  const move = newLiveMove([0, 0, -.01], { id: 'm' });
  assert.equal(moveItem({ ...move, stiff: true }).stiff, true);
  const doc = { ...defaultDocument(), steps: [
    { id: 'a', kind: 'delta_xyz', name: 'Slide in', delta_xyz: [0, .02, 0], stiff: true },
    { id: 'b', kind: 'move', name: 'Dock', q: q(.1), stiff: true },
    { id: 'c', kind: 'delta_xyz', name: 'Plain', delta_xyz: [0, .01, 0] }] };
  const [slide, dock, plain] = liveSources(doc).filter(s => s.group !== 'library');
  assert.equal(slide.stiff, true);
  assert.equal(dock.stiff, true);
  assert.equal(plain.stiff, undefined);
  assert.equal(liveStepFromSource(slide, defaultLiveTape(), 'wingman').stiff, true);
  assert.equal(sourceItem(dock, defaultLiveTape(), 'wingman').stiff, true);
  assert.equal('stiff' in sourceItem(plain, defaultLiveTape(), 'wingman'), false);
});
