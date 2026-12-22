import test from 'node:test';
import assert from 'node:assert/strict';
import {
  LIVE_HISTORY_MOVES, LIVE_PROTOCOL, liveProgram, initialLiveTrack, advanceLiveTrack,
  nextQueue, runQueue, backQueue, retryQueue, reachQueue, liveQueues, trackAfterDelete,
  liveStartProblem, liveCommandProblem, liveOwnedBy, liveHiddenHalt, liveAtMeasured,
  liveKeyAction, liveNudgeGate, nudgeItem, liveControllerDirection, liveControllerSpeed,
  liveStatusText, liveTripSummary, liveBackoffOutcome, liveBaselineIdentity,
  baselineRequests, storeBaseline, validBaseline, gotoItem, stepItem,
} from '../web/src/live.js';
import { capturedRobotPose, defaultDocument, validateDocument } from '../web/src/document.js';
import { inheritTools, planSteps, removeSequenceStep } from '../web/src/sequence.js';
import { toolContext, toolSceneAt, poseToolContext } from '../web/src/toolScene.js';

const q = (j1 = 0) => [j1, 1.2, 1.6, 0, 0, 0, 0];
const pose = (id, j1 = 0) => ({ id, name: id, kind: 'move', q: q(j1) });
const move = { id: 'xyz', name: 'Lift', kind: 'delta_xyz', delta_xyz: [.001, -.012, .002], frame: 'tool' };
const wait = seconds => ({ name: 'Wait', kind: 'wait', seconds });
const program = (n = 4) => ({ steps: Array.from({ length: n }, (_, i) => pose('s' + (i + 1), i / 20)) });
const at = cursor => ({ ...initialLiveTrack(), cursor, at: true });
const ids = items => items.map(i => i.id);
const hw = (live, undo = 0) => ({
  phase: 'holding', plan_id: 'session', live: { mode: 'hold', trip: null, ...live }, jog_stream: { undo_count: undo },
});

test('a single program preserves relative moves, repeats, waits and independent plan and live settings', () => {
  const loop = { kind: 'loop', name: 'Cycle', count: 2, steps: [
    { ...pose('a'), live: { mode: 'line' } },
    { ...move, speed: 18, live: { speed: .6, force_n: 135 } }, wait(.5), wait(1),
  ] };
  const doc = validateDocument({ ...defaultDocument(), tool: 'wingman', steps: [loop, pose('b')] });
  const projected = liveProgram(doc), queue = runQueue(projected, initialLiveTrack());
  assert.deepEqual(queue.map(i => i.kind), ['goto', 'move', 'goto', 'move', 'goto']);
  assert.equal(new Set(ids(queue)).size, 5);
  assert.equal(projected.steps[3].sourceId, doc.steps[0].steps[1].id);
  assert.equal(queue[0].mode, 'line');
  assert.equal(queue[0].speed, doc.live.speed);
  for (const item of [queue[1], queue[3]]) {
    assert.deepEqual(item.delta_m, move.delta_xyz);
    assert.equal(item.q, undefined);
    assert.deepEqual([item.frame, item.speed, item.force_n, item.dwell_s], ['tool', .6, 135, 1.5]);
  }
  const planned = planSteps(doc.steps)[0].steps[1];
  assert.deepEqual([planned.kind, planned.frame, planned.delta_xyz, planned.speed], ['delta_xyz', 'tool', move.delta_xyz, 18]);
  assert.equal(planned.live, undefined);
  assert.equal(planned.force_n, undefined);
});

test('live queues keep planned pushes, transfers, mismatched loads and incomplete steps as boundaries', () => {
  const project = { tool: 'wingman', tool_scene: toolSceneAt({ name: 'Dock', q: q() }) };
  const bare = toolContext(project), carried = poseToolContext(project, bare, 'adapter');
  const change = { kind: 'tool_change', name: 'Pick up', id: 'change', tool_context: carried };
  for (const boundary of [
    { ...move, kind: 'force_xyz', dock_line: true },
    { ...move, kind: 'force_xyz', force_n: 35 }, { ...move, kind: 'force_xyz', torque_nm: 2 },
    change, { ...move, tool_context: carried }, { ...move, delta_xyz: [0, 0, 0] },
    { kind: 'gripper', opening: .02 }, { kind: 'loop', count: 2, steps: [] },
  ]) {
    const t = liveProgram({ steps: [pose('a'), { ...boundary, id: 'blocked' }, move] }, bare);
    assert.equal(stepItem(t.steps[1]), null);
    assert.equal(nextQueue(t, at('a')), null);
    assert.equal(runQueue(t, initialLiveTrack()), null);
    assert.equal(reachQueue(t, 2), null);
    assert.equal(backQueue(t, at('xyz')), null);
    assert.equal(retryQueue(t, at('blocked')), null);
  }
  const doc = inheritTools({ ...project, steps: [pose('dock'), change, move] });
  assert.ok(liveProgram(doc, bare).steps[2].blocked);
  assert.deepEqual(stepItem(liveProgram(doc, carried).steps[2]).delta_m, move.delta_xyz);
  for (const steps of [[wait(1), move], [move, wait(20), wait(20)]])
    assert.equal(runQueue(liveProgram({ steps }), initialLiveTrack()), null);
});

test('relative Back preserves frame and reverses distance, Retry starts from the nearest pose', () => {
  const t = liveProgram({ steps: [pose('a'), { ...move, id: 'lift' }, move, wait(1), pose('b')] });
  const [reverse] = backQueue(t, at('xyz'));
  assert.deepEqual([reverse.id, reverse.frame, reverse.dwell_s, reverse.baseline], ['lift', 'tool', 0, null]);
  assert.deepEqual(reverse.delta_m, move.delta_xyz.map(v => -v));
  assert.deepEqual(ids(backQueue(t, at('b'))), ['a', 'lift', 'xyz']);
  assert.deepEqual(ids(retryQueue(t, at('xyz'))), ['a', 'lift', 'xyz']);
  assert.equal(retryQueue(liveProgram({ steps: [move] }), at('xyz')), null);
  assert.equal(nextQueue(t, at('b')), null);
});

test('deleting the current row selects its predecessor without restarting the program', () => {
  const doc = program(), t = liveProgram(doc), cursor = at('s3');
  const after = liveProgram({ steps: removeSequenceStep(doc.steps, 's3') });
  for (const queue of [nextQueue, runQueue, backQueue, retryQueue]) assert.equal(queue(after, cursor), null);
  const moved = trackAfterDelete(cursor, t, 's3');
  assert.deepEqual([moved.cursor, moved.at], ['s2', false]);
  assert.deepEqual(ids(nextQueue(after, moved)), ['s4']);
  assert.deepEqual(ids(backQueue(after, moved)), ['s2']);
  assert.deepEqual(ids(runQueue(after, initialLiveTrack())), ['s1', 's2', 's4']);
});

const identity = { gravity_sha: 'g', tool_identity: 'wingman', hardware_sha: 'h' };
function baseline(step, previous, key = {}) {
  const rows = value => Array.from({ length: 64 }, () => Array(6).fill(value));
  return { version: 1, bins: 64, residual_nm: rows(.123456), spread_nm: rows(.05),
    key: { ...identity, q0: previous.q, q1: step.q, mode: step.mode, speed: step.speed, direction: 'forward', ...key } };
}

test('live recordings match the target, approach and current tool, gravity and hardware identity', () => {
  const t = liveProgram(program()), [a, b, c] = t.steps;
  const current = liveBaselineIdentity(hw({ baseline_identity: identity }));
  const good = baseline(b, a), wrongApproach = baseline(b, c);
  assert.deepEqual(baselineRequests(t, ['s2', 'nudge', 's2'], current), ['s2']);
  for (const mismatch of [{ q1: q(.8) }, { mode: 'line' }, { speed: .6 },
    { gravity_sha: 'old' }, { tool_identity: 'old' }, { hardware_sha: 'old' }])
    assert.equal(storeBaseline(t, b.id, baseline(b, a, mismatch), current), t);
  const stale = storeBaseline(t, b.id, baseline(b, a, { gravity_sha: 'old' }));
  assert.deepEqual(baselineRequests(stale, [b.id], current), [b.id]);
  const restored = storeBaseline(stale, b.id, good, current);
  assert.deepEqual(baselineRequests(restored, [b.id], current), []);
  assert.equal(storeBaseline(restored, b.id, wrongApproach, current), restored);
  const saved = gotoItem(restored.steps[1]).baseline;
  assert.ok(validBaseline(saved));
  assert.deepEqual(saved.key, good.key);
  assert.equal(saved.residual_nm[0][0], .1235);
  assert.equal(t.steps[1].baseline, null);
});

test('a recording survives project export, except for obsolete gains or malformed samples', () => {
  const [a, b] = liveProgram(program()).steps;
  const recording = baseline(b, a);
  const doc = { ...defaultDocument(), steps: [
    pose(a.name, a.q[0]), { ...pose(b.name, b.q[0]), live: { baseline: recording } },
    { ...pose('old'), live: { baseline: recording }, stiff: true },
    { ...pose('bad'), live: { baseline: { ...recording, residual_nm: [] } } },
  ] };
  const rows = liveProgram(validateDocument(JSON.parse(JSON.stringify(doc)))).steps;
  assert.deepEqual(rows[1].baseline.key, recording.key);
  assert.deepEqual(rows.slice(2).map(s => s.baseline), [null, null]);
});

// Live completion serials and undo depth are sampled together. The separately
// reported jog stream depth may lag by one poll.
function session(t) {
  let track = initialLiveTrack(), serial = 0, completions = [], undo = 0;
  const poll = (extra = {}) => {
    const state = hw({ completions, undo_count: undo, ...extra }, Math.max(0, undo - 1));
    track = advanceLiveTrack(track, state, ids(t.steps));
    return liveQueues(t, track, state);
  };
  poll();
  return {
    get track() { return track; }, poll,
    complete(...rows) {
      poll({ mode: 'moving' });
      for (const item_id of rows) {
        undo = Math.min(undo + 1, LIVE_HISTORY_MOVES);
        completions = [...completions, { serial: ++serial, item_id, kind: 'goto' }].slice(-16);
      }
      return poll();
    },
    rewind(extra) { poll({ mode: 'moving' }); undo--; return poll(extra); },
    clear(extra) { undo = 0; return poll(extra); },
  };
}

test('rewinding follows clean completions including repeats, batched polls and history rollover', () => {
  const t = liveProgram(program(40)), s = session(t);
  assert.equal(s.complete('s1').back, null);
  assert.deepEqual(s.complete('s2', 's3').back, [{ kind: 'rewind' }]);
  assert.deepEqual(s.poll().retry.map(i => i.kind), ['rewind', 'goto']);
  assert.deepEqual(ids(s.rewind().next), ['s3']);
  s.complete('s3'); s.complete('s3');
  s.rewind(); s.rewind();
  assert.deepEqual([s.track.cursor, s.track.at], ['s2', true]);
  for (let i = 3; i <= 34; i++) s.complete('s' + i);
  assert.equal(s.track.stack.length, LIVE_HISTORY_MOVES);
  assert.deepEqual(s.track.stack[0], { from: 's2', to: 's3' });
  assert.deepEqual(ids(s.rewind().next), ['s34']);
  const reset = advanceLiveTrack(s.track, hw({ completions: [] }), ids(t.steps));
  assert.deepEqual([reset.at, reset.stack], [false, []]);
});

test('a nudge, interrupted rewind or contact trip cannot retrace to an unknown position', () => {
  const t = liveProgram(program()), s = session(t);
  s.complete('s1', 's2');
  assert.deepEqual(s.rewind({ mode: 'halted' }).back, [gotoItem(t.steps[1])]);
  assert.deepEqual(s.complete('nudge-1').back, [gotoItem(t.steps[1])]);
  s.complete('s2');
  const trip = { item_id: 's3', reason: 'TCP force', at_q: q(.15), backoff_done: false };
  s.clear({ mode: 'backoff', trip });
  const held = s.poll({ trip: { ...trip, backoff_done: true } });
  assert.deepEqual([s.track.cursor, s.track.at], ['s2', false]);
  assert.deepEqual(held.back, [gotoItem(t.steps[1])]);
  assert.deepEqual(ids(held.retry), ['s2', 's3']);
  assert.deepEqual(ids(s.complete('s2').back), ['s1']);
});

test('ending gravity guidance holds the hand position and invalidates rewind history', () => {
  for (const mode of ['hold', 'halted']) {
    const t = liveProgram(program()), s = session(t);
    s.complete('s1', 's2');
    s.clear({ mode: 'guide_transition' });
    s.poll({ mode: 'guide' });
    assert.equal(liveAtMeasured(hw({ mode: 'guide' })), false);
    const queues = s.poll({ mode });
    assert.deepEqual([s.track.at, s.track.origin, s.track.stack], [false, null, []]);
    assert.deepEqual(queues.back, [gotoItem(t.steps[1])]);
    assert.deepEqual(ids(s.complete('s3').retry), ['s2', 's3']);
    assert.equal(liveAtMeasured(hw({ mode })), true);
  }
});

test('the matching backend and installed, unpowered Wingman are required to start', () => {
  const ready = { phase: 'ready', live_protocol: LIVE_PROTOCOL, calibrated: true, allowed: true, tool: 'wingman',
    gravity: { ready: true }, motor_count: 6, motor_states: Array(6).fill(0) };
  assert.equal(liveStartProblem(ready, 'wingman'), '');
  for (const change of [{ phase: 'holding' }, { calibrated: false }, { allowed: false }, { tool: 'gripper' },
    { live_protocol: 1 }, { motor_states: [0, 0, 0, 0, 0, 2] }, { motor_states: [] },
    { phase: 'disconnected' }, { control_hz: 400 }, { gravity: { ready: false } }])
    assert.ok(liveStartProblem({ ...ready, ...change }, 'wingman'));
  assert.ok(liveStartProblem(ready, 'wingman', { online: false }));
});

test('motion requires session ownership and idle input, hidden pages never acknowledge a trip', () => {
  const held = hw({});
  assert.ok(liveOwnedBy(held, 'lease', 'session'));
  assert.equal(liveOwnedBy(held, 'lease', 'other'), false);
  assert.equal(liveOwnedBy(held, null, 'session'), false);
  assert.ok(liveCommandProblem(held, { owned: false }));
  for (const active of [hw({ mode: 'moving' }), hw({ mode: 'guide' }), hw({ guide_pending: 'on' }),
    hw({ trip: { backoff_done: false } }), { ...held, phase: 'support_hold' }])
    assert.ok(liveCommandProblem(active, { owned: true }));
  for (const ready of [held, hw({ mode: 'halted' }), hw({ trip: { backoff_done: true } })])
    assert.equal(liveCommandProblem(ready, { owned: true }), '');
  assert.ok(liveHiddenHalt(hw({ mode: 'moving' })));
  assert.ok(liveHiddenHalt(hw({ mode: 'guide' })));
  for (const live of [{ mode: 'hold' }, { mode: 'backoff' }, { mode: 'moving', trip: { backoff_done: false } }])
    assert.equal(liveHiddenHalt(hw(live)), false);
});

test('live capture accepts measured, fresh feedback both at rest and while guiding', () => {
  const state = { ...hw({}), jog: true, live_capture_ready: true, hold_settled: true, continuation_pending: false,
    calibrated: true, tool: 'wingman', motor_count: 6, feedback_valid: true, actual: q(.5),
    feedback_ages_ms: Array(6).fill(20), motor_states: Array(6).fill(2), measured: q() };
  assert.deepEqual(capturedRobotPose(state, 'wingman'), state.measured);
  assert.deepEqual(capturedRobotPose({ ...state, phase: 'teaching', live: { mode: 'guide' } }, 'wingman'), state.measured);
  for (const change of [{ live_capture_ready: false }, { live_capture_ready: undefined }, { feedback_ages_ms: Array(6).fill(101) },
    { motor_states: Array(6).fill(0) }, { error: 'fault' }, { phase: 'fault' }])
    assert.throws(() => capturedRobotPose({ ...state, ...change }, 'wingman'));
});

test('status distinguishes powered holds, queued dwell, guard activity and confirmed retreats', () => {
  const trip = { item_id: 's2', force_n: 18, threshold_n: 15, backoff_mm: 5, backoff_done: true };
  const done = { ...trip, backoff_result: 'done', backoff_moved_mm: 3.2 };
  assert.match(liveTripSummary(done, liveProgram(program())), /3\.2 mm/);
  assert.equal(liveBackoffOutcome({ ...trip, backoff_done: false }).state, 'pending');
  for (const result of ['skipped: at rest', 'failed: unreachable', 'interrupted: halt', undefined, '']) {
    const event = { ...trip, backoff_result: result };
    assert.equal(liveBackoffOutcome(event).state, 'not_done');
    assert.doesNotMatch(liveStatusText(hw({ trip: event })), /backed off|mm done/i);
  }
  for (const mode of ['hold', 'guide', 'moving', 'dwell', 'halted', 'guide_transition'])
    assert.doesNotMatch(liveStatusText(hw({ mode })), /disabled|motors off/i);
  const moving = hw({ mode: 'moving', guard: { baseline: 'recorded' } });
  assert.doesNotMatch(liveStatusText({ ...moving, phase: 'support_hold' }), /moving|armed|backing off/i);
  assert.doesNotMatch(liveStatusText(hw({ mode: 'dwell' })), /moving|armed/i);
  assert.doesNotMatch(liveStatusText(hw({ mode: 'moving', guard: { baseline: null } })), /guard armed/i);
});

test('live keys respect focused controls and shortcuts, and a trip requires a fresh nudge press', () => {
  const key = (key, extra) => liveKeyAction({ key, ...extra });
  assert.equal(key(' ').action, 'next');
  assert.equal(key(' ', { shiftKey: true }).action, 'run');
  assert.equal(key(' ', { target: { closest: () => ({}) } }), null);
  assert.equal(key('m').session, false);
  assert.equal(key('g').session, true);
  assert.equal(key('r').action, 'retry');
  assert.equal(key('Backspace').action, 'back');
  for (const k of ['u', 'c', 'e', 'l', '1', '2', '3', '?', 'Escape', 'z']) assert.equal(key(k), null);
  for (const modifier of ['metaKey', 'ctrlKey', 'altKey']) assert.equal(key(' ', { [modifier]: true }), null);
  const { axis, sign } = key('PageDown');
  const nudge = nudgeItem(axis, sign, 5, { frame: 'tool', speed: .4 });
  assert.deepEqual([nudge.delta_m, nudge.frame, nudge.speed], [[0, 0, -.005], 'tool', .4]);
  let needsPress = false;
  for (const [repeat, trip, drop] of [[true, false, false], [true, true, true], [true, false, true], [false, false, false]]) {
    const gate = liveNudgeGate(needsPress, repeat, trip);
    assert.equal(gate.drop, drop);
    needsPress = gate.needsPress;
  }
});

test('controller inputs stay neutral while hidden, switching modes or in another move', () => {
  const stick = { z: .6 };
  assert.deepEqual(liveControllerDirection(stick).direction, stick);
  for (const state of [{ commandProblem: 'Moving' }, { commandProblem: 'Gravity' }, { waiting: true }, { visible: false }])
    assert.deepEqual(liveControllerDirection(stick, state).direction, {});
  assert.deepEqual([.3, .04, 1.4, NaN].map(liveControllerSpeed), [.3, .05, 1, .3]);
});
