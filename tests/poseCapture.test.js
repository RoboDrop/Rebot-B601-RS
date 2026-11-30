import test from 'node:test';
import assert from 'node:assert/strict';
import { capturedRobotPose, defaultDocument, validateDocument, HOME, LOW, HIGH } from '../web/src/document.js';
import { createHistory } from '../web/src/history.js';

function snapshot(tool = 'gripper') {
  const count = tool === 'wingman' ? 6 : 7;
  return {
    phase: 'ready', error: '', calibrated: true, tool, motor_count: count,
    feedback_valid: true, feedback_ages_ms: Array(count).fill(12),
    motor_states: Array(count).fill(0),
    measured: [...HOME.slice(0, 6), count === 6 ? 0 : .031],
    actual: [...HOME],
    joint_limits: { lower: [...LOW], upper: [...HIGH] },
  };
}

test('captures the measured robot pose, independently of bounded and editor poses', () => {
  for (const tool of ['gripper', 'wingman']) {
    const state = snapshot(tool);
    state.measured[0] = .34;
    const q = capturedRobotPose(state, tool);
    assert.deepEqual(q, state.measured);
    assert.notDeepEqual(q, state.actual);
    const original = defaultDocument();
    const saved = { ...original, tool, q: [...q], poses: [...original.poses, {id:'capture', name:'Held pose', q}] };
    const history = createHistory();
    history.record(original);
    assert.deepEqual(history.undo(saved), original);
    assert.deepEqual(history.redo(original), saved);
    assert.deepEqual(validateDocument(JSON.parse(JSON.stringify(saved))).poses.at(-1).q, state.measured);
    q[0] = 1; // A library edit cannot mutate telemetry.
    assert.equal(state.measured[0], .34);
  }
});

test('jog capture requires a settled hold without queued motion and saves measured coordinates', () => {
  const state = {...snapshot('wingman'), phase:'holding',jog:true,hold_settled:true,
    continuation_pending:false,motor_states:Array(6).fill(2)};
  state.measured[0]=.21;
  assert.deepEqual(capturedRobotPose(state,'wingman'),state.measured);
  for (const change of [{jog:false},{hold_settled:false},{continuation_pending:true},{phase:'running'},
    {feedback_ages_ms:Array(6).fill(101)}, {motor_states:Array(6).fill(0)}])
    assert.throws(() => capturedRobotPose({...state,...change},'wingman'));
});

test('requires a ready calibrated robot, matching tools, and all installed motors off', () => {
  for (const phase of ['disconnected', 'preparing', 'running', 'holding', 'recording', 'stopping', 'fault'])
    assert.throws(() => capturedRobotPose({...snapshot(), phase}, 'gripper'));
  assert.throws(() => capturedRobotPose({...snapshot(), calibrated:false}, 'gripper'), /joint setup/);
  assert.throws(() => capturedRobotPose({...snapshot(), error:'motor fault'}, 'gripper'), /fault/);
  assert.throws(() => capturedRobotPose(snapshot('wingman'), 'gripper'), /installed tool/);
  for (const tool of ['gripper', 'wingman']) {
    const state = snapshot(tool);
    for (const bad of [1, 2, null]) {
      const motor_states = [...state.motor_states]; motor_states[motor_states.length - 1] = bad;
      assert.throws(() => capturedRobotPose({...state, motor_states}, tool), /stop the motors/);
    }
    assert.throws(() => capturedRobotPose({...state, motor_states:[]}, tool), /stop the motors/);
  }
});

test('stale, partial and malformed telemetry never falls back to a displayed pose', () => {
  const state = snapshot();
  assert.throws(() => capturedRobotPose({...state, feedback_valid:false}, 'gripper'), /Fresh feedback/);
  for (const age of [301, -1, NaN, Infinity, null]) {
    const feedback_ages_ms = [...state.feedback_ages_ms]; feedback_ages_ms[4] = age;
    assert.throws(() => capturedRobotPose({...state, feedback_ages_ms}, 'gripper'), /Fresh feedback/);
  }
  assert.throws(() => capturedRobotPose({...state, feedback_ages_ms:[0]}, 'gripper'));
  assert.throws(() => capturedRobotPose({...state, motor_count:6}, 'gripper'));
  for (const measured of [null, [], HOME.slice(0, 6), [...HOME.slice(0, 6), NaN], [...HOME.slice(0, 6), null]])
    assert.throws(() => capturedRobotPose({...state, measured}, 'gripper'), /complete measured/);
  assert.throws(() => capturedRobotPose({...snapshot('wingman'), measured:HOME}, 'wingman'));
});

test('boundary noise is not silently clipped and active recorded limits are respected', () => {
  const state = snapshot();
  state.measured[0] = LOW[0] - .0001;
  state.actual[0] = LOW[0]; // Existing feedback projection is for planning only.
  assert.throws(() => capturedRobotPose(state, 'gripper'), /not clipped/);
  state.measured[0] = .4;
  state.joint_limits.upper[0] = .3;
  assert.throws(() => capturedRobotPose(state, 'gripper'), /planning limits/);
  state.measured[0] = .3;
  assert.equal(capturedRobotPose(state, 'gripper')[0], .3);
  state.measured[6] = -.000001;
  assert.throws(() => capturedRobotPose(state, 'gripper'), /not clipped/);
});

test('powered teaching captures only stable fresh measurements with every motor running', () => {
  const state = {...snapshot('wingman'), phase:'teaching', teaching:true,
    gravity:{active:true}, teaching_capture_ready:true, motor_states:Array(6).fill(2)};
  for (const phase of ['teaching', 'support_hold']) {
    state.phase = phase;
    state.measured[0] = .27;
    state.hold_target = [...state.actual];
    assert.deepEqual(capturedRobotPose(state, 'wingman'), state.measured);
  for (const change of [{teaching_capture_ready:false}, {gravity:{active:false}},
    {phase:'teaching_transition'}, {teaching:false}, {feedback_ages_ms:Array(6).fill(101)}, {motor_states:[2,2,2,2,2,0]}])
    assert.throws(() => capturedRobotPose({...state, ...change}, 'wingman'));
  }
});
