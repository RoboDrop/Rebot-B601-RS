import test from 'node:test';
import assert from 'node:assert/strict';
import {
  defaultDocument, validateDocument, sample, HOME, HOME_REFERENCE, LOW, HIGH, setJointLimits,
  MAX_SPEED, speedPercent, homePose, displayJointAngle, isReferenceHome, defaultHomes,
  projectHome, projectHomeTool, withProjectHome, withProjectHomeTool, planStartSource, matchesPlanStart,
} from '../web/src/document.js';
import { createHistory } from '../web/src/history.js';
import { liveProgram, stepItem, legacySteps } from '../web/src/live.js';
import { initialToolScene, poseToolContext } from '../web/src/toolScene.js';

const roundTrip = doc => validateDocument(JSON.parse(JSON.stringify(doc)));
const legacy = () => {
  const doc = defaultDocument();
  delete doc.program_version;
  return doc;
};

test('legacy live poses, dwells and moves become one editable program without changing units', () => {
  const doc = legacy();
  doc.live = { speed: .4, nudge_mm: 5, backoff_mm: 8, steps: [
    { name: 'Point', q: HOME, dwell_s: .5, mode: 'line', stiff: true },
    { name: 'Lift', kind: 'move', delta_m: [0, 0, .02], speed: .6, force_n: 125 },
  ] };
  const migrated = validateDocument(doc);
  assert.equal(migrated.program_version, 2);
  assert.equal(doc.live.steps.length, 2);
  assert.deepEqual(migrated.live.steps, []);
  const saved = roundTrip(migrated);
  assert.deepEqual(saved.steps.map(s => s.kind), ['move', 'wait', 'delta_xyz']);
  assert.deepEqual([saved.live.nudge_mm, saved.live.backoff_mm], [5, 8]);
  const [point, move] = liveProgram(saved).steps.map(stepItem);
  assert.deepEqual([point.q, point.mode, point.speed, point.dwell_s], [HOME, 'line', .4, .5]);
  assert.deepEqual([move.delta_m, move.frame, move.speed, move.force_n], [[0, 0, .02], 'base', .6, 125]);
  assert.equal(saved.steps[0].stiff, undefined);
});

test('a separate legacy take stays available for explicit import when a program exists', () => {
  const doc = legacy();
  doc.steps = [{ name: 'Ready', kind: 'move', q: HOME }];
  doc.live.steps = [{ name: 'Recorded', q: HOME }];
  const saved = roundTrip(roundTrip(doc));
  assert.deepEqual(liveProgram(saved).steps.map(s => s.name), ['Ready']);
  assert.deepEqual(legacySteps(saved.live).map(s => s.name), ['Recorded']);
  const cleared = roundTrip({ ...saved, steps: [] });
  assert.deepEqual(cleared.steps, []);
  assert.equal(cleared.live.steps.length, 1);
});

test('old projects omit retired settings while preserving an actual push and its base axes', () => {
  const doc = legacy();
  doc.name = "Long descriptive project title ".repeat(4);
  doc.soft_wrist = true;
  doc.steps = [{ kind: 'force_xyz', name: 'Push', delta_xyz: [.01, 0, 0], force_n: 35,
    press: true, press_force_n: 55, stiff: true, slide_down: true }];
  const saved = validateDocument(doc), [step] = saved.steps;
  assert.equal(saved.name, doc.name);
  assert.equal(saved.soft_wrist, undefined);
  for (const key of ['press', 'press_force_n', 'stiff', 'slide_down']) assert.equal(step[key], undefined);
  assert.deepEqual([step.kind, step.force_n, step.frame ?? 'base'], ['force_xyz', 35, 'base']);
  assert.deepEqual(step.delta_xyz, doc.steps[0].delta_xyz);
  assert.equal(doc.steps[0].press, true);
});

test('pose library, step speeds, gripper travel and timing survive undo, redo and export', () => {
  const doc = { ...defaultDocument(), speed: 57.25, ramp: .25, blend: true, steps: [
    { kind: 'move', name: 'Ready', q: HOME }, { kind: 'delta_xyz', name: 'Shift', delta_xyz: [.02, 0, 0] },
    { kind: 'wait', name: 'Wait', seconds: 2 }, { kind: 'gripper', name: 'Grip', opening: .02 },
  ] };
  const edited = { ...doc, steps: doc.steps.map((s, i) => i === 1 ? { ...s, speed: 28.625 } : s) };
  const history = createHistory();
  history.record(doc);
  assert.deepEqual(history.undo(edited), doc);
  const saved = roundTrip(history.redo(doc));
  assert.equal(new Set(saved.poses.map(p => p.id)).size, doc.poses.length);
  assert.deepEqual(saved.poses.map(p => p.q), doc.poses.map(p => p.q));
  assert.deepEqual([saved.speed, saved.ramp, saved.blend], [57.25, .25, true]);
  const [pose, delta, wait, grip] = saved.steps;
  assert.deepEqual([pose.speed, delta.speed, wait.seconds, grip.opening], [undefined, 28.625, 2, .02]);
  assert.equal(speedPercent(MAX_SPEED), 100);
  const old = validateDocument({ ...doc, tool: undefined, ramp: undefined, blend: undefined });
  assert.deepEqual([old.tool, old.ramp, old.blend], ['gripper', 1, false]);
  for (const step of [wait, grip]) assert.throws(() => validateDocument({ ...doc, steps: [{ ...step, speed: 20 }] }));
});

test('project validation rejects corrupt coordinates, settings and live overrides', () => {
  const doc = defaultDocument(), pose = { kind: 'move', name: 'Ready', q: HOME };
  for (const fields of [{ q: [0] }, { q: [NaN, ...HOME.slice(1)] }, { tool: 'unknown' }, { model: 'PF400' },
    { speed: 0 }, { speed: MAX_SPEED + 1 }, { ramp: null }, { blend: 'yes' },
    { obstacles: [{ name: 'bad', size: [0, 1, 1], center: [0, 0, 0] }] },
    { steps: [{ kind: 'wait', name: 'bad', seconds: -1 }] },
    { live: { steps: [{ name: 'bad', q: [0] }] } }, { live: { speed: '1' } }])
    assert.throws(() => validateDocument({ ...doc, ...fields }));
  for (const fields of [{ speed: null }, { speed: '20' }, { live: { mode: 'bad' } }, { live: { speed: 5 } },
    { live: { force_n: NaN } }, { live: { force_n: 0 } }])
    assert.throws(() => validateDocument({ ...doc, steps: [{ ...pose, ...fields }] }));
});

test('recorded ranges update shared controls without clipping older saved poses', () => {
  const before = { lower: [...LOW], upper: [...HIGH] }, doc = defaultDocument();
  for (const q of [LOW, HIGH]) assert.deepEqual(roundTrip({ ...doc, q }).q, q);
  doc.poses.push({ name: 'Old endpoint', q: [...HIGH] });
  try {
    setJointLimits({ lower: [...LOW], upper: [1, ...HIGH.slice(1)] });
    assert.equal(HIGH[0], 1);
    assert.deepEqual(validateDocument(doc).poses.at(-1).q, before.upper);
    assert.throws(() => setJointLimits({ lower: [0], upper: [1] }));
    assert.throws(() => setJointLimits({ lower: LOW, upper: LOW }));
  } finally { setJointLimits(before); }
});

test('the measured Wingman reference displays zero while stored poses and gripper travel keep their units', () => {
  const home = homePose('wingman');
  assert.ok(isReferenceHome(home, 'wingman'));
  home.slice(0, 6).forEach((value, i) => assert.equal(displayJointAngle(value, i, 'wingman'), 0));
  assert.equal(displayJointAngle(.025, 6, 'wingman'), .025);
  assert.equal(displayJointAngle(.2, 2, 'gripper'), .2);
  const doc = roundTrip({ ...defaultDocument(), tool: 'wingman', q: home, poses: [{ name: 'Zero', q: home }] });
  assert.deepEqual(doc.q, HOME_REFERENCE.q);
  assert.deepEqual(doc.poses[0].q, HOME_REFERENCE.q);
});

test('Home keeps a separate pose and carried tool per installation across editor changes and undo', () => {
  const doc = { ...defaultDocument(), tool: 'wingman', poses: [{ name: 'Docked', q: homePose('wingman') }] };
  doc.tool_scene = initialToolScene(doc.poses);
  const old = validateDocument({ ...doc, homes: undefined, poses: [], tool_scene: { ...doc.tool_scene, attachment: 'attached' } });
  assert.deepEqual(projectHome(old), HOME_REFERENCE.q);
  assert.equal(projectHomeTool(old), null);
  const pipette = poseToolContext(doc, null, 'pipette');
  pipette.tool_scene.loads.pipette.mass_kg = .51;
  pipette.tool_scene.tcp_m = [-.16, .004, .07];
  const selected = withProjectHomeTool(doc, pipette);
  pipette.tool_scene.loads.pipette.mass_kg = .9;
  assert.equal(projectHomeTool(selected).tool_scene.loads.pipette.mass_kg, .51);
  assert.deepEqual(selected.tool_scene, doc.tool_scene);
  const target = projectHome(doc);
  target[0] += .1;
  const saved = roundTrip(withProjectHome(selected, target));
  assert.deepEqual(projectHomeTool(saved), projectHomeTool(selected));
  assert.deepEqual(projectHome(saved), target);
  assert.deepEqual(projectHome({ ...saved, tool: 'gripper' }), HOME);
  assert.equal(projectHomeTool({ ...saved, tool: 'gripper' }), null);
  assert.deepEqual(defaultHomes().wingman, HOME_REFERENCE.q);
  const bare = poseToolContext(doc, projectHomeTool(saved), 'none');
  const next = withProjectHome(saved, HOME_REFERENCE.q, bare), history = createHistory();
  history.record(saved);
  assert.deepEqual(projectHomeTool(history.undo(next)), projectHomeTool(selected));
  assert.deepEqual(projectHomeTool(history.redo(saved)), bare);
  assert.equal(projectHomeTool(withProjectHomeTool(saved, null)), null);
  for (const homes of [null, [], { wingman: [0] }, { wingman: HOME }, { unknown: HOME }])
    assert.throws(() => validateDocument({ ...doc, homes }));
  assert.throws(() => withProjectHomeTool(doc, { tool: 'gripper', tool_scene: null }), /must match/);
  assert.throws(() => validateDocument({ ...doc, home_tool_contexts: { wingman: { tool: 'gripper', tool_scene: null } } }));
});

test('plan start follows calibrated telemetry while editing a distant target', () => {
  const hardware = { phase: 'ready', calibrated: true, actual: Array(7).fill(0) };
  assert.equal(planStartSource(hardware), 'live');
  assert.equal(planStartSource({ ...hardware, phase: 'fault' }), 'live');
  assert.equal(planStartSource({ ...hardware, phase: 'disconnected' }), 'editor');
  assert.equal(planStartSource({ ...hardware, calibrated: false }), 'editor');
  const plan = { start: [...hardware.actual] };
  assert.ok(matchesPlanStart(plan, [.0005, 0, 0, 0, 0, 0, 0]));
  for (const q of [null, [-.537, 0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0, .002]])
    assert.equal(matchesPlanStart(plan, q), false);
});

test('playback matches controller pass-through curves, quintic holds and legacy frames', () => {
  const near = (actual, expected) => actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 1e-12));
  // Reference values from rebot_planner.motion.blended_septic.
  const blended = { interpolation: 'septic', pieces: [
    { start: 0, end: 3, q0: [0, .5], q1: [1, .2], v0: [.2, -.05], v1: [.1, 0] },
  ] };
  near(sample(blended, .9), [.2452131, .42869525]);
  near(sample(blended, 2.25), [.88406982421875, .216937255859375]);
  // Constant speed between ramps, from rebot_planner.motion.cruise.
  const cruise = { interpolation: 'septic-spline', pieces: [{ start: 0, end: 2, q0: [0], q1: [1], cruise_ramp: .2,
    cartesian_spline: [{ start: 0, end: 1, coefficients: [[1], [0]] }] }] };
  near(sample(cruise, .2), [.01953125]);
  near(sample(cruise, .5), [.1875]);
  near(sample(cruise, 1.8), [.98046875]);
  // Two strokes that meet at speed are the two halves of that curve.
  const [stroke] = cruise.pieces;
  near(sample({ ...cruise, pieces: [{ ...stroke, cruise_moving: "end" }] }, .4), [.0390625]);
  near(sample({ ...cruise, pieces: [{ ...stroke, cruise_moving: "start" }] }, 1.6), [.9609375]);
  const quintic = { interpolation: 'quintic', pieces: [
    { start: 0, end: 2, q0: [0, .02], q1: [.4, .02] },
    { start: 2, end: 3, q0: [.4, .02], q1: [.4, .02] },
    { start: 3, end: 5, q0: [.4, .02], q1: [.4, .04] },
  ] };
  near(sample(quintic, -1), [0, .02]);
  near(sample(quintic, .5), [.4 * .103515625, .02]);
  near(sample(quintic, 2.5), [.4, .02]);
  near(sample(quintic, 4), [.4, .03]);
  near(sample(quintic, 10), [.4, .04]);
  const frames = [{ t: 0, q: [0, 0] }, { t: 2, q: [2, 4] }];
  assert.deepEqual(sample({ frames }, 1), [1, 2]);
});
