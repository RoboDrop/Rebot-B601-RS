import test, { before, after } from 'node:test';
import assert from 'node:assert/strict';
import { createServer } from 'vite';
import React from 'react';
import { renderToStaticMarkup } from 'react-dom/server';
import { defaultDocument, withProjectDock } from '../web/src/document.js';
import { toolContext, poseToolContext, toolSceneAt } from '../web/src/toolScene.js';
import { inheritTools } from '../web/src/sequence.js';
import { initialLiveTrack, liveProgram, liveQueues, liveCommandProblem } from '../web/src/live.js';

let server, Program, Library, Fields, Scene;
before(async () => {
  server = await createServer({ configFile: false, server: { middlewareMode: true, hmr: false }, appType: 'custom' });
  const panel = async name => (await server.ssrLoadModule('/web/src/panels/' + name + '.jsx')).default;
  [Program, Library, Fields, Scene] = await Promise.all(['SequencePanel', 'PosePanel', 'StepFields', 'ScenePanel'].map(panel));
});
after(() => server?.close());
const render = (component, props) => renderToStaticMarkup(React.createElement(component, props));

const q = [0, 1, 1, 0, 0, 0, 0];
const pose = { id: 'saved', name: 'Receiver', q };
const project = { ...defaultDocument(), tool: 'wingman', q, poses: [pose], tool_scene: toolSceneAt(pose) };
const doc = inheritTools({ ...project, steps: [
  { ...pose, kind: 'move', id: 'point' },
  { kind: 'delta_xyz', id: 'move', name: 'Lift', frame: 'tool', delta_xyz: [.01, -.02, .03], speed: 12 },
  { kind: 'tool_change', id: 'pick', name: 'Pick up', tool_context: poseToolContext(project, null, 'adapter') },
  { kind: 'force_xyz', id: 'push', name: 'Pull', frame: 'tool', delta_xyz: [0, .15, 0], force_n: 135 },
] });
const ready = { phase: 'ready', configured: true, allowed: true, calibrated: true, tool: 'wingman' };
const tape = liveProgram(doc, toolContext(doc)), track = initialLiveTrack();
function studio(session, props = {}) {
  const hardware = session ? { ...ready, phase: 'holding', live: session } : ready;
  const live = { tape, track, actions: {}, owned: true, commandProblem: liveCommandProblem(hardware, { owned: true }),
    queues: liveQueues(tape, track, hardware) };
  return { doc, q, online: true, hardware, live, locked: !!session, active: !!session, programLocked: false, ...props };
}
function button(html, label, enabled = true) {
  const match = [...html.matchAll(/<button\b([^>]*)>(.*?)<\/button>/gs)]
    .find(([, attrs, text]) => text === label || attrs.includes('aria-label="' + label + '"'));
  assert.ok(match, label);
  assert.equal(match[1].includes('disabled='), !enabled, label);
  return match[1];
}

test('Program offers one step menu, pose capture and live starts alongside planning', () => {
  const html = render(Program, studio());
  assert.match(html, /aria-label="Add step"/);
  for (const label of ['Go to pose', 'Move XYZ', 'Push XYZ', 'Go to holder', 'Tool change', 'Repeat block'])
    assert.ok(html.includes('>' + label + '</option>'), label);
  for (const name of ['Record pose', 'Gravity', 'Start Live', 'Plan sequence']) button(html, name);
  assert.doesNotMatch(html, /Run step|Connect controller|Touch up|Press to seat|Stiffness|type="checkbox"/i);
  const planned = { plan: { segments: [] }, startMatches: true };
  button(render(Program, studio(null, planned)), 'Execute ×2');
  const stale = render(Program, studio(null, { ...planned, startMatches: false }));
  button(stale, 'Replan from robot');
  assert.doesNotMatch(stale, /Execute ×2/);
});

test('step details exchange poses, tool axes, millimeters and push units without per-step tool overrides', () => {
  const show = (i, patch = {}) => render(Fields, { doc, q, number: i + 1, step: { ...doc.steps[i], ...patch } });
  const point = show(0), move = show(1), change = show(2), push = show(3);
  button(point, 'Save to library');
  assert.match(point, /aria-label="Replace pose"/);
  assert.match(move, /value="tool" selected="">Tool axes/);
  for (const label of ['From pose', 'To pose']) assert.ok(move.includes('aria-label="' + label + '"'));
  assert.match(move, /value="saved">Receiver/);
  assert.match(move, /value="point">1 · Receiver/);
  for (const [axis, mm] of [['X', 10], ['Y', -20], ['Z', 30]])
    assert.match(move, new RegExp('aria-label="Step 2 delta ' + axis + ' millimeters"[^>]*value="' + mm + '"'));
  assert.match(move, /aria-label="Step 2 speed percent"[^>]*value="20"/);
  assert.match(change, /aria-label="Tool after change"/);
  assert.match(push, /Bare adapter/);
  assert.match(push, /aria-label="Push force newtons"[^>]*value="135"/);
  assert.match(show(3, { force_n: undefined, torque_nm: 4.5 }), /aria-label="Peak assist torque"[^>]*value="4.5"/);
  assert.match(move, /Live settings/);
  assert.doesNotMatch(push, /Live settings/);
  assert.doesNotMatch(point + move + push, /Tool after change|type="checkbox"|type="range"|joint \d+ degrees/i);
});

test('an owned Live hold leaves the library and program editable and stops playback at tool changes', () => {
  const props = studio({ mode: 'hold' }), program = render(Program, props), library = render(Library, props);
  for (const label of ['Record pose', 'Run step 1 now', 'Run step 2 now', 'Remove step 2']) button(program, label);
  assert.doesNotMatch(program, /Start Live|Run step [34] now/);
  button(library, 'Add Receiver to sequence');
  button(library, 'Next');
  button(library, 'Run to end', false);
  button(library, 'Gravity');
  button(library, 'Nudge plus z');
  assert.match(library, /aria-label="Nudge frame"/);
  assert.match(button(library, 'Pause'), /aria-pressed="true"/);
});

test('Pause stays available during gravity guidance, transitions and playback', () => {
  for (const mode of ['guide', 'guide_transition', 'moving']) {
    const props = studio({ mode }), html = render(Library, props);
    button(html, 'Pause');
    if (mode !== 'moving') {
      assert.match(button(html, 'Gravity'), /aria-pressed="true"/);
      assert.doesNotMatch(html, /Nudge plus|Run to end/);
    } else button(html, 'Next', false);
  }
  const props = studio({ mode: 'hold' });
  for (const patch of [{ live: { ...props.live, owned: false } }, { hardware: { ...props.hardware, phase: 'support_hold' } }])
    assert.doesNotMatch(render(Library, { ...props, ...patch }), /aria-label="Live session"/);
});

test('contact displays the measured retreat and only offers acknowledgement when complete', () => {
  const trip = { reason: 'TCP force', backoff_mm: 5 };
  const session = { mode: 'backoff', trip, guard: { ratio: .8, baseline: 'recorded', force_n: 12 } };
  const pending = render(Library, studio(session));
  assert.match(pending, /recorded · 12.0 N/);
  assert.match(pending, /Back-off in progress/);
  assert.doesNotMatch(pending, /Acknowledge/);
  const done = render(Library, studio({ mode: 'hold', trip: { ...trip, backoff_done: true, backoff_result: 'done', backoff_moved_mm: 3.2 } }));
  assert.match(done, /Back-off 3.2 mm done/);
  button(done, 'Acknowledge');
});

test('holder placement offers saved poses and numbered repeat targets, excluding relative moves', () => {
  const source = { ...project, tool_scene: null, steps: [{ id: 'loop', kind: 'loop', count: 2, steps: doc.steps }] };
  const html = render(Scene, { doc: source });
  assert.match(html, /value="saved">1 · Receiver/);
  assert.match(html, /value="point">Step 1.1 · Receiver/);
  assert.doesNotMatch(html, /Lift|Pull|Pick up|Load docking pose/);
  const placed = render(Scene, { doc: withProjectDock(source, pose), locked: true });
  assert.match(placed, /Tool holder · Receiver/);
  button(placed, 'Set holder', false);
  button(placed, 'Load docking pose', false);
  assert.doesNotMatch(render(Scene, { doc: defaultDocument() }), /Set holder/);
});

test('Dock line reuses XYZ controls and reports the estimate without a manual assist field', () => {
  const step = {...doc.steps[1],kind:'force_xyz',dock_line:true};
  const show = dock => render(Fields, {doc,q,step,number:2,result:{dock}});
  assert.match(show(), /Unverified/);
  const estimated = show({available_n:42.96,limiter:'J4',description:'Inner · bare wrist support'});
  assert.match(estimated,/value="dock" selected="">Dock line/);
  assert.match(estimated,/Available · 43.0 N · J4/);
  assert.match(estimated,/Inner · bare wrist support/);
  assert.match(estimated,/Step 2 delta Y millimeters/);
  assert.match(estimated,/From two poses/);
  assert.doesNotMatch(estimated,/Push force newtons|Peak assist torque|Live settings|type="checkbox"/);
  assert.match(show({guard:true}),/Guarded withdrawal/);
  assert.doesNotMatch(render(Fields,{doc:{...doc,tool:'gripper'},q,step:doc.steps[1],number:2}),/Dock line/);
});
