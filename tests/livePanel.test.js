import test from 'node:test';
import assert from 'node:assert/strict';
import { createServer } from 'vite';
import React from 'react';
import { renderToStaticMarkup } from 'react-dom/server';

function elements(tree, match) {
  if (!tree || typeof tree !== 'object') return [];
  if (Array.isArray(tree)) return tree.flatMap(node => elements(node, match));
  return [...(match(tree) ? [tree] : []), ...elements(tree.props?.children, match)];
}
function text(tree) {
  if (tree == null || typeof tree === 'boolean') return '';
  if (typeof tree !== 'object') return String(tree);
  return (Array.isArray(tree) ? tree : [tree.props?.children]).map(text).join('');
}
const button = (html, label) => html.match(new RegExp(`<button[^>]*>(?:(?!</button>).)*${label}(?:(?!</button>).)*</button>`))?.[0];

async function setup() {
  const server = await createServer({ configFile: false, server: { middlewareMode: true, hmr: false }, appType: 'custom' });
  const { default: LivePanel } = await server.ssrLoadModule('/web/src/panels/LivePanel.jsx');
  const live = await server.ssrLoadModule('/web/src/live.js');
  const { defaultDocument, homePose } = await server.ssrLoadModule('/web/src/document.js');
  const home = homePose('wingman');
  const tape = { ...live.defaultLiveTape(), steps: [
    live.newLiveStep(home, { id: 's1', name: 'Above holder' }),
    { ...live.newLiveStep([home[0] + .1, ...home.slice(1)], { id: 's2', name: 'Seat' }), mode: 'line', dwell_s: 1.5 },
    live.newLiveStep(home, { id: 's3', name: 'Lift' })] };
  const calls = [];
  const actions = new Proxy({}, { get: (_, name) => (...args) => { calls.push([name, ...args]); } });
  const base = { doc: { ...defaultDocument(), tool: 'wingman' }, tape, track: { ...live.initialLiveTrack(), undo: 0 },
    hardware: { phase: 'ready', tool: 'wingman' }, online: true, actions, setHardware: () => {}, message: () => {}, queues: {} };
  const render = props => renderToStaticMarkup(React.createElement(LivePanel, { ...base, ...props }));
  return { server, LivePanel, live, base, render, calls, tape };
}

test('idle Live tab edits the tape and starts a session only when the robot is ready', async () => {
  const { server, render, LivePanel, base, calls } = await setup();
  try {
    const html = render({});
    assert.match(html, /LIVE TAPE <span>3\/60 steps<\/span>/);
    assert.match(html, /No collision checking/);
    assert.doesNotMatch(html, /aria-label="Live transport"/);
    assert.doesNotMatch(button(html, '● Start live session'), /disabled/);
    assert.match(html, /aria-label="Select step 2: Seat"/);
    assert.match(html, /POSE · LINE · 30% · 15 N · 1.5 s/);
    assert.match(html, /Settings · Pose 0 \/ 0 \/ 0 \/ 0 \/ 0 \/ 0° · from Home/); // Home-relative angles
    assert.match(html, /aria-label="Live step 2 force limit newtons"[^>]*value="15"/);
    assert.match(html, /aria-label="Move step 1 up"[^>]*disabled=""/);
    // Gravity mode is offered before a session: it starts one, then hand-guiding.
    assert.doesNotMatch(button(html, 'Gravity mode'), /disabled/);
    assert.match(button(html, 'Gravity mode'), /title="Starts a live session \(motors on, holding\), then gravity mode"/);
    const blocked = render({ startProblem: 'All motors must report off before a live session starts.' });
    assert.match(button(blocked, '● Start live session'), /disabled=""/);
    assert.match(blocked, /All motors must report off/);
    assert.match(button(blocked, 'Gravity mode'), /disabled=""/);
    const noCapture = render({ captureProblem: 'Support the arm and stop the motors before positioning it by hand and saving.' });
    assert.match(button(noCapture, '⌖ Record pose'), /disabled=""/);
    assert.match(button(noCapture, 'Touch up'), /disabled=""/);
    const selected = render({ track: { ...base.track, cursor: 's2' } });
    assert.doesNotMatch(button(selected, 'Touch up'), /disabled/);
    assert.match(selected, /aria-current="step"/);
    assert.match(selected, />CURRENT</);
    // Selecting in idle never moves the robot.
    const tree = LivePanel({ ...base });
    const start = elements(tree, n => n.type === 'button' && text(n).startsWith('● Start live session'))[0];
    start.props.onClick();
    const select = elements(tree, n => n.props?.['aria-label'] === 'Select step 1: Above holder')[0];
    select.props.onClick();
    assert.deepEqual(calls, [['start'], ['selectStep', 's1']]);
  } finally { await server.close(); }
});

test('active owned session shows transport, guard meter, nudges and step markers', async () => {
  const { server, render, LivePanel, base, live, tape, calls } = await setup();
  try {
    const hardware = { phase: 'holding', tool: 'wingman', gravity: { active: true }, jog_stream: { undo_count: 1 },
      live: { mode: 'hold', queue: { index: 0, length: 0, item_id: null, kind: null }, completed_ids: ['s1', 's2'], trip: null,
        guard: { force_n: 4.2, threshold_n: 8, baseline: 'recorded', ratio: .525 }, guide_remaining_s: null, error: '' } };
    const track = { ...base.track, cursor: 's2', at: true, undo: 1, stack: [{ from: 's1', to: 's2' }] };
    const queues = live.liveQueues(tape, track, hardware);
    const props = { hardware, track, queues, owned: true, commandProblem: '' };
    const html = render(props);
    for (const label of ['⏮ Back', '↻ Retry', '▶ Next', '⏭ Run to end', '■ Halt'])
      assert.doesNotMatch(button(html, label), /disabled/, label);
    assert.match(button(html, '⏮ Back'), /title="Back: retrace the last movement"/);
    assert.match(button(html, '▶ Next'), /title="Next: go to “Lift”"/);
    assert.match(html, /Holding · motors on/);
    assert.match(html, /Recorded baseline/);
    assert.match(html, /role="meter"[^>]*aria-valuenow="0.525"/);
    assert.match(html, /width:52.5%/);
    assert.match(html, /<b>4.2 N<\/b><span>limit 8 N<\/span>/);
    assert.match(html, /aria-label="Go to step 3: Lift"/);
    assert.match(html, />AT</);
    assert.match(html, /aria-label="Nudge plus Z"/);
    assert.match(html, /<button aria-pressed="true">1 mm<\/button>/);
    assert.doesNotMatch(button(html, 'Gravity mode'), /disabled/);
    assert.match(html, /Pause &amp; hold position/); // inline Stop / Release stay available
    assert.doesNotMatch(html, /All motors disabled/);
    // Step settings stay editable while the session (and global lock) is active.
    assert.doesNotMatch(html.match(/<input aria-label="Live step 1 name"[^>]*>/)[0], /disabled/);
    const tree = LivePanel({ ...base, ...props });
    const click = label => elements(tree, n => n.type === 'button' && text(n).startsWith(label))[0].props.onClick();
    click('▶ Next'); click('⏭ Run to end'); click('■ Halt');
    elements(tree, n => n.props?.['aria-label'] === 'Go to step 2: Seat')[0].props.onClick();
    elements(tree, n => n.props?.['aria-label'] === 'Select step 3: Lift')[0].props.onClick(); // selecting never moves
    elements(tree, n => n.props?.['aria-label'] === 'Nudge minus Y')[0].props.onClick();
    elements(tree, n => n.props?.['aria-label'] === 'Delete step 1')[0].props.onClick();
    assert.deepEqual(calls, [['transport', 'next'], ['transport', 'run'], ['halt'], ['gotoStep', 's2'], ['selectStep', 's3'],
      ['nudge', 'y', -1], ['deleteStep', 's1']]);
    const moving = render({ ...props, hardware: { ...hardware, live: { ...hardware.live, mode: 'moving',
      queue: { index: 0, length: 2, item_id: 's3', kind: 'goto' }, guard: { baseline: 'model' } } }, commandProblem: 'Moving. Halt (Esc) to stop.' });
    for (const label of ['⏮ Back', '↻ Retry', '▶ Next', '⏭ Run to end'])
      assert.match(button(moving, label), /disabled=""/, label);
    assert.doesNotMatch(button(moving, '■ Halt'), /disabled/);
    assert.match(moving, />MOVING</);
    assert.match(moving, /Moving \(1\/2\)/);
    assert.match(moving, /aria-label="Go to step 1: Above holder"[^>]*disabled=""|disabled=""[^>]*aria-label="Go to step 1: Above holder"/);
    const foreign = render({ ...props, owned: false, commandProblem: 'This live session belongs to another browser tab.' });
    assert.match(button(foreign, '■ Halt'), /disabled=""/);
    assert.match(foreign, /belongs to another browser tab/);
    const gripper = render({ ...props, hardware: { ...hardware, tool: 'gripper' } });
    assert.match(button(gripper, 'Gravity mode'), /disabled=""/);
    const guiding = render({ ...props, hardware: { ...hardware, live: { ...hardware.live, mode: 'guide', guide_remaining_s: 12.2 } },
      commandProblem: 'Turn gravity mode off first.' });
    assert.match(button(guiding, 'End gravity mode'), /aria-pressed="true"/);
    assert.doesNotMatch(button(guiding, 'End gravity mode'), /disabled/);
    assert.match(guiding, /Gravity mode ends in 13 s/);
  } finally { await server.close(); }
});

test('trip banner reports force, limit, baseline and back-off with explicit next actions', async () => {
  const { server, render, live, base, tape } = await setup();
  try {
    const trip = { item_id: 's2', reason: 'TCP force', force_n: 19.4, force_vec_n: [0, 0, -19.4], joint_nm: [0, 1, 1, 0, 0, 0],
      threshold_n: 15, baseline: 'model', backoff_mm: 5, at_q: tape.steps[1].q, backoff_done: true, backoff_result: 'done' };
    const hardware = { phase: 'holding', tool: 'wingman', jog_stream: { undo_count: 2 },
      live: { mode: 'hold', queue: { index: 0, length: 0 }, completed_ids: ['s1'], trip, guard: { force_n: 1, threshold_n: 15, baseline: 'model', ratio: .07 } } };
    const track = { ...base.track, cursor: 's1', at: false, undo: 2, stack: [{ from: null, to: 's1' }, { from: 's1', to: null }] };
    const queues = live.liveQueues(tape, track, hardware);
    assert.deepEqual(queues.retry.map(i => i.id), ['s1', 's2']);
    const html = render({ hardware, track, queues, owned: true, commandProblem: '' });
    const banner = html.match(/<div class="live-trip" role="alert">.*?(?=<div class="live-transport")/)[0];
    assert.match(banner, /Force trip on “Seat”: 19.4 N \(limit 15.0 N, model baseline\) · TCP force\. Backed off 5 mm along the executed path; holding\./);
    assert.match(banner, /<dt>Back-off<\/dt><dd>5 mm done<\/dd>/);
    assert.match(banner, /<dt>Baseline<\/dt><dd>Model<\/dd>/);
    for (const label of ['↻ Retry', '⏮ Back', 'Acknowledge']) assert.doesNotMatch(button(banner, label), /disabled/, label);
    assert.match(html, />TRIP</);
    const backing = render({ hardware: { ...hardware, live: { ...hardware.live, trip: { ...trip, backoff_done: false } } },
      track, queues, owned: true, commandProblem: 'Backing off after a force trip…' });
    const backingBanner = backing.match(/<div class="live-trip" role="alert">.*?(?=<div class="live-transport")/)[0];
    for (const label of ['↻ Retry', '⏮ Back', 'Acknowledge']) assert.match(button(backingBanner, label), /disabled=""/, label);
    assert.match(backingBanner, /in progress/);
    // The distance the server actually retraced is shown when it reports one.
    const moved = render({ hardware: { ...hardware, live: { ...hardware.live, trip: { ...trip, backoff_moved_mm: 3.2 } } },
      track, queues, owned: true, commandProblem: '' });
    assert.match(moved, /Backed off 3\.2 mm along the executed path/);
    assert.match(moved, /<dt>Back-off<\/dt><dd>3\.2 mm done<\/dd>/);
  } finally { await server.close(); }
});

test('stop controls describe a powered live session without claiming motors are off', async () => {
  const { server } = await setup();
  try {
    const { default: Controls } = await server.ssrLoadModule('/web/src/RobotStopControls.jsx');
    const hardware = { phase: 'holding', jog: true, gravity: { active: true },
      live: { mode: 'moving', queue: { index: 1, length: 3 }, trip: null, guard: { baseline: 'recorded' } } };
    for (const floating of [false, true]) {
      const html = renderToStaticMarkup(React.createElement(Controls, { hardware, setHardware: () => {}, message: () => {}, floating }));
      assert.match(html, /Live session · Moving \(2\/3\) · force guard armed/);
      assert.doesNotMatch(html, /Sequence playback active|Sequence finished|All motors disabled/);
      if (floating) assert.match(html, /ENDS LIVE MOTION · KEEPS MOTORS ON/);
      assert.match(html, /Release motors/);
    }
    const stopped = renderToStaticMarkup(React.createElement(Controls, { hardware: { ...hardware, phase: 'support_hold',
      support_reason: 'Operator stop.' }, setHardware: () => {}, message: () => {} }));
    assert.match(stopped, /Live session stopped\. Fixed position hold requested\./);
    assert.doesNotMatch(stopped, /Live session ·/);
  } finally { await server.close(); }
});

const sessionHardware = (live = {}, extra = {}) => ({ phase: 'holding', tool: 'wingman', gravity: { active: true, ready: true },
  jog_stream: { undo_count: 0 }, plan_id: 'p1',
  live: { mode: 'hold', queue: { index: 0, length: 0, item_id: null, kind: null }, completed_ids: [], recorded_ids: [], trip: null,
    guard: { force_n: null, threshold_n: null, baseline: null, ratio: null }, guide_remaining_s: null, error: '', ...live }, ...extra });

test('step rows select in both modes; motion has its own labelled Go button only in a session', async () => {
  const { server, render, LivePanel, base, live, tape } = await setup();
  try {
    assert.doesNotMatch(render({}), /Go to step/);
    const hardware = sessionHardware();
    const props = { hardware, owned: true, commandProblem: '', queues: live.liveQueues(tape, base.track, hardware) };
    const html = render(props);
    assert.match(html, /<button class="pose-action live-step-move" aria-label="Go to step 2: Seat" title="Go to this pose now · no collision checking">▶ Go<\/button>/);
    assert.match(html, /class="live-step-select"[^>]*aria-label="Select step 2: Seat"[^>]*title="Select as the current step \(no motion\)"/);
    // The deleted-cursor state names no target and asks for a selection.
    const gone = { ...base.track, cursor: 'deleted', at: true };
    const missing = render({ ...props, track: gone, queues: live.liveQueues(tape, gone, hardware) });
    assert.match(button(missing, '▶ Next'), /disabled=""/);
    assert.match(button(missing, '⏭ Run to end'), /disabled=""/);
    assert.match(missing, /current step was deleted/);
  } finally { await server.close(); }
});

test('force meter keeps ARIA in range and states when the reading is over the limit', async () => {
  const { server, render } = await setup();
  try {
    const html = render({ owned: true, hardware: sessionHardware({ mode: 'moving', guard: { force_n: 19.5, threshold_n: 15, baseline: 'model',
      ratio: 1.3, note: 'no force map: joint floors only', baseline_note: 'model baseline: Recorded baseline gravity_sha differs from this move' } }) });
    assert.match(html, /role="meter"[^>]*aria-valuenow="1"/);
    assert.match(html, /aria-valuetext="130% of trip limit \(over limit\); force 19.5 N, limit 15 N"/);
    assert.match(html, /no force map: joint floors only/);
    assert.match(html, /model baseline: Recorded baseline gravity_sha differs/);
  } finally { await server.close(); }
});

test('live sessions are Wingman force-guarded: no rated-ceilings-only mode, server guard notes shown', async () => {
  const { server, render, base } = await setup();
  try {
    const startProblem = 'Live sessions need Wingman gravity support: the force guard uses the gravity model.';
    const idle = render({ doc: { ...base.doc, tool: 'gripper' }, hardware: { phase: 'ready', tool: 'gripper', gravity: { ready: false } },
      startProblem });
    assert.match(button(idle, '● Start live session'), /disabled=""/);
    assert.match(idle, /Live sessions need Wingman gravity support/);
    assert.match(idle, /a force guard stay on/);
    assert.doesNotMatch(idle, /rated joint-torque ceilings|rated ceilings only|n\/a/i);
    assert.match(idle, /aria-label="Live step 2 force limit newtons"[^>]*value="15"/);
    const html = render({ owned: true, hardware: sessionHardware({ mode: 'moving',
      queue: { index: 0, length: 1, item_id: 's1', kind: 'goto' }, guard: { force_n: 2, threshold_n: 15, baseline: 'model', ratio: .2,
        note: 'no force map: joint floors only', baseline_note: 'rated torque exceeded at rest: holding the commanded pose' } }) });
    assert.match(html, /force guard armed \(no force map: joint floors only\)/);
    assert.match(html, /Model baseline/);
    assert.match(html, /<p class="live-guard-note">no force map: joint floors only<\/p>/);
    assert.match(html, /<p class="live-guard-note">rated torque exceeded at rest: holding the commanded pose<\/p>/);
    assert.doesNotMatch(html, /NO force guard|Rated ceilings only|unsupported|live-unguarded/);
  } finally { await server.close(); }
});

test('back-off that was skipped, failed or interrupted is shown as holding at the contact', async () => {
  const { server, render, live, base, tape } = await setup();
  try {
    for (const result of ['skipped: tripped during back-off', 'failed: Back-off target is outside the joint limits',
      'interrupted: Controller input stopped arriving; movement has been paused.', undefined]) {
      const trip = { item_id: 's2', reason: 'TCP force', force_n: 19.4, threshold_n: 15, baseline: 'model', backoff_mm: 5,
        at_q: tape.steps[1].q, backoff_done: true, backoff_result: result };
      const hardware = sessionHardware({ trip });
      const html = render({ hardware, owned: true, queues: live.liveQueues(tape, base.track, hardware) });
      const banner = html.match(/<div class="live-trip no-backoff" role="alert">.*?(?=<div class="live-transport")/)?.[0];
      assert.ok(banner, String(result));
      assert.match(banner, /Force trip · holding at contact/);
      assert.match(banner, /Holding at the contact pose/);
      assert.doesNotMatch(banner, /Backed off|mm done/);
      assert.doesNotMatch(button(banner, 'Acknowledge'), /disabled/);
    }
  } finally { await server.close(); }
});

test('a support hold shows no moving marker, a frozen meter or an Acknowledge that cannot work', async () => {
  const { server, render, live, base, tape } = await setup();
  try {
    const trip = { item_id: 's2', reason: 'TCP force', force_n: 19.4, threshold_n: 15, baseline: 'model', backoff_mm: 5,
      at_q: tape.steps[1].q, backoff_done: true, backoff_result: 'done' };
    const hardware = sessionHardware({ mode: 'moving', queue: { index: 0, length: 2, item_id: 's2', kind: 'goto' }, trip,
      guard: { force_n: 12, threshold_n: 15, baseline: 'model', ratio: .8 } }, { phase: 'support_hold', support_reason: 'Operator stop.' });
    const html = render({ hardware, owned: true, commandProblem: live.liveCommandProblem(hardware, { owned: true }),
      queues: live.liveQueues(tape, base.track, hardware) });
    assert.doesNotMatch(html, />MOVING</);
    assert.match(html, /Live session stopped · fixed powered hold/);
    assert.doesNotMatch(html, /aria-valuenow/);
    assert.match(html, />Idle</);
    assert.match(button(html, 'Acknowledge'), /disabled=""/);
  } finally { await server.close(); }
});

test('stale or unrecorded baselines are labelled; a locked tape disables saving and copying', async () => {
  const { server, render, live, tape } = await setup();
  try {
    const b = { version: 1, bins: 64, source: 'recorded pass', key: { q0: [...tape.steps[0].q], q1: [...tape.steps[1].q], mode: 'line',
      speed: .3, tool_identity: 'wingman:abc', gravity_sha: 'OLD', direction: 'forward' },
      residual_nm: Array.from({ length: 64 }, () => Array(6).fill(0)), spread_nm: Array.from({ length: 64 }, () => Array(6).fill(0)) };
    const withBaseline = live.storeBaseline(tape, 's2', b);
    assert.ok(withBaseline.steps[1].baseline);
    const hardware = sessionHardware({ baseline_identity: { tool_identity: 'wingman:abc', gravity_sha: 'NEW', hardware_sha: null },
      recording_issues: { s3: 'Recorded pass refused: progress bins 40% filled' } });
    const html = render({ tape: withBaseline, hardware, owned: true });
    assert.match(html, /· REC \(stale\)/);
    assert.match(html, /from another gravity profile, tool or hardware setup/);
    assert.doesNotMatch(html, /A limit near 8 N is now practical/);
    assert.match(html, /NOT RECORDED/);
    assert.match(html, /Recorded pass refused: progress bins 40% filled/);
    const locked = render({ tapeLocked: true });
    assert.match(button(locked, 'Copy to Sequence'), /disabled=""/);
    assert.ok((locked.match(/<button disabled="">Save as pose<\/button>/g) ?? []).length === 3);
    assert.match(locked, /aria-label="Live back-off millimetres"[^>]*disabled=""|disabled=""[^>]*aria-label="Live back-off millimetres"/);
    assert.match(render({}), /aria-label="Live back-off millimetres"[^>]*value="5"/);
  } finally { await server.close(); }
});

test('project poses, Sequence moves and the controller are reachable from the Live tab', async () => {
  const { server, render, LivePanel, base, calls } = await setup();
  try {
    const { liveSources, newLiveMove } = await server.ssrLoadModule('/web/src/live.js');
    const { controllerLegend } = await server.ssrLoadModule('/web/src/panels/LivePanel.jsx');
    const { DEFAULT_MAPPING } = await server.ssrLoadModule('/web/src/controller.js');
    const doc = { ...base.doc, poses: [{ id: 'p1', name: 'Dock hover', q: [0, 1.2, 1.6, 0, 0, 0, 0], tool_context: null }],
      steps: [{ id: 'm1', kind: 'move', name: 'Seat', q: [0, 1.2, 1.6, 0, 0, 0, 0] },
        { id: 'm2', kind: 'delta_xyz', name: 'Lift', delta_xyz: [0, 0, .02] }] };
    const sources = liveSources(doc);
    const controller = { sample: { connected: true }, connected: true, connecting: false, note: { text: 'Jogging · release to hold.', bad: false },
      speed: .3, mapping: () => DEFAULT_MAPPING };
    const idle = render({ doc, sources, controller });
    assert.match(idle, /ADD FROM PROJECT <span>2 poses · 1 moves<\/span>/);
    assert.match(idle, /<optgroup label="Pose library"><option value="pose:p1">Dock hover<\/option><\/optgroup>/);
    assert.match(idle, /<optgroup label="Sequence · poses"><option value="step:m1">1 · Seat<\/option><\/optgroup>/);
    assert.match(idle, /<optgroup label="Sequence · moves"><option value="step:m2">2 · Lift<\/option><\/optgroup>/);
    assert.match(button(idle, '\\+ Add move'), /disabled=""/); // all distances zero
    assert.match(idle, /aria-label="New move Z millimetres"/);
    assert.match(button(idle, '\\+ Add'), /disabled=""/); // nothing chosen yet
    assert.doesNotMatch(button(idle, 'Add whole Sequence \\(2\\)'), /disabled/);
    assert.match(idle, /● USB connected/);
    assert.match(idle, /Start a live session to jog/);
    assert.match(idle, /<b>30%<\/b>/);
    assert.doesNotMatch(idle, /▶ Go<\/button>/); // no motion without a session
    const legend = controllerLegend(DEFAULT_MAPPING);
    assert.equal(legend, 'A/Capture record pose · B/Home halt · − rewind · + redo · L-stick press gravity mode · R-stick press next step');
    const hardware = { phase: 'holding', tool: 'wingman', gravity: { active: true },
      live: { mode: 'hold', queue: { index: 0, length: 0 }, completed_ids: [], trip: null, guard: {}, error: '' } };
    const session = render({ doc, sources, controller, hardware, owned: true, commandProblem: '' });
    assert.match(session, /Sticks and D-pad jog/);
    assert.match(session, /class="live-go"[^>]*disabled=""/); // nothing chosen
    const locked = render({ doc, sources, tapeLocked: true });
    assert.match(button(locked, 'Add whole Sequence \\(2\\)'), /disabled=""/);
    // A move step shows its distances, runs from where the arm is and has no pose to touch up or save.
    const tape = { ...base.tape, steps: [...base.tape.steps, newLiveMove([0, 0, .02], { id: 'mv', name: 'Up 20' })] };
    const withMove = render({ doc, sources, controller, hardware, owned: true, commandProblem: '', tape,
      track: { ...base.track, cursor: 'mv' } });
    assert.match(withMove, /MOVE Δ 0 \/ 0 \/ 20 mm · 30% · 15 N/);
    assert.match(withMove, /Settings · Move Δ 0 \/ 0 \/ 20 mm/);
    assert.match(withMove, /aria-label="Run step 4: Up 20" title="Run this move now from where the arm is · no collision checking"/);
    assert.match(button(withMove, 'Touch up'), /disabled=""[^>]*title="A move has no place to touch up/);
    assert.equal((withMove.match(/>Save as pose<\/button>/g) ?? []).length, 3);
    assert.match(withMove, /aria-label="Live step 4 move Z millimetres"[^>]*value="20"/);
    const tree = LivePanel({ ...base, doc, sources, controller });
    elements(tree, n => n.type === 'button' && text(n).startsWith('Gravity mode'))[0].props.onClick();
    assert.deepEqual(calls, [['gravity']]);
  } finally { await server.close(); }
});
