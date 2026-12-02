import test from 'node:test';
import assert from 'node:assert/strict';
import { createServer } from 'vite';

function elements(tree, type) {
  if (!tree || typeof tree !== 'object') return [];
  if (Array.isArray(tree)) return tree.flatMap(node => elements(node, type));
  return [...(tree.type === type ? [tree] : []), ...elements(tree.props?.children, type)];
}
function text(tree) {
  if (tree == null || typeof tree === 'boolean') return '';
  if (typeof tree !== 'object') return String(tree);
  return (Array.isArray(tree) ? tree : [tree.props?.children]).map(text).join('');
}

test('visible Release motors requires a double click in every powered gravity phase', async () => {
  const server = await createServer({configFile:false, server:{middlewareMode:true, hmr:false}, appType:'custom'});
  const original = globalThis.fetch;
  const requests = [];
  globalThis.fetch = async (url, options) => {
    requests.push({url, body:JSON.parse(options.body)});
    return {ok:true, json:async () => ({phase:'ready'})};
  };
  try {
    const {default:Controls} = await server.ssrLoadModule('/web/src/RobotStopControls.jsx');
    for (const phase of ['preparing', 'teaching_transition', 'teaching', 'support_hold']) {
      for (const floating of [false, true]) {
        const state = {phase, teaching:true, gravity:{active:true}, support_reason:'Operator requested pause'};
        const tree = Controls({hardware:state, setHardware:()=>{}, message:assert.fail, floating});
        const buttons = elements(tree, 'button');
        const release = buttons.find(button => text(button).startsWith('Release motors'));
        assert.ok(release);
        assert.ok(!release.props.disabled);
        assert.equal(release.props.onClick, undefined);
        requests.length = 0;
        await release.props.onDoubleClick();
        assert.deepEqual(requests, [{url:'/api/release',body:{confirm:'RELEASE SUPPORTED ARM'}}]);
        const pause = buttons.find(button => text(button).startsWith('Pause & hold'));
        if (phase === 'support_hold') {
          assert.equal(pause.props.disabled, true);
          assert.match(text(tree), /Operator requested pause/);
        } else {
          await pause.props.onClick();
          assert.equal(requests.at(-1).url, '/api/stop');
        }
      }
    }
  } finally {
    globalThis.fetch = original;
    await server.close();
  }
});

test('held teaching offers resume and saving guidance; playback and unsettled holds cannot resume', async () => {
  const server = await createServer({configFile:false, server:{middlewareMode:true, hmr:false}, appType:'custom'});
  try {
    const {default:Controls} = await server.ssrLoadModule('/web/src/RobotStopControls.jsx');
    let resumed = 0;
    for (const floating of [false, true]) {
      const state = {phase:'support_hold', teaching:true, teaching_resume_ready:true, gravity:{active:true}};
      const props = {hardware:state, floating, resumeTeaching:() => { resumed++; }, setHardware:()=>{}, message:assert.fail};
      const tree = Controls(props);
      const resume = elements(tree, 'button').find(button => text(button) === 'Resume gravity mode');
      assert.ok(resume);
      assert.equal(resume.props.disabled, false);
      assert.match(text(tree), /Save robot pose in the Pose library/);
      resume.props.onClick();
      const waiting = Controls({...props, hardware:{...state, teaching_resume_ready:false}});
      assert.equal(elements(waiting, 'button').find(button => text(button) === 'Resume gravity mode').props.disabled, true);
      const playback = Controls({...props, hardware:{...state, teaching:false}});
      assert.equal(elements(playback, 'button').some(button => text(button) === 'Resume gravity mode'), false);
      assert.match(text(playback), /Sequence playback paused/);
      assert.doesNotMatch(text(playback), /Hand guidance|Teaching paused|Save robot pose/);
    }
    assert.equal(resumed, 2);
  } finally { await server.close(); }
});

test('Pose library keeps measured capture enabled during a stable teaching hold', async () => {
  const server = await createServer({configFile:false, server:{middlewareMode:true, hmr:false}, appType:'custom'});
  try {
    const {default:React} = await import('react');
    const {renderToStaticMarkup} = await import('react-dom/server');
    const {default:PosePanel} = await server.ssrLoadModule('/web/src/panels/PosePanel.jsx');
    const {defaultDocument, HOME, LOW, HIGH} = await server.ssrLoadModule('/web/src/document.js');
    const hardware = {phase:'support_hold', teaching:true, gravity:{active:true}, teaching_capture_ready:true,
      calibrated:true, tool:'wingman', motor_count:6, feedback_valid:true,
      feedback_ages_ms:Array(6).fill(10), motor_states:Array(6).fill(2),
      measured:[...HOME.slice(0,6),0], joint_limits:{lower:LOW,upper:HIGH}};
    const props = {doc:{...defaultDocument(),tool:'wingman'}, q:hardware.measured,
      hardware, locked:true, online:true, showPoseEditor:false};
    const html = renderToStaticMarkup(React.createElement(PosePanel, props));
    const save = html.match(/<button[^>]*>⌖ Save robot pose<\/button>/)[0];
    assert.doesNotMatch(save, /disabled/);
    assert.doesNotMatch(html.match(/<input[^>]*aria-label="Pose name"[^>]*>/)[0], /disabled/);
    assert.doesNotMatch(html, /Save editor pose/);
    assert.match(html, /aria-label="Assign tool for Default Home"/);
    assert.doesNotMatch(html, /aria-label="Delete Default Home"/);
    const editor = renderToStaticMarkup(React.createElement(PosePanel, {...props, showPoseEditor:true}));
    assert.match(editor.match(/<button[^>]*>＋ Save editor pose<\/button>/)[0], /disabled/);
    const unsettled = renderToStaticMarkup(React.createElement(PosePanel, {...props,
      hardware:{...hardware,teaching_capture_ready:false}}));
    assert.match(unsettled.match(/<button[^>]*>⌖ Save robot pose<\/button>/)[0], /disabled/);
  } finally { await server.close(); }
});

test('timing hold stays explicit and cannot offer a motion resume', async () => {
  const server = await createServer({configFile:false, server:{middlewareMode:true, hmr:false}, appType:'custom'});
  try {
    const {default:Controls} = await server.ssrLoadModule('/web/src/RobotStopControls.jsx');
    for (const teaching of [false, true]) {
      const hardware = {phase:'support_hold', teaching, jog:!teaching, timing_hold_latched:true,
        teaching_resume_ready:false, gravity:{active:true}, support_reason:'Control timing interrupted; motion cancelled.'};
      const tree = Controls({hardware, setHardware:()=>{}, message:assert.fail});
      assert.match(text(tree), /Control timing interrupted/);
      assert.match(text(tree), /Motion cannot resume in this session/);
      assert.match(text(tree), /Fixed position hold requested/);
      const degraded = Controls({hardware:{...hardware, support_health:{verified:false, issues:['J3 feedback missing']}}, setHardware:()=>{}, message:()=>{}});
      assert.match(text(degraded), /support is unverified/);
      assert.match(text(degraded), /J3 feedback missing/);
      assert.doesNotMatch(text(tree), /Resume gravity mode/);
      const release = elements(tree, 'button').find(button => text(button).startsWith('Release motors'));
      assert.equal(release.props.onClick, undefined);
      assert.equal(typeof release.props.onDoubleClick, 'function');
    }
  } finally { await server.close(); }
});


test('playback reports a missed accuracy target without offering teaching controls', async () => {
  const server = await createServer({configFile:false, server:{middlewareMode:true, hmr:false}, appType:'custom'});
  try {
    const {default:Controls} = await server.ssrLoadModule('/web/src/RobotStopControls.jsx');
    for (const phase of ['running', 'holding', 'ready']) {
      const hardware = {phase, teaching:false, gravity:{active:phase !== 'ready'},
        playback_accuracy:{tolerance_rad:.003, endpoints:[{name:'Box', final:phase !== 'running',
          error_rad:[0,.0073,0,0,0,0], max_error_rad:.0073, worst_joint:2, within_tolerance:false}]}};
      const tree = Controls({hardware, setHardware:()=>{}, message:assert.fail});
      assert.match(text(tree), /largest measured error 0.42° \(J2\)/);
      assert.match(text(tree), /Accuracy target ±0.17° not met/);
      assert.doesNotMatch(text(tree), /hand guidance|Hand guidance|Resume gravity mode/);
      if (phase === 'running') assert.match(text(tree), /Sequence playback active/);
      if (phase === 'holding') assert.match(text(tree), /Sequence finished/);
      if (phase === 'ready') {
        assert.match(text(tree), /Previous run/);
        assert.match(text(tree), /not a result for the current plan/);
      } else assert.doesNotMatch(text(tree), /Previous run/);
    }
  } finally { await server.close(); }
});

test('pose-selected tools require no separate Settings installation confirmation', async () => {
  const server = await createServer({configFile:false, server:{middlewareMode:true, hmr:false}, appType:'custom'});
  try {
    const {default:React} = await import('react');
    const {renderToStaticMarkup} = await import('react-dom/server');
    const {default:ToolPanel} = await server.ssrLoadModule('/web/src/panels/ToolPanel.jsx');
    const {initialToolScene} = await server.ssrLoadModule('/web/src/toolScene.js');
    const doc={tool:'wingman',tool_scene:initialToolScene([{name:'docked',q:[0,0,0,0,0,0,0]}])};
    const before=JSON.stringify(doc);
    const props={doc,hardware:{phase:'ready',tool_context:{tool:'wingman',tool_scene:null}},
      edit:assert.fail,message:assert.fail,installTool:assert.fail,locked:false};
    const bare=renderToStaticMarkup(React.createElement(ToolPanel,props));
    assert.doesNotMatch(bare,/Editor and installed assembly differ/);
    const attached=renderToStaticMarkup(React.createElement(ToolPanel,{...props,
      doc:{...doc,tool_scene:{...doc.tool_scene,attachment:'attached'}}}));
    assert.doesNotMatch(attached,/Editor and installed assembly differ|Confirm bare adapter installed|Confirm pipette installed/);
    assert.match(attached,/Current pose: Bare adapter/);
    assert.equal(JSON.stringify(doc),before);
  } finally { await server.close(); }
});
