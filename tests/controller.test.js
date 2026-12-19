import test from 'node:test';
import assert from 'node:assert/strict';
import { ControllerInput, controllerDirection, DEFAULT_MAPPING, sanitizeMapping, loadMapping, MAPPING_KEY, deadzone, stickVelocity, jogDirection, jogFeedback } from '../web/src/controller.js';
const neutral = {connected:true, axes:{lx:0,ly:0,rx:0,ry:0},buttons:[]};

test('tool-axis jogging preserves analog diagonals, neutral, joints and gripper mappings', () => {
  const xyz = controllerDirection({ ...neutral, axes: { ly: .5 }, buttons: ['up', 'right'] }, DEFAULT_MAPPING, 'wingman');
  assert.deepEqual(jogDirection(xyz, 'tool'), { tool_x: 1, tool_y: -1, tool_z: xyz.z });
  assert.deepEqual(jogDirection(xyz, 'base'), { x: 1, y: -1, z: xyz.z });
  for (const command of [{}, { j1: -1 }, { j4: .5, j5: .2 }, { gripper: 1 }])
    assert.deepEqual(jogDirection(command, 'tool'), command);
});

test('stick response gives fine proportional movement while retaining full speed', () => {
  assert.equal(stickVelocity(.15,.15),0);
  assert.ok(Math.abs(stickVelocity(.25,.15)-(.1/.85)**2)<1e-12);
  assert.equal(stickVelocity(1,.15),1);
  assert.equal(stickVelocity(-1,.15),-1);
  const fine=controllerDirection({...neutral,axes:{ly:-.25}},DEFAULT_MAPPING,'wingman').z;
  assert.ok(fine>0 && fine<.02);
  assert.ok(controllerDirection({...neutral,axes:{ly:-.35}},DEFAULT_MAPPING,'wingman').z>fine);
});

test('jog feedback explains constraints without pausing and preserves interruption causes', () => {
  const blocked=jogFeedback({blocked_reason:'J2 would cross its lower joint limit'});
  assert.equal(blocked.pause,false);
  assert.match(blocked.text,/J2.*choose another direction/);
  const lost=jogFeedback({error:'Controller input stopped arriving'});
  assert.equal(lost.pause,true);
  assert.match(lost.text,/input stopped arriving.*Let go of both sticks.*Resume robot jogging/);
  assert.equal(jogFeedback({planning:true,stopped:true}).pause,false);
  assert.equal(jogFeedback({notice:'Checking the next movement'}).pause,false);
  assert.equal(jogFeedback({}),null);
});

test('restored teaching defaults preserve directions, diagonals and tool-aware finger controls', () => {
  assert.deepEqual(controllerDirection({...neutral,buttons:['up']},DEFAULT_MAPPING,'wingman'), {x:1});
  assert.deepEqual(controllerDirection({...neutral,buttons:['down']},DEFAULT_MAPPING,'wingman'), {x:-1});
  assert.deepEqual(controllerDirection({...neutral,buttons:['left']},DEFAULT_MAPPING,'wingman'), {y:1});
  assert.deepEqual(controllerDirection({...neutral,buttons:['right']},DEFAULT_MAPPING,'wingman'), {y:-1});
  assert.deepEqual(controllerDirection({...neutral,buttons:['up','right']},DEFAULT_MAPPING,'wingman'), {x:1,y:-1});
  assert.deepEqual(controllerDirection({...neutral,axes:{ly:-1}},DEFAULT_MAPPING,'wingman'), {z:1});
  assert.deepEqual(controllerDirection({...neutral,axes:{lx:1}},DEFAULT_MAPPING,'wingman'), {});
  assert.deepEqual(controllerDirection({...neutral,axes:{rx:1}},DEFAULT_MAPPING,'wingman'), {j5:-1});
  assert.deepEqual(controllerDirection({...neutral,axes:{ry:-1}},DEFAULT_MAPPING,'wingman'), {j4:1});
  assert.deepEqual(controllerDirection({...neutral,axes:{rx:-1,ry:1}},DEFAULT_MAPPING,'wingman'), {j4:-1,j5:1});
  assert.deepEqual(controllerDirection({...neutral,buttons:['L']},DEFAULT_MAPPING,'wingman'), {j6:-1});
  assert.deepEqual(controllerDirection({...neutral,buttons:['R']},DEFAULT_MAPPING,'wingman'), {j6:1});
  assert.deepEqual(controllerDirection({...neutral,buttons:['ZL']},DEFAULT_MAPPING,'wingman'), {j1:-1});
  assert.deepEqual(controllerDirection({...neutral,buttons:['ZR']},DEFAULT_MAPPING,'wingman'), {j1:1});
  const mapping = sanitizeMapping({buttons:{ZR:'gripper+'}});
  assert.deepEqual(controllerDirection({...neutral,buttons:['ZR']},mapping,'wingman'), {});
  assert.deepEqual(controllerDirection({...neutral,buttons:['ZR']},mapping,'gripper'), {gripper:1});
  assert.deepEqual(controllerDirection({...neutral,buttons:['L','R']},mapping,'gripper'), {});
});
test('reconnect, held buttons and reset never replay input before neutral', () => {
  const input = new ControllerInput();
  const read = s => input.read(s, DEFAULT_MAPPING, 'wingman', 100);
  assert.deepEqual(read({...neutral,axes:{ly:-1},buttons:['A']}),{direction:{},actions:[]});
  read(neutral);
  assert.deepEqual(read({...neutral,buttons:['A']}).actions,['save']);
  assert.deepEqual(read({...neutral,buttons:['A']}).actions,[]);
  assert.deepEqual(read({...neutral,axes:{ly:-1}}).direction,{z:1});
  read({connected:false});
  assert.deepEqual(read({...neutral,axes:{ly:-1}}).direction,{});
  read(neutral);
  input.reset();
  assert.deepEqual(read({...neutral,buttons:['A']}).actions,[]);
});
test('torque release needs two distinct presses within the double-press window', () => {
  const input = new ControllerInput(), mapping = sanitizeMapping({buttons:{home:'release'}});
  const read = (buttons,now) => input.read({...neutral,buttons},mapping,'wingman',now).actions;
  read([],0);
  assert.deepEqual(read(['home'],10),['release_hint']);
  assert.deepEqual(read(['home'],20),[]);
  read([],25);
  assert.deepEqual(read(['home'],100),['release']);
  read([],120);
  assert.deepEqual(read(['home'],130),['release_hint']);
  read([],200);
  assert.deepEqual(read(['home'],900),['release_hint']);
  input.reset(); read([],1000);
  assert.deepEqual(read(['home'],1100),['release_hint']);
  mapping.buttons.B = 'release'; input.reset(); read([],1200);
  assert.deepEqual(read(['home','B'],1300),['release_hint']);
});
test('invalid persisted mappings and nonfinite stick input cannot create commands', () => {
  assert.deepEqual(sanitizeMapping({axes:{lx:{command:'execute'}},buttons:{A:'zero-motors'},deadzone:0}),DEFAULT_MAPPING);
  assert.equal(deadzone(NaN,.15),0);
  assert.equal(deadzone(.1,.15),0);
  assert.equal(deadzone(20,.15),1);
  const mapping = sanitizeMapping({axes:{lx:{command:'z',invert:true}},deadzone:.2});
  assert.deepEqual(controllerDirection({...neutral,axes:{lx:1}},mapping,'wingman'),{z:-1});
});

test('minus and plus trigger one physical history action per distinct press', () => {
  const input = new ControllerInput();
  const read=buttons => input.read({...neutral,buttons},DEFAULT_MAPPING,'wingman',100);
  read([]);
  assert.deepEqual(read(['minus']).actions,['rewind']);
  assert.deepEqual(read(['minus']).actions,[]);
  read([]);
  assert.deepEqual(read(['plus']).actions,['redo']);
  assert.deepEqual(read(['plus']).direction,{});
});

test('new directional defaults replace old layout while keeping unrelated custom actions', () => {
  const original=globalThis.localStorage;
  try {
    const old={...structuredClone(DEFAULT_MAPPING),buttons:{...DEFAULT_MAPPING.buttons,up:'j2+',minus:'slower',A:'pause'},deadzone:.2};
    globalThis.localStorage={getItem:key => key===MAPPING_KEY ? null : JSON.stringify(old)};
    const mapping=loadMapping();
    assert.equal(mapping.buttons.up,'x+');
    assert.equal(mapping.buttons.minus,'rewind');
    assert.equal(mapping.buttons.A,'pause');
    assert.equal(mapping.deadzone,.2);
    globalThis.localStorage={getItem:() => JSON.stringify({...mapping,axes:{...mapping.axes,rx:{command:'j6',invert:true}}})};
    assert.deepEqual(loadMapping().axes.rx,{command:'j6',invert:true});
  } finally { if (original===undefined) delete globalThis.localStorage; else globalThis.localStorage=original; }
});
