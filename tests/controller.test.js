import test from 'node:test';
import assert from 'node:assert/strict';
import { ControllerInput, controllerDirection, DEFAULT_MAPPING, sanitizeMapping, deadzone, stickVelocity, jogFeedback } from '../web/src/controller.js';
const neutral = {connected:true, axes:{lx:0,ly:0,rx:0,ry:0},buttons:[]};

test('stick response gives fine proportional movement while retaining full speed', () => {
  assert.equal(stickVelocity(.15,.15),0);
  assert.ok(Math.abs(stickVelocity(.25,.15)-(.1/.85)**2)<1e-12);
  assert.equal(stickVelocity(1,.15),1);
  assert.equal(stickVelocity(-1,.15),-1);
  const fine=controllerDirection({...neutral,axes:{lx:.25}},DEFAULT_MAPPING,'wingman').x;
  assert.ok(fine>0 && fine<.02);
  assert.ok(controllerDirection({...neutral,axes:{lx:.35}},DEFAULT_MAPPING,'wingman').x>fine);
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

test('default directions, diagonals and tool-aware finger controls', () => {
  assert.deepEqual(controllerDirection({...neutral,axes:{lx:1,ly:-1}},DEFAULT_MAPPING,'wingman'), {x:1,y:1});
  assert.deepEqual(controllerDirection({...neutral,axes:{ry:-1}},DEFAULT_MAPPING,'wingman'), {z:1});
  assert.deepEqual(controllerDirection({...neutral,axes:{rx:1}},DEFAULT_MAPPING,'wingman'), {j6:1});
  assert.deepEqual(controllerDirection({...neutral,axes:{lx:.4,rx:1}},DEFAULT_MAPPING,'wingman'), {j6:1});
  const mapping = sanitizeMapping({buttons:{ZR:'gripper+'}});
  assert.deepEqual(controllerDirection({...neutral,buttons:['ZR']},mapping,'wingman'), {});
  assert.deepEqual(controllerDirection({...neutral,buttons:['ZR']},mapping,'gripper'), {gripper:1});
  assert.deepEqual(controllerDirection({...neutral,buttons:['L','R']},mapping,'gripper'), {});
});
test('reconnect, held buttons and reset never replay input before neutral', () => {
  const input = new ControllerInput();
  const read = s => input.read(s, DEFAULT_MAPPING, 'wingman', 100);
  assert.deepEqual(read({...neutral,axes:{lx:1},buttons:['A']}),{direction:{},actions:[]});
  read(neutral);
  assert.deepEqual(read({...neutral,buttons:['A']}).actions,['save']);
  assert.deepEqual(read({...neutral,buttons:['A']}).actions,[]);
  assert.deepEqual(read({...neutral,axes:{lx:1}}).direction,{x:1});
  read({connected:false});
  assert.deepEqual(read({...neutral,axes:{lx:1}}).direction,{});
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
