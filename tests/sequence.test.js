import test from 'node:test';
import assert from 'node:assert/strict';
import { moveSequenceStep, sequenceEntries, executedStepCount, sequenceProblem } from '../web/src/sequence.js';
import { defaultDocument, validateDocument, HOME } from '../web/src/document.js';
import { createHistory } from '../web/src/history.js';

const pause = id => ({id, kind:'wait', name:id, seconds:1});
const block = (steps, count=2) => ({id:'loop', kind:'loop', name:'Repeat', count, steps});

test('drag insertion moves in either direction, supports end slots and retains snapshots', () => {
  const saved = {id:'a', kind:'move', name:'A', q:[...HOME], speed:12, tool_context:{tool:'gripper',tool_scene:null}};
  const steps = [saved,pause('b'),pause('c')];
  const moved = moveSequenceStep(steps, 'a', null, 3);
  assert.deepEqual(moved.map(s=>s.id), ['b','c','a']);
  assert.equal(moved[2],saved);
  assert.deepEqual(moveSequenceStep(moved,'a',null,0),steps);
  assert.equal(moveSequenceStep(steps,'a',null,1),steps);
  for (const slot of [-1,4,1.5]) assert.equal(moveSequenceStep(steps,'a',null,slot),steps);
  assert.equal(moveSequenceStep(steps,'missing',null,0),steps);
  assert.deepEqual(steps.map(s=>s.id),['a','b','c']);
});

test('steps move into, within and out of repeats; blocks move together and cannot nest', () => {
  const initial = [pause('a'),block([pause('b'),pause('c')]),pause('d')];
  const inside = moveSequenceStep(initial,'a','loop',1);
  assert.deepEqual(inside[0].steps.map(s=>s.id),['b','a','c']);
  assert.equal(executedStepCount(inside),7);
  assert.deepEqual(sequenceEntries(inside).map(e=>e.number),['1','1.1','1.2','1.3','2']);
  const reordered = moveSequenceStep(inside,'c','loop',0);
  assert.deepEqual(reordered[0].steps.map(s=>s.id),['c','b','a']);
  const outside = moveSequenceStep(reordered,'b',null,2);
  assert.deepEqual(outside.map(s=>s.id),['loop','d','b']);
  const movedBlock = moveSequenceStep(outside,'loop',null,3);
  assert.deepEqual(movedBlock.at(-1).steps.map(s=>s.id),['c','a']);
  assert.equal(moveSequenceStep(outside,'loop','loop',0),outside);
  const history=createHistory(); history.record(initial);
  assert.deepEqual(history.undo(inside),initial); assert.deepEqual(history.redo(initial),inside);
});

test('repeat projects round trip nested load and speed snapshots, including incomplete drafts', () => {
  const move={id:'move',kind:'move',name:'Loaded',q:[...HOME],speed:18,tool_context:{tool:'gripper',tool_scene:null}};
  const doc={...defaultDocument(),steps:[block([move,pause('pause')],3)]};
  const restored=validateDocument(JSON.parse(JSON.stringify(doc)));
  assert.equal(restored.steps[0].count,3);
  const child=restored.steps[0].steps[0];
  assert.deepEqual(child.q,move.q); assert.equal(child.speed,18); assert.deepEqual(child.tool_context,move.tool_context);
  assert.notEqual(child.id,move.id);
  assert.equal(sequenceProblem(restored.steps,'gripper'),'');
  const empty=validateDocument({...doc,steps:[block([])]});
  assert.match(sequenceProblem(empty.steps,'gripper'),/at least one/);
  const over=validateDocument({...doc,steps:[block(Array.from({length:4},(_,i)=>pause(String(i))),20)]});
  assert.match(sequenceProblem(over.steps,'gripper'),/60 executed/);
  for (const count of [0,1,21,2.5,'2',true,null]) assert.throws(()=>validateDocument({...doc,steps:[block([pause('p')],count)]}));
  assert.throws(()=>validateDocument({...doc,steps:[block([block([pause('p')])])]}));
  assert.throws(()=>validateDocument({...doc,steps:[block(Array.from({length:60},(_,i)=>pause(String(i))))]}));
  assert.match(sequenceProblem([block([{kind:'linear_xy'}])],'gripper'),/legacy Linear XY/);
  assert.match(sequenceProblem([block([{kind:'gripper'}])],'wingman'),/require J7/);
});
