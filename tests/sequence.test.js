import test from 'node:test';
import assert from 'node:assert/strict';
import { sequenceStartContext, moveSequenceStep, sequenceEntries, executedStepCount, sequenceProblem } from '../web/src/sequence.js';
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


test('first movement selects the starting tool independently of editor tool and position', () => {
  const scene = {configuration:'adapter', attachment:'attached', dock:{name:'Docked',q:[...HOME.slice(0,6),0]},
    loads:{adapter:{mass_kg:.156}},tcp_m:[0,0,.006]};
  const loaded = {tool:'wingman',tool_scene:scene};
  const doc = {tool:'wingman',q:[...HOME],tool_scene:{...scene,attachment:'docked',loads:{}},
    steps:[pause('initial'),block([{kind:'move',q:[...HOME],tool_context:loaded}])]};
  const original = structuredClone(doc);
  assert.deepEqual(sequenceStartContext(doc),loaded);
  assert.deepEqual(doc,original);
  // Editing the first step changes the starting assembly without changing q.
  doc.steps[1].steps[0].tool_context={tool:'wingman',tool_scene:null};
  doc.tool_scene=scene;
  const bare = sequenceStartContext(doc);
  assert.equal(bare.tool_scene.attachment,'docked');
  assert.deepEqual(bare.tool_scene.loads,{});
  assert.deepEqual(bare.tool_scene.dock,scene.dock);
  assert.deepEqual(doc.q,original.q);
});

test('wait-only and legacy sequences preserve the explicitly selected editor tool', () => {
  const doc={tool:'gripper',tool_scene:null,steps:[pause('wait')]};
  assert.deepEqual(sequenceStartContext(doc),{tool:'gripper',tool_scene:null});
  doc.steps=[{kind:'move',q:[...HOME]}];
  assert.deepEqual(sequenceStartContext(doc),{tool:'gripper',tool_scene:null});
});

test('Delta XYZ snapshots round trip inside repeats, select the starting tool, and undo edits', () => {
  const step={id:'delta',kind:'delta_xyz',name:'Lift',delta_xyz:[.01,-.02,.03],speed:12,tool_context:{tool:'gripper',tool_scene:null}};
  const doc={...defaultDocument(),steps:[pause('before'),block([step],3)]};
  const restored=validateDocument(JSON.parse(JSON.stringify(doc)));
  const child=restored.steps[1].steps[0];
  assert.deepEqual(child.delta_xyz,step.delta_xyz);
  assert.equal(child.speed,12);
  assert.deepEqual(child.tool_context,step.tool_context);
  assert.equal(sequenceProblem(restored.steps,'gripper'),'');
  assert.deepEqual(sequenceStartContext({...doc,tool:'wingman'}),step.tool_context);
  for(const delta of [[],[1,2],[0,0,0,0],[NaN,0,0],[Infinity,0,0],[true,0,0],['.01',0,0],[0,0,1.01]])
    assert.throws(()=>validateDocument({...doc,steps:[{...step,delta_xyz:delta}]}));
  const zero=validateDocument({...doc,steps:[{...step,delta_xyz:[0,0,0]}]});
  assert.match(sequenceProblem(zero.steps,'gripper'),/nonzero/);
  const history=createHistory();history.record(doc);
  const changed={...doc,steps:[{...step,delta_xyz:[0,0,.05]}]};
  assert.deepEqual(history.undo(changed),doc);
  assert.deepEqual(history.redo(doc),changed);
});
