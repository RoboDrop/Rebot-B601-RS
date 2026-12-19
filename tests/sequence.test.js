import test from 'node:test';
import assert from 'node:assert/strict';
import {
  sequenceStartContext, moveSequenceStep, removeSequenceStep, inheritTools,
  sequenceEntries, executedStepCount, sequenceProblem, motionStep, planSteps,
} from '../web/src/sequence.js';
import { defaultDocument, validateDocument, HOME } from '../web/src/document.js';
import { poseToolContext, toolContext, toolSceneAt } from '../web/src/toolScene.js';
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
  assert.match(sequenceProblem([block([{kind:'gripper'}])],'wingman'),/require J7/);
});

const dock = { name: 'Dock', q: [...HOME.slice(0, 6), 0] };
const away = [.2, ...dock.q.slice(1)];
const project = { ...defaultDocument(), tool: 'wingman', tool_scene: toolSceneAt(dock) };
const bare = toolContext(project), loaded = poseToolContext(project, bare, 'adapter');
const joint = (q, tool_context) => ({ kind: 'move', name: 'Pose', q, tool_context });
const delta = { kind: 'delta_xyz', name: 'Lift', delta_xyz: [0, 0, .02], frame: 'tool' };
const change = (id, tool_context) => ({ kind: 'tool_change', id, name: id, tool_context });
const snapshots = steps => sequenceEntries(steps).map(e => e.step).filter(motionStep).map(s => s.tool_context);

test('explicit transfers govern poses, moves and pushes after reordering and deletion', () => {
  const original = { ...project, start_tool: bare, steps: [
    joint(dock.q, loaded), change('pick', loaded),
    block([{ ...delta, tool_context: bare }, { ...delta, kind: 'force_xyz', torque_nm: 2 }]),
    joint(dock.q), change('drop', bare), joint(away, loaded),
  ] };
  const saved = inheritTools(original);
  assert.deepEqual(snapshots(saved.steps), [bare, loaded, loaded, loaded, bare]);
  assert.deepEqual(snapshots(validateDocument(saved).steps), snapshots(saved.steps));
  const moved = inheritTools({ ...saved, steps: moveSequenceStep(saved.steps, 'pick', null, 3) });
  assert.deepEqual(snapshots(moved.steps), [bare, bare, bare, loaded, bare]);
  const removed = inheritTools({ ...saved, steps: removeSequenceStep(saved.steps, 'drop') });
  assert.deepEqual(snapshots(removed.steps).at(-1), loaded);
  assert.deepEqual(saved.steps[0].q, dock.q);
  assert.deepEqual(original.steps[0].tool_context, loaded);
});

test('legacy sequences infer start from the first movement and migrate dock arrivals and departures once', () => {
  const doc = { ...project, steps: [pause('before'), block([
    joint(away, loaded), joint(dock.q, bare), pause('empty'), joint(away, loaded),
  ])] };
  delete doc.program_version;
  assert.deepEqual(sequenceStartContext(doc), loaded);
  assert.deepEqual(sequenceStartContext({ ...doc, steps: [pause('only')] }), bare);
  const migrated = validateDocument(doc), loop = migrated.steps[1];
  assert.deepEqual(migrated.start_tool, loaded);
  assert.deepEqual(loop.steps.map(s => s.kind), ['move', 'move', 'tool_change', 'wait', 'tool_change', 'move']);
  assert.deepEqual(loop.steps.filter(motionStep).map(s => s.q), [away, dock.q, away]);
  assert.deepEqual(loop.steps.map(s => s.tool_context), [loaded, loaded, bare, null, loaded, loaded]);
  const saved = validateDocument(JSON.parse(JSON.stringify(migrated)));
  assert.deepEqual(planSteps(saved.steps), planSteps(migrated.steps));
  assert.equal(doc.steps[1].steps.length, 4);
});

test('relative coordinates retain their axes and reject malformed vectors while allowing zero drafts', () => {
  const restore = step => validateDocument({ ...project, steps: [step] }).steps;
  assert.deepEqual(restore(delta)[0].frame, 'tool');
  for (const delta_xyz of [[], [1, 2], [0, 0, 0, 0], [NaN, 0, 0], [true, 0, 0], ['.01', 0, 0]])
    assert.throws(() => restore({ ...delta, delta_xyz }));
  assert.throws(() => restore({ ...delta, frame: 'unknown' }));
  const draft = restore({ ...delta, delta_xyz: [0, 0, 0] });
  assert.match(sequenceProblem(draft, project.tool), /nonzero/);
});

test('push steps retain one positive force or torque setting through import and planning', () => {
  const push = { ...delta, kind: 'force_xyz', delta_xyz: [0, .15, 0] };
  const restore = effort => validateDocument({ ...project, steps: [{ ...push, ...effort }] }).steps;
  for (const effort of [{ force_n: .25 }, { force_n: 135 }, { torque_nm: 4.1 }]) {
    const steps = restore(effort);
    assert.equal(sequenceProblem(steps, project.tool), '');
    assert.deepEqual(planSteps(steps), [{ ...push, ...effort, tool_context: bare }]);
  }
  for (const effort of [{}, { force_n: 0 }, { force_n: '35' }, { torque_nm: NaN },
    { torque_nm: -2 }, { force_n: 30, torque_nm: 2 }]) assert.throws(() => restore(effort));
  assert.match(sequenceProblem([{ ...push, force_n: 35, delta_xyz: [0, 0, 0] }], project.tool), /direction and distance/);
});
