import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { execFileSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import * as THREE from 'three';
import { URDFRobot, URDFJoint } from 'urdf-loader/src/URDFClasses.js';
import { applyPose } from '../web/src/poseInteraction.js';
import { applyJointProfile } from '../web/src/jointProfile.js';
import { catalogue, initialToolScene, validateToolScene, toolContext, sameToolContext, installedTool, sameInstalledTool, toolContextLabel, poseToolChoice, poseToolContext, visualSceneKey } from '../web/src/toolScene.js';
import { validateDocument, defaultDocument, withProjectDock, projectHomeTool, HIGH } from '../web/src/document.js';
import { sequenceStartContext } from '../web/src/sequence.js';
import { createHistory } from '../web/src/history.js';

const dock = JSON.parse(readFileSync(new URL('../docs/hardware/wingman-dock-reference-2026-11-30.json', import.meta.url)));
test('installed tool comparison agrees with Python while preserving pose and scene snapshots', () => {
  const doc = {...defaultDocument(),tool:'wingman',tool_scene:initialToolScene([{name:'docked',q:dock.q}])};
  const bare = {tool:'wingman',tool_scene:null};
  const docked = poseToolContext(doc,null,'none');
  const saved = poseToolContext(doc,null,'adapter');
  const moved = structuredClone(saved);
  moved.tool_scene.dock.name = 'Moved holder'; moved.tool_scene.dock.q[0] += .1;
  assert.equal(sameInstalledTool(bare,docked),true);
  assert.equal(sameInstalledTool(null,bare),false);
  assert.equal(sameInstalledTool(bare,{tool:'gripper',tool_scene:null}),false);
  assert.equal(sameInstalledTool(saved,moved),true);
  assert.equal(sameToolContext(saved,moved),false,'Scene edits must still be saved');
  const different = ['mass_kg','com_m','inertia_kg_m2','source','tcp_m'].map(field => {
    const changed=structuredClone(moved), scene=changed.tool_scene, load=scene.loads.adapter;
    if(field==='mass_kg')load[field]+=.01;
    else if(field==='com_m')load[field][0]+=.001;
    else if(field==='inertia_kg_m2')load[field]=load[field].map(row=>row.map(v=>v*1.1));
    else if(field==='source')load[field]+=' revised';
    else scene[field][0]+=.001;
    return changed;
  });
  different.push(bare,poseToolContext(doc,null,'pipette'));
  for(const context of different)assert.equal(sameInstalledTool(saved,context),false);
  const contexts=[bare,docked,saved,moved,...different], before=JSON.stringify(contexts);
  const python=JSON.parse(execFileSync(fileURLToPath(new URL('../scripts/python.sh',import.meta.url)),['-c',`
import json,sys
from rebot_planner.tool_loads import installed_tool
print(json.dumps([installed_tool(c) for c in json.load(sys.stdin)]))
`],{input:before,encoding:'utf8'}));
  assert.deepEqual(contexts.map(installedTool),python);
  assert.equal(JSON.stringify(contexts),before,'Comparisons never rewrite saved snapshots');
});
test('pose tool selection assigns a carried load even while the editor assembly is docked', () => {
  const doc = {...defaultDocument(),tool:'wingman', tool_scene:initialToolScene([{name:'docked',q:dock.q}])};
  const before = structuredClone(doc);
  const adapter = poseToolContext(doc, null, 'adapter');
  const pipette = poseToolContext(doc, null, 'pipette');
  assert.equal(poseToolChoice(adapter),'adapter');
  assert.equal(adapter.tool_scene.attachment,'attached');
  assert.equal(adapter.tool_scene.loads.adapter.mass_kg,.156);
  assert.match(toolContextLabel(pipette),/Pipette.*470 g/);
  assert.ok(pipette.tool_scene.tcp_m[0]<-.1);
  assert.deepEqual(doc,before,'Selecting a saved tool must not install it or alter the editor');
  assert.equal(poseToolContext(doc,pipette,'unassigned'),null);
  const none=poseToolContext(doc,pipette,'none');
  assert.equal(poseToolChoice(none),'none');
  assert.deepEqual(none.tool_scene.loads,{});
  assert.deepEqual(none.tool_scene.dock,doc.tool_scene.dock);
});
test('pose reassignment preserves calibrated snapshots and keeps other assemblies independent', () => {
  const doc = {...defaultDocument(),tool:'wingman',tool_scene:initialToolScene([{name:'docked',q:dock.q}])};
  const saved = poseToolContext(doc,null,'pipette');
  saved.tool_scene.loads.pipette.mass_kg=.51;
  saved.tool_scene.loads.pipette.source='Measured assembly';
  saved.tool_scene.tcp_m=[-.16,.004,.07];
  const step={kind:'move',name:'Bench',q:[...dock.q],tool_context:structuredClone(saved)};
  const selected=poseToolContext(doc,saved,'pipette');
  assert.deepEqual(selected,saved,'Opening/reselecting must preserve measured mass and calibrated tip');
  const adapter=poseToolContext(doc,saved,'adapter');
  assert.equal(adapter.tool_scene.loads.adapter.mass_kg,.156);
  assert.notDeepEqual(adapter.tool_scene.tcp_m,saved.tool_scene.tcp_m);
  adapter.tool_scene.loads.adapter.mass_kg=.2;
  assert.equal(doc.tool_scene.loads.adapter.mass_kg,.156);
  assert.equal(step.tool_context.tool_scene.loads.pipette.mass_kg,.51);
  assert.deepEqual(step.tool_context.tool_scene.tcp_m,[-.16,.004,.07]);
  const imported=validateDocument({...doc,poses:[{name:'Bench',q:dock.q,tool_context:selected}],steps:[step]});
  assert.deepEqual(imported.poses[0].tool_context,saved);
  assert.equal(poseToolChoice(null),'unassigned');
  assert.throws(()=>poseToolContext({...doc,tool_scene:null,poses:[]},null,'pipette'),/holder/);
});
test('pose and sequence snapshots retain their tool and load through edits and export', () => {
  const selected = initialToolScene([{name:'docked',q:dock.q}]);
  selected.attachment = 'attached';
  const context = toolContext({tool:'wingman',tool_scene:selected});
  const pose = {name:'Bench',q:dock.q,tool_context:context};
  const move = {kind:'move',name:pose.name,q:[...pose.q],tool_context:structuredClone(pose.tool_context)};
  selected.loads.adapter.mass_kg = .25;
  assert.equal(pose.tool_context.tool_scene.loads.adapter.mass_kg,.156);
  assert.equal(move.tool_context.tool_scene.loads.adapter.mass_kg,.156);
  const imported = validateDocument(JSON.parse(JSON.stringify({...defaultDocument(), tool:'wingman',q:dock.q,
    tool_scene:selected,poses:[pose],steps:[move]})));
  assert.deepEqual(imported.poses[0].tool_context,context);
  assert.deepEqual(imported.steps[0].tool_context,context);
  assert.equal(sameToolContext(toolContext(imported),context),false);
  assert.match(toolContextLabel(context),/Bare adapter.*156/);
  const legacy = validateDocument({...defaultDocument(),poses:[{name:'Legacy',q:dock.q}]});
  assert.equal(legacy.poses[0].tool_context,null);
  assert.match(toolContextLabel(legacy.poses[0].tool_context),/unassigned/);
  assert.throws(() => validateDocument({...imported,poses:[{...pose,tool_context:{tool:'bogus',tool_scene:null}}]}),/saved pose tool/);
});
test('saved dock is frozen', () => {
  const poses = [{name:'docked',q:[...dock.q]}];
  const scene = initialToolScene(poses);
  poses[0].q[0] += .1;
  assert.deepEqual(scene.dock.q, dock.q);
  assert.equal(initialToolScene([]), null);
  assert.equal(initialToolScene([...poses,...poses]), null);
  assert.throws(() => validateToolScene(scene,'gripper'));
});
test('a new holder location updates every scene in one edit and leaves all targets and loads intact', () => {
  const scene = initialToolScene([{name:'Docked', q:dock.q}]);
  const doc = { ...defaultDocument(), tool:'wingman', tool_scene:scene };
  const empty = poseToolContext(doc,null,'none');
  const loaded = poseToolContext(doc,null,'adapter');
  loaded.tool_scene.loads.adapter.mass_kg = .201;
  loaded.tool_scene.tcp_m = [.012, .002, -.007];
  const q = [...dock.q]; q[0] += .023;
  const seat = {name:'New seat', q, tool_context:empty};
  const atDock = {...seat,kind:'move',speed:2};
  const pickup = {kind:'tool_change',name:'Pick up',tool_context:loaded};
  const drop = {kind:'tool_change',name:'Return',tool_context:empty};
  const move = {kind:'delta_xyz',name:'Depart',frame:'tool',delta_xyz:[0,.01,0]};
  const force = {...move,kind:'force_xyz',name:'Push',force_n:30,delta_xyz:[0,-.01,0]};
  const original = validateDocument({...doc, start_tool:empty, poses:[seat,{...seat,q:dock.q,tool_context:loaded}],
    steps:[{kind:'wait',name:'Wait',seconds:1},{kind:'loop',name:'Cycle',count:2,
      steps:[atDock,pickup,move,force,atDock,drop]}],
    home_tool_contexts:{wingman:empty,gripper:{tool:'gripper',tool_scene:null}}});
  const before = structuredClone(original);
  const history = createHistory();
  history.record(original);
  const updated = withProjectDock(original, original.poses[0]);
  const expected = {name:'New seat',q:[...q]};
  assert.deepEqual(updated, withProjectDock(original,original.steps[1].steps[0]));
  assert.deepEqual(original,before);
  const withoutDock = doc => JSON.stringify(doc,(k,v)=>k==='dock'?undefined:v);
  assert.equal(withoutDock(updated),withoutDock(before));
  assert.deepEqual(history.undo(updated),before);
  assert.deepEqual(history.redo(before),updated);
  for (const d of [updated, validateDocument(JSON.parse(JSON.stringify(updated)))]) {
    const loop = d.steps[1].steps;
    const sources = [d.tool_scene, d.home_tool_contexts.wingman.tool_scene, d.start_tool.tool_scene,
      ...[...d.poses,loop[1],loop[5]].map(p=>p.tool_context.tool_scene)];
    for (const scene of sources) assert.deepEqual(scene.dock, expected);
    assert.equal(new Set(sources.map(s=>s.dock.q)).size,sources.length);
    for (const row of loop.slice(2,5)) {
      assert.deepEqual(row.tool_context, loop[1].tool_context);
      assert.ok(sameInstalledTool(row.tool_context,loaded));
    }
    assert.equal(sequenceStartContext(d).tool_scene.attachment,'docked');
  }
  updated.poses[0].q[0] += .01;
  assert.deepEqual(updated.tool_scene.dock,expected);
});
test('placing a holder keeps bare wrists empty, unassigned poses unassigned and gripper poses independent', () => {
  const bare = {tool:'wingman',tool_scene:null};
  const gripper = {tool:'gripper',tool_scene:null};
  const pose = {name:'A new location', q:[...dock.q]};
  const doc = validateDocument({...defaultDocument(),tool:'wingman',tool_scene:null,
    poses:[pose,{...pose,tool_context:gripper},{...pose,tool_context:bare}],home_tool_contexts:{wingman:bare}});
  const updated = withProjectDock(doc,doc.poses[0]);
  assert.deepEqual(updated.tool_scene.dock,pose);
  const named = {...doc,poses:[{...pose,name:'Docked'}]};
  assert.throws(()=>poseToolContext(named,null,'adapter'),/Set the holder/);
  assert.deepEqual(poseToolContext(updated,null,'adapter').tool_scene.dock,pose);
  assert.equal(updated.poses[0].tool_context,null);
  assert.deepEqual(updated.poses[1].tool_context,gripper);
  for (const context of [updated.poses[2].tool_context, projectHomeTool(updated)]) {
    assert.ok(sameInstalledTool(context,bare));
    assert.equal(context.tool_scene.attachment,'docked');
    assert.deepEqual(context.tool_scene.dock,pose);
    assert.deepEqual(context.tool_scene.loads,{});
  }
  assert.throws(()=>withProjectDock({...doc,tool:'gripper'},pose),/Wingman/);
  for (const bad of [doc.poses[1],{...pose,kind:'delta_xyz'}, {...pose,name:' '},
    {...pose,q:[HIGH[0]+.001,...pose.q.slice(1)]}, {...pose,q:[...pose.q.slice(0,6),.01]}])
    assert.throws(()=>withProjectDock(doc,bad),/Wingman/);
  assert.equal(doc.tool_scene,null);
});
test('import and history retain tool state without asserting physical coupling', () => {
  const source = {...defaultDocument(),tool:'wingman',q:dock.q,poses:[{name:'docked',q:dock.q}]};
  const imported = validateDocument(source);
  assert.equal(imported.tool_scene.attachment,'docked');
  imported.tool_scene.attachment='attached';
  const roundtrip=validateDocument(JSON.parse(JSON.stringify(imported)));
  assert.deepEqual(roundtrip.tool_scene,imported.tool_scene);
  assert.equal(roundtrip.tool_scene.confirmed,undefined);
  const pipette={...imported.tool_scene,attachment:'docked',configuration:'pipette',tcp_m:[...catalogue.configurations.pipette.tcp_m]};
  assert.ok(pipette.tcp_m[0]<-.1, 'Default TCP reaches the added bare nozzle');
  // An existing calibrated/custom TCP is never silently replaced by new CAD.
  pipette.tcp_m=[-.15,.003,.06];
  assert.deepEqual(validateDocument({...source,tool_scene:pipette}).tool_scene.tcp_m,pipette.tcp_m);
});
test('Three joint transforms agree with backend coupling and payload frames', () => {
  const data = JSON.parse(execFileSync(fileURLToPath(new URL('../scripts/python.sh', import.meta.url)), ['-c', `
import json, xml.etree.ElementTree as ET
from rebot_planner.model import robot_root, coupling_transform
from tests.test_removable_tools import scene, DOCK
print(json.dumps({'xml':ET.tostring(robot_root('wingman',scene('pipette')),encoding='unicode'), 'frame':coupling_transform(DOCK).tolist(), 'tcp':scene('pipette')['tcp_m']}))
`], {encoding:'utf8',maxBuffer:4*1024*1024}));
  const robot = new URDFRobot(); robot.joints = {}; robot.links = {};
  for (const [,name] of data.xml.matchAll(/<link\s+name="([^"]+)"/g)) robot.links[name]=new THREE.Object3D();
  const numbers = s => s.split(/\s+/).map(Number), children = new Set();
  for (const [,name,type,body] of data.xml.matchAll(/<joint\s+name="([^"]+)"\s+type="([^"]+)"[^>]*>([\s\S]*?)<\/joint>/g)) {
    const joint = new URDFJoint(); joint.name=name; joint.jointType=type; joint.ignoreLimits=true;
    const parent=/<parent\s+link="([^"]+)"/.exec(body)[1], child=/<child\s+link="([^"]+)"/.exec(body)[1];
    const origin=/<origin\s+xyz="([^"]+)"\s+rpy="([^"]+)"/.exec(body);
    joint.position.fromArray(numbers(origin[1])); joint.quaternion.setFromEuler(new THREE.Euler(...numbers(origin[2]),'ZYX'));
    const axis=/<axis\s+xyz="([^"]+)"/.exec(body); if(axis) joint.axis.fromArray(numbers(axis[1]));
    robot.links[parent].add(joint); joint.add(robot.links[child]); children.add(child); robot.joints[name]=joint;
  }
  for(const [name,link] of Object.entries(robot.links)) if(!children.has(name))robot.add(link);
  applyJointProfile(robot); applyPose(robot,dock.q);
  const frame = new THREE.Matrix4().set(...data.frame.flat());
  const distance = (a,b) => Math.max(...a.elements.map((v,i)=>Math.abs(v-b.elements[i])));
  assert.ok(distance(robot.links.wingman_payload.matrixWorld,frame)<1e-12);
  assert.ok(distance(robot.links.tool_holder.matrixWorld,frame)<1e-12);
  const tip=new THREE.Vector3(...data.tcp).applyMatrix4(frame);
  assert.ok(tip.distanceTo(robot.links.tool_tcp.getWorldPosition(new THREE.Vector3()))<1e-12);
});


test('preview tool state switches at the retained transfer boundary and can scrub backward', async () => {
  const {planToolScene} = await import('../web/src/toolScene.js');
  const initial = {configuration:'adapter', attachment:'attached'};
  const empty = {configuration:'adapter', attachment:'docked'};
  const plan = {tool_scene:initial, tool_changes:[{start:2,end:3,tool_scene:empty},{start:5,end:6,tool_scene:initial}]};
  assert.equal(planToolScene(plan,0),initial);
  assert.equal(planToolScene(plan,1.999),initial);
  assert.equal(planToolScene(plan,2),empty);
  assert.equal(planToolScene(plan,5),initial);
  assert.equal(planToolScene(plan,3),empty);
  assert.equal(planToolScene({},0),null);
});

test('preview model key ignores loads but follows rendered geometry', () => {
  // Docked step contexts drop loads; starting a preview must not reload the arm.
  const docked = initialToolScene([{name:'docked',q:dock.q}]);
  const stripped = toolContext({tool:'wingman', tool_scene:docked}).tool_scene;
  assert.notDeepEqual(stripped.loads, docked.loads);
  assert.equal(visualSceneKey('wingman', stripped), visualSceneKey('wingman', docked));
  const heavier = structuredClone(docked);
  for (const load of Object.values(heavier.loads)) if (load) load.mass_kg += .1;
  assert.equal(visualSceneKey('wingman', heavier), visualSceneKey('wingman', docked));
  assert.notEqual(visualSceneKey('wingman', {...docked, attachment:'attached'}), visualSceneKey('wingman', docked));
  const moved = structuredClone(docked); moved.dock.q[0] += .01;
  assert.notEqual(visualSceneKey('wingman', moved), visualSceneKey('wingman', docked));
  assert.notEqual(visualSceneKey('wingman', {...docked, configuration:'pipette'}), visualSceneKey('wingman', docked));
  assert.equal(visualSceneKey('gripper', docked), visualSceneKey('gripper', null));
});
