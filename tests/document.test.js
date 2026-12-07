import test from 'node:test';
import assert from 'node:assert/strict';
import {defaultDocument,validateDocument,sample,HOME,MAX_SPEED,speedPercent} from '../web/src/document.js';
import { HOME_REFERENCE, homePose, displayJointAngle, storedJointAngle, isReferenceHome } from '../web/src/document.js';

test('measured home displays zero without rebasing stored poses or finger travel', () => {
 const home=homePose('wingman');
 assert.deepEqual(home,HOME_REFERENCE.q);
 assert.notEqual(home,HOME_REFERENCE.q);
 assert.ok(isReferenceHome(home,'wingman'));
 home.slice(0,6).forEach((value,index)=>{
  assert.equal(displayJointAngle(value,index,'wingman'),0);
  assert.equal(storedJointAngle(0,index,'wingman'),value);
  const saved=.3+index*.1;
  assert.ok(Math.abs(storedJointAngle(displayJointAngle(saved,index,'wingman'),index,'wingman')-saved)<1e-12);
 });
 assert.equal(displayJointAngle(.025,6,'wingman'),.025);
 assert.deepEqual(homePose('gripper'),HOME);
 assert.equal(displayJointAngle(.2,2,'gripper'),.2);
 const doc=defaultDocument();doc.tool='wingman';doc.q=home;
 doc.poses.push({name:'Home / zero',q:[...home]});
 const restored=validateDocument(JSON.parse(JSON.stringify(doc)));
 assert.deepEqual(restored.q,home);assert.deepEqual(restored.poses.at(-1).q,home);
});

test('project round trip preserves poses and sequence actions',()=>{
 const d=defaultDocument();d.steps=[{name:'Move',kind:'move',q:HOME},{name:'Wait',kind:'wait',seconds:1},{name:'Grip',kind:'gripper',opening:.02}];
 const loaded=validateDocument(JSON.parse(JSON.stringify(d)));
 assert.deepEqual(loaded.steps.map(s=>s.kind),['move','wait','gripper']);assert.deepEqual(loaded.q,HOME);assert.equal(new Set(loaded.poses.map(p=>p.id)).size,3);
});
test('blended pieces preview the same pass-through curve as the controller',()=>{
 // Expected values from rebot_planner.motion.blended_septic.
 const plan={interpolation:'septic',duration:3,pieces:[{start:0,end:3,q0:[0,.5],q1:[1,.2],v0:[.2,-.05],v1:[.1,0]}]};
 const near=(a,b)=>a.forEach((v,i)=>assert.ok(Math.abs(v-b[i])<1e-12,`${v} vs ${b[i]}`));
 near(sample(plan,.9),[0.24521310000000002,0.42869524999999997]);
 near(sample(plan,2.25),[0.88406982421875,0.216937255859375]);
 near(sample(plan,0),[0,.5]);near(sample(plan,3),[1,.2]);
});
test('soft wrist setting round trips, defaults off and must be boolean',()=>{
 const d=defaultDocument();
 assert.equal(d.soft_wrist,false);
 assert.equal(validateDocument({...d,soft_wrist:true}).soft_wrist,true);
 const old={...d};delete old.soft_wrist;assert.equal(validateDocument(old).soft_wrist,false);
 for(const soft_wrist of [1,'soft',null]) assert.throws(()=>validateDocument({...d,soft_wrist}));
});
test('Stiff is an optional boolean on Go-to-pose, Move and Force steps only',()=>{
 const d=defaultDocument();
 const move={id:'m',kind:'delta_xyz',name:'Slide',delta_xyz:[0,.02,0]};
 assert.equal(validateDocument({...d,steps:[{...move,stiff:true}]}).steps[0].stiff,true);
 assert.equal(validateDocument({...d,steps:[move]}).steps[0].stiff,undefined);
 for(const bad of [{...move,stiff:1},{id:'w',kind:'wait',name:'Wait',seconds:1,stiff:true}])
  assert.throws(()=>validateDocument({...d,steps:[bad]}));
});
test('blend setting round trips, defaults off for old projects and must be boolean',()=>{
 const d=defaultDocument();
 assert.equal(d.blend,false);
 assert.equal(validateDocument({...d,blend:true}).blend,true);
 const old={...d};delete old.blend;assert.equal(validateDocument(old).blend,false);
 for(const blend of [1,'yes',null]) assert.throws(()=>validateDocument({...d,blend}));
});
test('expanded speed and ramp settings round trip and old projects default ramps',()=>{
 const d=defaultDocument();d.speed=20;d.ramp=.25;
 assert.equal(validateDocument(d).speed,20);assert.equal(validateDocument(d).ramp,.25);
 delete d.ramp;assert.equal(validateDocument(d).ramp,1);
 for(const speed of [0,60.01,NaN]) assert.throws(()=>validateDocument({...d,speed}));
 for(const ramp of [0,1.01,NaN,null]) assert.throws(()=>validateDocument({...d,ramp}));
});
test('invalid bounds, nonfinite joints, models, and scene geometry are rejected',()=>{
 for(const mutate of [d=>d.q[0]=100,d=>d.q[2]=NaN,d=>d.model='PF400',d=>d.steps=[{kind:'wait',name:'bad',seconds:-1}],d=>d.obstacles=[{name:'bad',size:[0,1,1],center:[0,0,0]}]]){
  const d=defaultDocument();mutate(d);assert.throws(()=>validateDocument(d));
 }
});
test('playback clamps endpoints and interpolates the trajectory',()=>{
 const plan={frames:[{t:0,q:[0,0]},{t:2,q:[2,4]}]};
 assert.deepEqual(sample(plan,-1),[0,0]);assert.deepEqual(sample(plan,1),[1,2]);assert.deepEqual(sample(plan,5),[2,4]);
});

test('quintic playback follows exact motion pieces, dwell, and final hold',()=>{
 const plan={interpolation:'quintic',pieces:[
  {start:0,end:2,q0:[0,.02],q1:[.4,.02]},
  {start:2,end:3,q0:[.4,.02],q1:[.4,.02]},
  {start:3,end:5,q0:[.4,.02],q1:[.4,.04]},
 ]};
 const near=(actual,expected)=>actual.forEach((v,i)=>assert.ok(Math.abs(v-expected[i])<1e-12));
 near(sample(plan,-1),[0,.02]);
 near(sample(plan,.5),[.4*.103515625,.02]);
 near(sample(plan,1),[.2,.02]);
 near(sample(plan,2),[.4,.02]);
 near(sample(plan,2.5),[.4,.02]);
 near(sample(plan,3),[.4,.02]);
 near(sample(plan,4),[.4,.03]);
 near(sample(plan,10),[.4,.04]);
});

test('connected planning selects live start even while editing a distant target', async()=>{
 const {planStartSource, matchesPlanStart}=await import('../web/src/document.js');
 const hardware={phase:'ready',calibrated:true,actual:[0,0,0,0,0,0,0]};
 assert.equal(planStartSource(hardware),'live');
 assert.equal(planStartSource({...hardware,phase:'fault'}),'live');
 assert.equal(planStartSource({...hardware,phase:'disconnected'}),'editor');
 assert.equal(planStartSource({...hardware,calibrated:false}),'editor');
 const plan={start:[...hardware.actual]};
 assert.equal(matchesPlanStart(plan,hardware.actual),true);
 assert.equal(matchesPlanStart(plan,[-.537,0,0,0,0,0,0]),false);
 assert.equal(matchesPlanStart(plan,[0,0,0,0,0,0,.002]),false);
 assert.equal(matchesPlanStart(plan,[.0005,0,0,0,0,0,0]),true);
 assert.equal(matchesPlanStart(plan,null),false);
});

 test('recorded ranges load while legacy libraries survive narrower J1 bounds', async()=>{
 const {LOW,HIGH}=await import('../web/src/document.js');
 const d=defaultDocument();d.q=[...HIGH];
 assert.deepEqual(validateDocument(d).q,HIGH);
 d.q=[...LOW];assert.deepEqual(validateDocument(d).q,LOW);
 d.poses.push({name:'Legacy J1',q:[2.75,1.2,1.6,0,0,0,.025]});
 assert.equal(validateDocument(d).poses.at(-1).q[0],2.75);
 });

test('new maximum is 100 percent and old speed settings keep their physical value',()=>{
 assert.equal(MAX_SPEED,60);assert.equal(speedPercent(60),100);assert.equal(speedPercent(20),100/3);
 const d=defaultDocument();d.speed=10;assert.equal(validateDocument(d).speed,10);
});



test('recorded limits update shared controls without dropping older saved poses', async()=>{
 const {LOW,HIGH,setJointLimits}=await import('../web/src/document.js');
 const before={lower:[...LOW],upper:[...HIGH]};
 const d=defaultDocument();d.poses.push({name:'Old endpoint',q:[...HIGH]});
 try {
  const limits={lower:[...LOW],upper:[...HIGH]};limits.upper[0]=1;
  setJointLimits(limits);
  assert.equal(HIGH[0],1);
  assert.equal(validateDocument(d).poses.at(-1).q[0],before.upper[0]);
  assert.throws(()=>setJointLimits({lower:[0],upper:[1]}));
  assert.throws(()=>setJointLimits({lower:[...LOW],upper:LOW}));
 } finally {setJointLimits(before);}
});


test('optional step speed survives history and export without changing inherited steps', async()=>{
 const {createHistory}=await import('../web/src/history.js');
 const d=defaultDocument();d.speed=57.25;
 d.steps=[{id:'a',kind:'move',name:'Move',q:HOME},{kind:'delta_xyz',name:'Delta',delta_xyz:[.02,0,0]},{kind:'wait',name:'Wait',seconds:2},{kind:'gripper',name:'Grip',opening:.02}];
 const changed={...d,steps:d.steps.map((s,i)=>i===1?{...s,speed:28.625}:s)};
 const history=createHistory();history.record(d);
 assert.deepEqual(history.undo(changed),d);assert.deepEqual(history.redo(d),changed);
 const loaded=validateDocument(JSON.parse(JSON.stringify(changed)));
 assert.equal(loaded.steps[1].speed,28.625);
 assert.equal(loaded.steps[0].speed,undefined);
 assert.equal(loaded.steps[2].seconds,2);
 assert.equal(loaded.steps[3].opening,.02);
 for(const speed of [null,true,'20',0,60.01,NaN])
  assert.throws(()=>validateDocument({...d,steps:[{...d.steps[0],speed}]}));
 for(const i of [2,3]) assert.throws(()=>validateDocument({...d,steps:[{...d.steps[i],speed:20}]}));
});

test("tool selection round trips and legacy projects retain the gripper", () => {
  const original = defaultDocument();
  const wingman = validateDocument({ ...original, tool: "wingman" });
  assert.equal(wingman.tool, "wingman");
  assert.deepEqual(wingman.q, original.q); // Preserve future gripper poses.
  const legacy = { ...original };
  delete legacy.tool;
  assert.equal(validateDocument(legacy).tool, "gripper");
  assert.throws(() => validateDocument({ ...original, tool: "unknown" }));
});

test('default Home survives empty libraries, legacy import, tool changes and undo without changing the measured reference', async () => {
 const {projectHome,withProjectHome,defaultHomes} = await import('../web/src/document.js');
 const {createHistory} = await import('../web/src/history.js');
 const legacy = {...defaultDocument(), tool:'wingman', poses:[]}; delete legacy.homes;
 const d = validateDocument(legacy);
 assert.deepEqual(projectHome(d), HOME_REFERENCE.q);
 const target = [...HOME_REFERENCE.q]; target[0] += .1;
 const changed = withProjectHome(d, target);
 const restored = validateDocument(JSON.parse(JSON.stringify(changed)));
 assert.deepEqual(projectHome(restored),target);
 assert.deepEqual(projectHome({...restored,tool:'gripper'}), HOME);
 assert.deepEqual(defaultHomes().wingman, HOME_REFERENCE.q);
 const history=createHistory(); history.record(d);
 assert.deepEqual(projectHome(history.undo(changed)), HOME_REFERENCE.q);
 assert.deepEqual(projectHome(history.redo(d)), target);
 for (const homes of [null, [], {wingman:[0]}, {wingman:target.map(()=>NaN)}, {unknown:HOME}])
   assert.throws(()=>validateDocument({...d,homes}));
});

test('Default Home saves its own tool, preserves it on angle edits, and round trips independently', async () => {
 const {projectHome,projectHomeTool,withProjectHome,withProjectHomeTool}=await import('../web/src/document.js');
 const {poseToolContext,initialToolScene}=await import('../web/src/toolScene.js');
 const {createHistory}=await import('../web/src/history.js');
 const doc={...defaultDocument(),tool:'wingman',poses:[{name:'docked',q:[...HOME_REFERENCE.q]}]};
 doc.tool_scene=initialToolScene(doc.poses);
 const pipette=poseToolContext(doc,null,'pipette');
 pipette.tool_scene.loads.pipette.mass_kg=.51;
 pipette.tool_scene.tcp_m=[-.16,.004,.07];
 const selected=withProjectHomeTool(doc,pipette);
 pipette.tool_scene.loads.pipette.mass_kg=.9;
 assert.equal(projectHomeTool(selected).tool_scene.loads.pipette.mass_kg,.51);
 assert.deepEqual(selected.tool_scene,doc.tool_scene,'Assigning Home does not change the editor or installation');
 assert.deepEqual(projectHome(selected),projectHome(doc));
 const changed=withProjectHome(selected,[...HOME_REFERENCE.q.slice(0,5),.1,0]);
 assert.deepEqual(projectHomeTool(changed),projectHomeTool(selected),'Joint edits keep the saved tool');
 const restored=validateDocument(JSON.parse(JSON.stringify(changed)));
 assert.deepEqual(projectHomeTool(restored),projectHomeTool(selected));
 assert.deepEqual(projectHome(restored),projectHome(changed));
 assert.equal(projectHomeTool({...restored,tool:'gripper'}),null);
 const snapshot=projectHomeTool(restored); snapshot.tool_scene.loads.pipette.mass_kg=1;
 assert.equal(projectHomeTool(restored).tool_scene.loads.pipette.mass_kg,.51);
 const none=poseToolContext(doc,projectHomeTool(selected),'none');
 const copied=withProjectHome(selected,HOME_REFERENCE.q,none);
 assert.equal(projectHomeTool(copied).tool_scene.attachment,'docked');
 assert.deepEqual(projectHomeTool(copied).tool_scene.loads,{});
 const history=createHistory(); history.record(selected);
 assert.deepEqual(projectHomeTool(history.undo(copied)),projectHomeTool(selected));
 assert.deepEqual(projectHomeTool(history.redo(selected)),none);
 const legacy=validateDocument({...doc,tool_scene:{...doc.tool_scene,attachment:'attached'}});
 assert.equal(projectHomeTool(legacy),null,'Old Home must not silently adopt the active adapter');
 assert.equal(projectHomeTool(withProjectHomeTool(selected,null)),null);
 for(const home_tool_contexts of [null,[],{unknown:null},{wingman:{tool:'gripper',tool_scene:null}},{wingman:{tool:'invalid',tool_scene:null}}])
   assert.throws(()=>validateDocument({...doc,home_tool_contexts}));
 assert.throws(()=>withProjectHomeTool(doc,{tool:'gripper',tool_scene:null}),/must match/);
});
