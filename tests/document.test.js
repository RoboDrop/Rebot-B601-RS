import test from 'node:test';
import assert from 'node:assert/strict';
import {defaultDocument,validateDocument,sample,HOME,MAX_SPEED,speedPercent,linearXYStep,linearXYExample} from '../web/src/document.js';

test('project round trip preserves poses and sequence actions',()=>{
 const d=defaultDocument();d.steps=[{name:'Move',kind:'move',q:HOME},{name:'Wait',kind:'wait',seconds:1},{name:'Grip',kind:'gripper',opening:.02}];
 const loaded=validateDocument(JSON.parse(JSON.stringify(d)));
 assert.deepEqual(loaded.steps.map(s=>s.kind),['move','wait','gripper']);assert.deepEqual(loaded.q,HOME);assert.equal(new Set(loaded.poses.map(p=>p.id)).size,3);
});
test('expanded speed and ramp settings round trip and old projects default ramps',()=>{
 const d=defaultDocument();d.speed=20;d.ramp=.25;
 assert.equal(validateDocument(d).speed,20);assert.equal(validateDocument(d).ramp,.25);
 delete d.ramp;assert.equal(validateDocument(d).ramp,1);
 for(const speed of [0,60.01,NaN]) assert.throws(()=>validateDocument({...d,speed}));
 for(const ramp of [0,1.01,NaN,null]) assert.throws(()=>validateDocument({...d,ramp}));
});
test('invalid bounds, nonfinite joints, models, and scene geometry are rejected',()=>{
 for(const mutate of [d=>d.q[0]=8,d=>d.q[2]=NaN,d=>d.model='PF400',d=>d.steps=[{kind:'wait',name:'bad',seconds:-1}],d=>d.obstacles=[{name:'bad',size:[0,1,1],center:[0,0,0]}]]){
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

test('linear XY steps survive export/reload mixed with existing sequence actions',()=>{
 const d=defaultDocument();
 d.steps=[{name:'Start',kind:'move',q:HOME},...linearXYExample(),{name:'Wait',kind:'wait',seconds:1}];
 const loaded=validateDocument(JSON.parse(JSON.stringify(d)));
 assert.deepEqual(loaded.steps.map(s=>s.kind),['move','linear_xy','linear_xy','wait']);
 assert.deepEqual(loaded.steps.slice(1,3).map(s=>s.delta_xy),[[.02,.01],[-.02,-.01]]);
 assert.equal(new Set(loaded.steps.map(s=>s.id)).size,4);
 assert.deepEqual(loaded.poses.map(p=>p.q),d.poses.map(p=>p.q));
});

test('linear XY import rejects invalid displacement data without discarding zero drafts',()=>{
 const d=defaultDocument();
 for(const delta_xy of [null,[.01],[.01,0,0],[NaN,0],[Infinity,0],[1.001,0],['.01',0],[true,0]]){
  d.steps=[{...linearXYStep(),delta_xy}];assert.throws(()=>validateDocument(d));
 }
 d.steps=[linearXYStep([0,0])]; // Editable draft; planner rejects zero-length motion.
 assert.deepEqual(validateDocument(d).steps[0].delta_xy,[0,0]);
 const a=linearXYExample(), b=linearXYExample();
 a[0].delta_xy[0]=.3;
 assert.equal(b[0].delta_xy[0],.02);
});


test('optional step speed survives history and export without changing inherited steps', async()=>{
 const {createHistory}=await import('../web/src/history.js');
 const d=defaultDocument();d.speed=57.25;
 d.steps=[{id:'a',kind:'move',name:'Move',q:HOME},linearXYStep(),{kind:'wait',name:'Wait',seconds:2},{kind:'gripper',name:'Grip',opening:.02}];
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
