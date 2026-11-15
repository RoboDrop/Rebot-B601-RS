import test from 'node:test';
import assert from 'node:assert/strict';
import {defaultDocument,validateDocument,sample,HOME} from '../web/src/document.js';

test('project round trip preserves poses and sequence actions',()=>{
 const d=defaultDocument();d.steps=[{name:'Move',kind:'move',q:HOME},{name:'Wait',kind:'wait',seconds:1},{name:'Grip',kind:'gripper',opening:.02}];
 const loaded=validateDocument(JSON.parse(JSON.stringify(d)));
 assert.deepEqual(loaded.steps.map(s=>s.kind),['move','wait','gripper']);assert.deepEqual(loaded.q,HOME);assert.equal(new Set(loaded.poses.map(p=>p.id)).size,3);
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
