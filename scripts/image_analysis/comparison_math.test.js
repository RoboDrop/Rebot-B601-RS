import test from 'node:test';
import assert from 'node:assert/strict';
import {evaluateComparison,angleAt,sd} from './comparison_math.js';
const points={J2:[100,100],J3:[300,100],J4:[350,200]};
const data={label_schema:'j2-j4-rigid-v2',photos:[0,1,2].map(i=>({name:'p'+i,scales:{circle:10,ellipse:20},variants:{central_circle:points,central_ellipse:points,hole_ellipse_projective:i===2?{J2:points.J2}:{...points}}}))};
const base={photos:['p0','p1','p2'],methods:['central_circle','hole'],shape:'ellipse',pattern:'projective',scale:'circle',align:true,common:true,fallback:false};
test('common samples remove unavailable observations from every method',()=>{const r=evaluateComparison(data,base);assert.deepEqual(r.shared,['p0','p1']);assert.deepEqual(r.methods.map(x=>x.n),[2,2]);assert.deepEqual(r.methods.map(x=>x.available),[3,2]);});
test('fallback is explicit and counts missing joint centers',()=>{const r=evaluateComparison(data,{...base,fallback:true});assert.deepEqual(r.methods.map(x=>x.n),[3,3]);assert.equal(r.methods[1].fallbacks,2);});
test('scaling changes centers but preserves angles and slopes',()=>{const a=evaluateComparison(data,base).methods[0].frames[0],b=evaluateComparison(data,{...base,scale:'ellipse'}).methods[0].frames[0];assert.equal(a.J3,b.J3);assert.deepEqual(a.slopes,b.slopes);assert.equal(a.centers.J4[0],2*b.centers.J4[0]);assert.deepEqual(a.centers.J2,[0,0]);});
test('sparse hex data never silently use original centers',()=>{const r=evaluateComparison(data,{...base,methods:['central_circle','drive']});assert.equal(r.methods[1].available,0);assert.equal(r.methods[0].n,0);assert.equal(r.methods[1].J3sd,null);});
test('individual-coverage mode and no-scale output remain explicit',()=>{const r=evaluateComparison(data,{...base,common:false,scale:'none'});assert.deepEqual(r.methods.map(x=>x.n),[3,2]);assert.equal(r.units,'pixels');});
test('angle and sample deviation conventions',()=>{assert.equal(angleAt([0,1],[0,0],[1,0]),90);assert.equal(sd([1]),null);assert.equal(sd([1,2,3]),1);});
test('plane correction applies before alignment and uses corrected boundary scale',()=>{
 const h=[[1,0,0],[0,2,0],[0,0,1]];
 const d=structuredClone(data);for(const p of d.photos)p.rectifications={shared_projective:{H:h,scales:{circle:20,ellipse:40}}};
 const a=evaluateComparison(d,{...base,methods:['central_circle'],correction:'shared_projective'}).methods[0].frames[0];
 assert.deepEqual(a.centers.J2,[0,0]);assert.deepEqual(a.centers.J3,[10,0]);assert.deepEqual(a.centers.J4,[12.5,10]);
 assert.equal(a.J3,angleAt([0,0],[10,0],[12.5,10]));assert.deepEqual(d.photos[0].variants.central_circle.J4,points.J4);
});
test('requested correction never silently falls back to uncorrected geometry',()=>{
 const r=evaluateComparison(data,{...base,correction:'shared_projective'});assert.equal(r.methods[0].n,0);
});
