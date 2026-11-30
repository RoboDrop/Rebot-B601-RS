import test from 'node:test';
import assert from 'node:assert/strict';
import {homography,transform,invertHomography,angle,distance,summarize} from './review_math.js';
const close=(a,b)=>assert.ok(Math.abs(a-b)<1e-7,`${a} != ${b}`);
test('perspective rectangle recovers dimensions and perpendicular edges',()=>{
 const corners=[[100,80],[450,120],[380,380],[150,320]],h=homography(corners,200,100);
 const target=[[0,0],[200,0],[200,100],[0,100]];
 corners.forEach((p,i)=>transform(p,h).forEach((v,j)=>close(v,target[i][j])));
 target.forEach((p,i)=>transform(p,invertHomography(h)).forEach((v,j)=>close(v,corners[i][j])));
 close(distance(corners[0],corners[1],h),200);
 close(angle([corners[0],corners[1]],[corners[1],corners[2]],h),90);
 assert.ok(Math.abs(angle([corners[0],corners[1]],[corners[1],corners[2]])-90)>1);
});
test('scalar scale, reversed axes and zero-length rejection',()=>{
 close(distance([0,0],[3,4],null,2),10);
 close(angle([[0,0],[1,1]],[[1,0],[0,0]]),45);
 assert.throws(()=>angle([[0,0],[0,0]],[[0,0],[1,1]]));
});
test('invalid plane is rejected',()=>{
 assert.throws(()=>homography([[0,0],[0,0],[1,1],[0,1]],100,100));
 assert.throws(()=>homography([[0,0],[1,1],[1,0],[0,1]],100,100));
 assert.throws(()=>homography([[0,0],[1,0],[1,1],[0,1]],-1,100));
});
test('repeat groups separate units, poses and methods',()=>{
 const base={pose:'folded',label:'J2',kind:'angle',unit:'deg',method:'image pixels'};
 const rows=summarize([{...base,value:10},{...base,value:12},{...base,method:'rectified plane',value:30},{...base,pose:'raised',value:40}]);
 assert.equal(rows.length,3);close(rows[0].mean,11);close(rows[0].sd,Math.sqrt(2));assert.equal(rows[0].count,2);
});
