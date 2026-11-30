import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';
class Element {
 constructor(tag='div'){this.tag=tag;this.children=[];this.value='';this.checked=false;}
 append(...es){this.children.push(...es);if(this.tag==='select'&&this.children.length===1)this.value=String(es[0].value);}
 replaceChildren(...es){this.children=es;}
 setAttribute(k,v){this[k]=v;}
 getScreenCTM(){return {inverse:()=>null};}
 setPointerCapture(){}
 remove(){}
}
test('comparison controls, partial overlay, image navigation and box zoom',()=>{
 const nodes=new Map(), all=[];
 const create=tag=>{const e=new Element(tag);all.push(e);return e;};
 const get=id=>{if(!nodes.has(id))nodes.set(id,create(['photo','shape','pattern','scale','joint','metric1','metric2'].includes(id)?'select':'div'));return nodes.get(id);};
 for(const [k,v]of Object.entries({shape:'ellipse',pattern:'projective',scale:'circle',joint:'full'}))get(k).value=v;
 get('align').checked=true;get('common').checked=true;
 const centers={J2:[10,10],J3:[40,10],J4:[60,40]};
 const variants=Object.fromEntries(['central_circle','central_ellipse','hole_ellipse_projective','head_ellipse_projective','hole_circle_affine','head_circle_affine'].map(k=>[k,centers]));
 const details=Object.fromEntries(Object.keys(centers).map(j=>[j,{roi:[0,0,100,100],bolts:[{bolt_index:0,partial_drive:{kind:'partial_drive',vertices_px:[[1,1],[2,2],[3,2],[4,3],[3,4],[1,4]],supported_sides:[0,2],near_best_center_span_px:2}}]}]));
 const data={label_schema:'j2-j4-rigid-v2',records:2,counts:{hole_mouth:0,bolt_head:0,drive_hex:0},photos:[0,1].map(i=>({name:'IMG_'+i,width:200,height:100,image:'test.jpg',variants,details,scales:{circle:20,ellipse:21}}))};
 const events={};const context=vm.createContext({document:{getElementById:get,createElement:create,createElementNS:(ns,tag)=>create(tag),querySelectorAll:q=>all.filter(e=>e.className===q.slice(1).split(':')[0]&&e.checked),addEventListener:(k,f)=>events[k]=f},DOMPoint:class{constructor(x,y){this.x=x;this.y=y;}matrixTransform(){return this;}},Blob,URL,setTimeout,console});
 const html=fs.readFileSync(new URL('./boundary_comparison.html',import.meta.url),'utf8');
 assert.match(html, /value="shared_projective" selected>Shared projective \(POR\)/);
 assert.match(html, /Off \(original\)/);
 const script=html.split('<script>')[1].split('</script>')[0].replace('/*DATA*/',JSON.stringify(data)).replace('/*MATH*/',fs.readFileSync(new URL('./comparison_math.js',import.meta.url),'utf8').replaceAll('export function','function'));
 vm.runInContext(script,context);const run=s=>vm.runInContext(s,context);
 assert.equal(run('current.shared.length'),2);
 get('shape').value='circle';get('pattern').value='affine';get('shape').onchange();assert.equal(run('current.methods[2].n'),2);
 const drive=all.find(e=>e.className==='method'&&e.value==='drive');drive.checked=true;drive.onchange();assert.equal(run('current.shared.length'),0);
 get('fallback').checked=true;get('fallback').onchange();assert.equal(run('current.shared.length'),2);
 const partial=all.find(e=>e.value==='partial_drive');partial.checked=true;partial.onchange();assert.match(get('flags').textContent,/excluded from measurements/);
 get('next').onclick();assert.equal(Number(get('photo').value),1);
 events.keydown({key:'ArrowLeft',target:{tagName:'DIV'},preventDefault(){}});assert.equal(Number(get('photo').value),0);
 get('box').onclick();get('scene').onpointerdown({clientX:10,clientY:20,pointerId:1});get('scene').onpointerup({clientX:50,clientY:60});assert.equal(get('scene').viewBox,'10 20 40 40');get('unzoom').onclick();assert.equal(get('scene').viewBox,'0 0 200 100');
});
