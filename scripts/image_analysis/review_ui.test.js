import test from 'node:test';
import assert from 'node:assert/strict';
import vm from 'node:vm';
import fs from 'node:fs';
class Element {
 constructor(tag='div'){this.tag=tag;this.children=[];this.style={};this.value='';this.checked=false;this.textContent='';this.dataset={};this.handlers={};this.classList={toggle(){}};}
 append(e){this.children.push(e);if(this.tag==='select'&&this.children.length===1)this.value=String(e.value);}
 replaceChildren(){this.children=[];if(this.tag==='select')this.value='';}
 setAttribute(k,v){if(k==='hidden')this.hiddenAttribute=String(v);else this[k]=v;}
 hasAttribute(k){return k==='hidden'?this.hiddenAttribute!==undefined:Object.hasOwn(this,k);}
 removeAttribute(k){if(k==='hidden')delete this.hiddenAttribute;else delete this[k];}
 toggleAttribute(k,force){const show=force??!this.hasAttribute(k);if(show)this.setAttribute(k,'');else this.removeAttribute(k);return show;}
 addEventListener(k,v){this.handlers[k]=v;}
 get options(){return this.children;}
 insertRow(){const row=new Element('tr');this.append(row);return row;}
 insertCell(){const cell=new Element('td');this.append(cell);return cell;}
 getScreenCTM(){return {inverse:()=>null};}
 setPointerCapture(){}
 releasePointerCapture(){}
 remove(){}
 click(){}
}
function setup(workspace=false){const nodes=new Map(),get=id=>{if(!nodes.has(id))nodes.set(id,new Element(['photo','centerA','centerB','lineA','lineB','role'].includes(id)?'select':'div'));return nodes.get(id);};
 get('wholeWarp').setAttribute('hidden','');
 get('lines').checked=true;get('width').value='100';get('height').value='50';
 const modes=['select','joint','line','scale','plane','boxzoom'].map(mode=>{const e=new Element('button');e.dataset.mode=mode;return e;});
 const initial=[0,1].map(i=>({label_schema:'j2-j4-rigid-v2',id:String(i),image:`photo-${i}.jpg`,width:1000,height:800,calibration:null,metadata:{Model:'test'},correction:'none',name:`photo${i}`,pose:'',features:{C0:{kind:'circle',center_px:[100,100],radius_px:10,status:'candidate',label:'',role:'unassigned'}},measurements:[],scale:null,plane:null}));
 const ctx=vm.createContext({initial,document:{addEventListener:(name,fn)=>{get('document').handlers[name]=fn;},getElementById:get,createElement:tag=>new Element(tag),createElementNS:(ns,tag)=>new Element(tag),querySelectorAll:()=>modes},structuredClone,localStorage:{getItem:()=>null,setItem(){}},DOMPoint:class{constructor(x,y){this.x=x;this.y=y;}matrixTransform(){return this;}},console,Date,Blob,URL,setTimeout});
 vm.runInContext(fs.readFileSync(new URL('./joint_schema.js',import.meta.url),'utf8')+'\n'+fs.readFileSync(new URL('./review_math.js',import.meta.url),'utf8').replaceAll('export function','function')+'\n'+fs.readFileSync(new URL('./review.js',import.meta.url),'utf8')+(workspace?'\n'+fs.readFileSync(new URL('./review_workspace.js',import.meta.url),'utf8'):''),ctx);
 let now=100;ctx.Date={now:()=>++now};
 return {ctx,get,modes,run:s=>vm.runInContext(s,ctx),click:(x,y)=>get('scene').onclick({clientX:x,clientY:y})};}
test('manual geometry, angle, scale, plane, undo and repeat workflow',()=>{
 const s=setup(),{get,run,click}=s;
 const mode=name=>s.modes.find(b=>b.dataset.mode===name).onclick();
 mode('joint');click(200,200);mode('joint');click(400,200);
 mode('line');click(200,200);click(400,200);mode('line');click(200,200);click(200,400);
 const ids=run('Object.keys(photo().features).filter(id=>id!=="C0")');
 get('centerA').value=ids[0];get('centerB').value=ids[1];get('lineA').value=ids[2];get('lineB').value=ids[3];get('measureLabel').value='elbow';get('angle').onclick();
 assert.equal(run('photo().measurements.length'),1);assert.equal(run('calc(photo().measurements[0]).value'),90);
 get('assumption').value='coplanar test';mode('scale');click(0,0);click(100,0);get('measureLabel').value='link';get('distance').onclick();assert.equal(run('calc(photo().measurements[1]).value'),200);
 mode('plane');click(0,0);click(200,0);click(200,100);click(0,100);assert.equal(run('calc(photo().measurements[1]).value'),100);
 get('rectified').checked=true;get('rectified').onchange();assert.ok(get('scene').children.length>500);
 get('undo').onclick();assert.equal(run('photo().plane'),null);assert.ok(run('photo().scale'));
 get('pose').value='folded';get('pose').onchange();assert.ok(get('comparison').children[0].children.length>1);
 const saved=run('JSON.stringify(photos)');run(`photos=validate(JSON.parse(${JSON.stringify(saved)}))`);assert.equal(run('photo().measurements.length'),2);
});
test('candidate accept/reject and invalid scale do not create measurements',()=>{
 const {run,get,modes,click}=setup();run('choose("C0")');get('label').value='passive pivot';get('role').value='passive';get('accept').onclick();assert.equal(run('photo().features.C0.status'),'accepted');get('reject').onclick();assert.equal(run('photo().features.C0.status'),'rejected');
 get('width').value='0';get('assumption').value='test';modes.find(b=>b.dataset.mode==='scale').onclick();click(0,0);click(100,0);assert.equal(run('photo().scale'),null);assert.match(get('message').textContent,/positive/);
});
test('named joint reposition, undo, and compact export restore',()=>{
 const {run,click}=setup();run('markJoint("J2");mode="joint"');click(250,300);click(275,310);
 assert.equal(run('Object.values(photo().features).filter(f=>f.label==="J2").length'),1);
 assert.equal(run('Object.values(photo().features).find(f=>f.label==="J2").center_px[0]'),275);
 run('$("undo").onclick()');
 assert.equal(run('Object.values(photo().features).find(f=>f.label==="J2").center_px[0]'),250);
 assert.equal(run('JSON.parse(serialized())[0].image'),undefined);
 assert.equal(run('validate(JSON.parse(serialized()))[0].image'),'photo-0.jpg');
 run('markJoint("Pivot A");mode="joint"');click(400,500);
 assert.equal(run('Object.values(photo().features).find(f=>f.label==="Pivot A").role'),'passive');
});

test('image arrows respect editing, boundaries, and clear zoom',()=>{
 const {get,run}=setup();
 run('zoomBox=[10,20,100,200];zoom=3');get('nextPhoto').onclick();
 assert.equal(run('index'),1);assert.equal(run('zoomBox'),null);assert.equal(run('zoom'),1);
 assert.equal(get('nextPhoto').disabled,true);get('nextPhoto').onclick();assert.equal(run('index'),1);
 const key=(tag,key)=>get('document').handlers.keydown({key,target:{tagName:tag},preventDefault(){}});
 key('INPUT','ArrowLeft');assert.equal(run('index'),1);key('SELECT','ArrowLeft');assert.equal(run('index'),1);
 key('DIV','ArrowLeft');assert.equal(run('index'),0);assert.equal(get('previousPhoto').disabled,true);
});
test('box zoom changes view only, permits marking, and fully resets',()=>{
 const {get,run,click,modes}=setup(),scene=get('scene');const event=(x,y)=>({clientX:x,clientY:y,pointerId:1,button:0,preventDefault(){}});
 modes.find(b=>b.dataset.mode==='boxzoom').onclick();scene.onpointerdown(event(400,400));scene.onpointermove(event(200,100));scene.onpointerup(event(200,100));
 assert.equal(run('JSON.stringify(zoomBox)'),'[200,100,200,300]');assert.equal(scene.viewBox,'200 100 200 300');
 assert.equal(run('Object.keys(photo().features).length'),1);
 run('markJoint("J2");mode="joint"');click(250,200);
 assert.equal(run('Object.values(photo().features).find(f=>f.label==="J2").center_px[0]'),250);
 get('fullImage').onclick();assert.equal(run('zoomBox'),null);assert.equal(scene.viewBox,'0 0 1000 800');
 modes.find(b=>b.dataset.mode==='boxzoom').onclick();scene.onpointerdown(event(100,100));scene.onpointerup(event(102,102));assert.equal(run('zoomBox'),null);
});

test('circle selection preserves fit, advances labels, overrides, and undoes',()=>{
 const {get,run}=setup();
 run('photo().features.C1={kind:"circle",center_px:[300,300],radius_px:40,status:"candidate",label:"",role:"unassigned",method:"detected circle contour fit"};markJoint("J2")');
 const circle=get('scene').children.find(e=>e.tag==='circle'&&e.cx===100);
 assert.equal(circle.r,10);circle.handlers.click({stopPropagation(){}});
 assert.equal(run('photo().features.C0.label'),'J2');assert.equal(run('jointLabel'),'J3');
 assert.equal(run('photo().features.C0.center_px[0]'),100);
 run('markJoint("J4");assignCircle("C1")');assert.equal(run('jointLabel'),null);assert.equal(run('mode'),'select');
 assert.equal(run('photo().features.C1.label'),'J4');
 get('undo').onclick();assert.equal(run('jointLabel'),'J4');assert.equal(run('photo().features.C1.status'),'candidate');
 run('markJoint("J2");assignCircle("C1")');assert.equal(run('photo().features.C0.center_px[0]'),300);
 assert.equal(run('Object.values(photo().features).filter(f=>f.label==="J2").length'),1);
});
test('joint connections export directed interior angles and follow center edits',()=>{
 const {run,get}=setup();
 run('for(const [n,p] of [[2,[100,200]],[3,[200,200]],[4,[300,100]]])photo().features["J"+n]={kind:"circle",center_px:p,radius_px:20,status:"accepted",label:"J"+n,role:"powered"}');
 get('connectJoints').onclick();
 assert.equal(run('photo().measurements.filter(m=>m.kind==="joint_angle").length'),1);
 assert.equal(run('photo().measurements.filter(m=>m.kind==="distance").length'),2);
 assert.equal(run('calc(photo().measurements.find(m=>m.label==="J2–J3–J4")).value'),135);
 run('photo().features.J4.center_px=[200,100];render()');
 assert.equal(run('calc(photo().measurements.find(m=>m.label==="J2–J3–J4")).value'),90);
 assert.equal(run('JSON.parse(serialized())[0].features["joint-link-3-4"].endpoints_px[1][0]'),200);
 run('photo().features.J3.status="rejected";render()');
 assert.equal(run('photo().measurements.filter(m=>m.kind==="joint_angle").length'),0);
 assert.equal(run('photo().measurements.filter(m=>m.kind==="distance").length'),0);
 get('connectJoints').onclick();assert.equal(run('Object.values(photo().features).filter(f=>f.generated).length'),0);
 assert.equal(run('photo().features.J2.label'),'J2');
});

test('ellipse rendering, joint assignment, connections and import validation',()=>{
 const {run,get}=setup();
 run(`photo().features.E0={kind:'ellipse',center_px:[200,100],diameters_px:[30,60],angle_deg:20,status:'candidate',label:'',role:'unassigned',method:'detected ellipse contour fit'};markJoint('J2');assignCircle('E0');`);
 assert.equal(run('photo().features.E0.label'),'J2');
 assert.ok(get('scene').children.some(e=>e.tag==='ellipse'&&e.rx===15&&e.ry===30));
 assert.match(get('selection').textContent,/minor\/major 0.500/);
 run(`photo().features.E1={kind:'ellipse',center_px:[300,100],diameters_px:[40,60],angle_deg:10,status:'candidate',label:'',role:'unassigned',method:'detected ellipse contour fit'};assignCircle('E1');photo().connect_joints=true;syncConnections(photo());`);
 assert.equal(run('photo().features.E1.label'),'J3');
 assert.equal(run('photo().measurements.find(m=>m.label==="J2–J3").kind'),'distance');
 assert.equal(run('validate(structuredClone(photos))[0].features.E0.kind'),'ellipse');
 assert.throws(()=>run(`const bad=structuredClone(photos);bad[0].features.E0.diameters_px=[0,10];validate(bad)`),/Invalid ellipse/);
});

test('workspace coin snap uses fitted ellipse, preserves zoom and does not replace metric plane',()=>{
 const {get,run}=setup(true);get('coinDiameter').value='24.26';get('coinType').value='24.26';
 run('photo().features.coin={kind:"ellipse",center_px:[500,500],diameters_px:[80,100],angle_deg:30,status:"candidate",label:"",role:"unassigned"};zoomBox=[400,400,200,200]');
 get('snapCoin').onclick();assert.equal(run('mode'),'coin');assert.equal(run('zoomBox[2]'),200);
 run('assignCoin("coin")');assert.ok(Math.abs(run('photo().scale.mm_per_px')-24.26/Math.sqrt(8000))<1e-12);
 assert.equal(run('photo().scale.fit.angle_deg'),30);assert.equal(run('mode'),'select');
 run('photo().plane={points:[[0,0],[100,0],[100,100],[0,100]],width:10,height:10};assignCoin("coin")');
 assert.equal(run('photo().plane.width'),10);
 run('photo().features.C0.label="J2"');assert.throws(()=>run('assignCoin("C0")'),/labeled joint/);
 get('coinDiameter').value='NaN';assert.throws(()=>run('assignCoin("coin")'),/positive/);
});
test('workspace views track current photo and keep mapping unverified',()=>{
 const {get,run}=setup(true);get('fitJoint').value='J2';run('photo().features.C0.label="J2";photo().features.C0.status="accepted";showWorkspace("fits")');
 assert.equal(get('annotationPanel').hidden,true);assert.equal(get('fitsPanel').hidden,false);assert.match(get('fitStatus').textContent,/Live J2/);
 get('nextPhoto').onclick();assert.match(get('fitStatus').textContent,/Tag J2/);
 assert.equal(run('getMapping().enabled'),false);assert.equal(run('getMapping().joints.J2.target'),null);
 assert.throws(()=>run('importMapping({...defaultMapping(),enabled:true})'),/disabled/);
 run('const m=defaultMapping();m.joints.J2.offset_mm=[1,2,3];importMapping(m)');assert.equal(run('getMapping().joints.J2.offset_mm[2]'),3);
 run('showWorkspace("warp")');assert.equal(get('warpImage').hidden,true);assert.match(get('warpStatus').textContent,/No saved overlay/);
});
test('joint buttons, saved boundary layers and whole-image correction toggles',()=>{
 const {get,run}=setup(true);
 assert.equal(get('fitJoint').children.map(b=>b.textContent).join(','),'J2,J3,J4');
 assert.equal(get('warpJoint').children.map(b=>b.textContent).join(','),'J2,J3,J4');
 run(`const circle={kind:'circle',center_px:[100,100],radius_px:10};const ellipse={kind:'ellipse',center_px:[100,100],diameters_px:[18,20],angle_deg:20,circle_fit:circle};
 photo().features.C0.label='J2';photo().features.C0.status='accepted';
 analysisManifest={photos:{'0':{fits:{J2:{roi:[50,50,100,100],central_circle:circle,central_ellipse:ellipse,bolts:[{bolt_head:ellipse,hole_mouth:ellipse}]},J3:{central_circle:{...circle,center_px:[300,100]},bolts:[]}},projective:[[1,0,0],[0,1.1,0],[0.0001,0,1]]}}};`);
 for(const id of ['centerEllipse','boltCircles','boltEllipses'])get(id).checked=true;
 run('showWorkspace("fits")');assert.equal(get('fitZoom').children.filter(e=>e.tag==='polyline').length,5);
 get('boltCircles').checked=false;get('boltCircles').onchange();assert.equal(get('fitZoom').children.filter(e=>e.tag==='polyline').length,3);
 get('fitJoint').children[2].onclick();assert.equal(get('fitJoint').value,'J4');assert.match(get('fitStatus').textContent,/Tag J4/);
 get('warpView').value='whole';run('showWorkspace("warp")');assert.equal(get('warpImage').hidden,true);assert.equal(get('wholeWarp').hasAttribute('hidden'),false);
 assert.match(get('warpStatus').textContent,/1× correction/);const image=get('wholeWarp').children[0].href;
 get('extraCorrection').onclick();assert.match(get('warpStatus').textContent,/5× correction/);assert.equal(get('wholeWarp').children[0].href,image);
 assert.equal(get('wholeWarp').hasAttribute('hidden'),false);
 get('warpView').value='closeup';get('warpView').onchange();assert.equal(get('wholeWarp').hasAttribute('hidden'),true);
 get('warpView').value='whole';get('warpView').onchange();assert.equal(get('wholeWarp').hasAttribute('hidden'),false);
 run('const correction=registeredCorrection(analysisManifest.photos["0"].projective,[100,100],[300,100])');
 for(const point of [[100,100],[300,100]])assert.ok(run(`Math.hypot(...correction(${JSON.stringify(point)}).map((v,i)=>v-${JSON.stringify(point)}[i]))`)<1e-9);
});
test('legacy migration preserves evidence, renames once and draws only the powered chain',()=>{
 const {run}=setup();
 run(`const legacy=structuredClone(photo());delete legacy.label_schema;legacy.features={};
 for(const [j,p] of [['J2',[0,0]],['J3',[200,0]],['J4',[160,70]],['J5',[5,70]]])legacy.features[j]={kind:'circle',center_px:p,radius_px:20,status:'accepted',label:j,role:'unassigned'};
 legacy.features.oldLine={kind:'line',status:'accepted',role:'edge',label:'J3–J4',generated:'joint-connections',joint_center_ids:['J3','J4'],endpoints_px:[[200,0],[160,70]]};
 legacy.connect_joints=true;legacy.measurements=[{kind:'joint_angle',label:'J3–J4–J5',ids:['J3','J4','J5'],generated:'joint-connections'}];
 const migrated=migratePhoto(legacy);photos[0]=migrated;syncConnections(migrated);`);
 assert.equal(run('photo().features.J4.label'),'R34');assert.equal(run('photo().features.J5.label'),'J4');
 assert.equal(run('photo().features.J4.role'),'reference');assert.equal(run('photo().features["joint-link-3-4"].joint_center_ids[1]'),'J5');
 assert.equal(run('photo().measurements.length'),3);assert.equal(run('photo().measurements.filter(m=>m.kind==="joint_angle").length'),1);
 assert.equal(run('photo().legacy_measurements.length'),1);assert.equal(run('legacy.features.J5.label'),'J5');
 assert.equal(run('JSON.stringify(migratePhoto(photo()))'),run('JSON.stringify(photo())'));
 assert.equal(run('photo().features["joint-link-4-5"]'),undefined);
});
