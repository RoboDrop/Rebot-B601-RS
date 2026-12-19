import * as T from 'three';
import {GLTFLoader} from 'three/examples/jsm/loaders/GLTFLoader.js';
import {OrbitControls} from 'three/examples/jsm/controls/OrbitControls.js';
import {toCreasedNormals} from 'three/examples/jsm/utils/BufferGeometryUtils.js';
const $=s=>document.getElementById(s), root=$('stage'), data=window.layout;
async function boot(){
 const bytes=Uint8Array.from(atob(window.bytes),c=>c.charCodeAt(0)), stream=new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'));
 const gltf=await new GLTFLoader().parseAsync(await new Response(stream).arrayBuffer(),'');
 const scene=new T.Scene(), camera=new T.OrthographicCamera(-200,200,120,-120,1,4000);
 const renderer=new T.WebGLRenderer({alpha:true,antialias:true,preserveDrawingBuffer:true});
 renderer.localClippingEnabled=true;
 renderer.setPixelRatio(Math.min(window.devicePixelRatio,2)); root.append(renderer.domElement);
 const controls=new OrbitControls(camera,renderer.domElement); controls.minZoom=.4;controls.maxZoom=12;
 const light=new T.HemisphereLight(0xf7fbff,0xd7e0ed,1.37);scene.add(light);
 function lamp(x,y,z,watts,color){let s=new T.DirectionalLight(color,watts);s.position.set(x,y,z);scene.add(s)}
 lamp(-300,430,270,1.64,0xfff5e7);lamp(300,145,-250,1.4,0xeafbff);lamp(80,-275,10,.65,0xffffff);
 const parts=[];
 gltf.scene.traverse(m=>{if(m.isMesh)parts.push(m)});
 const hidden=new Set(['04_cover','perfboard','MAX3485','Pico2','buck','E_A4988','P_A4988']);
 for(let m of parts){
   const info=data[m.name];if(!info)throw Error(m.name);
   m.geometry=toCreasedNormals(m.geometry,Math.PI/5);m.geometry.scale(1000,1000,1000);m.material=m.material.clone();
   if(m.name==='02_deck'||m.name==='05_P_clamp'){
     m.material.clippingPlanes=[new T.Plane(new T.Vector3(0,0,1),1500)];
     m.material.side=T.DoubleSide;
   }
   m.userData=info;scene.add(m);
   $('part').append(new Option(m.name.replace('_','  ·  '),m.name));
 }
 let span=205, mode='assembly';
 function render(){renderer.render(scene,camera)}
 function fit(){
   let w=root.clientWidth,h=root.clientHeight,ratio=w/h,half=Math.max(span,mode==='section'?90/ratio:mode==='thread'?89/ratio:mode==='explode'?550/ratio:390/ratio)/2;
   camera.top=half;camera.bottom=-half;camera.left=-half*ratio;camera.right=half*ratio;camera.updateProjectionMatrix();renderer.setSize(w,h);render()
 }
 function draw(){
   const t=+$('split').value/100,p=+$('ram').value,e=+$('finger').value,sel=$('part').value;
   for(let m of parts){
     let {explode:[x,y,z],axis}=m.userData;
     m.position.set(x*t-(axis==='P'?p:axis==='E'?e:axis==='button'?Math.max(0,e-1):axis==='tube'?Math.max(0,p-2):0),-z*t,y*t);
     if(m.material.clippingPlanes)m.material.clippingPlanes[0].constant=(!sel&&mode==='section'&&t===0)?(m.name==='02_deck'?3.42:.04):1500;
     m.visible=($('case').checked||!(hidden.has(m.name)||m.name.startsWith('PCB_')||m.name.startsWith('C_')))&&($('donor').checked||!m.name.startsWith('SPACE_'))&&(!sel||m.name===sel);

     if(!sel&&mode==='section'&&!['02_deck','05_P_clamp','SPACE_tube','P_Tr35','Jubilee_body'].includes(m.name))m.visible=false;
   }
   $('limit').textContent='Modeled contact travel   ·   P '+Math.max(0,p-2).toFixed(2)+' mm   /   E '+Math.max(0,e-1).toFixed(2)+' mm. ';
   $('splitv').textContent=Math.round(t*100)+'%';$('ramv').textContent=p.toFixed(2)+' mm';$('fingerv').textContent=e.toFixed(1)+' mm';
   render()
 }
 function setView(m){
   mode=m;
   $('case').checked=m!=='drive'&&m!=='section';$('part').value='';$('split').value=m==='explode'?100:0;
   $('donor').checked=true;$('ram').value=0;$('finger').value=0;
   let [pos,target,s]=m==='section'? [[-.15,-.4,-1],[-8,-69,.2],50]:m==='thread'? [[-1,.21,.15],[-81,-79,0],78]:m==='drive' ? [[.12,-.52,1],[-13,-83,2],173]:m==='explode'? [[-.53,.61,1],[-56,-116,0],392] : [[-.56,.50,1],[-24,-61,0],230];
   if(m==='thread')$('part').value='Jubilee_body';
   span=s;controls.target.set(...target);camera.position.copy(controls.target).addScaledVector(new T.Vector3(...pos),950);camera.zoom=1;camera.up.set(0,m==="section"?-1:1,0);controls.update();
   for(let b of document.querySelectorAll('button'))b.classList.toggle('on',b.id===mode);
   draw();fit();
 }
 for(let b of document.querySelectorAll('button'))b.onclick=()=>setView(b.id);
 for(let i of document.querySelectorAll('input,select'))i.oninput=draw;
 $('part').onchange=()=>{if($('part').value){$('case').checked=true;draw();let mesh=parts.find(m=>m.visible);let box=new T.Box3().setFromObject(mesh);let mid=box.getCenter(new T.Vector3()),off=camera.position.clone().sub(controls.target);controls.target.copy(mid);camera.position.copy(mid).add(off);camera.zoom=1;span=box.getSize(new T.Vector3()).length()*1.2;controls.update();fit();camera.zoom=Math.max(1,2*camera.top/span);camera.updateProjectionMatrix();render()}else setView(mode==='thread'?'assembly':mode)};
 const ray=new T.Raycaster(),pointer=new T.Vector2();
 renderer.domElement.onpointermove=evt=>{
  let box=renderer.domElement.getBoundingClientRect(); pointer.set((evt.clientX-box.x)/box.width*2-1,-(evt.clientY-box.y)/box.height*2+1);
  ray.setFromCamera(pointer,camera);let hit=ray.intersectObjects(parts.filter(x=>x.visible),false)[0];
  $('name').textContent=hit?hit.object.name.replaceAll('_',' '):'Drag to rotate · scroll to zoom · right drag to pan';
 };
 controls.addEventListener('change',render);new ResizeObserver(fit).observe(root);
 setView('assembly');$('status').textContent=parts.length+' bodies  /  mm';document.body.dataset.ready='yes'
}
boot().catch(e=>{$('status').textContent='Viewer error · '+e.message;console.error(e)})
