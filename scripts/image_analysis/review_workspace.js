// Optional workspace views; source annotations remain the authoritative editable data.
var workspaceReady=false, workspaceTab='annotation', analysisManifest=null, correctionMultiplier=1;
for(const id of ['fitJoint','warpJoint']){
 $(id).value='J2';for(const joint of POWERED_JOINTS){const b=document.createElement('button');b.textContent=joint;b.onclick=()=>{$(id).value=joint;renderWorkspace();};$(id).append(b);}
}
for(const [id,multiplier] of [['actualCorrection',1],['extraCorrection',5]])$(id).onclick=()=>{correctionMultiplier=multiplier;renderWorkspace();};
const workspacePanels={annotation:'annotationPanel',fits:'fitsPanel',warp:'warpPanel',plots:'plotsPanel',methods:'methodsPanel',settings:'settingsPanel',repeats:'compare'};
for(const [name,label] of Object.entries({annotation:'Annotate',fits:'Joint fits',warp:'Correction & 5× stretch',plots:'Plots & exclusions',methods:'Fit options',repeats:'Live repeats',settings:'Settings'})){
 const b=document.createElement('button');b.textContent=label;b.dataset.tab=name;b.setAttribute('role','tab');b.onclick=()=>showWorkspace(name);$('workspaceTabs').append(b);
}
$('workspaceTabs').setAttribute('role','tablist');
function showWorkspace(name){workspaceTab=name;for(const [tab,id] of Object.entries(workspacePanels))$(id).hidden=tab!==name;for(const b of $('workspaceTabs').children){b.classList.toggle('active',b.dataset.tab===name);b.setAttribute('aria-selected',String(b.dataset.tab===name));}renderWorkspace();}
function renderWorkspace(){
 if(!workspaceReady)return;
 const p=photo();if(!p)return;
 const record=analysisManifest?.photos?.[p.id];
 for(const id of ['fitJoint','warpJoint'])for(const b of $(id).children){b.classList.toggle('active',b.textContent===$(id).value);b.setAttribute('aria-pressed',String(b.textContent===$(id).value));}
 if(workspaceTab==='fits'){
  const label=$('fitJoint').value, f=Object.values(p.features).find(f=>f.label===label&&f.status==='accepted'&&['circle','ellipse'].includes(f.kind));
  const svg=$('fitZoom');svg.replaceChildren();
  if(!f){$('fitStatus').textContent=`Tag ${label} in this image first.`;return;}
  const radius=f.kind==='ellipse'?Math.max(...f.diameters_px)/2:f.radius_px, size=Math.max(40,radius*3),[x,y]=f.center_px;
  const details=record?.fits?.[label];
  const roi=details?.roi;svg.setAttribute('viewBox',roi?roi.join(' '):`${x-size} ${y-size} ${2*size} ${2*size}`);
  el('image',{href:p.image,width:p.width,height:p.height},svg);
  const attrs={fill:'none',stroke:'#ffdb70','stroke-width':Math.max(.8,size/140)};
  if(f.kind==='ellipse')el('ellipse',{...attrs,cx:x,cy:y,rx:f.diameters_px[0]/2,ry:f.diameters_px[1]/2,transform:`rotate(${f.angle_deg} ${x} ${y})`},svg);
  else el('circle',{...attrs,cx:x,cy:y,r:f.radius_px},svg);
  el('path',{d:`M ${x-size/12} ${y} h ${size/6} M ${x} ${y-size/12} v ${size/6}`,stroke:'#6bf2a6','stroke-width':size/160},svg);
  if(details){
   if($('centerEllipse').checked)fitOutline(svg,details.central_ellipse,'#ff8bd1');
   for(const bolt of details.bolts||[])for(const [boundary,color] of [['bolt_head','#ffae50'],['hole_mouth','#58e3ad']]){const fit=bolt[boundary];if(!fit)continue;if($('boltCircles').checked)fitOutline(svg,fit.circle_fit,color,true);if($('boltEllipses').checked)fitOutline(svg,fit,color);}
  }
  $('fitStatus').textContent=`Live ${label} · ${f.method||f.kind} · center ${f.center_px.map(v=>v.toFixed(2)).join(', ')} px`+(f.kind==='ellipse'?` · axes ${f.diameters_px.map(v=>v.toFixed(2)).join(' × ')} px · minor/major ${(Math.min(...f.diameters_px)/Math.max(...f.diameters_px)).toFixed(4)}`:` · diameter ${(2*f.radius_px).toFixed(2)} px`);
  $('fitStatus').textContent+=details?.central_ellipse?` · saved ellipse minor/major ${(Math.min(...details.central_ellipse.diameters_px)/Math.max(...details.central_ellipse.diameters_px)).toFixed(4)}`:' · No saved center ellipse or surrounding bolt fits available.';
 }
 if(workspaceTab==='warp'){
  const whole=$('warpView').value==='whole';$('wholeControls').hidden=!whole;$('wholeWarp').toggleAttribute('hidden',!whole);
  if(whole){$('warpImage').hidden=true;renderWholeCorrection(record,p);}
  else{
  const source=record?.[$('warpView').value],url=typeof source==='object'?source?.[$('warpJoint').value]:source;
  $('warpImage').hidden=!url;if(url)$('warpImage').src=url;
  $('warpStatus').textContent=url?`Saved overlay · ${record.name}`:'No saved overlay for this source image. Live tagged fits are available in Joint fits.';
  }
 }
 if(workspaceTab==='plots'){
  const excluded=analysisManifest?.exclusions?.[{all:0,one:1,two:2}[$('plotSubset').value]]||[];
  const url=analysisManifest?.plots?.[$('plotSubset').value]?.[$('plotKind').value];$('plotImage').hidden=!url;if(url)$('plotImage').src=url;
  $('plotStatus').textContent=url?'Saved J2–J4 study. Excluded: '+(excluded.join(', ')||'none')+'. Independent of current tags.':'Saved plots unavailable. Open this workspace using the local annotation launcher.';
 }
 if(workspaceTab==='methods'&&!$('methodFrame').src&&analysisManifest?.comparison)$('methodFrame').src=analysisManifest.comparison;
}
for(const id of ['warpView','plotKind','plotSubset','centerEllipse','boltCircles','boltEllipses'])$(id).onchange=renderWorkspace;
function boundaryPoints(f){
 if(!f)return [];const [x,y]=f.center_px,axes=f.kind==='ellipse'?f.diameters_px:[2*f.radius_px,2*f.radius_px],a=(f.angle_deg||0)*Math.PI/180;
 return Array.from({length:73},(_,i)=>{const t=i*Math.PI/36,u=axes[0]/2*Math.cos(t),v=axes[1]/2*Math.sin(t);return [x+u*Math.cos(a)-v*Math.sin(a),y+u*Math.sin(a)+v*Math.cos(a)];});
}
function fitOutline(svg,fit,color,dashed=false,map=q=>q){if(!fit)return;el('polyline',{points:boundaryPoints(fit).map(map).map(q=>q.join(',')).join(' '),fill:'none',stroke:color,'stroke-width':1.5,'vector-effect':'non-scaling-stroke',...(dashed?{'stroke-dasharray':'5 4'}:{})},svg);}
function registeredCorrection(h,a,b){
 const project=q=>{const d=h[2][0]*q[0]+h[2][1]*q[1]+h[2][2];return [0,1].map(i=>(h[i][0]*q[0]+h[i][1]*q[1]+h[i][2])/d);};
 const u=project(a),v=project(b),dx=v[0]-u[0],dy=v[1]-u[1],tx=b[0]-a[0],ty=b[1]-a[1],den=dx*dx+dy*dy;
 if(den<1e-12)throw Error('Degenerate reference segment');const real=(tx*dx+ty*dy)/den,imag=(ty*dx-tx*dy)/den;
 return q=>{const r=project(q),x=r[0]-u[0],y=r[1]-u[1];return [a[0]+real*x-imag*y,a[1]+imag*x+real*y];};
}
function renderWholeCorrection(record,p){
 const svg=$('wholeWarp');svg.replaceChildren();svg.setAttribute('viewBox',`0 0 ${p.width} ${p.height}`);el('image',{href:p.image,width:p.width,height:p.height},svg);
 for(const [id,n] of [['actualCorrection',1],['extraCorrection',5]]){$(id).classList.toggle('active',correctionMultiplier===n);$(id).setAttribute('aria-pressed',String(correctionMultiplier===n));}
 const fits=record?.fits,h=record?.projective;
 if(!h||!fits?.J2?.central_circle||!fits?.J3?.central_circle){$('warpStatus').textContent='No saved projective correction for this source image.';return;}
 const corrected=registeredCorrection(h,fits.J2.central_circle.center_px,fits.J3.central_circle.center_px);
 const map=q=>{const r=corrected(q);return q.map((v,i)=>v+correctionMultiplier*(r[i]-v));};
 const centers=[],original=[];
 for(const [j,color] of [['J2','#22e4d1'],['J3','#ffd23f'],['J4','#a2ed62']]){
  const d=fits[j];if(!d)continue;const center=d.central_circle.center_px,q=map(center);original.push(center);centers.push(q);
  for(const f of [d.central_circle,...(d.bolts||[]).flatMap(b=>[b.bolt_head,b.hole_mouth])]){fitOutline(svg,f,'#ffffff',true);fitOutline(svg,f,color,false,map);}
  el('line',{x1:center[0],y1:center[1],x2:q[0],y2:q[1],stroke:color,'stroke-width':3},svg);
  el('circle',{cx:q[0],cy:q[1],r:8,fill:color},svg);el('text',{x:q[0]+18,y:q[1]-20,fill:color,'font-size':38},svg).textContent=j;
 }
 for(const [pts,color,dash] of [[original,'#ffffff','8 6'],[centers,'#62caff','none']])el('polyline',{points:pts.map(q=>q.join(',')).join(' '),fill:'none',stroke:color,'stroke-width':3,'stroke-dasharray':dash},svg);
 $('warpStatus').textContent=`${correctionMultiplier}× correction displacement on the original image. White dashed: original fits; colored: corrected fits. Display registration holds J2 and J3 fixed (removes translation, rotation and uniform scale). ${correctionMultiplier===5?'Synthetic exaggeration; not measurement.':'Actual shared projective shape correction.'} Saved geometry; background pixels remain original.`;
}
$('coinType').onchange=()=>{if($('coinType').value!=='custom')$('coinDiameter').value=$('coinType').value;};
$('snapCoin').onclick=()=>{if(!photo())return;mode='coin';jointLabel=null;pending=[];$('candidates').checked=true;if($('rectified').checked)resetView();$('rectified').checked=false;render();message('Coin snap: click the detected outer coin boundary. You can box-zoom first, then activate coin snapping again.');};
function assignCoin(id){
 const f=photo().features[id],diameter=Number($('coinDiameter').value);
 if(!(diameter>0&&Number.isFinite(diameter)))throw Error('Enter a positive coin diameter.');
 if(!f||!['circle','ellipse'].includes(f.kind)||f.method==='manual center')throw Error('Choose a fitted coin boundary, not a manual mark.');
 if(/^J\d+$/.test(f.label))throw Error('This boundary is a labeled joint. Select the coin boundary.');
 const axes=f.kind==='ellipse'?f.diameters_px:[2*f.radius_px,2*f.radius_px],px=Math.sqrt(axes[0]*axes[1]);
 if(!(px>0&&Number.isFinite(px)))throw Error('Invalid fitted coin dimensions.');
 change(()=>{photo().scale={type:'coin',feature_id:id,fit:structuredClone(f),coin:$('coinType').value,diameter_mm:diameter,diameters_px:axes.slice(),mm_per_px:diameter/px,method:'local area-equivalent coin diameter; unrectified approximation',assumption:'Coin taped to arm in joint plane; local approximate scale only. Perspective requires independent rectification.'};selected=id;});
 mode='select';render();message(`Coin snapped: ${axes.map(v=>v.toFixed(2)).join(' × ')} px; local approximate scale ${(diameter/px).toFixed(5)} mm/px.`+(photo().plane?' Existing metric reference plane takes precedence.':''));
}
const mappingKey='robot-photo-review-mapping-v2';
function defaultMapping(){return {label_schema:LABEL_SCHEMA,frame:'urdf_base',units:'mm',enabled:false,status:'unverified',joints:Object.fromEntries(POWERED_JOINTS.map(j=>[j,{target:null,offset_mm:[0,0,0]}]))};}
function checkedMapping(source){const m=structuredClone(source);if(!m.label_schema){m.legacy_joints=structuredClone(m.joints);m.joints={J2:m.joints.J2,J3:m.joints.J3,J4:m.joints.J5};m.label_schema=LABEL_SCHEMA;}if(m.label_schema!==LABEL_SCHEMA)throw Error('Unknown mapping schema');if(m.frame!=='urdf_base'||m.units!=='mm'||m.enabled!==false||m.status!=='unverified')throw Error('Mapping must remain unverified and disabled.');for(const j of POWERED_JOINTS){const row=m.joints?.[j];if(!row||!(row.target===null||typeof row.target==='string')||!Array.isArray(row.offset_mm)||row.offset_mm.length!==3||!row.offset_mm.every(Number.isFinite))throw Error('Invalid mapping offsets.');}return structuredClone(m);}
var mapping=defaultMapping();try{const saved=localStorage.getItem(mappingKey)||localStorage.getItem('robot-photo-review-mapping-v1');if(saved)mapping=checkedMapping(JSON.parse(saved));}catch(e){$('mappingStatus').textContent=e.message;}
function getMapping(){return structuredClone(mapping);}
function importMapping(m){mapping=checkedMapping(m);localStorage.setItem(mappingKey,JSON.stringify(mapping));renderMapping();}
function renderMapping(){const root=$('mappingRows');root.replaceChildren();const table=document.createElement('table');table.className='settings-grid';const head=table.insertRow();for(const t of ['Photo feature','URDF target (unset until mapped)','ΔX mm','ΔY mm','ΔZ mm'])head.insertCell().textContent=t;for(const j of POWERED_JOINTS){const row=table.insertRow();row.insertCell().textContent=j;const target=document.createElement('input');target.id='target'+j;target.value=mapping.joints[j].target||'';target.setAttribute('aria-label',j+' URDF target');row.insertCell().append(target);for(let i=0;i<3;i++){const input=document.createElement('input');input.id='offset'+j+i;input.type='number';input.step='any';input.value=mapping.joints[j].offset_mm[i];input.setAttribute('aria-label',j+' '+['X','Y','Z'][i]+' offset mm');row.insertCell().append(input);}}root.append(table);}
$('saveMapping').onclick=()=>{try{const m=defaultMapping();for(const j of POWERED_JOINTS){m.joints[j].target=$('target'+j).value.trim()||null;m.joints[j].offset_mm=[0,1,2].map(i=>{const text=$('offset'+j+i).value;if(String(text).trim()==='')throw Error('Enter all three offsets.');return Number(text);});}importMapping(m);$('mappingStatus').textContent='Saved locally and included in Export review. Unverified; not applied.';}catch(e){$('mappingStatus').textContent=e.message;}};
renderMapping();workspaceReady=true;showWorkspace('annotation');
if(typeof location!=='undefined'&&location.protocol==='http:')fetch('/analysis-manifest').then(r=>{if(!r.ok)throw Error('Saved analysis unavailable');return r.json();}).then(data=>{analysisManifest=data;renderWorkspace();}).catch(()=>{});
