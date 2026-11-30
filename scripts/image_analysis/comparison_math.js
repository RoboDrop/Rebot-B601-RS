export function mean(v){return v.length?v.reduce((a,b)=>a+b,0)/v.length:null;}
export function sd(v){if(v.length<2)return null;const m=mean(v);return Math.sqrt(v.reduce((s,x)=>s+(x-m)**2,0)/(v.length-1));}
export function angleAt(a,b,c){const u=a.map((v,i)=>v-b[i]),v=c.map((v,i)=>v-b[i]);return Math.acos(Math.max(-1,Math.min(1,(u[0]*v[0]+u[1]*v[1])/Math.hypot(...u)/Math.hypot(...v))))*180/Math.PI;}
export function variantKey(source,shape,pattern){return source.startsWith('central_')?source:`${source}_${source==='drive'?'hex':shape}_${pattern}`;}
export function evaluateComparison(data,options){
 if(data.label_schema!=='j2-j4-rigid-v2')throw Error('Rebuild comparison data for J2–J4; legacy labels cannot be interpreted as current joints.');
 const requested=data.photos.filter(p=>options.photos.includes(p.name));
 const methods=options.methods.map(source=>({source,frames:requested.map(p=>{
  const original=p.variants[variantKey(source,options.shape,options.pattern)]||{};const centers=Object.fromEntries(['J2','J3','J4'].filter(j=>original[j]).map(j=>[j,original[j]]));let fallbacks=0;
  for(const j of ['J2','J3','J4'])if(!centers[j]&&options.fallback){centers[j]=p.variants.central_circle[j];fallbacks++;}
  if(!['J2','J3','J4'].every(j=>centers[j]))return null;
  const correction=options.correction||'none';let scales=p.scales;
  if(correction!=='none'){
   const rect=p.rectifications?.[correction];if(!rect)return null;
   const h=rect.H;scales=rect.scales;
   for(const [j,[x,y]]of Object.entries(centers)){const den=h[2][0]*x+h[2][1]*y+h[2][2];if(!Number.isFinite(den)||den<=1e-10)return null;centers[j]=[(h[0][0]*x+h[0][1]*y+h[0][2])/den,(h[1][0]*x+h[1][1]*y+h[1][2])/den];}
  }
  const d=options.scale==='none'?1:scales[options.scale];if(!(d>0))return null;
  const origin=centers.J2,dx=centers.J3[0]-origin[0],dy=centers.J3[1]-origin[1],len=Math.hypot(dx,dy);if(len<1e-9)return null;
  const out={};for(const [j,xy]of Object.entries(centers)){const x=xy[0]-origin[0],y=xy[1]-origin[1];out[j]=options.align?[(x*dx+y*dy)/len/d,(-x*dy+y*dx)/len/d]:xy.map(v=>v/d);}
  const axes=[],slopes=[];for(const [a,b] of [['J2','J3'],['J3','J4']]){const x=out[b][0]-out[a][0],y=out[b][1]-out[a][1];axes.push(((Math.atan2(y,x)*180/Math.PI+90)%180+180)%180-90);slopes.push(Math.abs(x)<1e-10?null:y/x);}
  return {name:p.name,centers:out,J3:angleAt(out.J2,out.J3,out.J4),axes,slopes,fallbacks};
 }).filter(Boolean)}));
 const shared=requested.map(p=>p.name).filter(n=>methods.every(m=>m.frames.some(f=>f.name===n)));
 for(const m of methods){m.available=m.frames.length;if(options.common)m.frames=m.frames.filter(f=>shared.includes(f.name));const f=m.frames;m.n=f.length;m.fallbacks=f.reduce((s,x)=>s+x.fallbacks,0);
  m.J3mean=mean(f.map(x=>x.J3));m.J3sd=sd(f.map(x=>x.J3));
  m.centerStats={};for(const j of ['J2','J3','J4']){const xs=f.map(x=>x.centers[j][0]),ys=f.map(x=>x.centers[j][1]),mx=mean(xs),my=mean(ys);m.centerStats[j]={meanX:mx,meanY:my,sdX:sd(xs),sdY:sd(ys),rms:f.length?Math.sqrt(mean(f.map(x=>(x.centers[j][0]-mx)**2+(x.centers[j][1]-my)**2))):null};}
 }
 return {options,shared,methods,units:options.scale==='none'?'pixels':'central-bolt diameter units',interpretation:'Observed 2D cross-view scatter; not physical accuracy. Fallbacks and coverage are explicit.'};
}
