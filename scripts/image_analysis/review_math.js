export function transform(p, h) {
  if (!h) return [...p];
  const z = h[6]*p[0]+h[7]*p[1]+1;
  if (!Number.isFinite(z) || Math.abs(z)<1e-9) throw Error('Point lies on the perspective horizon');
  return [(h[0]*p[0]+h[1]*p[1]+h[2])/z,(h[3]*p[0]+h[4]*p[1]+h[5])/z];
}
export function invertHomography(h) {
  const [a,b,c,d,e,f,g,k]=h;
  const adj=[e-f*k,c*k-b,b*f-c*e,f*g-d,a-c*g,c*d-a*f,d*k-e*g,b*g-a*k,a*e-b*d];
  if(Math.abs(adj[8])<1e-12)throw Error('Reference plane cannot be rendered');
  return adj.slice(0,8).map(v=>v/adj[8]);
}
export function homography(points, width, height) {
  if (points.length!==4 || !(width>0 && height>0) || !Number.isFinite(width+height)) throw Error('Enter four rectangle corners and positive dimensions');
  const cross = (a,b,c)=>(b[0]-a[0])*(c[1]-b[1])-(b[1]-a[1])*(c[0]-b[0]);
  const signs=points.map((p,i)=>cross(p,points[(i+1)%4],points[(i+2)%4]));
  if (!(signs.every(x=>x>1e-3)||signs.every(x=>x< -1e-3))) throw Error('Corners must surround a convex rectangle in order');
  const target=[[0,0],[width,0],[width,height],[0,height]], a=[];
  points.forEach(([x,y],i)=>{const [u,v]=target[i];a.push([x,y,1,0,0,0,-u*x,-u*y,u],[0,0,0,x,y,1,-v*x,-v*y,v]);});
  for(let c=0;c<8;c++) {let k=c;for(let i=c+1;i<8;i++)if(Math.abs(a[i][c])>Math.abs(a[k][c]))k=i;
    [a[c],a[k]]=[a[k],a[c]];if(Math.abs(a[c][c])<1e-10)throw Error('Degenerate reference points');
    const d=a[c][c];a[c]=a[c].map(v=>v/d);
    for(let r=0;r<8;r++)if(r!==c){const f=a[r][c];a[r]=a[r].map((v,j)=>v-f*a[c][j]);}
  }return a.map(row=>row[8]);
}
export function angle(a,b,h=null) {
  const d=line=>{const x=transform(line[0],h),y=transform(line[1],h);return [y[0]-x[0],y[1]-x[1]];};
  const u=d(a),v=d(b),n=Math.hypot(...u)*Math.hypot(...v);
  if(n<1e-9)throw Error('Line is too short');
  return Math.acos(Math.min(1,Math.abs(u[0]*v[0]+u[1]*v[1])/n))*180/Math.PI;
}
export function distance(a,b,h=null,scale=null) {
  const u=transform(a,h),v=transform(b,h);
  return Math.hypot(u[0]-v[0],u[1]-v[1])*(h?1:(scale??1));
}
export function jointAngle(a,center,b,h=null) {
  const p=transform(a,h),c=transform(center,h),q=transform(b,h);
  const u=[p[0]-c[0],p[1]-c[1]],v=[q[0]-c[0],q[1]-c[1]],n=Math.hypot(...u)*Math.hypot(...v);
  if(n<1e-9)throw Error('Neighboring joint centers coincide');
  return Math.acos(Math.max(-1,Math.min(1,(u[0]*v[0]+u[1]*v[1])/n)))*180/Math.PI;
}
export function summarize(rows) {
  const groups=new Map();
  for(const row of rows){const key=JSON.stringify([row.pose,row.label,row.kind,row.unit,row.method]);if(!groups.has(key))groups.set(key,[]);groups.get(key).push(row);}
  return [...groups.values()].map(g=>{const values=g.map(r=>r.value),mean=values.reduce((a,b)=>a+b,0)/values.length;
    return {...g[0],count:g.length,mean,min:Math.min(...values),max:Math.max(...values),sd:g.length>1?Math.sqrt(values.reduce((a,b)=>a+(b-mean)**2,0)/(g.length-1)):null};});
}
