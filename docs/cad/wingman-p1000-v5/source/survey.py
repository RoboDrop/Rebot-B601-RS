"""Run with path to the extracted c1dcc98 Jubilee-drive tree. Never runs upstream code."""
import sys,json,hashlib
from pathlib import Path
import numpy as np
import trimesh as tm
from scipy.optimize import least_squares
src=Path(sys.argv[1]);out=Path(__file__).resolve().parents[1]/'evidence'
hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(src.iterdir()) if p.suffix in ('.md','.jpg','.stl')}
assert hashes['body.stl']=='89b9b1e7150e9b39504b8208450891d69e6798096ab9fd8bd60c16177f5435fd'
assert hashes['connector.stl']=='bf1be839e057c35ff6fa6b59846da86ab207245ea358ab815e2bafc8221633f6'
m=tm.load_mesh(src/'body.stl')
v=m.vertices;r=np.linalg.norm(v[:,:2]-[3.7,-3.6],axis=1)
u=v[(v[:,2]>1.5)&(v[:,2]<11.8)&(r<9.1)]
def func(x):
 a,b,c,d=x;return np.linalg.norm(u[:,:2]-[a,b],axis=1)-np.where(np.linalg.norm(u[:,:2]-[a,b],axis=1)>8.1,c,d)
p=least_squares(func,[3.7,-3.6,8.75,7.45]);cx,cy,major,minor=p.x
# Median interval between successive groups of root vertices on +X ray.
sec=m.section([0,1,0],[cx,cy,0]);a=np.concatenate(sec.discrete);x,y,z=a.T
q=np.sort(z[(abs(x-cx-major)<.01)&(z>1.1)&(z<11.8)])
groups=np.split(q,np.flatnonzero(np.diff(q)>.5)+1)
pitch=np.median(np.diff([np.mean(k) for k in groups]))
assert abs(pitch-1.5)<.005
phi=np.arctan2(u[:,1]-cy,u[:,0]-cx)
# Four clustered vertices per pitch at any fixed angle. Compare either handedness.
def phase_err(hand):
 phase=(u[:,2]-hand*pitch*phi/(2*np.pi))%pitch
 keys=pitch*np.array([0,.3125,.4375,.75,1])
 return round(float(np.median(np.min(abs(phase[:,None]-keys),axis=1))),5)
def sections(m,zs):
 return {str(z):[dict(xy_midbox=((k.min(0)+k.max(0))[:2]/2).round(4).tolist(),span=np.ptp(k[:,:2],axis=0).round(4).tolist()) for k in m.section([0,0,1],[0,0,z]).discrete] for z in zs}
c=tm.load_mesh(src/'connector.stl')
report={'source':'https://github.com/zlite/Jubilee-drive/tree/c1dcc9846488e1d2ca3e23593f210ae45a7ee021','SHA256':hashes,
'body_extents':m.extents.round(4).tolist(),'connector_extents':c.extents.round(4).tolist(),
'thread_mm':{'vertices':len(u),'cx_cy_rmax_rmin':p.x.round(5).tolist(),'maximum_vertex_radial_residual':round(float(max(abs(p.fun))),5),'pitch':round(float(pitch),5),'crest_groups_on_ray':[round(float(np.mean(k)),4) for k in groups],'median_phase_residual_RH':phase_err(1),'median_phase_residual_LH':phase_err(-1)},
'body_sections_mm':sections(m,[3.45,12.5,18.375,34.9,35.1,39.1,58]),
'connector_sections_mm':sections(c,[1.1,12,17.8,29.6,36])}
print(report['thread_mm'])
(out/'Jubilee.json').write_text(json.dumps(report,indent=2)+'\n')
