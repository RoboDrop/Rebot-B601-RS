"""Static projection proof for added parts against holder along saved local translations.
Read the saved numbers as geometry. Does not load or run a plan.
"""
from parking import *
import itertools
design()
steps=json.loads((repo/'projects/tool-change-cycle-taught-force-v4-2026-12-03.json').read_text())['steps']
T=frames(dock)['wingman_tcp']
holder=tm.load_mesh(pub/'tools/wingman/attachments/holder.stl',process=False)
tri=holder.triangles*1000
m=Rotation.from_euler('z',yaw,degrees=True).as_matrix()
start=frames(steps[4]['q'])['wingman_tcp']
base=T[:3,:3].T@(start[:3,3]-T[:3,3]);rot=T[:3,:3].T@start[:3,:3]
print('dock offset',base,'rot error',np.linalg.norm(rot-np.eye(3)))
def delta(i):return T[:3,:3].T@np.array(steps[i]['delta_xyz'])*1000
def corners(sh):
    o=sh.BoundingBox()
    return np.array(list(itertools.product([o.xmin,o.xmax],[o.ymin,o.ymax],[o.zmin,o.zmax])))@m.T+[0,0,6]
shapes={**parts,**{n:s for n,(s,c) in refs.items()}}
vectors={n:corners(s) for n,s in shapes.items()}
R=max(np.linalg.norm(t,axis=1).max() for t in vectors.values())
def leg(x,y,rotation):
    # Entire interval bounded by extreme projections. Holder triangle boxes
    # around the mounting flange and axial plane for everything outside mount.
    err=R*np.linalg.norm(rotation-np.eye(3),2)
    lo=np.minimum(x,y);hi=np.maximum(x,y)
    plane=float(lo[2]+1-tri[:,:,2].max())-err
    body=float(lo[2]+min(t[:,2].min() for n,t in vectors.items() if n!='01_mount' and not n.startswith(('washer_', 'M6x16_')))-tri[:,:,2].max())-err
    # Metal fastener radial extent <=31.1. Round plate and stalk <=33.
    a=np.maximum(0,np.maximum(tri.min(1)[:,:2]-hi[:2],lo[:2]-tri.max(1)[:,:2]))
    radial=np.linalg.norm(a,axis=1).min()-33-err
    return dict(start=x.round(4).tolist(),end=y.round(4).tolist(),rotation_allowance=round(float(err),4),
        structure_z=round(body,4),mount_z=round(plane,4),mount_radial=round(float(radial),4),
        guaranteed_gap_mm=round(float(min(body,max(plane,radial))),4))
out={}
for name,initial,seq in [('out',4,[6,7,8]),('return',11,[12,14,15,17])]:
    q=frames(steps[initial]['q'])['wingman_tcp']
    p=T[:3,:3].T@(q[:3,3]-T[:3,3])
    for i in seq:
        z=p+delta(i)
        out[name+str(i)]=leg(p,z,T[:3,:3].T@q[:3,:3])
        p=z
print(out)
# Global bound on the parked bottom height through each of the local segments
low=min((apply(T,t)[:,2].min()) for t in vectors.values())
min_z=min(low+(T[:3,:3]@np.array(l[k]))[2]-l['rotation_allowance'] for l in out.values() for k in ('start','end'))
report=dict(scope='Rigid added parts, parked actuators, holder surface. Excludes mating metal, electrical module, wires, arm trajectory and workcell.',segments=out,low_vs_base_datum_mm=round(float(min_z),3))
print(min_z)
(ROOT/'evidence/approach.json').write_text(json.dumps(report,indent=2)+'\n')
