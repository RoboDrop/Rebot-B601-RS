"""Fit screen only. Retained interfaces do not imply tolerance or load approval."""
from compact import *
import numpy as np, trimesh as tm
import itertools, manifold3d as mf
def mesh(s,name):
    v,f=s.tessellate(.035,.12)
    m=tm.Trimesh([p.toTuple() for p in v],f)
    m.update_faces(m.nondegenerate_faces())
    assert m.is_volume,name
    a=mf.Manifold(mf.Mesh(np.asarray(m.vertices,np.float32),np.asarray(m.faces,np.uint32)))
    assert a.status()==mf.Error.NoError and not a.is_empty(),name
    return a
def common(a,b):
    A=a.bounding_box();B=b.bounding_box()
    if any(A[i]>=B[i+3]-1e-5 or B[i]>=A[i+3]-1e-5 for i in range(3)):return 0
    return (a^b).volume()
def world():
    objs={**parts,**{n:s for n,(s,c) in refs.items()}}
    return {n:mesh(s,n) for n,s in objs.items()}
def motion(M,u):
    # u>0 retracts. First 2 mm are clear, then the rocker turns.
    d=max(0,u-2)
    a=math.degrees(math.asin(d/13))
    m=M.copy()
    for n in ('05_pusher','screw'):m[n]=M[n].translate((u,0,0))
    m['plunger']=M['plunger'].translate((min(0,2+u),0,0))
    m['06_rocker']=M['06_rocker'].translate((-19,0,0)).rotate((0,0,-a)).translate((19,0,0))
    m['07_eject_fork']=M['07_eject_fork'].translate((-d,0,0))
    m['return_spring_space']=M['return_spring_space'].translate((54,0,0)).scale(((29-d)/29,1.,1.)).translate((-54,0,0))
    return m
def check():
    design();m=world();print('solids',len(m),flush=True)
    failures={};sizes={}
    for n,s in parts.items():
        mp=tm.load_mesh(ROOT/'print'/(n+'.stl'))
        st=cq.importers.importStep(str(ROOT/'print'/(n+'.step'))).val()
        assert st.isValid() and len(st.Solids())==1 and abs(st.computeMass(st,1e-7)-s.computeMass(s,1e-7))<.05,n
        assert mp.is_volume and mp.body_count==1 and all(mp.extents<[250,210,210]),n
        sizes[n]=mp.extents.round(2).tolist()
    a=cq.importers.importStep(str(ROOT/'compact.step')).val()
    assert a.isValid()
    poses=np.arange(-20,10.001,.5)
    for u in poses:
        moved=motion(m,u)
        for k,h in itertools.combinations(moved,2):
            if u!=0 and moved[k] is m[k] and moved[h] is m[h]:continue
            v=common(moved[k],moved[h])
            if v>.002 and v>failures.get(k+' vs '+h,[0])[0]:
                failures[k+' vs '+h]=[round(v,4),float(u)]
    print(failures,flush=True)
    wmfile=ROOT.parent/'triplea-wingman/source/8412/8412/8412.STEP'
    wmcheck=None
    if wmfile.exists():
        wm=cq.importers.importStep(str(wmfile)).val().translate((7.043051796859,6.923215189213,4.471143722534))
        wm=R(wm.rotate((0,0,0),(1,0,0),-90),-yaw)
        wmcheck=round(sum(abs(s.Volume()) for s in wm.intersect(parts['01_coupler']).Solids()),6)
    print('tool',wmcheck)
    result={'scope':'Fit model only. Rigid solids at 0.5 mm intervals. Excludes wiring, physical tolerances, screw heads, electrical modules, flex, loads and the tip itself. The cartridge is an assumption.',
        'volume_screen_threshold_mm3':.002,'carriage_samples':len(poses),'worst_overlap_mm3_and_stroke_mm':failures,
        'closed_meshes_and_reimported_steps_mm':sizes,'tool_side_step_intersection_mm3':wmcheck,
        'summed_print_solid_cm3':round(sum(s.Volume() for s in parts.values())/1e3,2)}
    assert not failures and (wmcheck is None or wmcheck<1e-5)
    (ROOT/'validation.json').write_text(json.dumps(result,indent=2)+'\n')
if __name__=='__main__':check()
