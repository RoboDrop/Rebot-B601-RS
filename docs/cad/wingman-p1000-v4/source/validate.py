"""Fit screen only. Retained interfaces do not imply tolerance or load approval."""
from build import *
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
def group(n):
    return 'P' if n.startswith(('09_','P_screw','P_button','P_bush','P_magnet')) else 'E' if n.startswith(('10_','E_screw','E_button','E_bush','E_contact','E_magnet','E_sleeve')) else ''
def positions(n):
    if group(n):return np.arange(0,P[group(n)+'_clearance_sweep']+.001,.5)
    return [0.]
def moved(s,n,v):
    if n.endswith(('_button','_sleeve')):v=max(0,v-g)
    return s.translate((-v,0,0))
def check():
    design();m=world();print('solids',len(m),flush=True)
    failures={};sizes={}
    for n,s in parts.items():
        mp=tm.load_mesh(ROOT/'parts'/(n+'.stl'))
        st=cq.importers.importStep(str(ROOT/'parts'/(n+'.step'))).val()
        assert st.isValid() and len(st.Solids())==1 and abs(st.computeMass(st,1e-7)-s.computeMass(s,1e-7))<.05,n
        assert mp.is_volume and mp.body_count==1 and all(mp.extents<[250,210,210]),n
        sizes[n]=mp.extents.round(2).tolist()
    a=cq.importers.importStep(str(ROOT/'Wingman_ONiLAB_V4.step')).val()
    assert a.isValid()
    # Check every combination of independent axial displacements. For same-axis
    # pairs only simultaneous positions are physical. Cache repeated offsets.
    combos=0
    for k,h in itertools.combinations(m,2):
        seen=set()
        for u in positions(k):
            for v in positions(h):
                if group(k)==group(h) and u!=v:continue
                a=moved(m[k],k,u)
                b=moved(m[h],h,v)
                delta=round(a.bounding_box()[0]-b.bounding_box()[0],5)
                if delta in seen:continue
                seen.add(delta)
                combos+=1
                vol=common(a,b)
                if vol>.002 and vol>failures.get(k+' vs '+h,[0])[0]:
                    failures[k+' vs '+h]=[round(vol,4),float(u),float(v)]
    print(failures,flush=True)
    wmfile=ROOT.parent/'triplea-wingman/source/8412/8412/8412.STEP'
    wmcheck=None
    if wmfile.exists():
        wm=cq.importers.importStep(str(wmfile)).val().translate((7.043051796859,6.923215189213,4.471143722534))
        wm=R(wm.rotate((0,0,0),(1,0,0),-90),-yaw)
        wmcheck=round(sum(abs(s.Volume()) for s in wm.intersect(parts['01_flange']).Solids()),6)
    print('tool',wmcheck)
    result={'scope':'Fit model only. Rigid solids at 0.5 mm intervals. Excludes wiring, physical tolerances, screw heads, electrical modules, flex, loads and the tip itself. The cartridge and full collar travel are estimates, internal donor linkage omitted.',
        'volume_screen_threshold_mm3':.002,'independent_carriage_combinations':int(len(positions('09_plunger'))*len(positions('10_eject'))),'distinct_pair_offsets_checked':combos,'worst_overlap_mm3_and_stroke_mm':failures,
        'closed_meshes_and_reimported_steps_mm':sizes,'tool_side_step_intersection_mm3':wmcheck,
        'summed_print_solid_cm3':round(sum(s.Volume() for s in parts.values())/1e3,2)}

    # Distance to the photographed beam modeled as a long conservative slab.
    shells=[R(parts[n],yaw-4.525762) for n in ('01_flange','02_neck','03_deck','12_guard')]
    result['estimated_beam_gap_mm']={}
    for depth in (40,45,50,55):
        row={}
        for y in (35,45,55,65):
            block=B(-400,400,y,300,-3,depth)
            row[y]=round(min(o.distance(block) for o in shells),2)
        result['estimated_beam_gap_mm'][depth]=row
    print('beam',result['estimated_beam_gap_mm'])
    (ROOT/'validation.json').write_text(json.dumps(result,indent=2)+'\n')
    assert not failures and (wmcheck is None or wmcheck<1e-5)
if __name__=='__main__':check()
