"""Discrete interference screen. No physical tolerances implied."""
from build import *
import itertools, manifold3d as mf
def mesh(s,name):
    if name in originals:return originals[name].copy()
    v,f=s.tessellate(.025,.085)
    m=tm.Trimesh([p.toTuple() for p in v],f)
    m.update_faces(m.nondegenerate_faces())
    assert m.is_volume,name
    return m
def solid(s,name):
    m=mesh(s,name)
    a=mf.Manifold(mf.Mesh64(np.array(m.vertices,np.float64),np.array(m.faces,np.uint64)))
    assert a.status()==mf.Error.NoError and not a.is_empty(),name
    return a
def common(a,b):
    A=a.bounding_box();B=b.bounding_box()
    if any(A[i]>=B[i+3]-1e-6 or B[i]>=A[i+3]-1e-6 for i in range(3)):return 0
    return (a^b).volume()
def check():
    design()
    objs={**parts,**{n:s for n,(s,c) in refs.items()}}
    print(len(objs),flush=True)
    m={n:solid(s,n) for n,s in objs.items()}
    failures={};combos=0;intrusion=[]
    gap=E-Mgap-40-U['button_rest_station']
    assert gap>=0
    def advance(n,p,e):
        return {'':0,'P':p,'E':e,'button':max(0,e-gap)}[motion[n]]
    stops=np.arange(0,13.51,.5)
    for k,h in itertools.combinations(m,2):
        seen=set()
        for p,e in itertools.product(stops,repeat=2):
            u,v=advance(k,p,e),advance(h,p,e)
            if u-v in seen:continue
            seen.add(u-v);combos+=1
            vol=common(m[k].translate((-u,0,0)),m[h].translate((-v,0,0)))
            if {k,h}=={'P_Jubilee_connector','SPACE_cone'} and vol>.002:
                intrusion.append([float(p),round(vol,4)])
                continue
            if vol>.002 and vol>failures.get(k+' vs '+h,[0])[0]:
                failures[k+' vs '+h]=[round(vol,5),float(p),float(e)]
    print(combos,failures,flush=True)
    report=dict(objects=len(m),relative_pair_placements=combos,independent_positions_per_drive=len(stops),
        scope='Nominal E mount only, 0 to 13.5 mm by 0.5 mm. Same relative transforms counted once. 0.002 mm³ reporting floor. Excludes real donor internals, thread engagement, leads, sensors and tolerances.',
        P_enters_reserved_barrel_at_mm_and_overlap_mm3=intrusion,other_overlap_mm3_P_E_mm=failures)
    print(intrusion,flush=True)
    assert not failures
    if '--verify' in sys.argv:
        for name,s in parts.items():
            if name in originals:continue
            shape=cq.importers.importStep(str(ROOT/'parts'/(name+'.step'))).val()
            assert shape.isValid() and len(shape.Solids())==1 and abs(shape.Volume()-s.Volume())<.1,name
        model=cq.importers.importStep(str(ROOT/'Jubilee_V53.step')).val()
        print('Reimport',len(model.Solids()),flush=True)
        assert model.isValid() and len(model.Solids())==len(m)
        report['assembly_STEP_verified_solids']=len(model.Solids())
        wmfile=ROOT.parent/'triplea-wingman/source/8412/8412/8412.STEP'
        if wmfile.exists():
            wm=cq.importers.importStep(str(wmfile)).val().translate((7.043051796859,6.923215189213,4.471143722534))
            wm=R(wm.rotate((0,0,0),(1,0,0),-90),-yaw)
            v=round(sum(abs(s.Volume()) for s in wm.intersect(parts['01_mount']).Solids()),6)
            print('Metal face overlap',v,flush=True)
            assert v<1e-5
            report['tool_side_step_intersection_mm3']=v
    (ROOT/'evidence/fit.json').write_text(json.dumps(report,indent=2)+'\n')
if __name__=='__main__':check()
