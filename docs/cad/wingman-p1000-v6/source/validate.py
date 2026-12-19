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
    stroke=pmax
    design()
    objects={**parts,**{n:s for n,(s,c) in refs.items()}}
    solids={n:solid(s,n) for n,s in objects.items()}
    # Each movement is a translation parallel to X. For different drives,
    # extrema are opposite corners. Same-drive followers use the exact lost
    # motion function at the kink. Distinct relative offsets cover the product.
    def offsets(a,c):
        def delta(n,p,e):
            return {'':0,'P':p,'E':e,'tube':max(0,p-pgap),'button':max(0,e-gap)}[motion[n]]
        vs=[delta(a,p,e)-delta(c,p,e) for p,e in itertools.product([0,min(pgap,stroke),stroke],[0,gap,emax])]
        return min(vs),max(vs)
    failures={}; pairs={};count=0
    step=.5 if '--quick' in sys.argv else .05
    for a,c in itertools.combinations(objects,2):
        lo,hi=offsets(a,c);k=a+' / '+c
        steps=math.ceil((hi-lo)/step)
        count+=steps+1
        A1=solids[a].bounding_box();A2=solids[c].bounding_box()
        if any(A1[i]>=A2[i+3]-1e-6 or A2[i]>=A1[i+3]-1e-6 for i in [1,2]) or A1[0]-hi>=A2[3] or A1[3]-lo<=A2[0]:continue
        pairs[k]=[lo,hi,steps+1]
        for x in np.linspace(lo,hi,steps+1):
            vol=common(solids[a].translate((-x,0,0)),solids[c])
            if vol>.001 and vol>failures.get(k,[0])[0]:failures[k]=[round(vol,6),round(float(x),4)]
    print('bodies',len(solids),'relative offsets',count,'issues',failures,flush=True)
    report=dict(bodies=len(solids),relative_offsets=count,mm_step_max=step,threshold_mm3=.001,
                worst_overlap_and_delta=failures,broad_phase_candidates=pairs)
    report.update(stroke=stroke)
    if '--verify' in sys.argv:
        model=cq.importers.importStep(str(ROOT/'V6_review.step')).val()
        assert model.isValid() and len(model.Solids())==len(solids)
        report['reimport_valid_STEP_solids']=len(model.Solids())
        for n in poses:
            part=cq.importers.importStep(str(ROOT/'parts'/(n+'.step'))).val()
            assert part.isValid() and len(part.Solids())==1 and abs(part.Volume()-parts[n].Volume())<.1
        wmfile=ROOT.parent/'triplea-wingman/source/8412/8412/8412.STEP'
        wm=cq.importers.importStep(str(wmfile)).val().translate((7.043051796859,6.923215189213,4.471143722534))
        wm=R(wm.rotate((0,0,0),(1,0,0),-90),-yaw)
        v=round(sum(abs(s.Volume()) for s in wm.intersect(parts['01_mount']).Solids()),6)
        report['8412_vs_mount_intersection_mm3']=v
        assert v<1e-5
    if '--verify' in sys.argv:
        (ROOT/('evidence/fit.json')).write_text(json.dumps(report,indent=2)+'\n')
    assert not failures
if __name__=='__main__':
    check()
