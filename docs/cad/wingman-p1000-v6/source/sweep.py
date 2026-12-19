"""Continuous relative translation for every pair of CAD meshes.
Each moving part is swept against each other part over its exact relative interval.
A very thin rectangular prism contains the corresponding mathematical line.
Only a broad-phase disjoint pair or a same-velocity pair can skip an extrusion.
"""
from validate import *
from functools import lru_cache

def run():
    stroke=pmax
    design()
    objects={**parts,**{n:s for n,(s,c) in refs.items()}}
    m={n:solid(s,n) for n,s in objects.items()}
    eps=.001
    @lru_cache(None)
    def swept(n,lo,hi):
        if hi==lo:return m[n].translate((-lo,0,0))
        d=mf.Manifold.cube((hi-lo,2*eps,2*eps)).translate((-hi,-eps,-eps))
        a=m[n].minkowski_sum(d)
        assert a.status()==mf.Error.NoError and a.volume()>=m[n].volume()-1e-6,n
        return a
    def delta(n,p,e):
        return {'':0,'P':p,'E':e,'tube':max(0,p-pgap),'button':max(0,e-gap)}[motion[n]]
    per_pair={};issues={};tested=0;trace={}
    for a,c in itertools.combinations(m,2):
        if motion[a]==motion[c]:continue
        if not motion[a]:a,c=c,a
        vs=[delta(a,p,e)-delta(c,p,e) for p,e in itertools.product([0,min(pgap,stroke),stroke],[0,gap,emax])]
        lo,hi=min(vs),max(vs)
        A1=np.array(m[a].bounding_box())-[hi,eps,eps,lo,-eps,-eps];A2=np.array(m[c].bounding_box())
        lower=float(np.linalg.norm(np.maximum(0,np.maximum(A1[:3]-A2[3:],A2[:3]-A1[3:]))))
        tested+=1
        if lower>5:continue
        s=swept(a,lo,hi);v=common(s,m[c]);k=a+' / '+c
        if v>.001:issues[k]=v
        dist=s.min_gap(m[c],5.)
        per_pair[k]=[round(lo,4),round(hi,4),round(v,7),round(dist,4)]
    for d in ([0,0.5,1,1.5,2,2.5,3,4]):
        a=m['05_P_clamp'].translate((-pmax-d,0,0))
        trace[d]=[round(common(a,m['Jubilee_body']),6),round(a.min_gap(m['Jubilee_body'],6.),5)]
    data=dict(method='Relative translations, 0.001 mm Y/Z dilation. Separate STEP and static pair check in matching fit file.',
        differing_motion_pairs=tested,overlap_above_0p001mm3=issues,columns=['lo','hi','intersection_mm3','gap_capped_5mm'],
        nearby=per_pair,extra_P_translation_beyond_study_vs_receiver_only_mm3_and_gap=trace)
    print('checks',tested,'issues',issues,'P sensitivity',trace,flush=True)
    data.update(stroke=stroke)
    (ROOT/('evidence/sweep.json')).write_text(json.dumps(data,indent=2)+'\n')
    assert not issues
if __name__=='__main__':
    run()
