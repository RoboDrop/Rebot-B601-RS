"""Check exported geometry and nominal rear-stop engagement, not real motion."""
import json
import cadquery as cq
import numpy as np
import trimesh
from build_harness import ROOT,REPO,P,V,box,cyl,C

def overlap(a,b):
    return sum(abs(s.Volume()) for s in a.intersect(b).Solids())

def main():
    A=REPO/'.runtime/analysis/pipette-harness-v3-1mm'
    names=['saddle_CHECK_FIT_FIRST','rear_capture_cradle_CHECK_FIT_FIRST']
    cad={n:cq.importers.importStep(str(ROOT/f'{n}.step')).val() for n in names}
    meshes={n:trimesh.load_mesh(ROOT/f'{n}.stl') for n in names}
    pip=trimesh.load_mesh(A/'pipette_assembly.stl')
    checks={}
    def collision(m,n):
        result=trimesh.boolean.intersection([m,n],engine='manifold')
        return abs(result.volume) if len(result.faces) else 0
    checks['nominal_full_mesh_overlap_mm3']={n:collision(m,pip) for n,m in meshes.items()}
    assert max(checks['nominal_full_mesh_overlap_mm3'].values())<1e-5
    checks['printed_parts_overlap_mm3']=overlap(*cad.values())
    assert checks['printed_parts_overlap_mm3']<1e-5
    wm_src=ROOT.parent/'triplea-wingman/source/8412/8412/8412.STEP'
    wm=cq.importers.importStep(str(wm_src)).val()
    wm=wm.translate(tuple(-v for v in P['wingman_source_center'])).rotate((0,0,0),(1,0,0),90).translate((0,0,48))
    checks['supplier_step_overlap_mm3']={n:overlap(m,wm) for n,m in cad.items()}
    assert max(checks['supplier_step_overlap_mm3'].values())<1e-5
    keepouts={'front':V.front_corridor(),'barrel':box(-200,1,-30,30,-30,30)}
    checks['reserved_region_overlap_mm3']={}
    for key,region in keepouts.items():
        checks['reserved_region_overlap_mm3'][key]={n:overlap(s,region) for n,s in {**cad,'wingman':wm}.items()}
        assert max(checks['reserved_region_overlap_mm3'][key].values())<1e-5
    checks['M6_driver_access_mm3']=[overlap(cad[names[0]],cyl(6,-50,37.99,x,y)) for x,y in C.mount_holes()]
    assert max(checks['M6_driver_access_mm3'])<1e-5
    checks['M4_driver_access_mm3']=[sum(overlap(s,cyl(4.5,-50,-11.51,x,y)) for s in cad.values()) for x,y in [(6,-28),(6,28),(85,-35)]]
    assert max(checks['M4_driver_access_mm3'])<1e-5
    # Restrict translated-pipette test to the rear hook: do not count front
    # button or lower band collision as proof of a positive axial stop.
    region=trimesh.creation.box(extents=[34,36,60]);region.apply_translation([78,-38,0])
    hook=trimesh.boolean.intersection([pip,region],engine='manifold')
    checks['rear_hook_headward_translation_overlap_mm3']={}
    for shift in [0,.5,1,2]:
        moved=hook.copy();moved.apply_translation([shift,0,0])
        checks['rear_hook_headward_translation_overlap_mm3'][str(shift)]=sum(collision(m,moved) for m in meshes.values())
    assert checks['rear_hook_headward_translation_overlap_mm3']['0']<1e-5
    assert checks['rear_hook_headward_translation_overlap_mm3']['2']>1,'No positive rear stop found'
    checks['nominal_rear_stop_engagement_is_not_load_validation']=True
    # The gauge must retain the same housing contact surfaces; intersection
    # with the source mesh should therefore also be zero.
    checks['gauge_source_overlap_mm3']={}
    for n in ['fit_gauge_upper','fit_gauge_lower']:
        m=trimesh.load_mesh(ROOT/f'{n}.stl');assert m.is_volume and len(m.split())==1
        checks['gauge_source_overlap_mm3'][n]=collision(m,pip)
        assert checks['gauge_source_overlap_mm3'][n]<1e-5
    checks['all_geometric_checks_passed']=True
    v=json.loads((ROOT/'validation.json').read_text());v['geometric_checks']=checks
    (ROOT/'validation.json').write_text(json.dumps(v,indent=2)+'\n')
    print(json.dumps(checks,indent=2))

if __name__=='__main__':main()
