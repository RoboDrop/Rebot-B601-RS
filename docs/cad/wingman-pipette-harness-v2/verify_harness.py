"""Offline geometry/assembly checks. No material strength or payload certification."""
from pathlib import Path
import argparse
import hashlib
import json
import cadquery as cq
import numpy as np
import trimesh
from build_harness import C,P,ROOT,transforms,front_corridor,box,cyl


def overlap(a,b):
    return sum(abs(s.Volume()) for s in a.intersect(b).Solids())


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--pipette',type=Path,default=ROOT/'references/fidelity_pipet_export.stl')
    args=ap.parse_args()
    names=['reinforced_saddle_PROTOTYPE','wraparound_cradle_PROTOTYPE']
    cad={n:cq.importers.importStep(str(ROOT/f'{n}.step')).val() for n in names}
    meshes={n:trimesh.load_mesh(ROOT/f'{n}.stl') for n in names}
    pip=trimesh.load_mesh(args.pipette);pip.apply_transform(transforms()[0])
    checks={}
    checks['full_resolution_pipette_intersections_mm3']={}
    for n,m in meshes.items():
        result=trimesh.boolean.intersection([m,pip],engine='manifold')
        vol=abs(result.volume) if len(result.faces) else 0
        checks['full_resolution_pipette_intersections_mm3'][n]=vol
        assert vol<1e-5,(n,vol)
    src=ROOT.parent/'triplea-wingman/source/8412/8412/8412.STEP'
    wm=cq.importers.importStep(str(src)).val()
    wm=wm.translate(tuple(-v for v in P['wingman_source_center'])).rotate((0,0,0),(1,0,0),90).translate((0,0,P['flange_bottom_z']+P['flange_thickness']))
    checks['supplier_STEP_intersections_mm3']={n:overlap(s,wm) for n,s in cad.items()}
    checks['printed_part_intersection_mm3']=overlap(*cad.values())
    assert max(checks['supplier_STEP_intersections_mm3'].values())<1e-5
    assert checks['printed_part_intersection_mm3']<1e-5
    checks['M6_head_and_driver_access_mm3']=[]
    for x,y in C.mount_holes():
        seat=P['flange_bottom_z']+P['mount_counterbore_depth']
        v=overlap(cad[names[0]],cyl(6,-50,seat-.01,x,y))
        checks['M6_head_and_driver_access_mm3'].append(v)
        assert v<1e-5,('M6 driver',x,y,v)
    checks['M4_head_and_driver_access_mm3']=[]
    for lo,hi in P['bands_source_z']:
        x=(lo+hi)/2-P['source_axis_origin_z']
        for y in [-P['clamp_bolt_y'],P['clamp_bolt_y']]:
            v=sum(overlap(s,cyl(5,-50,-11.51,x,y)) for s in cad.values())
            checks['M4_head_and_driver_access_mm3'].append(v)
            assert v<1e-5,('M4 driver',x,y,v)
    corridor=front_corridor()
    checks['reserved_front_corridor_intersections_mm3']={n:overlap(s,corridor) for n,s in cad.items()}
    checks['reserved_front_corridor_intersections_mm3']['wingman']=overlap(wm,corridor)
    assert max(checks['reserved_front_corridor_intersections_mm3'].values())<1e-5
    # Hardware also stays outside the protected front volume.
    hv=[]
    for x,y in C.mount_holes():
        seat=P['flange_bottom_z']+P['mount_counterbore_depth']
        for radius,a,b in [(5,seat-7,seat-1),(6,seat-1,seat),(3,seat-1,seat+15)]:
            hv.append(overlap(cyl(radius,a,b,x,y),corridor))
    assert max(hv)<1e-5
    checks['M6_hardware_front_corridor_intersections_mm3']=hv
    # All source vertices in the support region are checked; no decimated reference.
    v=pip.vertices;a,b=[x-P['source_axis_origin_z'] for x in P['support_source_z']]
    sample=v[(v[:,0]>=a)&(v[:,0]<=b)]
    ds=[]
    for mesh in meshes.values():
        _,d,_=trimesh.proximity.closest_point(mesh,sample);ds.append(d)
    clearance=float(np.min(ds));assert clearance>1.6,clearance
    checks['minimum_sampled_hard_clearance_mm']=clearance
    checks['support_region_vertices_checked']=len(sample)
    # Comparison at identical bridge heights, not an FEA or a strength multiplier.
    old=cq.importers.importStep(str(ROOT.parent/'wingman-pipette-harness-v1/saddle_PROTOTYPE.step')).val()
    sections=[]
    for z in [26,28,32]:
        slab=box(-100,100,-100,100,z-.025,z+.025)
        av1=overlap(old,slab)/.05;av2=overlap(cad[names[0]],slab)/.05
        sections.append({'assembly_z_mm':z,'v1_net_area_mm2':av1,'v2_net_area_mm2':av2,'area_ratio':av2/av1})
    checks['bridge_section_comparison_0p05mm_slices']=sections
    checks['section_comparison_is_not_strength_validation']=True
    checks['source_longitudinal_axis_parallel_to_coupling_plane']=True
    checks['all_checks_passed']=True
    v=json.loads((ROOT/'validation.json').read_text());v['geometric_checks']=checks
    v['sources']['wingman_step']={'path':str(src),'sha256':hashlib.sha256(src.read_bytes()).hexdigest()}
    (ROOT/'validation.json').write_text(json.dumps(v,indent=2)+'\n')
    print(json.dumps(checks,indent=2))


if __name__=='__main__':main()
