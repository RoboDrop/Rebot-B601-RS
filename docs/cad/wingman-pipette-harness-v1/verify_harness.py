"""Repeatable geometric checks against original full-resolution reference meshes."""
from pathlib import Path
import argparse
import json
import math
import cadquery as cq
import numpy as np
import trimesh
from build_harness import P, ROOT, transform_matrices, cyl, box, mount_holes


def common_volume(a,b):
    s = a.intersect(b)
    return sum(abs(x.Volume()) for x in s.Solids())


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--pipette',type=Path,default=Path('/Users/neilson/Documents/Codex/2026-11-15/thi/outputs/best_estimate_pipette_v2_symmetric_mm.stl'))
    args=ap.parse_args()
    validation=json.loads((ROOT/'validation.json').read_text())
    meshes={n:trimesh.load_mesh(ROOT/f'{n}.stl') for n in ['saddle_PROTOTYPE','lower_cradle_PROTOTYPE']}
    cad={n:cq.importers.importStep(str(ROOT/f'{n}.step')).val() for n in meshes}
    pipette=trimesh.load_mesh(args.pipette); pipette.apply_transform(transform_matrices()[0])
    # Common volumes use full-resolution pipette, not rendering decimation.
    intersections={}
    for n,m in meshes.items():
        common=trimesh.boolean.intersection([m,pipette],engine='manifold')
        intersections[n]=float(abs(common.volume))
        assert intersections[n]<1e-5,(n,intersections[n])
    wingman=cq.importers.importStep(str(ROOT.parent/'triplea-wingman/source/8412/8412/8412.STEP')).val()
    center=P['wingman_source_center']
    wingman=wingman.translate(tuple(-v for v in center)).rotate((0,0,0),(1,0,0),90).rotate((0,0,0),(0,0,1),P['wingman_rotation_deg']).translate((0,0,P['flange_bottom_z']+P['flange_thickness']))
    supplier_intersections={n:common_volume(s,wingman) for n,s in cad.items()}
    assert max(supplier_intersections.values())<1e-4,supplier_intersections
    tool_access={}
    for x,y in mount_holes():
        # Ø10 M6 head / straight driver envelope; fit washer laterally above bands.
        volume=common_volume(cad['saddle_PROTOTYPE'],cyl(5,-40,P['flange_bottom_z']-.01,x,y))
        tool_access[f'{x},{y}']=volume
        assert volume<1e-5,tool_access
    clamps={}
    for x in [-7,7]:
        for y in [-28,28]:
            # Ø10 washer/head/driver access from the cap side.
            envelope=cyl(5,-45,-11.51,x,y)
            volume=sum(common_volume(s,envelope) for s in cad.values())
            clamps[f'{x},{y}']=volume
            assert volume<1e-5,clamps
    own_intersections={}
    names=list(cad)
    for i,a in enumerate(names):
        for b in names[i+1:]:
            own_intersections[f'{a}/{b}']=common_volume(cad[a],cad[b])
    assert max(own_intersections.values())<1e-5
    # Check clearance in the actual clamping bands; scipy proximity is sampled.
    v=pipette.vertices
    mask=np.zeros(len(v),dtype=bool)
    for low,high in P['bands_from_nozzle']:
        a,b=low-P['pipette_origin_from_nozzle'],high-P['pipette_origin_from_nozzle']
        mask|=(v[:,0]>=a)&(v[:,0]<=b)
    sample=v[mask][::10]
    distances=[]
    for m in meshes.values():
        _,d,_=trimesh.proximity.closest_point(m,sample)
        distances.append(d)
    min_clear=float(np.min(distances))
    assert min_clear>1.7,min_clear
    # Photo-derived conservative reserve, not a manufacturer stroke specification.
    # Side supports stay behind Y=6; the FRONT corridor remains open from z=145.
    control_check={'clamp_end_from_nozzle_mm':141,
                   'conservative_front_keepout_start_from_nozzle_mm':145,
                   'axial_clamp_to_keepout_margin_mm':4,
                   'control_stroke_and_hand_access_physically_verified':False}
    keepout_x=P['front_keepout_from_nozzle']-P['pipette_origin_from_nozzle']
    control_envelope=box(keepout_x,170,P['front_keepout_min_y'],100,-P['front_keepout_half_z'],P['front_keepout_half_z'])
    control_intersections={n:common_volume(s,control_envelope) for n,s in cad.items()}
    control_intersections['wingman']=common_volume(wingman,control_envelope)
    assert max(control_intersections.values())<1e-5,control_intersections
    control_check['front_access_box_assembly_xyz_mm']=[[keepout_x,8,-28],[170,100,28]]
    control_check['front_access_box_intersections_mm3']=control_intersections
    # Include actual specified screw/head/washer envelopes, beyond the printed CAD.
    fastener_intrusions=[]
    for x,y in mount_holes():
        z=P['flange_bottom_z']
        for r,low,high in [(5,z-7,z-1),(6,z-1,z),(3,z-1,z+15)]:
            fastener_intrusions.append(common_volume(cyl(r,low,high,x,y),control_envelope))
    assert max(fastener_intrusions)<1e-5,fastener_intrusions
    control_check['M6_fastener_intersections_mm3']=fastener_intrusions
    validation['geometric_checks']={
        'full_resolution_pipette_intersections_mm3':intersections,
        'supplier_STEP_intersections_mm3':supplier_intersections,
        'printed_part_intersections_mm3':own_intersections,
        'M6_driver_access_saddle_only_intersections_mm3':tool_access,
        'M4_driver_access_intersections_mm3':clamps,
        'sampled_minimum_hard_clearance_in_clamping_bands_mm':min_clear,
        'sample_count':len(sample),'control_envelope':control_check,
        'pipette_axis_to_horizontal_mating_plane_angle_deg':0.0,
        'all_checks_passed':True}
    (ROOT/'validation.json').write_text(json.dumps(validation,indent=2)+'\n')
    print(json.dumps(validation['geometric_checks'],indent=2))


if __name__=='__main__':main()
