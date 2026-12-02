"""Dry-fit harness with rear finger-rest capture; offline CAD only, mm.

Print/check the fit gauges before the full parts. No measured motion envelope
or physical retention test has yet been supplied for this revision.
"""
from pathlib import Path
import argparse
import hashlib
import importlib.util
import json
import cadquery as cq
import numpy as np
import trimesh

ROOT=Path(__file__).resolve().parent
REPO=ROOT.parents[2]
P=json.loads((ROOT/'parameters.json').read_text())
spec=importlib.util.spec_from_file_location('v2_geometry',ROOT.parent/'wingman-pipette-harness-v2/build_harness.py')
V=importlib.util.module_from_spec(spec);spec.loader.exec_module(V)
V.ROOT=ROOT;V.P=P;V.C.P=P
C=V.C
# Disable v2's liner/taper allowance wrapper: use the unmodified section helper.
C.wire=V._section_wire
box,cyl=V.box,V.cyl

def detailed_cavity(mesh,low,high,offset=None):
    if offset is None:offset=P['hard_shell_clearance']
    xs=sorted(set([low,high]+[float(x) for x in np.arange(low,high,2)]+
                  [float(x) for x in np.arange(104-39,126-39,.5) if low<x<high]))
    return cq.Solid.makeLoft([C.wire(C.section_polygon(mesh,x),x,offset) for x in xs],ruled=True)

C.cavity=detailed_cavity

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--analysis-dir',type=Path,default=REPO/'.runtime/analysis/pipette-harness-v3-1mm')
    args=ap.parse_args();A=args.analysis_dir;A.mkdir(parents=True,exist_ok=True)
    src=ROOT.parent/'wingman-pipette-harness-v2/references/fidelity_pipet_export.stl'
    pip=trimesh.load_mesh(src);pt,wt=V.transforms();pip.apply_transform(pt)
    a,b=[z-P['source_axis_origin_z'] for z in P['support_source_z']]
    h=P['split_gap']/2
    outer=C.cavity(pip,a,b,P['hard_shell_clearance']+P['shell_wall'])
    bore=C.cavity(pip,a-.1,b+.1,P['hard_shell_clearance'])
    # Rear channel encloses both faces of the rear finger rest. The headward
    # face narrows above it, providing bearing against axial headward motion.
    rear=outer.intersect(box(a-1,b+1,-70,P['support_front_limit_y'],-60,60))
    upper=rear.intersect(box(a-1,b+1,-70,50,h,60))
    lower=rear.intersect(box(a-1,b+1,-70,50,-60,-h))
    lo,hi=P['bands_source_z'][0];c,d=lo-39,hi-39;x=(c+d)/2
    band=C.cavity(pip,c,d,P['hard_shell_clearance']+P['shell_wall'])
    upper=upper.fuse(band.intersect(box(c,d,-60,60,h,60)))
    lower=lower.fuse(band.intersect(box(c,d,-60,60,-60,-h)))
    for sign in [-1,1]:
        y0,y1=sorted([sign*14,sign*P['ear_outer_y']]);y=sign*P['clamp_bolt_y']
        upper=upper.fuse(box(c,d,y0,y1,h,11.5))
        lower=lower.fuse(box(c,d,y0,y1,-11.5,-h))
        hole=cyl(2.25,-40,40,x,y)
        upper=upper.cut(hole).cut(C.hex_socket(x,y,8,11.7));lower=lower.cut(hole)
    # Rear stop uses a second reused M4 screw, beyond the hook at source Z124.
    # Its ears lie behind the housing and outside the front mechanism corridor.
    stop_x=124-39;stop_y=-35
    upper=upper.fuse(box(stop_x-4,stop_x+4,-41,-22,h,11.5))
    lower=lower.fuse(box(stop_x-4,stop_x+4,-41,-22,-11.5,-h))
    hole=cyl(2.25,-40,40,stop_x,stop_y)
    upper=upper.cut(hole).cut(C.hex_socket(stop_x,stop_y,8,11.7));lower=lower.cut(hole)
    upper=upper.clean().cut(bore,tol=1e-5).clean()
    lower=lower.clean().cut(bore,tol=1e-5).clean()
    # Thin gauges keep the same inner contacts and screw ears, with 2 mm walls.
    mask=C.cavity(pip,a,b,P['hard_shell_clearance']+2)
    for y0,y1 in [(-35,-19),(19,35)]:mask=mask.fuse(box(c,d,y0,y1,-12,12))
    mask=mask.fuse(box(stop_x-4,stop_x+4,-41,-28,-12,12))
    gauge_u=upper.intersect(mask).clean();gauge_l=lower.intersect(mask).clean()
    # Preserve the sturdy tool interface but no low material toward the barrel.
    pedestal=cq.Solid.makeLoft([V.rounded_wire(w,dep,r,z) for z,w,dep,r in P['pedestal_sections']],ruled=False)
    upper=upper.fuse(pedestal)
    upper=upper.fuse(V.rib([(2,18),(30,18),(26,37),(2,37)],-12,-4))
    upper=upper.fuse(V.rib([(25,18),(62,19),(28,37),(12,37)],-12,-4))
    z0=P['flange_bottom_z'];z1=z0+P['flange_thickness']
    upper=upper.fuse(cyl(35,z0,z1)).fuse(cyl(15.6,z1,z1+2.1))
    upper=upper.fuse(cq.Solid.makeCone(15.6,15.2,.4,cq.Vector(0,0,z1+2.1)))
    for x,y in C.mount_holes():
        upper=upper.cut(cyl(3.3,-40,z1+4,x,y)).cut(cyl(6.4,-40,z0+2,x,y))
    upper=upper.cut(cyl(3.1,z1-5,z1+.1,0,25))
    # Open barrel region below source Z40, through a 60 x 60 mm cross-section.
    barrel=box(-200,a,-30,30,-30,30)
    upper=upper.clean().cut(bore,tol=1e-5).cut(V.front_corridor(),tol=1e-5).cut(barrel).clean()
    # Leave the narrow projecting tip of the finger rest free. Retention bears
    # on the broader headward/root area, not the scan's sharp distal tip.
    tip_relief=box(64,76,-65,-38,-14,14)
    upper=upper.cut(tip_relief).clean();lower=lower.cut(tip_relief).clean()
    gauge_u=gauge_u.cut(tip_relief).clean();gauge_l=gauge_l.cut(tip_relief).clean()
    for x,y in [(6,-28),(6,28),(85,-35)]:
        access=cyl(4.7,-60,-11.5,x,y)
        lower=lower.cut(access).clean();gauge_l=gauge_l.cut(access).clean()
        nut_loading=C.hex_socket(x,y,8,60)
        upper=upper.cut(nut_loading).clean();gauge_u=gauge_u.cut(nut_loading).clean()
    parts={'saddle_CHECK_FIT_FIRST':upper,'rear_capture_cradle_CHECK_FIT_FIRST':lower,
           'fit_gauge_upper':gauge_u,'fit_gauge_lower':gauge_l}
    report=[V.export_part(s,n) for n,s in parts.items()]
    ass=cq.Assembly(name='Dry-fit rear capture harness v3 - 1 mm per side')
    ass.add(upper,name='saddle',color=cq.Color(.03,.4,.46))
    ass.add(lower,name='cradle',color=cq.Color(.95,.38,.12))
    ass.export(str(ROOT/'harness_assembly.step'))
    pip.export(A/'pipette_assembly.stl')
    wm_src=ROOT.parent/'triplea-wingman/stl/WM1-P-02-01-01_tool-side.stl'
    wm=trimesh.load_mesh(wm_src);wm.apply_transform(wt);wm.export(A/'wingman_assembly.stl')
    v={'status':'CHECK FIT GAUGES FIRST; actual ejector travel and axial retention unverified',
       'parts':report,'source_sha256':hashlib.sha256(src.read_bytes()).hexdigest(),
       'separate_liners_required':False,'nominal_radial_clearance_mm':P['hard_shell_clearance'],
       'barrel_exclusion_source_z_max_mm':40,'barrel_exclusion_half_width_mm':30,
       'finger_rest_tip_relief':{'source_z':[103,115],'assembly_y_max':-38,'assembly_z':[-14,14]},
       'physical_motion_clearance_verified':False,'physical_retention_verified':False,
       'source_pipette_transform':pt.tolist()}
    (ROOT/'validation.json').write_text(json.dumps(v,indent=2)+'\n')
    print(json.dumps(report,indent=2),flush=True)

if __name__=='__main__':main()
