"""Reinforced accessory fitted to fidelity_pipet_export.stl, millimeters.

Offline CAD only. Reuse v1 geometric primitives; keep v1 delivered parts intact.
"""
from pathlib import Path
import argparse
import importlib.util
import hashlib
import json
import math
import cadquery as cq
import numpy as np
import trimesh

ROOT=Path(__file__).resolve().parent
REPO=ROOT.parents[2]
P=json.loads((ROOT/'parameters.json').read_text())
spec=importlib.util.spec_from_file_location('harness_common',ROOT.parent/'wingman-pipette-harness-v1/build_harness.py')
C=importlib.util.module_from_spec(spec);spec.loader.exec_module(C)
C.ROOT=ROOT;C.P=P
box,cyl=C.box,C.cyl
_section_wire=C.wire


def section_with_taper_relief(poly,x,offset):
    # A 2 mm planar offset gives less normal clearance on the steep lower taper.
    # Add local relief to the rigid cavity and outer shell, preserving wall depth.
    # The liner's inner reference stays on the pipette surface.
    source_z=x+P['source_axis_origin_z']
    relief=P['taper_extra_clearance']*max(0,min(1,(26-source_z)/6)) if offset>1 else 0
    return _section_wire(poly,x,offset+relief)


C.wire=section_with_taper_relief


def transforms():
    # Rotation only plus translation: supplied mesh is NEVER scaled or mirrored.
    pip=np.array([[0,0,1,-P['source_axis_origin_z']],
                  [1,0,0,-P['source_front_origin_x']],
                  [0,1,0,-P['source_side_origin_y']], [0,0,0,1]],dtype=float)
    a=math.radians(P['wingman_rotation_deg'])
    rot=np.array([[math.cos(a),-math.sin(a),0],[math.sin(a),math.cos(a),0],[0,0,1]])
    wm=np.eye(4);wm[:3,:3]=rot@np.array([[1,0,0],[0,0,-1],[0,1,0]])
    wm[:3,3]=-wm[:3,:3]@np.array(P['wingman_source_center'])
    wm[2,3]+=P['flange_bottom_z']+P['flange_thickness']
    return pip,wm


def rounded_wire(width,depth,radius,z):
    solid=cq.Workplane('XY').box(width,depth,1,centered=(True,True,False)).edges('|Z').fillet(radius)
    return solid.faces('>Z').val().outerWire().translate((0,0,z-1))


def rib(points,y0,y1):
    w=cq.Wire.makePolygon([cq.Vector(x,y0,z) for x,z in points],close=True)
    return cq.Solid.extrudeLinear(w,[],cq.Vector(0,y1-y0,0))


def front_corridor(margin=0):
    return box(P['front_keepout_source_z']-P['source_axis_origin_z']-margin,170,
               P['front_keepout_min_y']-margin,100,
               -P['front_keepout_half_z']-margin,P['front_keepout_half_z']+margin)


def export_part(shape,name):
    assert shape.isValid() and len(shape.Solids())==1,name
    cq.exporters.export(shape,str(ROOT/f'{name}.step'))
    # Finer tessellation resolves the small trimmed faces at the rear ear roots.
    cq.exporters.export(shape,str(ROOT/f'{name}.stl'),tolerance=.015,angularTolerance=.05)
    m=trimesh.load_mesh(ROOT/f'{name}.stl')
    assert m.is_volume and len(m.split())==1,name
    assert abs(m.volume-shape.Volume())/shape.Volume()<.005,name
    return {'name':name,'valid_cad':True,'solids':1,'watertight':m.is_watertight,
            'consistent_winding':m.is_winding_consistent,'volume_mm3':shape.Volume(),
            'stl_volume_mm3':m.volume,'bounds_mm':m.bounds.tolist(),'triangles':len(m.faces)}


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--pipette',type=Path,default=ROOT/'references/fidelity_pipet_export.stl')
    ap.add_argument('--analysis-dir',type=Path,default=REPO/'.runtime/analysis/pipette-harness-v2')
    args=ap.parse_args();A=args.analysis_dir;A.mkdir(parents=True,exist_ok=True)
    pip=trimesh.load_mesh(args.pipette)
    source_bounds=pip.bounds.copy()
    assert pip.is_volume, 'Input STL must be a consistent closed solid'
    wm_path=ROOT.parent/'triplea-wingman/stl/WM1-P-02-01-01_tool-side.stl'
    wm=trimesh.load_mesh(wm_path);pt,wt=transforms();pip.apply_transform(pt);wm.apply_transform(wt)
    half=P['split_gap']/2;upper=[];lower=[];pads=[];coupons=[]
    for lo,hi in P['bands_source_z']:
        a,b=lo-P['source_axis_origin_z'],hi-P['source_axis_origin_z'];x=(a+b)/2
        outer=C.cavity(pip,a,b,P['hard_shell_clearance']+P['shell_wall'])
        u=outer.intersect(box(a-1,b+1,-60,60,half,70))
        l=outer.intersect(box(a-1,b+1,-60,60,-70,-half))
        for sign in [-1,1]:
            y0,y1=sorted([sign*15,sign*P['ear_outer_y']]);y=sign*P['clamp_bolt_y']
            u=u.fuse(box(a,b,y0,y1,half,11.5));l=l.fuse(box(a,b,y0,y1,-11.5,-half))
            hole=cyl(P['clamp_bolt_clearance']/2,-30,30,x,y)
            u=u.cut(hole).cut(C.hex_socket(x,y,8,11.7));l=l.cut(hole)
        upper.append(u);lower.append(l)
        if not coupons:
            local_bore=C.cavity(pip,a-.1,b+.1)
            coupons=[u.cut(local_bore).clean(),l.cut(local_bore).clean()]
        lin=C.band(pip,a+1,b-1,.1,P['hard_shell_clearance'])
        pads.extend([lin.intersect(box(a,b,-60,60,2.5,60)),lin.intersect(box(a,b,-60,60,-60,-2.5))])
    a,b=[z-P['source_axis_origin_z'] for z in P['support_source_z']]
    full=C.cavity(pip,a,b,P['hard_shell_clearance']+P['side_support_wall'])
    # Both lateral cheeks continue round the rear, sharing torsional loads.
    u=full.intersect(box(a-1,b+1,-65,P['support_front_limit_y'],half,70))
    l=full.intersect(box(a-1,b+1,-65,P['support_front_limit_y'],-70,-half))
    body=upper[0].fuse(upper[1]).fuse(u)
    cradle=lower[0].fuse(lower[1]).fuse(l)
    pedestal=cq.Solid.makeLoft([rounded_wire(w,d,r,z) for z,w,d,r in P['pedestal_sections']],ruled=False)
    body=body.fuse(pedestal)
    # Eight-millimeter fore/aft webs connect the flange into the contoured saddle.
    body=body.fuse(rib([(-33,19),(-10,18),(-6,37),(-28,37)],-10,-2))
    body=body.fuse(rib([(12,18),(48,20),(26,37),(12,37)],-10,-2))
    z0=P['flange_bottom_z'];z1=z0+P['flange_thickness']
    body=body.fuse(cyl(P['flange_diameter']/2,z0,z1))
    body=body.fuse(cyl(P['pilot_diameter']/2,z1,z1+P['pilot_height']-.4))
    body=body.fuse(cq.Solid.makeCone(P['pilot_diameter']/2,P['pilot_diameter']/2-.4,.4,cq.Vector(0,0,z1+P['pilot_height']-.4)))
    # Counterbore floor preserves the prior 10 mm bolt stack despite thicker deck.
    for x,y in C.mount_holes():
        body=body.cut(cyl(P['mount_bolt_clearance']/2,-40,z1+4,x,y))
        body=body.cut(cyl(P['mount_counterbore_diameter']/2,-40,z0+P['mount_counterbore_depth'],x,y))
    body=body.cut(cyl(P['index_hole_diameter']/2,z1-P['index_hole_depth'],z1+.1,0,25))
    bore=C.cavity(pip,a-.2,b+.2)
    assert body.isValid() and cradle.isValid() and bore.isValid(), 'Invalid precursor solid'
    body=body.clean().cut(bore,tol=1e-5).cut(front_corridor(2),tol=1e-5).clean()
    cradle=cradle.clean().cut(bore,tol=1e-5).clean()
    parts={'reinforced_saddle_PROTOTYPE':body,'wraparound_cradle_PROTOTYPE':cradle,
           'fit_test_upper':coupons[0],'fit_test_lower':coupons[1]}
    report=[export_part(s,name) for name,s in parts.items()]
    ass=cq.Assembly(name='Fidelity mesh harness - reinforced v2')
    for name,col in [('reinforced_saddle_PROTOTYPE',(.03,.4,.46)),('wraparound_cradle_PROTOTYPE',(.95,.38,.12))]:
        ass.add(parts[name],name=name,color=cq.Color(*col))
    ass.export(str(ROOT/'harness_assembly.step'))
    # Extension pads exclude the bands to avoid overlapping silicone thickness.
    e=P['bands_source_z'][-1][1]+1-P['source_axis_origin_z']
    lin=C.band(pip,e,b-1,.1,P['hard_shell_clearance'])
    pads.extend([lin.intersect(box(e,b,-60,P['support_front_limit_y']-1,half,60)),
                 lin.intersect(box(e,b,-60,P['support_front_limit_y']-1,-60,-half))])
    e0=a+1;e1=P['bands_source_z'][0][0]-1-P['source_axis_origin_z']
    tail_lin=C.band(pip,e0,e1,.1,P['hard_shell_clearance'])
    pads.extend([tail_lin.intersect(box(e0,e1,-60,P['support_front_limit_y']-1,half,60)),
                 tail_lin.intersect(box(e0,e1,-60,P['support_front_limit_y']-1,-60,-half))])
    for i,p in enumerate(pads):cq.exporters.export(p,str(A/f'liner_{i}.stl'),tolerance=.06)
    pip.export(A/'pipette_assembly.stl');wm.export(A/'wingman_assembly.stl')
    evidence={'status':'GEOMETRY PROTOTYPE; strength and actual mechanism fit unverified',
              'units':'mm','source_mesh_bounds':source_bounds.tolist(),'scale_applied':1,
              'parts':report,'source_pipette_transform':pt.tolist(),'source_wingman_transform':wt.tolist(),
              'sources':{label:{'path':str(path),'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}
                         for label,path in [('pipette',args.pipette),('wingman',wm_path)]},
              'M6x16_with_1mm_washer_insertion_mm':5,'manufacturer_max_insertion_mm':6.5,
              'nominal_bolt_stack_thickness_mm':10,'physical_strength_verified':False,
              'physical_motion_clearance_verified':False,'load_rating':None}
    (ROOT/'validation.json').write_text(json.dumps(evidence,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
