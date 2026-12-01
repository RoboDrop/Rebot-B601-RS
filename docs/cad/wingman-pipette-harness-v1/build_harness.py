"""Offline accessory CAD; never imports the robot application or accesses hardware.

Requires cadquery 2.8, trimesh 5, numpy, scipy, shapely, manifold3d.
The supplier tool changer remains an unmodified reference, never a printed part.
"""
from pathlib import Path
import argparse
import hashlib
import json
import math

import cadquery as cq
import numpy as np
import trimesh
from shapely.geometry import LineString, MultiPoint

ROOT = Path(__file__).resolve().parent
REPO = ROOT.parents[2]
P = json.loads((ROOT / 'parameters.json').read_text())


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1-x0, y1-y0, z1-z0, cq.Vector(x0, y0, z0))


def cyl(r, z0, z1, x=0, y=0):
    return cq.Solid.makeCylinder(r, z1-z0, cq.Vector(x, y, z0))


def transform_matrices():
    pipette = np.array([[0, 0, 1, -P['pipette_origin_from_nozzle']],
                        [0, 1, 0, P['pipette_front_coordinate_shift']],
                        [-1, 0, 0, 0], [0, 0, 0, 1]], dtype=float)
    # Source +Y is away from its tool mounting face; source -Z becomes +Y.
    a = math.radians(P['wingman_rotation_deg'])
    r = np.array([[math.cos(a), -math.sin(a), 0],
                  [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    source_axes = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
    wingman = np.eye(4)
    wingman[:3, :3] = r @ source_axes
    wingman[:3, 3] = -wingman[:3, :3] @ np.array(P['wingman_source_center'])
    wingman[2, 3] += P['flange_bottom_z'] + P['flange_thickness']
    return pipette, wingman


def section_polygon(mesh, x):
    section = mesh.section(plane_origin=[x, 0, 0], plane_normal=[1, 0, 0])
    if section is None:
        raise ValueError(f'Missing pipette section at {x}')
    return MultiPoint(section.vertices[:, 1:]).convex_hull


def wire(poly, x, offset):
    # Convex hull ignores tiny scan dents; true planar buffer adds soft-liner space.
    # Sampling has a small chord error, measured again against the full mesh.
    outline = poly.buffer(offset, quad_segs=24)
    pts = []
    for theta in np.linspace(0, 2*math.pi, P['section_vertices'], endpoint=False):
        d = np.array([math.cos(theta), math.sin(theta)])
        hit = outline.boundary.intersection(LineString([(0, 0), tuple(d*100)]))
        if hit.geom_type != 'Point':
            raise ValueError('Section is not star-shaped about assembly axis')
        pts.append(cq.Vector(x, hit.x, hit.y))
    return cq.Wire.makePolygon(pts, close=True)


def band(mesh, low, high, inner, outer):
    xs = np.linspace(low, high, round((high-low)/P['section_step'])+1)
    polys = [section_polygon(mesh, x) for x in xs]
    outside = cq.Solid.makeLoft([wire(p, x, outer) for p, x in zip(polys, xs)], ruled=True)
    inside = cq.Solid.makeLoft([wire(p, x, inner) for p, x in zip(polys, xs)], ruled=True)
    return outside.cut(inside).clean()


def cavity(mesh, low, high, offset=None):
    xs = np.linspace(low, high, round((high-low)/P['section_step'])+1)
    if offset is None:
        offset = P['hard_shell_clearance']
    return cq.Solid.makeLoft([wire(section_polygon(mesh,x),x,offset)
                             for x in xs], ruled=True)


def hex_socket(x, y, z0, z1):
    r = P['clamp_nut_across_flats']/math.sqrt(3)
    pts = [cq.Vector(x+r*math.cos(i*math.pi/3+math.pi/6), y+r*math.sin(i*math.pi/3+math.pi/6), z0) for i in range(6)]
    return cq.Solid.extrudeLinear(cq.Wire.makePolygon(pts, close=True), [], cq.Vector(0, 0, z1-z0))


def mount_holes():
    for deg in [45,135,225,315]:
        theta=math.radians(deg+P['wingman_rotation_deg'])
        yield P['mount_bolt_circle']/2*math.cos(theta), P['mount_bolt_circle']/2*math.sin(theta)


def export(solid, name):
    assert solid.isValid(), name
    assert len(solid.Solids()) == 1, (name, len(solid.Solids()))
    cq.exporters.export(solid, str(ROOT / f'{name}.step'))
    cq.exporters.export(solid, str(ROOT / f'{name}.stl'), tolerance=.04, angularTolerance=.12)
    mesh = trimesh.load_mesh(ROOT / f'{name}.stl')
    assert mesh.is_watertight and mesh.is_winding_consistent and mesh.volume > 0, name
    assert len(mesh.split()) == 1, name
    return {'name': name, 'valid_cad': True, 'solids': 1, 'watertight': True,
            'consistent_winding': True, 'volume_mm3': solid.Volume(),
            'bounds_mm': mesh.bounds.tolist(), 'triangles': len(mesh.faces)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pipette', type=Path, default=Path('/Users/neilson/Documents/Codex/2026-11-15/thi/outputs/best_estimate_pipette_v2_symmetric_mm.stl'))
    parser.add_argument('--wingman', type=Path, default=ROOT.parent/'triplea-wingman/stl/WM1-P-02-01-01_tool-side.stl')
    parser.add_argument('--analysis-dir', type=Path, default=REPO/'.runtime/analysis/pipette-harness-v1')
    args = parser.parse_args()
    args.analysis_dir.mkdir(parents=True, exist_ok=True)
    pipette = trimesh.load_mesh(args.pipette)
    wingman = trimesh.load_mesh(args.wingman)
    pt, wt = transform_matrices()
    pipette.apply_transform(pt)
    wingman.apply_transform(wt)
    parts, caps, pads = {}, [], []
    uppers, outer_uppers, outer_lowers = [], [], []
    profile_report = []
    halfgap = P['split_gap']/2
    for n, (lo, hi) in enumerate(P['bands_from_nozzle'], 1):
        a, b = lo-P['pipette_origin_from_nozzle'], hi-P['pipette_origin_from_nozzle']
        # Cut the bore only ONCE after fusing the ears. Re-cutting near-coincident
        # loft faces can leave uncaught Boolean remnants at the ear roots.
        ring = cavity(pipette, a, b, P['hard_shell_clearance']+P['shell_wall'])
        upper = ring.intersect(box(a-1,b+1,-60,60,halfgap,60))
        lower = ring.intersect(box(a-1,b+1,-60,60,-60,-halfgap))
        x = (a+b)/2
        for sign in [-1,1]:
            y0,y1 = sorted([sign*16, sign*P['ear_outer_y']])
            upper = upper.fuse(box(a,b,y0,y1,halfgap,11.5))
            lower = lower.fuse(box(a,b,y0,y1,-11.5,-halfgap))
            y = sign*P['clamp_bolt_y']
            hole = cyl(P['clamp_bolt_clearance']/2,-25,25,x,y)
            upper = upper.cut(hole).cut(hex_socket(x,y,8,11.7))
            lower = lower.cut(hole)
        outer_uppers.append(upper)
        outer_lowers.append(lower)
        # Separate fit-test half; final assembly is bored once after rail fusion.
        bore = cavity(pipette,a-.1,b+.1)
        upper = upper.cut(bore).clean()
        lower = lower.cut(bore).clean()
        uppers.append(upper)
        caps.append(lower)
        # Visual silicone envelopes only, excluded from printed parts.
        liner = band(pipette,a+1,b-1,.05,P['hard_shell_clearance'])
        pads.extend([liner.intersect(box(a,b,-60,60,2.5,60)),
                     liner.intersect(box(a,b,-60,60,-60,-2.5))])
        poly = section_polygon(pipette, x)
        profile_report.append({'band':n,'from_nozzle_mm':[lo,hi],
                               'mid_section_bounds_yz_mm':list(poly.bounds),
                               'approx_half_liner_length_mm':poly.length/2-5})
    side_a,side_b=[v-P['pipette_origin_from_nozzle'] for v in P['side_support_from_nozzle']]
    sy0,sy1=P['side_support_y']
    side_outer=cavity(pipette,side_a,side_b,P['hard_shell_clearance']+P['side_support_wall'])
    upper_side=side_outer.intersect(box(side_a-1,side_b+1,sy0,sy1,halfgap,60))
    lower_side=side_outer.intersect(box(side_a-1,side_b+1,sy0,sy1,-60,-halfgap))
    body = outer_uppers[0].fuse(outer_uppers[1]).fuse(upper_side)
    lower_cradle=outer_lowers[0].fuse(outer_lowers[1]).fuse(lower_side)
    # Wide continuous spine joins both bands to the flange; no hollow struts.
    z0 = P['flange_bottom_z']; z1 = z0+P['flange_thickness']
    body = body.fuse(box(-12,12,-7,7,20,z0+1))
    body = body.fuse(cyl(P['flange_diameter']/2,z0,z1))
    # Male pilot fits the tool-side FEMALE recess; not the robot-side interface.
    body = body.fuse(cyl(P['pilot_diameter']/2,z1,z1+P['pilot_height']-.4))
    body = body.fuse(cq.Solid.makeCone(P['pilot_diameter']/2,P['pilot_diameter']/2-.4,.4,cq.Vector(0,0,z1+P['pilot_height']-.4)))
    for x,y in mount_holes():
        body = body.cut(cyl(P['mount_bolt_clearance']/2,z0-1,z1+4,x,y))
    angle=math.radians(P['wingman_rotation_deg'])
    body = body.cut(cyl(P['index_hole_diameter']/2,z1-P['index_hole_depth'],z1+1,-25*math.sin(angle),25*math.cos(angle)))
    long_bore=cavity(pipette,side_a-.1,side_b+.1)
    body = body.cut(long_bore).clean()
    lower_cradle = lower_cradle.cut(long_bore).clean()
    parts = {'saddle_PROTOTYPE':body, 'lower_cradle_PROTOTYPE':lower_cradle}
    # Extension pads do not overlap the band liners: no double-thickness stack.
    ext_a=P['bands_from_nozzle'][-1][1]+1-P['pipette_origin_from_nozzle']
    extension_liner=band(pipette,ext_a,side_b-1,.05,P['hard_shell_clearance'])
    pads.extend([extension_liner.intersect(box(ext_a,side_b,sy0+1,sy1-1,halfgap,60)),
                 extension_liner.intersect(box(ext_a,side_b,sy0+1,sy1-1,-60,-halfgap))])
    # One complete band checks the profile, liner, screw holes and nut traps.
    parts['fit_test_upper'] = uppers[0].clean()
    parts['fit_test_lower'] = caps[0].clean()
    reports = [export(shape,name) for name,shape in parts.items()]
    assembly = cq.Assembly(name='Pipette harness ONLY - nominal 3 mm jaw gaps')
    for name in ['saddle_PROTOTYPE','lower_cradle_PROTOTYPE']:
        assembly.add(parts[name],name=name,color=cq.Color(.1,.55,.63) if name.startswith('saddle') else cq.Color(.95,.56,.18))
    assembly.export(str(ROOT/'harness_assembly.step'))
    # Remove only this builder's superseded, unissued separate-cap exports.
    for name in ['cap_1_PROTOTYPE','cap_2_PROTOTYPE']:
        for suffix in ['.step','.stl']:
            (ROOT/(name+suffix)).unlink(missing_ok=True)
    # Render-only intermediates stay out of the source tree.
    for n,pad in enumerate(pads):
        cq.exporters.export(pad,str(args.analysis_dir/f'liner_{n}.stl'),tolerance=.06)
    pipette.export(args.analysis_dir/'pipette_assembly.stl')
    wingman.export(args.analysis_dir/'wingman_assembly.stl')
    check={'status':'PROTOTYPE; physical fit, grip strength, and docking unverified',
           'units':'mm','parts':reports,'profiles':profile_report,
           'pipette_transform':pt.tolist(),'wingman_transform':wt.tolist(),
           'sources':{label:{'path':str(path),'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}
                      for label,path in [('pipette',args.pipette),('wingman',args.wingman)]},
           'mating_face_z_mm':z1,'pipette_axis_parallel_to_mating_face':True,
           'mount_screw_M6x16_with_1mm_washer_engagement_mm':5,
           'manufacturer_max_mount_screw_insertion_mm':6.5,
           'load_rating':None,'physical_tests_performed':False}
    (ROOT/'validation.json').write_text(json.dumps(check,indent=2)+'\n')
    print(json.dumps({'parts':reports,'profiles':profile_report},indent=2))


if __name__=='__main__':
    main()
