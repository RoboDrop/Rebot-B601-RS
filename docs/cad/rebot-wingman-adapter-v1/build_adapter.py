"""New adapter geometry; millimeters. No robot or network access.

Requires cadquery-ocp and numpy. Run: python build_adapter.py
Source parameters and evidence are separate from the vendor's simulation CAD.
"""
from pathlib import Path
import hashlib
import json
import math
import struct

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCone, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism
from OCP.GeomAbs import GeomAbs_Circle
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
from OCP.StlAPI import StlAPI_Writer
from OCP.TopAbs import TopAbs_EDGE, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Vec

ROOT = Path(__file__).resolve().parent
P = json.loads((ROOT / 'parameters.json').read_text())
EPS = 0.1


def cylinder(diameter, z, height, xy=(0, 0)):
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*xy, z), gp_Dir(0, 0, 1)), diameter / 2, height).Shape()


def cone(r1, r2, z, height):
    return BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0, 0, z), gp_Dir(0, 0, 1)), r1, r2, height).Shape()


def boolean(operation, a, b):
    tool = operation(a, b)
    tool.Build()
    if not tool.IsDone():
        raise RuntimeError('CAD boolean failed')
    return tool.Shape()


def fuse(a, b):
    return boolean(BRepAlgoAPI_Fuse, a, b)


def cut(a, b):
    return boolean(BRepAlgoAPI_Cut, a, b)


def bolt_centers(pcd, count, start):
    for i in range(count):
        theta = math.radians(start + i * 360 / count)
        yield (pcd / 2 * math.cos(theta), pcd / 2 * math.sin(theta)), theta


def hex_prism(center, across_flats, z, depth, angle):
    # Flat normal points radially, maximizing inner wall at the contact pad.
    radius = across_flats / math.sqrt(3)
    poly = BRepBuilderAPI_MakePolygon()
    for i in range(6):
        a = angle + math.radians(30 + 60 * i)
        poly.Add(gp_Pnt(center[0] + radius * math.cos(a), center[1] + radius * math.sin(a), z))
    poly.Close()
    return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(poly.Wire()).Face(), gp_Vec(0, 0, depth)).Shape()


def rounded_pad(root):
    fillet = BRepFilletAPI_MakeFillet(root)
    edges = TopExp_Explorer(root, TopAbs_EDGE)
    selected = []
    while edges.More():
        edge = TopoDS.Edge_s(edges.Current())
        curve = BRepAdaptor_Curve(edge)
        if curve.GetType() == GeomAbs_Circle:
            circle = curve.Circle()
            if abs(circle.Radius() - P['contact_pad_diameter'] / 2) < 1e-6 and abs(circle.Location().Z() - P['outer_underside_height']) < 1e-6:
                if not any(edge.IsSame(other) for other in selected):
                    fillet.Add(P['pad_root_fillet'], edge)
                    selected.append(edge)
        edges.Next()
    if len(selected) != 1:
        raise RuntimeError(f'Expected one pad shoulder edge, found {len(selected)}')
    fillet.Build()
    if not fillet.IsDone():
        raise RuntimeError('Pad shoulder fillet failed')
    return fillet.Shape()


def wingman_features(shape, height):
    shape = cut(shape, cylinder(P['central_clearance_diameter'], -EPS, height + 2 * EPS))
    for xy, angle in bolt_centers(P['wingman_pcd'], P['wingman_hole_count'], P['wingman_first_angle_deg']):
        shape = cut(shape, cylinder(P['wingman_clearance_diameter'], -EPS, height + 2 * EPS, xy))
    floor = height - P['pilot_recess_depth']
    shape = cut(shape, cylinder(P['pilot_recess_diameter'], floor, P['pilot_recess_depth'] + EPS))
    c = P['pilot_entry_chamfer']
    shape = cut(shape, cone(P['pilot_recess_diameter'] / 2, P['pilot_recess_diameter'] / 2 + c, height - c, c))
    shape = cut(shape, cylinder(P['index_hole_diameter'], height - P['index_hole_depth'], P['index_hole_depth'] + EPS, P['index_hole_xy']))
    return shape


def make_adapter():
    r = P['outer_diameter'] / 2
    b, t, c = P['outer_underside_height'], P['overall_height'], P['outer_edge_chamfer']
    body = cylinder(P['outer_diameter'], b + c, t - b - 2 * c)
    body = fuse(body, cone(r - c, r, b, c))
    body = fuse(body, cone(r, r - c, t - c, c))
    body = fuse(body, cylinder(P['contact_pad_diameter'], 0, b + EPS))
    body = rounded_pad(body)
    body = wingman_features(body, t)
    for xy, angle in bolt_centers(P['wrist_pcd'], P['wrist_hole_count'], P['wrist_first_angle_deg']):
        body = cut(body, cylinder(P['wrist_clearance_diameter'], -EPS, t + 2 * EPS, xy))
        body = cut(body, cylinder(P['wrist_counterbore_diameter'], P['wrist_counterbore_floor'], t - P['wrist_counterbore_floor'] + EPS, xy))
    for xy, angle in bolt_centers(P['wingman_pcd'], P['wingman_hole_count'], P['wingman_first_angle_deg']):
        body = cut(body, hex_prism(xy, P['nut_pocket_across_flats'], b - EPS, P['nut_pocket_depth'] + EPS, angle))
    return body


def make_wrist_coupon():
    body = cylinder(P['contact_pad_diameter'], 0, P['wrist_counterbore_floor'])
    body = cut(body, cylinder(P['central_clearance_diameter'], -EPS, P['wrist_counterbore_floor'] + 2 * EPS))
    for xy, _ in bolt_centers(P['wrist_pcd'], P['wrist_hole_count'], P['wrist_first_angle_deg']):
        body = cut(body, cylinder(P['wrist_clearance_diameter'], -EPS, P['wrist_counterbore_floor'] + 2 * EPS, xy))
    return body


def make_wingman_coupon():
    return wingman_features(cylinder(65, 0, 6), 6)


def export(shape, name):
    if not BRepCheck_Analyzer(shape).IsValid():
        raise RuntimeError(f'{name}: invalid B-rep')
    solids = TopExp_Explorer(shape, TopAbs_SOLID)
    count = 0
    while solids.More():
        count += 1
        solids.Next()
    if count != 1:
        raise RuntimeError(f'{name}: expected one solid, found {count}')
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props)
    writer = STEPControl_Writer()
    if writer.Transfer(shape, STEPControl_AsIs) != IFSelect_RetDone or writer.Write(str(ROOT / (name + '.step'))) != IFSelect_RetDone:
        raise RuntimeError(f'{name}: STEP export failed')
    mesher = BRepMesh_IncrementalMesh(shape, 0.03, False, 0.08, True)
    if not mesher.IsDone():
        raise RuntimeError(f'{name}: meshing failed')
    stl = StlAPI_Writer()
    stl.ASCIIMode = False
    path = ROOT / (name + '.stl')
    if not stl.Write(shape, str(path)):
        raise RuntimeError(f'{name}: STL export failed')
    data = path.read_bytes()
    n = struct.unpack_from('<I', data, 80)[0]
    if len(data) != 84 + 50 * n or n == 0:
        raise RuntimeError('Invalid binary STL')
    dtype = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])
    vertices = np.frombuffer(data, dtype=dtype, offset=84, count=n)['vertices'].astype(float)
    if not np.isfinite(vertices).all():
        raise RuntimeError('Nonfinite mesh coordinate')
    unique, inverse = np.unique(np.round(vertices.reshape(-1, 3), 5), axis=0, return_inverse=True)
    faces = inverse.reshape(-1, 3)
    edges = np.sort(np.vstack([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]]), axis=1)
    _, edge_counts = np.unique(edges, axis=0, return_counts=True)
    bad = int(np.sum(edge_counts != 2))
    if bad:
        raise RuntimeError(f'{name}: mesh has {bad} nonmanifold/boundary edges at 0.00001 mm merge')
    return {'name': name, 'cad_valid': True, 'solids': count, 'closed_manifold_mesh': True,
            'triangles': n, 'volume_mm3': props.Mass(),
            'pla_mass_g_at_1_24_g_cm3_solid': props.Mass() / 1000 * 1.24,
            'bounds_mm': [vertices.min(axis=(0, 1)).tolist(), vertices.max(axis=(0, 1)).tolist()],
            'sha256_stl': hashlib.sha256(data).hexdigest()}


def main():
    wrist_insertion = P['wrist_screw_length_under_head'] - P['wrist_counterbore_floor'] - P['wrist_washer_thickness']
    assert 3 <= wrist_insertion <= P['wrist_max_blind_thread_depth'] - 1
    results = [export(make_adapter(), 'rebot_wingman_adapter_v1_PROTOTYPE'),
               export(make_wrist_coupon(), 'fit_coupon_RS00_wrist'),
               export(make_wingman_coupon(), 'fit_coupon_WINGMAN')]
    info = {'status': 'GEOMETRY CHECKED; PHYSICAL FIT AND STRENGTH UNVERIFIED',
            'units': 'mm', 'models': results,
            'nominal_M3_thread_engagement_mm': wrist_insertion,
            'nominal_M6_tip_z_mm': P['overall_height'] - (P['wingman_screw_length_including_head'] - P['wingman_approx_screw_length_consumed']),
            'wrist_screw_head_top_z_mm': P['wrist_counterbore_floor'] + P['wrist_washer_thickness'] + 3.0,
            'wingman_pilot_bottom_z_mm': P['overall_height'] - 2.5,
            'mesh_linear_deflection_mm': 0.03, 'mesh_angular_deflection_radians': 0.08,
            'payload_rating': None, 'structural_analysis_or_load_test_performed': False}
    (ROOT / 'validation.json').write_text(json.dumps(info, indent=2) + '\n')
    print(json.dumps(info, indent=2))


if __name__ == '__main__':
    main()
