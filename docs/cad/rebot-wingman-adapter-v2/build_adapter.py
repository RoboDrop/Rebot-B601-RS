"""Independent keyed adapter geometry, millimeters; no hardware/network access.

Reuses v1's general OCC primitives/export checks, not its motor-mount design.
Requires cadquery-ocp and numpy; run from the project checkout.
"""
from pathlib import Path
import importlib.util
import json
import math

from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf

ROOT = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('adapter_common', ROOT.parent / 'rebot-wingman-adapter-v1/build_adapter.py')
C = importlib.util.module_from_spec(spec)
spec.loader.exec_module(C)
P = json.loads((ROOT / 'parameters.json').read_text())
C.ROOT, C.P = ROOT, P
EPS = 0.1


def radial_box(r0, r1, width, z, height, angle):
    shape = BRepPrimAPI_MakeBox(gp_Pnt(r0, -width / 2, z), r1 - r0, width, height).Shape()
    tr = gp_Trsf()
    tr.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), angle)
    return BRepBuilderAPI_Transform(shape, tr, True).Shape()


def radial_cylinder(diameter, r0, r1, z, angle):
    direction = gp_Dir(math.cos(angle), math.sin(angle), 0)
    point = gp_Pnt(r0 * math.cos(angle), r0 * math.sin(angle), z)
    return BRepPrimAPI_MakeCylinder(gp_Ax2(point, direction), diameter / 2, r1 - r0).Shape()


def socket_tool():
    tool = C.cylinder(P['socket_diameter'], -EPS, P['socket_depth'] + EPS)
    # Clear the wider motor output disk behind the retained connector.
    tool = C.fuse(tool, C.cylinder(P['socket_mouth_relief_diameter'], -EPS,
                                  P['socket_mouth_relief_depth'] + EPS))
    for degrees, width in [(90, P['socket_narrow_key_width']),
                           (270, P['socket_narrow_key_width']),
                           (0, P['socket_wide_key_width'])]:
        tool = C.fuse(tool, radial_box(0, P['socket_key_outer_radius'], width,
                                      -EPS, P['socket_depth'] + EPS, math.radians(degrees)))
    return tool


def connector_features(body, height):
    body = C.cut(body, socket_tool())
    body = C.cut(body, C.cylinder(P['central_clearance_diameter'], -EPS, height + 2 * EPS))
    for degrees in P['connector_screw_angles_deg']:
        a = math.radians(degrees)
        z = P['connector_screw_axis_z']
        seat = P['connector_head_seat_radius']
        outside = P['contact_pad_diameter'] / 2 + 2
        body = C.cut(body, radial_cylinder(P['connector_screw_clearance'], 0, outside, z, a))
        body = C.cut(body, radial_cylinder(P['connector_head_recess_diameter'], seat, outside, z, a))
        # An intentional rear-open U recess avoids a tangent, zero-thickness skin.
        body = C.cut(body, radial_box(seat, outside, P['connector_head_recess_diameter'],
                                     -EPS, z + EPS, a))
    return body


def wingman_features(body):
    b, t = P['outer_underside_height'], P['overall_height']
    floor, roof = P['nut_tunnel_floor'], P['nut_tunnel_roof']
    for xy, a in C.bolt_centers(P['wingman_pcd'], P['wingman_hole_count'], P['wingman_first_angle_deg']):
        # These holes end at the flange underside, preserving the receiver barrel.
        body = C.cut(body, C.cylinder(P['wingman_clearance_diameter'], b, t - b + EPS, xy))
        # Radial vertices keep the hex flats parallel to the insertion tunnel.
        pocket = C.hex_prism(xy, P['nut_pocket_across_flats'], floor, roof - floor, a - math.pi / 6)
        tunnel = radial_box(P['wingman_pcd'] / 2, P['outer_diameter'] / 2 + 2,
                            P['nut_pocket_across_flats'], floor, roof - floor, a)
        body = C.cut(body, C.fuse(pocket, tunnel))
    body = C.cut(body, C.cylinder(P['pilot_recess_diameter'], t - P['pilot_recess_depth'], P['pilot_recess_depth'] + EPS))
    c = P['pilot_entry_chamfer']
    body = C.cut(body, C.cone(P['pilot_recess_diameter'] / 2, P['pilot_recess_diameter'] / 2 + c, t - c, c))
    return C.cut(body, C.cylinder(P['index_hole_diameter'], t - P['index_hole_depth'], P['index_hole_depth'] + EPS, P['index_hole_xy']))


def make_adapter():
    r = P['outer_diameter'] / 2
    b, t, c = P['outer_underside_height'], P['overall_height'], P['outer_edge_chamfer']
    body = C.cylinder(P['outer_diameter'], b + c, t - b - 2 * c)
    body = C.fuse(body, C.cone(r - c, r, b, c))
    body = C.fuse(body, C.cone(r, r - c, t - c, c))
    body = C.fuse(body, C.cylinder(P['contact_pad_diameter'], 0, b + EPS))
    body = C.rounded_pad(body)
    return wingman_features(connector_features(body, t))


def make_fit_test():
    return connector_features(C.cylinder(P['contact_pad_diameter'], 0, P['fit_test_height']), P['fit_test_height'])


def main():
    models = [C.export(make_adapter(), 'rebot_wingman_adapter_v2_PROTOTYPE'),
              C.export(make_fit_test(), 'connector_fit_test')]
    engagement = P['connector_screw_length'] - (P['connector_head_seat_radius'] + P['connector_washer_thickness'] - P['connector_thread_entry_radius'])
    tip = P['overall_height'] - (P['wingman_screw_length_including_head'] - P['wingman_approx_screw_length_consumed'])
    nut_bottom = P['nut_tunnel_roof'] - P['nut_nominal_thickness']
    assert engagement > 0 and P['outer_underside_height'] < tip < nut_bottom
    info = {'status': 'GEOMETRY CHECKED; PHYSICAL FIT AND STRENGTH UNVERIFIED',
            'units': 'mm', 'models': models,
            'retained_arm_part': '2-M6-ROTOR; leave its motor mounting screws untouched',
            'replaced_part': '2-M7-STATOR receiver; remove intact with gripper/motor assembly',
            'nominal_radial_M3_engagement_mm': engagement,
            'nominal_M6_tip_local_z_mm': tip,
            'nominal_seated_nut_bottom_local_z_mm': nut_bottom,
            'M6_projection_beyond_nut_mm': nut_bottom - tip,
            'installed_socket_floor_wrist_z_mm': P['socket_depth'] + P['installed_rear_z'],
            'installed_radial_screw_axes_wrist_z_mm': P['connector_screw_axis_z'] + P['installed_rear_z'],
            'installed_WINGMAN_plane_wrist_z_mm': P['overall_height'] + P['installed_rear_z'],
            'payload_rating': None, 'structural_analysis_or_load_test_performed': False}
    (ROOT / 'validation.json').write_text(json.dumps(info, indent=2) + '\n')
    print(json.dumps(info, indent=2))


if __name__ == '__main__':
    main()
