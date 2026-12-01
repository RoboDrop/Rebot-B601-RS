"""Promote the reviewed v2 CAD into runtime assets; no CAD/runtime dependency.

STLs are converted from mm to the existing link6 frame in meters. Collision
hulls enclose the full source surfaces (no decimation or inward offsets).
Run with scripts/python.sh; design originals stay in docs/cad.
"""
from pathlib import Path
import hashlib
import json
import shutil
import struct
import xml.etree.ElementTree as ET
import argparse
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import ConvexHull

ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / 'public/robot/tools/wingman'
DTYPE = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])


def read(path):
    return np.frombuffer(path.read_bytes()[84:], dtype=DTYPE)['vertices'].astype(float)


def write(path, triangles):
    data = np.zeros(len(triangles), dtype=DTYPE)
    data['vertices'] = triangles
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    data['normal'] = normals / np.maximum(np.linalg.norm(normals, axis=1)[:, None], 1e-30)
    path.write_bytes(b'Wingman v2 runtime geometry; see manifest.json and licenses'.ljust(80, b'\0') + struct.pack('<I', len(data)) + data.tobytes())


def shells(triangles):
    vertices, faces = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
    faces = faces.reshape(-1, 3)
    edges = np.vstack([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
    graph = coo_matrix((np.ones(len(edges)), (edges[:, 0], edges[:, 1])), shape=(len(vertices),) * 2)
    count, labels = connected_components(graph, directed=False)
    return [vertices[faces[labels[faces[:, 0]] == i]] for i in range(count)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--attachments', action='store_true', help='Build removable tools without changing the commissioned robot-side assets')
    parser.add_argument('--reconcile-pipette', action='store_true', help='Offline CAD: rebuild the pipette lower union before promoting attachments (requires isolated trimesh/manifold environment)')
    args = parser.parse_args()
    if args.reconcile_pipette:
        reconcile_pipette()
    if args.attachments or args.reconcile_pipette:
        build_attachments()
        return
    DEST.mkdir(parents=True, exist_ok=True)
    alignment_path = ROOT / 'docs/hardware/wingman-mount-alignment.json'
    alignment = json.loads(alignment_path.read_text())
    yaw = alignment['assembly_yaw_rad']
    c, s = np.cos(yaw), np.sin(yaw)
    rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    sources = {
        'rotor': ROOT / 'public/robot/meshes/shared/link6.STL',
        'adapter': ROOT / 'docs/cad/rebot-wingman-adapter-v2/rebot_wingman_adapter_v2_PROTOTYPE.stl',
        'robot_side': ROOT / 'docs/cad/triplea-wingman/stl/WM1-P-01-01-01_robot-side.stl',
    }
    pieces = shells(read(sources['rotor']))
    # Retained keyed 2-M6-ROTOR reaches z=6 mm; the removed receiver reaches 9 mm.
    rotor = [s for s in pieces if np.isclose(s[:, :, 2].max(), .006, atol=1e-7)]
    assert len(rotor) == 1 and len(pieces) == 2
    adapter = read(sources['adapter']) / 1000
    adapter[:, :, 2] -= .0002
    raw = read(sources['robot_side'])
    center = np.array([-1.7655282967567456, 11.745115870779284, -.2636924750705305])
    wingman = (raw - center) @ np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
    # Preserve changer-to-adapter CAD indexing; the common output alignment
    # below rotates the rotor, adapter and changer together.
    wingman /= 1000
    wingman[:, :, 2] += .022
    assembly = ET.Element('robot', name='wingman_assembly')
    link = ET.SubElement(assembly, 'link', name='link6')
    manifest = {'tool': 'wingman', 'adapter_version': 2, 'units': 'm',
                'robot_side_rotation_relative_adapter_deg': 0,
                'assembly_yaw_rad': yaw,
                'alignment_evidence': str(alignment_path.relative_to(ROOT)),
                'pneumatic_port_direction_link6': (rotation @ [0, -1, 0]).tolist(),
                'mounting_note': 'Rotor, adapter and changer share a photo-based fixed alignment to link6; their CAD screw/key/dowel fit is unchanged. Whole-wrist turns remain joint6 motion.',
                'tcp': {'link': 'wingman_tcp', 'xyz': [0, 0, .046], 'rpy': [0, 0, yaw],
                        'description': 'Nominal robot-side coupling face center, +Z outward'},
                'notes': ['J7 motor, gripper and 2-M7-STATOR removed; 2-M6-ROTOR retained.',
                          'Bare mechanical robot side only; no tool-side plate, electrical module, cable or payload.',
                          'Adapter is the unqualified PLA fit-check prototype; no inertial/load rating claimed.',
                          'Conservative convex collision hulls enclose all source triangles.'],
                'sources': {}, 'parts': {}}
    colors = {'rotor': '.72 .76 .73 1', 'adapter': '.725 .835 .118 1', 'robot_side': '.35 .38 .40 1'}
    for name, triangles in [('rotor', rotor[0]), ('adapter', adapter), ('robot_side', wingman)]:
        triangles = triangles @ rotation.T
        manifest['sources'][name] = {'path': str(sources[name].relative_to(ROOT)),
                                    'sha256': hashlib.sha256(sources[name].read_bytes()).hexdigest()}
        write(DEST / (name + '.stl'), triangles)
        visual = ET.SubElement(link, 'visual')
        ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh', filename=f'../tools/wingman/{name}.stl')
        ET.SubElement(ET.SubElement(visual, 'material', name='wingman_' + name), 'color', rgba=colors[name])
        # One hull per rigid component is conservative for external collision.
        points = np.unique(triangles.reshape(-1, 3), axis=0)
        hull = ConvexHull(points)
        out = points[hull.simplices].copy()
        normals = np.cross(out[:, 1] - out[:, 0], out[:, 2] - out[:, 0])
        flip = np.sum(normals * hull.equations[:, :3], axis=1) < 0
        out[flip] = out[flip][:, [0, 2, 1]]
        write(DEST / (name + '_collision.stl'), out)
        col = ET.SubElement(link, 'collision')
        ET.SubElement(ET.SubElement(col, 'geometry'), 'mesh', filename=f'../tools/wingman/{name}_collision.stl')
        manifest['parts'][name] = {'bounds_m': [points.min(0).tolist(), points.max(0).tolist()],
                                   'visual_triangles': len(triangles), 'collision_triangles': len(out)}
    ET.SubElement(assembly, 'link', name='wingman_tcp')
    joint = ET.SubElement(assembly, 'joint', name='wingman_tcp_fixed', type='fixed')
    ET.SubElement(joint, 'parent', link='link6')
    ET.SubElement(joint, 'child', link='wingman_tcp')
    ET.SubElement(joint, 'origin', xyz='0 0 0.046', rpy=f'0 0 {yaw:.16g}')
    ET.indent(assembly)
    ET.ElementTree(assembly).write(DEST / 'assembly.urdf', encoding='unicode')
    # Browser mesh URLs change whenever rendered/collision geometry changes.
    manifest['geometry_revision'] = hashlib.sha256(b''.join(
        p.read_bytes() for p in sorted(DEST.iterdir()) if p.suffix in ('.stl', '.urdf')
    )).hexdigest()
    (DEST / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    shutil.copyfile(ROOT / 'docs/cad/triplea-wingman/Licensing and limitations of use.txt', DEST / 'WINGMAN-LICENSE.txt')
    shutil.copyfile(ROOT / 'docs/cad/rebot-wingman-adapter-v1/references/Rebot-source-LICENSE', DEST / 'REBOT-LICENSE.txt')
    print(json.dumps(manifest['parts'], indent=2))


def reconcile_pipette():
    """Offline-only CAD composition; never imported by the controller."""
    import trimesh
    folder = ROOT / 'docs/cad/pipette-completed-v1'
    registration = json.loads((folder / 'registration.json').read_text())
    meshes = {}
    for name, source in registration['sources'].items():
        path = ROOT / source['path']
        if hashlib.sha256(path.read_bytes()).hexdigest() != source['sha256']:
            raise ValueError('Pipette source changed; review registration before rebuilding: ' + str(path))
        meshes[name] = trimesh.load_mesh(path)
    reference = meshes['lower_reference']
    transform = np.array(registration['reference_to_fidelity_mm'])
    if (not np.allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3), atol=1e-10)
            or not np.isclose(np.linalg.det(transform[:3, :3]), 1)):
        raise ValueError('Pipette registration must preserve scale and handedness')
    reference.apply_transform(transform)
    cutoff = registration['keep_reference_below_fidelity_z_mm']
    lower = trimesh.intersections.slice_mesh_plane(reference, [0, 0, -1], [0, 0, cutoff], cap=True)
    result = trimesh.boolean.union([meshes['upper'], lower], engine='manifold')
    if not result.is_volume or len(result.split()) != 1:
        raise ValueError('Completed pipette must be one closed, consistently wound solid')
    # Check both authoritative regions against the final Boolean surface.
    regions = {'upper': meshes['upper'].vertices[meshes['upper'].vertices[:, 2] > cutoff],
               'lower': reference.vertices[reference.vertices[:, 2] < meshes['upper'].bounds[0, 2]]}
    validation = {}
    for name, points in regions.items():
        distances = np.concatenate([trimesh.proximity.closest_point(result, batch)[1]
                                   for batch in np.array_split(points, max(1, len(points)//1000))])
        error = float(distances.max())
        if error > .00005:
            raise ValueError(f'Pipette {name} source surface changed by {error} mm')
        validation[name] = {'vertices_checked': len(points), 'max_surface_deviation_mm': error}
    intersections = {}
    for filename in ('reinforced_saddle_PROTOTYPE.stl', 'wraparound_cradle_PROTOTYPE.stl'):
        part = trimesh.load_mesh(ROOT/'docs/cad/wingman-pipette-harness-v2'/filename)
        part.vertices = part.vertices[:, [1, 2, 0]] + [1, .7, 39]
        intersection = trimesh.boolean.intersection([result, part], engine='manifold')
        volume = float(intersection.volume) if len(intersection.faces) else 0.
        if volume > 1e-6:
            raise ValueError(f'Completed pipette intersects {filename}: {volume} mm³')
        intersections[filename] = volume
    # Source Z=0 is the bare nozzle end of the supplied symmetric reference.
    tip = transform[:3, 3].tolist()
    output = folder / 'fidelity_with_v2_lower_mm.stl'
    result.export(output)
    evidence = {'sources': registration['sources'],
                'registration_sha256': hashlib.sha256((folder/'registration.json').read_bytes()).hexdigest(),
                'mesh_sha256': hashlib.sha256(output.read_bytes()).hexdigest(),
                'triangles': len(result.faces), 'watertight': bool(result.is_watertight),
                'connected_solids': 1, 'bounds_mm': result.bounds.tolist(),
                'bare_nozzle_fidelity_mm': tip,
                'source_surface_checks': validation, 'harness_intersection_mm3': intersections,
                'method': registration['composition'], 'limitations': registration['limitations']}
    (folder/'manifest.json').write_text(json.dumps(evidence, indent=2)+'\n')


def build_attachments():
    """All meshes expressed in the existing wingman_tcp coupling reference.

    The supplier's installed stack is 30 mm, not the sum of the separate
    bounding boxes. Robot mount is 24 mm behind the legacy TCP, so the tool
    mounting face is +6 mm from it. Supplier source axes preserve
    the common air-port direction. No encoder or arm transform is changed.
    """
    dest = DEST / 'attachments'
    dest.mkdir(parents=True, exist_ok=True)
    cad = ROOT / 'docs/cad'
    harness = cad / 'wingman-pipette-harness-v2'
    completed = cad / 'pipette-completed-v1'
    pipette_evidence = json.loads((completed / 'manifest.json').read_text())
    params = json.loads((harness / 'parameters.json').read_text())
    center = np.array(params['wingman_source_center'])
    side_axes = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0.]])
    harness_axes = np.diag([1., -1., -1.])
    sources = {
        'tool_side': cad / 'triplea-wingman/stl/WM1-P-02-01-01_tool-side.stl',
        'holder': cad / 'triplea-wingman/stl/WM1-P-03-01_tool-holder.stl',
        'saddle': harness / 'reinforced_saddle_PROTOTYPE.stl',
        'cradle': harness / 'wraparound_cradle_PROTOTYPE.stl',
        'pipette': completed / 'fidelity_with_v2_lower_mm.stl',
    }
    parts = {}
    for name, path in sources.items():
        triangles = read(path)
        if name == 'pipette' and hashlib.sha256(path.read_bytes()).hexdigest() != pipette_evidence['mesh_sha256']:
            raise ValueError('Completed pipette changed; rebuild its reconciliation manifest')
        if name == 'tool_side':
            triangles = (triangles - center) @ side_axes.T + [0, 0, 6]
        elif name == 'holder':
            # Nominal holder datum is explicit and reviewable in the manifest.
            triangles = (triangles - [-8.827640533447, 3.62055385, -27.5]) @ side_axes.T + [0, 0, -9]
        else:
            if name == 'pipette':
                triangles = triangles[:, :, [2, 0, 1]] - [params['source_axis_origin_z'], params['source_front_origin_x'], params['source_side_origin_y']]
            triangles = triangles @ harness_axes.T + [0, 0, 6 + params['flange_bottom_z'] + params['flange_thickness']]
        triangles /= 1000
        write(dest / f'{name}.stl', triangles)
        # Partition by triangle centroid, then enclose every triangle's three
        # vertices in its cell hull. This cannot cut through source surfaces,
        # unlike mesh decimation. Local hulls retain the holder's open fork.
        cells = np.floor(triangles.mean(axis=1) / .008).astype(int)
        _, groups = np.unique(cells, axis=0, return_inverse=True)
        collision_files = []
        for index in range(groups.max()+1):
            vertices = np.unique(triangles[groups == index].reshape(-1, 3), axis=0)
            # Planar cells need thickness for a valid Bullet convex solid.
            # A 1 micron outward enclosure is below source tessellation accuracy.
            vertices = np.concatenate([vertices + offset for offset in
                (np.eye(3)*1e-6).tolist() + (-np.eye(3)*1e-6).tolist()])
            hull = ConvexHull(vertices)
            hull_triangles = vertices[hull.simplices].copy()
            normals = np.cross(hull_triangles[:, 1]-hull_triangles[:, 0], hull_triangles[:, 2]-hull_triangles[:, 0])
            flip = np.sum(normals*hull.equations[:, :3], axis=1) < 0
            hull_triangles[flip] = hull_triangles[flip][:, [0, 2, 1]]
            filename = f'{name}_collision_{index}.stl'
            write(dest / filename, hull_triangles)
            collision_files.append(filename)
        points = triangles.reshape(-1, 3)
        parts[name] = {'mesh': f'{name}.stl', 'source': str(path.relative_to(ROOT)),
                       'source_sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
                       'visual_sha256': hashlib.sha256((dest / f'{name}.stl').read_bytes()).hexdigest(),
                       'collision_sha256': hashlib.sha256(b''.join((dest / f).read_bytes() for f in collision_files)).hexdigest(),
                       'bounds_m': [points.min(0).tolist(), points.max(0).tolist()],
                       'triangles': len(triangles), 'collision_files': collision_files}
        if name == 'pipette':
            parts[name]['reconciliation'] = pipette_evidence
        # Remove only superseded generated pieces of this part. A shorter rebuild
        # must not leave old collision geometry in the runtime asset directory.
        for obsolete in dest.glob(f'{name}_collision_*.stl'):
            if obsolete.name not in collision_files:
                obsolete.unlink()
    tip = np.array(pipette_evidence['bare_nozzle_fidelity_mm'])[[2, 0, 1]] - [params['source_axis_origin_z'], params['source_front_origin_x'], params['source_side_origin_y']]
    tip = (harness_axes @ tip + [0, 0, 6 + params['flange_bottom_z'] + params['flange_thickness']]) / 1000
    catalogue = {'schema': 1, 'frame': 'wingman_tcp', 'units': 'm, kg, kg m²',
        'source': 'TripleA WINGMAN datasheet V5.0, E-3 (30 mm assembled stack) and E-7; supplier STEP and harness v2 parameters.',
        'parts': parts,
        'mating': {'mount_stack_m': .030, 'tool_mount_from_tcp_m': .006,
                   'holder_datum': 'Nominal CAD registration; physical holder placement and latch state unverified.',
                   'holder_source_origin_mm': [-8.827640533447, 3.62055385, -27.5]},
        'configurations': {
            'adapter': {'name': 'Bare tool-side adapter', 'parts': ['tool_side'],
                        'tcp_m': [0, 0, .006], 'tcp_note': 'Tool mounting-face center',
                        'catalogue_mass_kg': .156},
            'pipette': {'name': 'Adapter + harness + INTEGRA pipette', 'parts': ['tool_side', 'saddle', 'cradle', 'pipette'],
                        'tcp_m': tip.tolist(),
                        'tcp_note': 'Model reference: estimated bare nozzle end from the reconciled v2 mesh. No disposable tip is included; calibrate the operating tip before use.',
                        'catalogue_mass_kg': None}},
        'limitations': ['Exact INTEGRA model, physical mass/COM/inertia and fastening/liner contributions require evidence.',
                         'Prototype geometry is not a load rating. Holder contact and coupling are not certified.',
                         'Visual meshes retain all triangles. Collision uses 8 mm spatial cells enclosing every source triangle plus 1 micron outward thickness; no collision pair is waived.'],
        'license': '../WINGMAN-LICENSE.txt'}
    catalogue['revision'] = hashlib.sha256(json.dumps(catalogue, sort_keys=True).encode()).hexdigest()
    (dest / 'manifest.json').write_text(json.dumps(catalogue, indent=2) + '\n')
    print(json.dumps(catalogue, indent=2))


if __name__ == '__main__':
    main()
