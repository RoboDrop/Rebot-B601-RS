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


if __name__ == '__main__':
    main()
