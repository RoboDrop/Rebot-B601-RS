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
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / 'public/robot/tools/wingman'
HOLDER_REGISTRATION = 'docs/hardware/wingman-holder-registration-2026-12-03-taught.json'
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



# Attachment collision: a few convex pieces per part instead of a fine grid.
# Pieces are hulls of the source surface clipped by recursive planes, so their
# union encloses every source triangle. A piece is accepted once it extends no
# more than `tolerance` mm beyond the solid; openings narrower than
# 2 * COLLISION_CLOSING_MM are treated as solid. The harness and pipette are
# carried rigidly together, so their pieces may fill space the others occupy.
# Each hull is then replaced by an enclosing polytope with fewer vertices
# (outward growth <= COLLISION_GROWTH_MM). Units here are mm.
PAYLOAD = ('tool_side', 'saddle', 'cradle', 'pipette')
COLLISION = {'holder': (('holder',), 3.0), 'tool_side': (('tool_side',), 3.0),
             'saddle': (PAYLOAD, 3.0), 'cradle': (PAYLOAD, 3.0), 'pipette': (PAYLOAD, 4.0)}
COLLISION_VOXEL_MM = 0.5
COLLISION_CLOSING_MM = 6.0
COLLISION_GROWTH_MM = 0.25


def voxelize(origin, shape, h, triangles):
    """Solid occupancy from z-ray parity per closed shell, plus surface hits."""
    solid = np.zeros(shape, bool)
    jitter = np.array([1.37e-4, 2.71e-4])  # keep rays off shared edges and vertices
    for shell in shells(triangles):
        a, b, c = shell[:, 0], shell[:, 1], shell[:, 2]
        lo = np.floor((shell[:, :, :2].min(1) - origin[:2]) / h - .5 - 1e-9).astype(int) + 1
        hi = np.floor((shell[:, :, :2].max(1) - origin[:2]) / h - .5).astype(int)
        count = np.maximum(hi - lo + 1, 0)
        total = count[:, 0] * count[:, 1]
        tri = np.repeat(np.arange(len(shell)), total)
        if not len(tri):
            continue
        k = np.arange(len(tri)) - np.repeat(np.cumsum(total) - total, total)
        ix, iy = lo[tri, 0] + k // count[tri, 1], lo[tri, 1] + k % count[tri, 1]
        p = origin[:2] + (np.stack([ix, iy], 1) + .5) * h + jitter
        A, B, C = a[tri], b[tri], c[tri]
        def edge(u, v):
            return (v[:, 0]-u[:, 0])*(p[:, 1]-u[:, 1]) - (v[:, 1]-u[:, 1])*(p[:, 0]-u[:, 0])
        w0, w1, w2 = edge(B, C), edge(C, A), edge(A, B)
        area = w0 + w1 + w2
        inside = (((w0 >= 0) & (w1 >= 0) & (w2 >= 0)) | ((w0 <= 0) & (w1 <= 0) & (w2 <= 0))) & (np.abs(area) > 1e-15)
        z = (w0*A[:, 2] + w1*B[:, 2] + w2*C[:, 2])[inside] / area[inside]
        column = (ix * shape[1] + iy)[inside]
        order = np.lexsort((z, column))
        column, z = column[order], z[order]
        solid[column // shape[1], column % shape[1], np.clip(np.floor((z - origin[2]) / h).astype(int), 0, shape[2]-1)] = True
        starts = np.flatnonzero(np.r_[True, column[1:] != column[:-1]])
        even = np.repeat(np.diff(np.r_[starts, len(column)]) % 2 == 0, np.diff(np.r_[starts, len(column)]))
        column, z = column[even], z[even]
        k0 = np.ceil((z[0::2] - origin[2]) / h - .5).astype(int)
        k1 = np.floor((z[1::2] - origin[2]) / h - .5).astype(int)
        run = np.maximum(k1 - k0 + 1, 0)
        rep = np.repeat(np.arange(len(run)), run)
        kz = k0[rep] + np.arange(len(rep)) - np.repeat(np.cumsum(run) - run, run)
        ok = (kz >= 0) & (kz < shape[2])
        cells = column[0::2][rep][ok]
        solid[cells // shape[1], cells % shape[1], kz[ok]] = True
    return solid


def clip(triangles, normal, offset):
    """Split triangles exactly at a plane; both sides stay on the source surface."""
    distance = triangles @ normal - offset
    negative = distance < 0
    count = negative.sum(1)
    left, right = [triangles[count == 3]], [triangles[count == 0]]
    for lone_negative in (True, False):
        select = count == (1 if lone_negative else 2)
        t, d = triangles[select], distance[select]
        lone = np.argmax(negative[select] if lone_negative else ~negative[select], axis=1)
        index = (lone[:, None] + np.arange(3)) % 3
        rows = np.arange(len(t))[:, None]
        t, d = t[rows, index], d[rows, index]
        A, B, C = t[:, 0], t[:, 1], t[:, 2]
        P = A + (B - A) * (d[:, 0] / (d[:, 0] - d[:, 1]))[:, None]
        Q = A + (C - A) * (d[:, 0] / (d[:, 0] - d[:, 2]))[:, None]
        (left if lone_negative else right).append(np.stack([A, P, Q], 1))
        (right if lone_negative else left).append(np.concatenate([np.stack([P, B, C], 1), np.stack([P, C, Q], 1)]))
    return np.concatenate(left), np.concatenate(right)


def subdivide(triangles, max_edge=3.0):
    """Midpoint subdivision so split scoring sees large flat faces."""
    done = []
    while len(triangles):
        edge = np.linalg.norm(triangles - np.roll(triangles, -1, axis=1), axis=2).max(1)
        done.append(triangles[edge <= max_edge])
        a, b, c = (triangles[edge > max_edge][:, i] for i in range(3))
        ab, bc, ca = (a + b) / 2, (b + c) / 2, (c + a) / 2
        triangles = np.concatenate([np.stack(v, 1) for v in ((a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca))])
    return np.concatenate(done)


def solid_hull(points):
    points = np.unique(points, axis=0)
    if len(points) < 4 or np.linalg.matrix_rank(points - points[0], tol=1e-9) < 3:
        # Planar pieces need thickness for a valid Bullet convex solid.
        points = np.concatenate([points + e for e in np.eye(3) * 1e-3] + [points - e for e in np.eye(3) * 1e-3])
    return ConvexHull(points)


def collision_pieces(triangles, context, tolerance):
    from scipy import ndimage
    h = COLLISION_VOXEL_MM
    everything = np.concatenate([t.reshape(-1, 3) for t in context])
    pad = tolerance + COLLISION_CLOSING_MM + 2 * h
    origin = everything.min(0) - pad
    shape = tuple(np.ceil((everything.max(0) + pad - origin) / h).astype(int) + 1)
    solid = np.zeros(shape, bool)
    for part in context:
        solid |= voxelize(origin, shape, h, part)
    grown = ndimage.distance_transform_edt(~solid) * h <= COLLISION_CLOSING_MM
    solid |= ~(ndimage.distance_transform_edt(grown) * h <= COLLISION_CLOSING_MM)
    allowed = ndimage.distance_transform_edt(~solid) * h <= tolerance

    def excess(hull):
        """Voxel centres inside the hull but beyond the allowed region."""
        points = hull.points[hull.vertices]
        lo = np.clip(np.floor((points.min(0) - origin) / h).astype(int), 0, np.array(shape) - 1)
        hi = np.clip(np.ceil((points.max(0) - origin) / h).astype(int), 0, np.array(shape) - 1)
        centres = origin + (np.argwhere(~allowed[lo[0]:hi[0]+1, lo[1]:hi[1]+1, lo[2]:hi[2]+1]) + lo + .5) * h
        planes = hull.equations[np.random.default_rng(0).permutation(len(hull.equations))]
        for chunk in np.array_split(planes, max(1, len(planes) // 16)):
            centres = centres[np.all(centres @ chunk[:, :3].T + chunk[:, 3] <= 0, axis=1)]
            if not len(centres):
                break
        return len(centres)

    accepted, stack = [], [subdivide(triangles)]
    while stack:
        group = stack.pop()
        hull = solid_hull(group.reshape(-1, 3))
        points = np.unique(group.reshape(-1, 3), axis=0)
        if not excess(hull) or np.ptp(points, axis=0).max() < 2:
            accepted.append(group)
            continue
        centre = points.mean(0)
        best = None
        for axis in [*np.eye(3), *np.linalg.svd(points - centre, full_matrices=False)[2]]:
            projection = points @ axis
            a, b = projection.min(), projection.max()
            for cut in a + (b - a) * np.arange(1, 10) / 10:
                if min(cut - a, b - cut) < 1:
                    continue  # no slivers
                sides = points[projection < cut], points[projection >= cut]
                if min(len(sides[0]), len(sides[1])) < 4:
                    continue
                try:
                    hulls = [ConvexHull(side) for side in sides]
                except Exception:
                    continue
                score = (sum(excess(x) for x in hulls), sum(x.volume for x in hulls))
                if best is None or score < best[0]:
                    best = (score, axis, cut)
        if best is None:
            accepted.append(group)
        else:
            stack += list(clip(group, best[1], best[2]))

    pieces = []
    for group in accepted:
        out = enclosing_polytope(group.reshape(-1, 3))
        planes = ConvexHull(out.reshape(-1, 3)).equations
        if np.max(group.reshape(-1, 3) @ planes[:, :3].T + planes[:, 3]) > 1e-6:
            raise AssertionError('Collision piece does not enclose its source surface')
        pieces.append(out)
    return pieces


def enclosing_polytope(points, growth=COLLISION_GROWTH_MM):
    """Outward-wound triangles of a polytope enclosing `points` (mm) with few
    vertices: support planes in a growing direction set, refined until every
    corner is within `growth` of the points' convex hull."""
    from scipy.optimize import nnls
    from scipy.spatial import HalfspaceIntersection
    hull = solid_hull(points)
    vertices = hull.points[hull.vertices]
    directions = [*np.eye(3), *-np.eye(3)] + [np.array(v) / np.linalg.norm(v) for v in
        [(x, y, z) for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]
        + [(x, y, 0) for x in (-1, 1) for y in (-1, 1)] + [(x, 0, z) for x in (-1, 1) for z in (-1, 1)]
        + [(0, y, z) for y in (-1, 1) for z in (-1, 1)]]

    def offset(point):
        weight = 1e3
        system = np.vstack([vertices.T, weight * np.ones(len(vertices))])
        return point - vertices.T @ nnls(system, np.r_[point, weight], maxiter=5000)[0]

    for _ in range(500):
        D = np.array(directions)
        halfspaces = np.hstack([D, -(vertices @ D.T).max(0)[:, None]])
        corners = HalfspaceIntersection(halfspaces, vertices.mean(0)).intersections
        corners = np.unique(np.round(corners, 9), axis=0)
        corners = corners[ConvexHull(corners).vertices]
        outside = np.flatnonzero((corners @ hull.equations[:, :3].T + hull.equations[:, 3]).max(1) > 1e-9)
        far = [v for v in (offset(corners[i]) for i in outside) if np.linalg.norm(v) > growth]
        if not far:
            break
        directions += [v / np.linalg.norm(v) for v in sorted(far, key=lambda v: -np.linalg.norm(v))[:4]]
    else:
        corners = vertices
    polytope = ConvexHull(corners)
    out = corners[polytope.simplices].copy()
    normals = np.cross(out[:, 1] - out[:, 0], out[:, 2] - out[:, 0])
    flip = np.sum(normals * polytope.equations[:, :3], axis=1) < 0
    out[flip] = out[flip][:, [0, 2, 1]]
    return out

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
    parts, placed = {}, {}
    for name, path in sources.items():
        triangles = read(path)
        if name == 'pipette' and hashlib.sha256(path.read_bytes()).hexdigest() != pipette_evidence['mesh_sha256']:
            raise ValueError('Completed pipette changed; rebuild its reconciliation manifest')
        if name == 'tool_side':
            triangles = (triangles - center) @ side_axes.T + [0, 0, 6]
        elif name == 'holder':
            # Nominal holder datum is explicit and reviewable in the manifest.
            triangles = (triangles - [-8.827640533447, 3.62055385, -27.5]) @ side_axes.T + [0, 0, -9]
            # Measured correction from operator contact poses, applied in the coupling frame.
            registration = json.loads((ROOT / HOLDER_REGISTRATION).read_text())
            rotation = Rotation.from_euler('xyz', registration['rotation_xyz_deg'], degrees=True).as_matrix()
            triangles = triangles @ rotation.T + registration['translation_mm']
        else:
            if name == 'pipette':
                triangles = triangles[:, :, [2, 0, 1]] - [params['source_axis_origin_z'], params['source_front_origin_x'], params['source_side_origin_y']]
            triangles = triangles @ harness_axes.T + [0, 0, 6 + params['flange_bottom_z'] + params['flange_thickness']]
        placed[name] = triangles  # mm, coupling frame
        write(dest / f'{name}.stl', triangles / 1000)
    for name, path in sources.items():
        triangles = placed[name]
        context, tolerance = COLLISION[name]
        collision_files = []
        for index, polytope in enumerate(collision_pieces(triangles, [placed[c] for c in context], tolerance)):
            filename = f'{name}_collision_{index}.stl'
            write(dest / filename, polytope / 1000)
            collision_files.append(filename)
        points = triangles.reshape(-1, 3) / 1000
        parts[name] = {'mesh': f'{name}.stl', 'source': str(path.relative_to(ROOT)),
                       'source_sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
                       'visual_sha256': hashlib.sha256((dest / f'{name}.stl').read_bytes()).hexdigest(),
                       'collision_sha256': hashlib.sha256(b''.join((dest / f).read_bytes() for f in collision_files)).hexdigest(),
                       'bounds_m': [points.min(0).tolist(), points.max(0).tolist()],
                       'triangles': len(triangles), 'collision_files': collision_files,
                       'collision_concavity_fill_mm': tolerance, 'collision_context': list(context)}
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
                   'holder_datum': 'Nominal CAD registration corrected by operator prong-contact fit; latch state and full physical registration unverified.',
                   'holder_registration': HOLDER_REGISTRATION,
                   'holder_registration_sha256': hashlib.sha256((ROOT / HOLDER_REGISTRATION).read_bytes()).hexdigest(),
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
                         'Visual meshes retain all triangles. Collision uses a few convex pieces per part that enclose every source triangle; each may fill concavities up to collision_concavity_fill_mm deep and openings narrower than 12 mm, plus at most 0.25 mm outward vertex reduction. Harness and pipette pieces may also fill space occupied by the other rigidly carried parts. No collision pair is waived.'],
        'license': '../WINGMAN-LICENSE.txt'}
    catalogue['revision'] = hashlib.sha256(json.dumps(catalogue, sort_keys=True).encode()).hexdigest()
    (dest / 'manifest.json').write_text(json.dumps(catalogue, indent=2) + '\n')
    print(json.dumps(catalogue, indent=2))


if __name__ == '__main__':
    main()
