"""Split the official CAD's disconnected shells into conservative convex parts.

No decimation or inward offsets: source triangles are enclosed by convex hulls,
except small concave patches retained as exact source triangles. This
retains assembly recesses that a single whole-link hull incorrectly fills. Hulls
wholly enclosed by another kept hull are omitted; the union is unchanged. Runtime needs only
these generated STL files, not this build step. Source license: CERN-OHL-W-2.0.
"""

from pathlib import Path
import hashlib
import json
import struct
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import ConvexHull

ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / "public/robot/collision_parts"
DEST.mkdir(exist_ok=True)
manifest = {}
# Only these concave housing shells fill the folded-arm recess when hulled.
# Bisect triangle groups along their longest centroid axis. Whole triangles
# stay in a group, so the union of hulls still encloses the complete surface.
REFINEMENT = {("link2", 83): 6, ("link5", 0): 6}
# The folded wrist passes close to these concave housing surfaces. Part 30
# of link2's housing also needs its original triangles: its convex hull
# creates a ~0.033 mm false overlap near the measured execution-stop pose.
EXACT_PATCHES = {("link2", 83): {26, 27, 30}, ("link5", 0): {39, 52}}
# 1 nm: far below float32 STL vertex precision at these coordinates.
CONTAINMENT_TOLERANCE_M = 1e-9


def split_triangles(triangles, depth):
    if depth == 0 or len(triangles) < 2:
        return [triangles]
    centers = triangles.mean(axis=1)
    axis = np.ptp(centers, axis=0).argmax()
    order = np.argsort(centers[:, axis], kind="stable")
    halves = np.array_split(order, 2)
    return [
        points
        for half in halves
        for points in split_triangles(triangles[half], depth - 1)
    ]


for name in ("link2", "link3", "link4", "link5", "link6", "gripper_end", "gripper_left", "gripper_right"):
    source = next((ROOT / "public/robot").rglob(name + ".STL"))
    content = source.read_bytes()
    data = np.frombuffer(
        content[84:],
        dtype=np.dtype(
            [("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")]
        ),
    )
    vertices, faces = np.unique(
        data["vertices"].reshape(-1, 3), axis=0, return_inverse=True
    )
    faces = faces.reshape(-1, 3)
    edges = np.vstack([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
    graph = coo_matrix(
        (np.ones(len(edges)), (edges[:, 0], edges[:, 1])), shape=(len(vertices),) * 2
    )
    count, labels = connected_components(graph, directed=False)
    paths, convex = [], []
    for index in range(count):
        shell_triangles = vertices[faces[labels[faces[:, 0]] == index]].astype(float)
        groups = split_triangles(shell_triangles, REFINEMENT.get((name, index), 0))
        for part, triangles_group in enumerate(groups):
            if part in EXACT_PATCHES.get((name, index), set()):
                # Keep original triangles only in these small concave patches.
                # Grouping them retains a bounding hierarchy, unlike one
                # convex body per triangle, and avoids filling the recess.
                out = np.zeros(len(triangles_group), dtype=data.dtype)
                out["vertices"] = triangles_group
                normals = np.cross(
                    triangles_group[:, 1] - triangles_group[:, 0],
                    triangles_group[:, 2] - triangles_group[:, 0],
                )
                norms = np.linalg.norm(normals, axis=1)
                out["normal"] = normals / np.maximum(norms[:, None], 1e-30)
                path = DEST / f"{name}_{index:03}_{part:02}_exact.stl"
                path.write_bytes(
                    b"Exact CAD patch; Seeed B601-RS; CERN-OHL-W-2.0".ljust(80, b"\0")
                    + struct.pack("<I", len(out))
                    + out.tobytes()
                )
                paths.append(path.name)
                continue
            points = np.unique(triangles_group.reshape(-1, 3), axis=0)
            if np.linalg.matrix_rank(points - points[0], tol=1e-10) < 3:
                # Outward 1 micrometer enclosure for an exactly planar group.
                points = np.concatenate(
                    [points + delta for delta in np.eye(3) * 1e-6]
                    + [points - delta for delta in np.eye(3) * 1e-6]
                )
            hull = ConvexHull(points)
            triangles = points[hull.simplices].copy()
            normals = np.cross(
                triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]
            )
            reversed_faces = np.einsum("ij,ij->i", normals, hull.equations[:, :3]) < 0
            triangles[reversed_faces] = triangles[reversed_faces][:, [0, 2, 1]]
            for batch in np.array_split(points, max(1, len(points) // 1000)):
                assert (
                    np.max(batch @ hull.equations[:, :3].T + hull.equations[:, 3])
                    < 1e-8
                )
            out = np.zeros(len(triangles), dtype=data.dtype)
            out["vertices"] = triangles
            out["normal"] = hull.equations[:, :3]
            path = DEST / f"{name}_{index:03}_{part:02}.stl"
            paths.append(path.name)
            convex.append((path, out, hull.equations,
                           np.unique(out["vertices"].reshape(-1, 3), axis=0).astype(float)))
    # Internal shells (screws, bearings, inserts) often lie wholly inside a
    # larger hull. Dropping them leaves the union, and so every collision
    # result, unchanged. Larger pieces are kept first; a piece is dropped only
    # when a kept convex piece encloses all of its vertices.
    kept = []
    for path, out, equations, points in sorted(convex, key=lambda c: -np.prod(np.ptp(c[3], axis=0))):
        if any(np.all(points @ other[:, :3].T + other[:, 3] <= CONTAINMENT_TOLERANCE_M) for other in kept):
            paths.remove(path.name)
            continue
        kept.append(equations)
        path.write_bytes(
            b"Convex CAD part; Seeed B601-RS; CERN-OHL-W-2.0".ljust(80, b"\0")
            + struct.pack("<I", len(out))
            + out.tobytes()
        )
    manifest[name] = {
        "source": str(source.relative_to(ROOT / "public/robot")),
        "sha256": hashlib.sha256(content).hexdigest(),
        "parts": paths,
    }
    print(name, len(paths), "parts", flush=True)
(DEST / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
# Generated geometry only: remove parts no longer listed in the manifest.
listed = {path for record in manifest.values() for path in record["parts"]}
for obsolete in DEST.glob("*.stl"):
    if obsolete.name not in listed:
        obsolete.unlink()
