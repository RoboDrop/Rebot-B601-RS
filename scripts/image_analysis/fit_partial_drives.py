"""Experimental partial dark-edge hex search, constrained by a reviewed head ellipse.

Outputs diagnostic hypotheses only. Inferred sides and centers never enter the
measurement comparison. A head ellipse supplies an affine shape prior, not a
validated perspective correction for the recessed socket.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from analyze import load_image


def search_edges(edge, center, transform, gradients=None):
    """Search a bounded hex template without demanding a closed contour."""
    if np.count_nonzero(edge) < 6:
        return None
    distance = cv2.distanceTransform(255-edge, cv2.DIST_L2, 5)
    offsets = np.array([(x, y) for x in np.linspace(-.12, .12, 5)
                        for y in np.linspace(-.12, .12, 5)])
    radii = np.linspace(.30, .70, 9)
    poses = np.array([(x, y, r) for x, y in offsets for r in radii])
    candidates = []
    for degrees in range(0, 60, 3):
        theta = np.arange(6)*np.pi/3+np.deg2rad(degrees)
        vertices = np.c_[np.cos(theta), np.sin(theta)]
        # Avoid corners so a single dark corner cannot support two whole sides.
        t = np.linspace(.15, .85, 9)
        samples = vertices[:, None, :]*(1-t[None, :, None]) + np.roll(vertices, -1, axis=0)[:, None, :]*t[None, :, None]
        normalized = poses[:, None, None, :2] + poses[:, None, None, 2:]*samples
        points = normalized @ transform.T + center
        distances = cv2.remap(distance, points[..., 0].astype('float32').reshape(-1, 9),
                              points[..., 1].astype('float32').reshape(-1, 9),
                              cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT,
                              borderValue=100).reshape(-1, 6, 9)
        if gradients is not None:
            gx, gy = gradients
            magnitude = np.hypot(gx, gy)+1e-6
            native = vertices @ transform.T
            for side in range(6):
                tangent = native[(side+1)%6]-native[side]
                normal = np.array([-tangent[1], tangent[0]])/np.linalg.norm(tangent)
                aligned = np.abs(gx*normal[0]+gy*normal[1])/magnitude > np.cos(np.deg2rad(20))
                directed = edge.copy()
                directed[~aligned] = 0
                dd = cv2.distanceTransform(255-directed, cv2.DIST_L2, 5)
                distances[:, side] = cv2.remap(dd, points[:, side, :, 0].astype('float32'),
                                               points[:, side, :, 1].astype('float32'),
                                               cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT,
                                               borderValue=100)
        supports = np.mean(distances <= 1., axis=2)
        supported = supports >= .75
        counts = supported.sum(axis=1)
        # Require at least two nonparallel sides; opposite sides alone leave
        # motion along their tangent essentially unconstrained.
        informative = np.array([len(set(np.flatnonzero(s) % 3)) >= 2 for s in supported])
        for i in np.flatnonzero((counts >= 2) & informative):
            candidates.append((float(np.sort(supports[i])[-3:].sum()), poses[i], degrees,
                               supports[i], vertices))
    if not candidates:
        return None
    candidates.sort(key=lambda c: c[0], reverse=True)
    score, pose, degrees, supports, vertices = candidates[0]
    plausible = [c for c in candidates if c[0] >= score-.15]
    centers = np.array([c[1][:2] @ transform.T + center for c in plausible])
    result_center = pose[:2] @ transform.T + center
    span = float(np.linalg.norm(np.ptp(centers, axis=0)))
    return dict(kind='partial_drive', center_px=result_center.tolist(),
                vertices_px=((pose[:2]+pose[2]*vertices)@transform.T+center).tolist(),
                side_support=supports.tolist(), supported_sides=np.flatnonzero(supports >= .75).tolist(),
                near_best_center_span_px=span, near_best_templates=len(plausible),
                relative_radius=float(pose[2]), orientation_deg=degrees,
                at_search_boundary=bool(np.any(np.abs(pose[:2]) >= .119) or pose[2] in (radii[0], radii[-1])),
                status='unreviewed prior-constrained hypothesis; excluded from measurements',
                warning='Span is search ambiguity, not statistical uncertainty; hidden sides are not observations.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('boundaries', type=Path)
    parser.add_argument('--images', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    data = json.loads(args.boundaries.read_text())
    last = None
    for row in data['records']:
        row['partial_drive'] = None
        head = row.get('bolt_head')
        # Do not complete heads already excluded for occlusion/uncertain edges.
        if not head:
            continue
        if row['photo'] != last:
            gray = cv2.cvtColor(load_image(args.images/row['photo']), cv2.COLOR_BGR2GRAY)
            last = row['photo']
        x, y, w, h = row['roi']
        patch = gray[y:y+h, x:x+w]
        center = np.array(head['center_px'])-[x, y]
        angle = np.deg2rad(head['angle_deg'])
        rot = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
        transform = rot @ np.diag(np.array(head['diameters_px'])/2)
        yy, xx = np.indices(patch.shape)
        norm = (np.stack([xx, yy], axis=-1)-center) @ np.linalg.inv(transform).T
        inside = np.linalg.norm(norm, axis=-1) < .83
        values = patch[inside]
        if not len(values):
            continue
        # Dark is relative to this bolt, not a material classifier. Highlights
        # and black reflections can still create false-positive edge support.
        dark = np.uint8((patch <= np.percentile(values, 45)) & inside)*255
        near_dark = cv2.dilate(dark, np.ones((3, 3), np.uint8))
        edge = cv2.Canny(patch, 30, 80) & near_dark
        edge[~inside] = 0
        gradients = (cv2.Sobel(patch, cv2.CV_32F, 1, 0), cv2.Sobel(patch, cv2.CV_32F, 0, 1))
        fit = search_edges(edge, center, transform, gradients)
        if fit:
            fit['center_px'] = (np.array(fit['center_px'])+[x, y]).tolist()
            fit['vertices_px'] = (np.array(fit['vertices_px'])+[x, y]).tolist()
            row['partial_drive'] = fit
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(data, indent=2))
    print(json.dumps({'diagnostic_hypotheses': sum(r['partial_drive'] is not None for r in data['records']),
                      'used_in_measurements': 0}))


if __name__ == '__main__':
    main()
