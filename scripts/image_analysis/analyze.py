"""Offline photo geometry; never imports the robot controller."""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageOps
from pillow_heif import register_heif_opener


def load_image(path):
    register_heif_opener()
    with Image.open(path) as image:
        return cv2.cvtColor(np.array(ImageOps.exif_transpose(image).convert("RGB")), cv2.COLOR_RGB2BGR)


def fit_points(points, kind):
    p = np.asarray(points, dtype=np.float32)
    minimum = 5 if kind == "ellipse" else 3 if kind == "circle" else 2
    if p.ndim != 2 or p.shape[1] != 2 or len(p) < minimum or not np.isfinite(p).all():
        raise ValueError(f"{kind} needs at least {minimum} finite [x,y] points")
    if kind not in ("line", "ellipse", "circle"):
        raise ValueError(f"Unknown shape: {kind}")
    if np.linalg.matrix_rank(p - p.mean(axis=0)) < (1 if kind == "line" else 2):
        raise ValueError("Degenerate points")
    if kind == "line":
        vx, vy, x, y = cv2.fitLine(p, cv2.DIST_HUBER, 0, .01, .01).ravel()
        direction = np.array([vx, vy])
        origin = np.array([x, y])
        projection = (p - origin) @ direction
        residual = np.abs((p - origin) @ np.array([-vy, vx]))
        result = {"point_px": origin.tolist(), "direction": direction.tolist(),
                  "endpoints_px": [list(map(float, origin + t * direction)) for t in (projection.min(), projection.max())]}
    elif kind == "circle":
        # Center coordinates before least squares to avoid large image-offset conditioning.
        origin = p.mean(axis=0).astype(float)
        z = p.astype(float) - origin
        solution = np.linalg.lstsq(np.column_stack((2*z, np.ones(len(z)))), (z*z).sum(axis=1), rcond=None)[0]
        center = solution[:2] + origin
        radius = float(np.sqrt(solution[2] + solution[:2] @ solution[:2]))
        residual = np.abs(np.linalg.norm(p - center, axis=1) - radius)
        result = {"center_px": center.tolist(), "radius_px": radius}
    else:
        center, diameters, angle = cv2.fitEllipse(p)
        if min(diameters) <= 0 or not np.isfinite([*center, *diameters, angle]).all():
            raise ValueError("Degenerate ellipse")
        nearest = cv2.getClosestEllipsePoints((center, diameters, angle), p).reshape(-1, 2)
        residual = np.linalg.norm(p - nearest, axis=1)
        ratio = float(min(diameters)/max(diameters))
        result = {"center_px": list(center), "diameters_px": list(diameters), "angle_deg": angle,
                  "minor_major_ratio": ratio, "flattening_pct": 100*(1-ratio),
                  "major_axis_angle_deg": float((angle + (90 if diameters[1] > diameters[0] else 0)) % 180)}
    result.update(kind=kind, point_count=len(p), residual_rms_px=float(np.sqrt(np.mean(residual**2))),
                  residual_p95_px=float(np.percentile(residual, 95)))
    return result


def detect(image, roi, kind="circle"):
    """Fit the explicitly requested shape; this primitive retains circle default."""
    if kind not in ("circle", "ellipse"):
        raise ValueError("Detection kind must be circle or ellipse")
    h, w = image.shape[:2]
    if len(roi) != 4 or any(int(v) != v for v in roi):
        raise ValueError("ROI must be integer [x,y,width,height]")
    x, y, rw, rh = map(int, roi)
    if min(x, y) < 0 or min(rw, rh) < 3 or x+rw > w or y+rh > h:
        raise ValueError("ROI is outside the oriented image")
    gray = cv2.cvtColor(image[y:y+rh, x:x+rw], cv2.COLOR_BGR2GRAY)
    edges = cv2.Canny(cv2.GaussianBlur(gray, (5, 5), 1), 50, 150)
    contours, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    candidates = []
    for contour in contours:
        if len(contour) < 30:
            continue
        p = contour.reshape(-1, 2).astype(np.float32)
        try:
            fit = fit_points(p + [x, y], kind)
        except (ValueError, cv2.error):
            continue
        a, b = fit["diameters_px"] if kind == "ellipse" else [2*fit["radius_px"]]*2
        cx, cy = fit["center_px"]
        if min(a, b) < 12 or max(a, b) > 1.5*max(rw, rh) or min(a,b)/max(a,b) < .25:
            continue
        if not (x <= cx < x+rw and y <= cy < y+rh) or fit["residual_rms_px"] > 2.5:
            continue
        theta = np.deg2rad(fit.get("angle_deg", 0))
        z = (p + [x, y] - [cx, cy]) @ np.array([[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]])
        angles = np.sort(np.mod(np.arctan2(z[:, 1]/b, z[:, 0]/a), 2*np.pi))
        coverage = 1 - np.diff(np.r_[angles, angles[0]+2*np.pi]).max()/(2*np.pi)
        if coverage < .8:
            continue
        fit["angular_coverage_fraction"] = float(coverage)
        candidates.append((a*b, fit, p + [x, y]))
    candidates.sort(key=lambda c: c[0], reverse=True)
    unique = []
    for _, fit, points in candidates:
        if any(np.linalg.norm(np.array(fit["center_px"])-other[0]["center_px"]) < 4
               and np.max(np.abs(np.sort(fit.get("diameters_px", [2*fit.get("radius_px", 0)]*2))-np.sort(other[0].get("diameters_px", [2*other[0].get("radius_px", 0)]*2)))) < 8 for other in unique):
            continue
        unique.append((fit, points))
    return unique


def detect_lines(image, roi, min_length=60):
    """Detect finite straight edge segments; no physical link identity is inferred."""
    h, w = image.shape[:2]
    if len(roi) != 4 or any(int(v) != v for v in roi):
        raise ValueError("ROI must be integer [x,y,width,height]")
    x, y, rw, rh = map(int, roi)
    if min(x, y) < 0 or min(rw, rh) < 3 or x+rw > w or y+rh > h:
        raise ValueError("ROI is outside the oriented image")
    if not np.isfinite(min_length) or min_length <= 0:
        raise ValueError("Minimum line length must be positive")
    gray = cv2.cvtColor(image[y:y+rh, x:x+rw], cv2.COLOR_BGR2GRAY)
    segments = cv2.createLineSegmentDetector(cv2.LSD_REFINE_STD).detect(gray)[0]
    result = []
    if segments is None:
        return result
    for segment in segments.reshape(-1, 4):
        endpoints = segment.reshape(2, 2).astype(float) + [x, y]
        delta = endpoints[1]-endpoints[0]
        length = float(np.linalg.norm(delta))
        if length < min_length:
            continue
        direction = delta/length
        result.append({"kind": "line", "method": "OpenCV LSD", "endpoints_px": endpoints.tolist(),
                       "point_px": endpoints.mean(axis=0).tolist(), "direction": direction.tolist(),
                       "length_px": length, "orientation_deg": float(np.degrees(np.arctan2(direction[1], direction[0])) % 180)})
    result.sort(key=lambda fit: fit["length_px"], reverse=True)
    return result


def line_angle(a, b):
    """Smaller angle between unoriented axes: invariant to endpoint reversal."""
    u, v = np.array(a["direction"]), np.array(b["direction"])
    return float(np.degrees(np.arccos(np.clip(abs(u @ v)/(np.linalg.norm(u)*np.linalg.norm(v)), 0, 1))))


def joint_angles(fits, selections=None):
    rows = []
    if selections is None:
        selections = []
        for name, circle in fits.items():
            if circle["kind"] not in ("circle", "ellipse"):
                continue
            center = np.array(circle["center_px"])
            radius = circle.get("radius_px", max(circle.get("diameters_px", [0]))/2)
            nearby = []
            for line_name, line in fits.items():
                if line["kind"] != "line":
                    continue
                a, b = np.array(line["endpoints_px"])
                length = np.linalg.norm(b-a)
                t = np.clip((center-a) @ (b-a)/(length*length), 0, 1)
                distance = np.linalg.norm(center-(a+t*(b-a)))
                # Ignore tiny chords and segments contained inside the joint face.
                if length >= max(40, radius*.8) and distance <= radius*2 and max(np.linalg.norm(a-center), np.linalg.norm(b-center)) > radius*1.5:
                    nearby.append((float(distance/radius + radius/length), line_name))
            nearby.sort()
            chosen = []
            for _, line_name in nearby:
                if all(line_angle(fits[line_name], fits[other]) >= 8 for other in chosen):
                    chosen.append(line_name)
                if len(chosen) == 2:
                    selections.append([name, *chosen])
                    break
        status = "automatic candidate; review line-to-joint association"
    else:
        status = "user-selected features; image-plane angle only"
    for circle, a, b in selections:
        if fits[circle]["kind"] not in ("circle", "ellipse") or any(fits[n]["kind"] != "line" for n in (a,b)):
            raise ValueError("Angle selections must be [circle_or_ellipse, line, line]")
        if a == b:
            raise ValueError("Angle requires two different lines")
        angle = line_angle(fits[a], fits[b])
        rows.append({"joint_feature": circle, "line_features": [a,b], "center_px": fits[circle]["center_px"],
                     "acute_axis_angle_deg": angle, "supplementary_angle_deg": 180-angle,
                     "status": status, "convention": "Unoriented edge axes, 0–90 degrees; not an encoder/joint rotation"})
    return rows


def analyze(image, spec, *, enable_ellipses=True):
    fits = {}
    for feature in spec.get("features", []):
        name, kind = feature["name"], feature["kind"]
        if kind == "ellipse" and not enable_ellipses:
            raise ValueError("Ellipse detection/fitting is disabled; remove --no-ellipses")
        if name in fits:
            raise ValueError(f"Duplicate feature: {name}")
        if "points" in feature:
            fit = fit_points(feature["points"], kind)
        else:
            if kind == "line":
                candidates = [(line, None) for line in detect_lines(image, feature["roi"], feature.get("min_length_px", 60))]
            else:
                candidates = detect(image, feature["roi"], kind=kind)
            index = feature.get("candidate", 0)
            if not isinstance(index, int) or index < 0 or index >= len(candidates):
                raise ValueError(f"{name}: candidate {index} unavailable; {len(candidates)} found")
            fit, points = candidates[index]
            fit = dict(fit, roi=feature["roi"], candidate=index, candidate_count=len(candidates))
        fits[name] = fit
    scale = spec.get("scale")
    mm_per_px = None
    if scale:
        if not scale.get("assumption"):
            raise ValueError("Scale requires an explicit plane/perspective assumption")
        points = np.asarray(scale["points"], dtype=float)
        if points.shape != (2, 2) or not np.isfinite(points).all():
            raise ValueError("Scale requires two finite image points")
        length = float(np.linalg.norm(points[1]-points[0]))
        mm = float(scale["length_mm"])
        if length <= 0 or not np.isfinite(mm) or mm <= 0:
            raise ValueError("Scale lengths must be positive and finite")
        mm_per_px = mm/length
    distances = []
    for a, b in spec.get("distances", []):
        length = float(np.linalg.norm(np.array(fits[a]["center_px"])-fits[b]["center_px"]))
        row = {"features": [a,b], "image_center_distance_px": length}
        if mm_per_px is not None:
            row["approximate_planar_distance_mm"] = length*mm_per_px
        distances.append(row)
    return {"features": fits, "distances": distances, "scale": scale, "mm_per_px": mm_per_px,
            "limitations": ["Candidates need visual review; labels do not establish motor identities.",
                            "Ellipse image centers need not be projected physical circle centers.",
                            "No lens distortion or perspective correction is applied.",
                            "Scale applies only under the supplied planar/local-scale assumption; depth offsets invalidate it.",
                            "Fit residuals are pixel agreement, not physical accuracy or calibration."]}


def overlay(image, fits, angles=()):
    result = image.copy()
    for name, fit in fits.items():
        color = (255, 180, 30) if fit["kind"] == "line" else (30, 220, 255)
        if fit["kind"] == "line":
            start, end = [tuple(np.rint(p).astype(int)) for p in fit["endpoints_px"]]
            cv2.line(result, start, end, color, 3)
            anchor = start
        else:
            anchor = tuple(np.rint(fit["center_px"]).astype(int))
            if fit["kind"] == "circle":
                cv2.circle(result, anchor, round(fit["radius_px"]), color, 3)
            else:
                cv2.ellipse(result, (tuple(fit["center_px"]), tuple(fit["diameters_px"]), fit["angle_deg"]), color, 3)
            cv2.drawMarker(result, anchor, (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
        cv2.putText(result, name, (anchor[0]+10, anchor[1]-10), cv2.FONT_HERSHEY_SIMPLEX, .8, color, 2)
    for row in angles:
        center = np.array(row["center_px"])
        circle = fits[row["joint_feature"]]
        radius = max(35, min(120, circle.get("radius_px", 60)*1.4))
        directions = [np.array(fits[n]["direction"]) for n in row["line_features"]]
        if directions[0] @ directions[1] < 0:
            directions[1] *= -1
        start = np.degrees(np.arctan2(directions[0][1], directions[0][0]))
        sweep = (np.degrees(np.arctan2(directions[1][1], directions[1][0]))-start+180) % 360-180
        origin = tuple(np.rint(center).astype(int))
        color = (255, 80, 255)
        for direction in directions:
            end = tuple(np.rint(center+direction*radius*1.3).astype(int))
            cv2.line(result, origin, end, color, 2)
        cv2.ellipse(result, origin, (round(radius), round(radius)), 0, min(start,start+sweep), max(start,start+sweep), color, 2)
        label = f"{row['joint_feature']}: {row['acute_axis_angle_deg']:.1f} deg (candidate)"
        cv2.putText(result, label, (origin[0]+10, origin[1]+35), cv2.FONT_HERSHEY_SIMPLEX, .7, color, 2)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", type=Path)
    parser.add_argument("--spec", type=Path, help="JSON regions/points, optional scale and distance pairs")
    parser.add_argument("--output", type=Path, required=True, help="New output directory (never overwrites)")
    parser.add_argument("--enable-ellipses", action=argparse.BooleanOptionalAction, default=True,
                        help="Ellipse detection/fitting (enabled by default)")
    parser.add_argument("--no-ellipses", dest="enable_ellipses", action="store_false", help="Use circle-only detection")
    parser.add_argument("--no-lines", action="store_true", help="Disable automatic line detection")
    parser.add_argument("--min-line-length", type=float, default=60, help="Minimum automatic segment length in pixels (default: 60)")
    args = parser.parse_args()
    image = load_image(args.image)
    if args.spec:
        spec = json.loads(args.spec.read_text())
        report = analyze(image, spec, enable_ellipses=args.enable_ellipses)
        report["input_spec"] = spec
    else:
        h, w = image.shape[:2]
        candidates = detect(image, [0,0,w,h], kind="ellipse" if args.enable_ellipses else "circle")
        report = analyze(image, {})
        report["features"] = {f"candidate_{i}": fit for i, (fit, _) in enumerate(candidates[:40])}
        report["candidate_count"] = len(candidates)
    if not args.spec and not args.no_lines:
        lines = detect_lines(image, [0,0,image.shape[1],image.shape[0]], args.min_line_length)
        report["features"].update({f"line_{i}": line for i, line in enumerate(lines)})
    report["angles"] = joint_angles(report["features"], spec.get("angles") if args.spec else None)
    report["limitations"].append("Automatic nearby-line associations may select background edges; angles are unoriented image-plane axes, not calibrated joint rotations.")
    report["line_detection"] = {"automatic": not args.spec and not args.no_lines, "min_length_px": args.min_line_length}
    report["ellipse_detection_enabled"] = args.enable_ellipses
    report.update(source=str(args.image.resolve()), source_sha256=hashlib.sha256(args.image.read_bytes()).hexdigest(),
                  oriented_size_px=[image.shape[1], image.shape[0]], coordinates="EXIF-oriented pixels: x right, y down")
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output/"measurements.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    associated = {name for row in report["angles"] for name in row["line_features"]}
    review_fits = {name: fit for name, fit in report["features"].items() if fit["kind"] != "line" or name in associated or args.spec}
    if not cv2.imwrite(str(args.output/"overlay.png"), overlay(image, review_fits, report["angles"])):
        raise RuntimeError("Could not write overlay")
    if not cv2.imwrite(str(args.output/"lines.png"), overlay(image, {name: fit for name, fit in report["features"].items() if fit["kind"] == "line"})):
        raise RuntimeError("Could not write line overlay")
    print(args.output/"measurements.json")


if __name__ == "__main__":
    main()
