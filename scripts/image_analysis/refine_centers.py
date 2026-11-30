"""Propose circle-fit centers near exported manual joint labels, preserving original clicks."""
import argparse
import copy
import hashlib
import json
from pathlib import Path

import numpy as np
from analyze import detect, load_image
from annotate import decode_photo, page


def fit_near_seed(image, seed):
    """Fit a small, near-centered circular aperture; never snap to a distant screw."""
    h, w = image.shape[:2]
    x, y = seed
    x0, y0 = max(0, int(x - 220)), max(0, int(y - 220))
    roi = [x0, y0, min(w, x0 + 440) - x0, min(h, y0 + 440) - y0]
    candidates = [fit for fit, _ in detect(image, roi)
                  if 15 < fit['radius_px'] < 150 and
                  np.linalg.norm(np.array(fit['center_px']) - seed) < max(20, .5 * fit['radius_px'])]
    candidates.sort(key=lambda fit: np.linalg.norm(np.array(fit['center_px']) - seed))
    if not candidates:
        return None
    # Concentric rims are acceptable; distinct nearby centers require manual review.
    if any(np.linalg.norm(np.array(f['center_px']) - candidates[0]['center_px']) > 5
           for f in candidates[1:]):
        return None
    return candidates[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('review', type=Path)
    parser.add_argument('--images', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise ValueError('Choose a new output directory; existing evidence is never overwritten')
    source = json.loads(args.review.read_text())
    photos, summary = [], []
    for original in source['photos']:
        p = copy.deepcopy(original)
        if not any(f.get('status') == 'accepted' for f in p['features'].values()):
            continue
        if p.get('calibration') is not None:
            raise ValueError('Use original, uncorrected photos for this aperture-fit workflow')
        path = args.images / Path(p['name']).name
        raw = path.read_bytes()
        if hashlib.sha256(raw).hexdigest() != p['id']:
            raise ValueError(f'Source hash mismatch: {path}')
        image = load_image(path)
        if [image.shape[1], image.shape[0]] != [p['width'], p['height']]:
            raise ValueError(f'Image orientation/dimensions mismatch: {path}')
        for f in p['features'].values():
            if f.get('status') != 'accepted' or f.get('kind') != 'circle':
                continue
            seed = list(f['center_px'])
            fit = fit_near_seed(image, seed)
            f['manual_center_px'] = seed
            f['fit_review_status'] = 'proposed' if fit else 'needs manual edge selection'
            if fit:
                f.update(fit)
                f['method'] = 'circle fit to nearby central aperture; review required'
            summary.append(dict(photo=p['name'], label=f['label'], manual_center_px=seed,
                                center_px=f['center_px'], fit_status=f['fit_review_status'],
                                shift_px=float(np.linalg.norm(np.array(f['center_px']) - seed)),
                                residual_rms_px=fit['residual_rms_px'] if fit else None))
        p['image'] = decode_photo(raw)['image']
        photos.append(p)
    args.output.mkdir(parents=True)
    clean = [{k: v for k, v in p.items() if k != 'image'} for p in photos]
    # Results are recalculated by the viewer, not copied from the original export.
    (args.output / 'review.json').write_text(json.dumps(dict(version=1, photos=clean, results=[],
        refinement=dict(source_review_sha256=hashlib.sha256(args.review.read_bytes()).hexdigest(),
                        note='Proposed image-plane centers, not validated physical joint axes', summary=summary)), indent=2))
    (args.output / 'index.html').write_bytes(page(photos))
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
