"""Local joint annotation UI with HEIC decoding; no robot or network services imported."""
import argparse
import base64
import hashlib
import io
import json
import mimetypes
from urllib.parse import unquote, urlsplit
from review_assets import saved_assets
from joint_schema import migrate_photo, SCHEMA
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from PIL import Image, ImageOps
from pillow_heif import register_heif_opener
import cv2
import numpy as np
from analyze import detect

ROOT = Path(__file__).resolve().parent
SUFFIXES = {'.heic', '.heif', '.jpg', '.jpeg', '.png', '.webp', '.bmp', '.tif', '.tiff'}


def decode_photo(raw, candidates=False):
    register_heif_opener()
    with Image.open(io.BytesIO(raw)) as source:
        image = ImageOps.exif_transpose(source).convert('RGB')
        output = io.BytesIO()
        image.save(output, format='JPEG', quality=95)
    result = dict(id=hashlib.sha256(raw).hexdigest(), width=image.width, height=image.height,
                image='data:image/jpeg;base64,' + base64.b64encode(output.getvalue()).decode('ascii'))
    if candidates:
        bgr = cv2.cvtColor(np.array(image), cv2.COLOR_RGB2BGR)
        result['features'] = {f'D{i}': dict(fit, status='candidate', label='', role='unassigned',
                                          method='detected circle contour fit')
                              for i, (fit, _) in enumerate(detect(bgr, [0, 0, image.width, image.height]))
                              if fit['radius_px'] >= 15}
        result['features'].update({f'E{i}': dict(fit, status='candidate', label='', role='unassigned',
                                                method='detected ellipse contour fit')
                                   for i, (fit, _) in enumerate(detect(bgr, [0, 0, image.width, image.height], 'ellipse'))
                                   if min(fit['diameters_px']) >= 30})
    return result


def page(photos):
    return ((ROOT / 'review.html').read_text()
            .replace('/*SCHEMA*/', (ROOT / 'joint_schema.js').read_text())
            .replace('/*DATA*/', json.dumps([migrate_photo(p) for p in photos]).replace('<', '\\u003c'))
            .replace('/*MATH*/', (ROOT / 'review_math.js').read_text().replace('export function', 'function'))
            .replace('/*WORKSPACE*/', (ROOT / 'review_workspace.js').read_text())
            .replace('/*APP*/', (ROOT / 'review.js').read_text())).encode()


def handler_for(html):
    manifest, assets = saved_assets()
    class Handler(BaseHTTPRequestHandler):
        def respond(self, code, body, kind='text/plain; charset=utf-8'):
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.end_headers()
            self.wfile.write(body)

        def local_request(self):
            expected = f'127.0.0.1:{self.server.server_port}'
            return (self.headers.get('Host') == expected and
                    self.headers.get('Origin', f'http://{expected}') == f'http://{expected}')

        def do_GET(self):
            if not self.local_request():
                return self.respond(403, b'Local origin required')
            path = unquote(urlsplit(self.path).path)
            if path == '/analysis-manifest':
                return self.respond(200, json.dumps(manifest).encode(), 'application/json')
            if path in assets:
                asset = assets[path]
                return self.respond(200, asset.read_bytes(), mimetypes.guess_type(str(asset))[0] or 'application/octet-stream')
            if path != '/':
                return self.respond(404, b'Not found')
            self.respond(200, html() if callable(html) else html, 'text/html; charset=utf-8')

        def do_POST(self):
            if not self.local_request():
                return self.respond(403, b'Local origin required')
            if self.path != '/decode':
                return self.respond(404, b'Not found')
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= 50 * 1024 * 1024:
                    return self.respond(413, b'Choose an image smaller than 50 MB')
                raw = self.rfile.read(size)
                result = decode_photo(raw, candidates=True)
                self.respond(200, json.dumps(result).encode(), 'application/json')
            except Exception as exc:
                self.respond(400, ('Cannot decode image: ' + str(exc)).encode())

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('paths', nargs='*', type=Path, help='Images or folders to preload')
    parser.add_argument('--port', type=int, default=8878)
    parser.add_argument('--review', type=Path, help='Restore matching photo annotations from an export')
    args = parser.parse_args()
    paths = []
    for path in args.paths:
        paths.extend(sorted(p for p in path.iterdir() if p.suffix.lower() in SUFFIXES)
                     if path.is_dir() else [path])
    photos, seen = [], set()
    for path in paths:
        print(f'Loading {path.name}', flush=True)
        p = decode_photo(path.read_bytes(), candidates=True)
        if p['id'] in seen:
            continue
        seen.add(p['id'])
        p.update(name=path.name, measurements=[], pose='', scale=None, plane=None,
                 metadata={}, calibration=None, correction='EXIF oriented; no extra lens correction')
        photos.append(p)
    if args.review:
        reviewed = {p['id']: migrate_photo(p) for p in json.loads(args.review.read_text())['photos']}
        for p in photos:
            saved = reviewed.get(p['id'])
            if saved:
                if saved.get('calibration') is not None or [saved['width'], saved['height']] != [p['width'], p['height']]:
                    raise ValueError('Review calibration or dimensions do not match original photos')
                p['features'].update(saved['features'])
                for key in ('measurements', 'pose', 'scale', 'plane'):
                    p[key] = saved[key]
                p['connect_joints'] = bool(saved.get('connect_joints', False))
                p['label_schema'] = SCHEMA
                for key in ('legacy_features', 'legacy_measurements'):
                    p[key] = saved.get(key, {} if key == 'legacy_features' else [])
    server = ThreadingHTTPServer(('127.0.0.1', args.port), handler_for(lambda: page(photos)))
    print(f'Open http://127.0.0.1:{server.server_port} — Ctrl+C stops this annotation tool.', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
