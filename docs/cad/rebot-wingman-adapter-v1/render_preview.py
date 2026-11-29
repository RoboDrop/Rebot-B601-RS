"""Render deterministic CAD previews using STL triangles; requires Pillow/numpy."""
from pathlib import Path
import json
import math
import struct
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent
REPO = ROOT.parents[2]
P = json.loads((ROOT / 'parameters.json').read_text())
S = 2
BG = (246, 248, 250)
INK = (28, 42, 57)
MUTED = (86, 105, 120)


def font(size, bold=False):
    paths = ['/System/Library/Fonts/Supplemental/Arial Bold.ttf' if bold else '/System/Library/Fonts/Supplemental/Arial.ttf', '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf']
    for path in paths:
        if Path(path).exists():
            return ImageFont.truetype(path, round(size * S))
    return ImageFont.load_default()


def text(draw, xy, value, size=20, color=INK, bold=False):
    draw.text((xy[0] * S, xy[1] * S), value, font=font(size, bold), fill=color)


def load(path):
    b = Path(path).read_bytes()
    n = struct.unpack_from('<I', b, 80)[0]
    dtype = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])
    return np.frombuffer(b, dtype=dtype, offset=84, count=n)['vertices'].astype(float)


def camera(direction):
    look = np.array(direction, dtype=float)
    look /= np.linalg.norm(look)
    right = np.cross([0., 0., 1.], look)
    right /= np.linalg.norm(right)
    up = np.cross(look, right)
    return np.array([right, up, look])


def render(draw, objects, box, direction=(0.8, -1, 1.15)):
    rotation = camera(direction)
    triangles = np.concatenate([a for a, color in objects])
    basecolors = np.concatenate([np.tile(color, (len(a), 1)) for a, color in objects])
    projected = triangles @ rotation.T
    lo, hi = projected[:, :, :2].min(axis=(0, 1)), projected[:, :, :2].max(axis=(0, 1))
    scale = min((box[2] - box[0]) / (hi[0] - lo[0]), (box[3] - box[1]) / (hi[1] - lo[1])) * 0.88
    center = (lo + hi) / 2
    pixelcenter = np.array([(box[0] + box[2]) / 2, (box[1] + box[3]) / 2])
    points = (projected[:, :, :2] - center) * [scale, -scale] + pixelcenter
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    norm = np.linalg.norm(normals, axis=1)
    normals /= np.maximum(norm[:, None], 1e-20)
    light = np.array([0.2, -0.5, 0.84]); light /= np.linalg.norm(light)
    diffuse = np.abs(normals @ light)
    intensity = 0.48 + 0.52 * diffuse
    colors = np.clip(basecolors * intensity[:, None], 0, 255).astype(np.uint8)
    for index in np.argsort(projected[:, :, 2].mean(axis=1)):
        polygon = [tuple(p) for p in points[index] * S]
        draw.polygon(polygon, fill=tuple(colors[index]))
    def project(point):
        return (np.array(point) @ rotation.T)[:2] * [scale, -scale] - center * [scale, -scale] + pixelcenter
    return project


def finish(image, name):
    image.resize((image.width // S, image.height // S), Image.Resampling.LANCZOS).save(ROOT / name)


adapter = load(ROOT / 'rebot_wingman_adapter_v1_PROTOTYPE.stl')
orange = (234, 137, 57)
image = Image.new('RGB', (1500 * S, 920 * S), BG)
draw = ImageDraw.Draw(image)
text(draw, (55, 35), 'Rebot J6  /  WINGMAN adapter', 34, bold=True)
text(draw, (55, 83), 'PLA fit-check prototype     •     Dimensions in millimeters     •     No payload rating', 19, MUTED)
render(draw, [(adapter, orange)], (35, 135, 740, 630))
render(draw, [(adapter, orange)], (760, 135, 1465, 630), (0.7, -1, -1.2))
text(draw, (65, 640), 'WINGMAN face', 25, bold=True)
text(draw, (65, 680), '4 × M6 on Ø50  •  Ø31.9 pilot recess + entry chamfer', 19, MUTED)
text(draw, (65, 711), '6 deep M3 counterbores clear the locating boss.', 19, MUTED)
text(draw, (795, 640), 'Wrist face', 25, bold=True)
text(draw, (795, 680), 'Ø34 contact pad  •  2 mm relief around the wrist', 19, MUTED)
text(draw, (795, 711), '4 rear M6 nut pockets; retain nuts during assembly.', 19, MUTED)
draw.line((55 * S, 767 * S, 1445 * S, 767 * S), fill=(204, 214, 221), width=S)
text(draw, (65, 797), 'Ø74 overall  ×  16 high', 25, bold=True)
text(draw, (65, 840), 'Approx. 65 g of solid PLA, excluding supports and hardware.', 17, MUTED)
text(draw, (795, 797), 'Print the two fit coupons first', 25, bold=True)
text(draw, (795, 840), 'Confirm the bare J6 flange and WINGMAN pilot before the full print.', 17, MUTED)
finish(image, 'adapter_preview.png')

motor = load(REPO / 'public/robot/meshes/visual/motor_6.STL') * 1000
motor = np.stack([48 - motor[:, :, 2], motor[:, :, 1], motor[:, :, 0] - 36.5], axis=-1)
wing = load(REPO / 'docs/cad/triplea-wingman/stl/WM1-P-01-01-01_robot-side.stl')
wing = np.stack([wing[:, :, 0] + 1.7655282968, wing[:, :, 2] + 0.2636924751, 11.7451158708 - wing[:, :, 1]], axis=-1)
module = load(REPO / 'docs/cad/triplea-wingman/stl/WM1-A-01-01-01_electrical-robot-side-M8.stl')
t = module[:, :, 0] + 9.4054508
r = 46.55 - module[:, :, 2]
h = 2.4690849 - module[:, :, 1]
module = np.stack([(t + r) / math.sqrt(2), (t - r) / math.sqrt(2), h], axis=-1)

image = Image.new('RGB', (1500 * S, 1000 * S), BG)
draw = ImageDraw.Draw(image)
text(draw, (55, 35), 'Mount to the rotating J6 output', 34, bold=True)
text(draw, (55, 84), 'Remove the gripper, motor 7 and both stock gripper connector pieces.', 20, MUTED)
objects = [(motor, (69, 78, 88)), (adapter + [0, 0, 18], orange),
           (wing + [0, 0, 65], (133, 151, 166)), (module + [0, 0, 65], (94, 112, 125))]
project = render(draw, objects, (30, 125, 1010, 920), (1, -1.8, 0.7))
text(draw, (1000, 220), 'WINGMAN robot side', 23, bold=True)
text(draw, (1000, 255), 'Electrical module kept', 18, MUTED)
text(draw, (1000, 400), 'New printed adapter', 23, color=(164, 78, 23), bold=True)
text(draw, (1000, 435), 'M6 nuts + M6 × 20 screws', 18, MUTED)
text(draw, (1000, 590), 'Bare J6 wrist motor', 23, bold=True)
text(draw, (1000, 625), '6 × M3 × 8 + 0.5 mm washers', 18, MUTED)
text(draw, (1000, 658), 'Ø27 rotating-output pattern', 18, MUTED)
for point, y in [([0, 0, 76], 240), ([0, 0, 25], 420), ([0, 0, -12], 610)]:
    xy = project(point)
    draw.line((xy[0] * S, xy[1] * S, 970 * S, y * S), fill=(110, 128, 140), width=2 * S)
text(draw, (55, 943), 'Exploded CAD view. Fasteners and wiring omitted; module placement is an envelope-based illustration.', 17, MUTED)
finish(image, 'assembly_preview.png')
