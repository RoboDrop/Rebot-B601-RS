"""Plot exported photo joint centers and slopes, before/after rigid J2/J3 alignment."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path

os.environ.setdefault('MPLCONFIGDIR', '/tmp/rebot-photo-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def extract(review):
    frames = []
    for photo in sorted(review['photos'], key=lambda p: p['name']):
        centers = {}
        for f in photo['features'].values():
            if f.get('kind') in ('circle', 'ellipse') and f.get('status') == 'accepted' and f.get('label') in ('J2', 'J3', 'J4', 'J5'):
                if f['label'] in centers:
                    raise ValueError('Duplicate joint label in ' + photo['name'])
                centers[f['label']] = np.array(f['center_px'], dtype=float)
        lines = {}
        for f in photo['features'].values():
            if f.get('kind') != 'line' or f.get('status') != 'accepted':
                continue
            points = np.array(f['endpoints_px'], dtype=float)
            if f.get('joint_center_ids'):
                points = np.array([photo['features'][i]['center_px'] for i in f['joint_center_ids']], dtype=float)
            lines[f['label']] = points
        frames.append(dict(name=photo['name'], centers=centers, lines=lines, dimensions=[photo['width'], photo['height']]))
    return frames


def align(frames):
    output, excluded = [], []
    for f in frames:
        if not all(j in f['centers'] for j in ('J2', 'J3')):
            excluded.append(f['name'])
            continue
        origin = f['centers']['J2']
        d = f['centers']['J3'] - origin
        length = np.linalg.norm(d)
        if length < 1e-9:
            raise ValueError('Coincident J2/J3 in ' + f['name'])
        c, s = d / length
        rotation = np.array([[c, s], [-s, c]])
        convert = lambda p: (np.asarray(p) - origin) @ rotation.T
        centers = {j: convert(p) for j, p in f['centers'].items()}
        centers['J2'] = np.zeros(2)
        centers['J3'] = np.array([length, 0.0])
        lines = {name: convert(points) for name, points in f['lines'].items()}
        # Eliminate only floating-point roundoff on the reference line.
        for name, points in lines.items():
            if name == 'J2–J3':
                points[:, 1] = 0.0
        output.append(dict(f, centers=centers, lines=lines, rotation_degrees=float(-np.degrees(np.arctan2(d[1], d[0])))))
    return output, excluded


def slope(points):
    dx, dy = points[1] - points[0]
    return None if abs(dx) < 1e-9 else float(dy / dx)


def write_csv(path, rows):
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def save(fig, folder, name, caption):
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    for ax in fig.axes:
        placed = []
        for text in ax.texts:
            if not isinstance(text, matplotlib.text.Annotation):
                continue
            for dx, dy in [(5, 8), (5, -14), (-35, 8), (-35, -14), (5, 24), (5, -30), (-35, 24), (-35, -30)]:
                text.set_position((dx, dy))
                box = text.get_window_extent(renderer).expanded(1.08, 1.15)
                if not any(box.overlaps(other) for other in placed):
                    break
            placed.append(box)
    fig.text(.02, .015, caption, fontsize=9, color='#475569', va='bottom')
    fig.savefig(folder / (name + '.png'), dpi=170, facecolor='white')
    fig.savefig(folder / (name + '.svg'), facecolor='white')
    plt.close(fig)


def plot_set(frames, folder, aligned, source, normalized=False):
    prefix = 'scaled' if normalized else 'aligned' if aligned else 'original'
    unit = 'bolt diameters' if normalized else 'px'
    csv_unit = 'bolt_diameters' if normalized else 'px'
    title = 'J2 at origin · J2→J3 horizontal · no rescaling' if aligned else 'Original image coordinates · X right, Y down'
    if normalized:
        title = 'J2 at origin · J2→J3 horizontal · divided by per-image mean bolt diameter'
    names = [f['name'].removeprefix('IMG_').removesuffix('.HEIC') for f in frames]
    caption = f'Source: {source} · photos ' + ', '.join(names) + '\n'
    caption += ('Rigid translation + rotation only; pixel scale and perspective differences remain.' if aligned else '1425/1426 are portrait close-ups; other photos are landscape. These are separate photo views, not a motion trace.')
    if normalized:
        caption = f'Source: {source} · photos ' + ', '.join(names) + '\n' + 'Scale: 1 unit = each image’s mean J2–J5 bolt diameter. Translation and rotation aligned; perspective remains.'
    xpos = np.arange(len(frames))
    joints = ['J2', 'J3', 'J4', 'J5']
    fig, axes = plt.subplots(4, 2, figsize=(14, 12), layout=None)
    fig.suptitle('Joint center coordinates by photo\n' + title, fontsize=17, y=.98)
    for r, joint in enumerate(joints):
        for dim, axis in enumerate(('X', 'Y')):
            ax = axes[r, dim]
            values = [f['centers'].get(joint, np.array([np.nan, np.nan]))[dim] for f in frames]
            ax.plot(xpos, values, 'o', color='#166b8f' if dim == 0 else '#a65e24', markersize=6)
            ax.set_title(f'{joint} · {axis}', loc='left', fontweight='bold')
            ax.set_xticks(xpos, names, rotation=35)
            ax.set_xlabel('Photo (IMG_…HEIC)')
            ax.set_ylabel(f'{axis}{"′" if aligned else ""} coordinate ({unit})')
            ax.ticklabel_format(axis='y', style='plain', useOffset=False)
            ax.grid(axis='y', alpha=.2)
            if not aligned:
                ax.axvspan(-.4, 1.4, color='#e2e8f0', alpha=.4)
    fig.subplots_adjust(top=.9, bottom=.11, hspace=.75, wspace=.22)
    save(fig, folder, prefix + '-coordinates', caption)

    fig, axes = plt.subplots(2, 2, figsize=(13, 11))
    fig.suptitle('Individual joint centers · X versus Y\n' + title, fontsize=17, y=.98)
    for joint, ax in zip(joints, axes.flat):
        points = [(i, f['centers'][joint]) for i, f in enumerate(frames) if joint in f['centers']]
        ax.set_title(joint, loc='left', fontsize=14, fontweight='bold')
        for k, (i, p) in enumerate(sorted(points, key=lambda item: item[1][0])):
            ax.scatter(*p, color='#166b8f', s=35, marker='s' if not aligned and names[i] in ('1425', '1426') else 'o')
            if joint == 'J2' and aligned:
                continue
            ax.annotate(names[i], p, xytext=(5, -14 if aligned and joint == 'J3' and k % 2 else 8), textcoords='offset points', fontsize=9)
        if joint == 'J2' and aligned:
            ax.annotate(f'All {len(points)} photos: (0, 0)', (0, 0), xytext=(10, 12), textcoords='offset points')
            ax.set_xlim(-1, 1)
            ax.set_ylim(-1, 1)
        ax.set_xlabel(f'X{"′" if aligned else ""} ({unit}) →')
        ax.set_ylabel(f'Y{"′" if aligned else ""} ({unit}), positive downward')
        ax.invert_yaxis()
        ax.set_aspect('equal', adjustable='datalim')
        ax.margins(.18)
        ax.grid(alpha=.2)
    fig.subplots_adjust(top=.89, bottom=.12, hspace=.32, wspace=.3)
    save(fig, folder, prefix + '-centers-xy', caption + '\nEach panel has its own axis range; photo numbers label the points.')

    line_names = sorted({name for f in frames for name in f['lines']})
    fig, axes = plt.subplots(len(line_names), 1, figsize=(13, 9), squeeze=False)
    fig.suptitle('Neighboring-joint line slopes by photo\n' + title, fontsize=17, y=.98)
    slope_rows = []
    for name, ax in zip(line_names, axes.flat):
        values = []
        for f in frames:
            points = f['lines'].get(name)
            value = slope(points) if points is not None else None
            values.append(np.nan if value is None else value)
            if points is not None:
                slope_rows.append(dict(photo=f['name'], line=name, **{f'x1_{csv_unit}':points[0, 0], f'y1_{csv_unit}':points[0, 1],
                                       f'x2_{csv_unit}':points[1, 0], f'y2_{csv_unit}':points[1, 1]}, slope_dy_dx='' if value is None else value,
                                       status='vertical / undefined' if value is None else 'finite'))
        ax.plot(xpos, values, 'o', color='#166b8f', markersize=7)
        ax.set_title(name, loc='left', fontweight='bold')
        ax.set_xticks(xpos, names)
        ax.set_xlabel('Photo (IMG_…HEIC)')
        ax.set_ylabel('Slope ΔY / ΔX (dimensionless)')
        ax.grid(axis='y', alpha=.2)
        ax.ticklabel_format(axis='y', style='plain', useOffset=False)
        if aligned and name == 'J2–J3':
            ax.set_ylim(-.01, .01)
        else:
            ax.margins(y=.25)
    fig.subplots_adjust(top=.88, bottom=.13, hspace=.7)
    save(fig, folder, prefix + '-slopes', caption + '\nOnly exported segments are plotted. Missing segments are omitted; vertical slopes are undefined. Panel Y-axis ranges differ.')
    center_rows = [dict(photo=f['name'], joint=j, **{f'x_{csv_unit}':p[0], f'y_{csv_unit}':p[1]}) for f in frames for j, p in f['centers'].items()]
    write_csv(folder / (prefix + '-centers.csv'), center_rows)
    write_csv(folder / (prefix + '-slopes.csv'), slope_rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('review', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise ValueError('Choose a new output directory')
    data = json.loads(args.review.read_text())
    frames = extract(data)
    aligned, excluded = align(frames)
    # Translation/rotation must preserve every center-to-center distance.
    for new in aligned:
        old = next(f for f in frames if f['name'] == new['name'])
        assert np.allclose(new['centers']['J2'], [0, 0])
        assert new['centers']['J3'][0] > 0 and new['centers']['J3'][1] == 0
        for a in old['centers']:
            for b in old['centers']:
                assert np.isclose(np.linalg.norm(old['centers'][a]-old['centers'][b]), np.linalg.norm(new['centers'][a]-new['centers'][b]))
    args.output.mkdir(parents=True)
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'axes.spines.top': False, 'axes.spines.right': False, 'font.size': 10})
    plot_set(frames, args.output, False, args.review.name)
    plot_set(aligned, args.output, True, args.review.name)
    summary = dict(source=str(args.review), source_sha256=hashlib.sha256(args.review.read_bytes()).hexdigest(),
                   original_photos=len(frames), aligned_photos=len(aligned), excluded_from_alignment=excluded,
                   transformation='q=(p-J2); Xprime=cos(theta)*qx+sin(theta)*qy; Yprime=-sin(theta)*qx+cos(theta)*qy; theta=atan2(J3y-J2y,J3x-J2x)',
                   scale='pixels, no rescaling', y_convention='positive downward', rotations={f['name']:f['rotation_degrees'] for f in aligned})
    (args.output / 'provenance.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
