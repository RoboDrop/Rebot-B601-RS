"""Compare selected bolt-circle diameters without changing image geometry or calibration."""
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


def analyze(data):
    records, summary = [], []
    for p in sorted(data['photos'], key=lambda x: x['name']):
        by_joint = {}
        for f in p['features'].values():
            if f.get('status') != 'accepted' or f.get('kind') not in ('circle', 'ellipse') or f.get('label') not in ('J2','J3','J4','J5'):
                continue
            joint = f['label']
            if joint in by_joint:
                raise ValueError(f'Duplicate label: {p["name"]} {joint}')
            valid = f.get('method') != 'manual center' and 'residual_rms_px' in f and f.get('point_count', 0) >= 3
            diameter = (float(np.sqrt(np.prod(f['diameters_px']))) if f['kind']=='ellipse'
                        else 2 * f['radius_px']) if valid else None
            if diameter is not None and not (np.isfinite(diameter) and diameter > 0):
                raise ValueError('Invalid diameter')
            by_joint[joint] = diameter
            records.append(dict(photo=p['name'], joint=joint, diameter_px=diameter,
                                fit_kind=f['kind'], diameter_definition='area-equivalent sqrt(major*minor)' if f['kind']=='ellipse' else '2*radius',
                                fit_rms_px=f.get('residual_rms_px') if valid else None,
                                coverage=f.get('angular_coverage_fraction') if valid else None,
                                status='fitted' if valid else 'excluded: manual marker, not measured radius'))
        vals = np.array([v for v in by_joint.values() if v is not None])
        if not len(vals):
            continue
        mean = float(vals.mean())
        row = dict(photo=p['name'], count=len(vals), **{j:by_joint.get(j) for j in ('J2','J3','J4','J5')},
                   mean_diameter_px=mean, median_diameter_px=float(np.median(vals)),
                   sample_sd_px=float(vals.std(ddof=1)) if len(vals)>1 else None,
                   range_pct_of_mean=float(np.ptp(vals)/mean*100) if len(vals)>1 else None,
                   max_abs_deviation_pct=float(np.max(np.abs(vals/mean-1))*100) if len(vals)>1 else None)
        summary.append(row)
    for row in records:
        s = next(s for s in summary if s['photo'] == row['photo'])
        row['deviation_pct_of_image_mean'] = (row['diameter_px']/s['mean_diameter_px']-1)*100 if row['diameter_px'] is not None else None
    return records, summary


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('review',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--complete-only',action='store_true',help='Only photos with fitted J2, J3, J4 and J5 circles')
    args=parser.parse_args()
    if args.output.exists():raise ValueError('Choose a new output directory')
    records, summary=analyze(json.loads(args.review.read_text()))
    if args.complete_only:
        summary=[s for s in summary if s['count']==4 and all(s[j] is not None for j in ('J2','J3','J4','J5'))]
        names={s['photo'] for s in summary}
        records=[r for r in records if r['photo'] in names]
    args.output.mkdir(parents=True)
    for name,rows in [('diameters',records),('per-image-summary',summary)]:
        with (args.output/(name+'.csv')).open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    (args.output/'analysis.json').write_text(json.dumps(dict(source=args.review.name,
        source_sha256=hashlib.sha256(args.review.read_bytes()).hexdigest(),
        assumption='Same physical bolt diameter and same selected circular boundary at each joint; not independently validated',
        diameter_definition='2 × selected fitted radius; no new fit or averaging of pixel edges',
        summary=summary,diameters=records),indent=2))
    plt.rcParams.update({'font.family':'DejaVu Sans','axes.spines.top':False,'axes.spines.right':False,'font.size':11})
    fig=plt.figure(figsize=(14,12));grid=fig.add_gridspec(2,1,height_ratios=[1,1.2],hspace=.22)
    top=fig.add_subplot(grid[0]);top.axis('off')
    labels=['Photo','J2 (px)','J3 (px)','J4 (px)','J5 (px)','Mean (px)','Range / mean','Max deviation']
    rows=[]
    for s in summary:
        fmt=lambda v:'—' if v is None else f'{v:.2f}'
        rows.append([s['photo'].replace('IMG_','').replace('.HEIC',''),*[fmt(s[j]) for j in ('J2','J3','J4','J5')],fmt(s['mean_diameter_px']),
                     'not comparable' if s['range_pct_of_mean'] is None else f'{s["range_pct_of_mean"]:.2f}%',
                     'not comparable' if s['max_abs_deviation_pct'] is None else f'{s["max_abs_deviation_pct"]:.2f}%'])
    table=top.table(cellText=rows,colLabels=labels,loc='center',cellLoc='center',colWidths=[.1,.115,.115,.115,.115,.12,.16,.16]);table.auto_set_font_size(False);table.set_fontsize(10);table.scale(1,1.8)
    for (r,c),cell in table.get_celld().items():
        cell.set_edgecolor('#d6dce3');cell.set_linewidth(.6)
        if r==0:cell.set_facecolor('#e8edf2');cell.set_text_props(weight='bold')
        elif c==5:cell.set_facecolor('#eef5f8')
    top.set_title('Selected bolt-circle diameters—not motor or joint-body sizes',loc='left',fontsize=14,pad=8)
    ax=fig.add_subplot(grid[1]);positions=np.arange(len(summary));names=[s['photo'].replace('IMG_','').replace('.HEIC','') for s in summary]
    for n,(joint,color,marker) in enumerate(zip(('J2','J3','J4','J5'),('#166b8f','#313c48','#aa641f','#6d7180'),('o','s','^','D'))):
        xx=[];yy=[]
        for i,s in enumerate(summary):
            if s[joint] is not None and s['count']>1:xx.append((s[joint]/s['mean_diameter_px']-1)*100);yy.append(i+(n-1.5)*.13)
        ax.scatter(xx,yy,label=joint,color=color,marker=marker,s=45)
    ax.axvline(0,color='#687580',linewidth=1)
    ax.set_yticks(positions,names);ax.invert_yaxis();ax.grid(axis='x',alpha=.2)
    ax.set_ylabel('Photo (IMG_…HEIC)');ax.set_xlabel('Diameter deviation from that photo’s mean (%)')
    ax.set_title('How closely do equal-size bolt circles agree within each photo?',loc='left',fontsize=14,pad=16)
    ax.legend(ncol=4,loc='lower right',frameon=False)
    if any(s['count']==1 for s in summary):
        ax.text(.98,.02,'One-fit photos have no within-photo comparison',transform=ax.transAxes,ha='right',fontsize=9,color='#596675')
    fig.suptitle('Can one bolt-based scale represent each image?',fontsize=19,y=.975)
    fig.subplots_adjust(top=.91,bottom=.16,left=.08,right=.96)
    fig.text(.035,.035,'Source: '+args.review.name+f' · {len(summary)} photos · {sum(s["count"] for s in summary)} fitted diameters · '+('Only complete J2–J5 photos; IMG_1425 and IMG_1426 excluded.' if args.complete_only else 'Manual marker radii excluded.')+'\n'
             'Mean is unweighted over available fitted joints. Range = (largest − smallest) / mean. Max deviation = largest |diameter / mean − 1|.\n'
             'These are observed within-photo differences, not measurement uncertainty. Equal physical bolt size is an assumption supplied by the operator.\n'
             'A mean provides approximate relative scaling; it cannot remove depth, perspective, lens distortion, or inconsistent edge selection.',fontsize=9,color='#475569',linespacing=1.55)
    for ext in ('png','svg'):fig.savefig(args.output/('bolt-diameter-comparison.'+ext),dpi=170,facecolor='white')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':main()
