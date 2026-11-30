"""Translate to J2, rotate J2→J3 horizontal, then scale by mean fitted bolt diameter."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from plot_review import extract, align, slope, plot_set, save, write_csv, plt
from compare_bolt_scale import analyze


def interior(a, b, c):
    u, v = a-b, c-b
    n = np.linalg.norm(u)*np.linalg.norm(v)
    if n < 1e-12: raise ValueError('Coincident joint centers')
    return float(np.degrees(np.arccos(np.clip(u@v/n, -1, 1))))


def metrics(f):
    c=f['centers']
    lengths={f'J{j}–J{j+1}':float(np.linalg.norm(c[f'J{j+1}']-c[f'J{j}'])) for j in (2,3,4)}
    return dict(photo=f['name'], **lengths,
                ratio_J34_J23=lengths['J3–J4']/lengths['J2–J3'],
                ratio_J45_J23=lengths['J4–J5']/lengths['J2–J3'],
                angle_at_J3_deg=interior(c['J2'],c['J3'],c['J4']),
                angle_at_J4_deg=interior(c['J3'],c['J4'],c['J5']))


def normalize(frames, summaries):
    means={s['photo']:s['mean_diameter_px'] for s in summaries if s['count']==4 and all(s[j] is not None for j in ('J2','J3','J4','J5'))}
    complete=[f for f in frames if f['name'] in means and all(j in f['centers'] for j in ('J2','J3','J4','J5'))]
    aligned,_=align(complete)
    normalized=[]
    for original, f in zip(complete,aligned):
        d=means[f['name']]
        new=dict(f, mean_bolt_diameter_px=d, centers={j:p/d for j,p in f['centers'].items()}, lines={j:p/d for j,p in f['lines'].items()})
        # Invariant checks use the raw source coordinates independently.
        assert np.allclose(new['centers']['J2'],[0,0],atol=1e-12)
        assert new['centers']['J3'][0]>0 and abs(new['centers']['J3'][1])<1e-12
        for a in original['centers']:
            for b in original['centers']:
                assert np.isclose(np.linalg.norm(new['centers'][a]-new['centers'][b]),np.linalg.norm(original['centers'][a]-original['centers'][b])/d,rtol=1e-12,atol=1e-12)
        for line in f['lines']:
            before,after=slope(f['lines'][line]),slope(new['lines'][line])
            assert (before is None and after is None) or np.isclose(before,after,rtol=1e-12,atol=1e-12)
        a,b=metrics(original),metrics(new)
        for key in ('ratio_J34_J23','ratio_J45_J23','angle_at_J3_deg','angle_at_J4_deg'):
            assert np.isclose(a[key],b[key],rtol=1e-12,atol=1e-10)
        normalized.append(new)
    return normalized


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('review',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if args.output.exists():raise ValueError('Choose a new output directory')
    data=json.loads(args.review.read_text());frames=extract(data);_,summaries=analyze(data)
    normalized=normalize(frames,summaries)
    args.output.mkdir(parents=True)
    plt.rcParams.update({'font.family':'DejaVu Sans','axes.spines.top':False,'axes.spines.right':False,'font.size':10})
    plot_set(normalized,args.output,True,args.review.name,normalized=True)
    rows=[metrics(f) for f in normalized]
    write_csv(args.output/'geometry-comparison.csv',rows)
    factors=[dict(photo=f['name'],mean_bolt_diameter_px=f['mean_bolt_diameter_px'],scale_bolt_diameters_per_pixel=1/f['mean_bolt_diameter_px'],rotation_degrees=f['rotation_degrees']) for f in normalized]
    write_csv(args.output/'transforms.csv',factors)
    spreads=[]
    for key in list(rows[0])[1:]:
        v=np.array([r[key] for r in rows]);mean=float(v.mean())
        spreads.append(dict(metric=key,mean=mean,min=float(v.min()),max=float(v.max()),range=float(np.ptp(v)),sample_sd=float(v.std(ddof=1)),range_pct_of_mean=float(np.ptp(v)/abs(mean)*100)))
    write_csv(args.output/'geometry-spread.csv',spreads)
    # Spread excludes the alignment constraints: J2 and J3's Y are fixed by construction.
    center_spreads=[]
    for j in ('J3','J4','J5'):
        pts=np.array([f['centers'][j] for f in normalized]);mean=pts.mean(axis=0)
        center_spreads.append(dict(joint=j,mean_x=float(mean[0]),mean_y=float(mean[1]),range_x=float(np.ptp(pts[:,0])),range_y=float(np.ptp(pts[:,1])),rms_distance_from_mean=float(np.sqrt(np.mean(np.sum((pts-mean)**2,axis=1))))))
    write_csv(args.output/'center-spread.csv',center_spreads)
    fig,axes=plt.subplots(2,3,figsize=(15,9));x=np.arange(1,len(rows)+1);names=[r['photo'].replace('IMG_','').replace('.HEIC','') for r in rows]
    fig.suptitle('Same-pose agreement after mean-bolt scaling',fontsize=18,y=.98)
    keys=['J2–J3','J3–J4','J4–J5','ratio_J34_J23','ratio_J45_J23']
    titles=['J2–J3 length','J3–J4 length','J4–J5 length','J3–J4 / J2–J3','J4–J5 / J2–J3']
    for key,title,ax in zip(keys,titles,axes.flat):
        vals=[r[key] for r in rows];ax.scatter(x,vals,color='#166b8f');ax.axhline(np.mean(vals),color='#687580',linestyle='--',linewidth=1)
        ax.set_title(title,loc='left');ax.set_ylabel('Bolt diameters' if key in keys[:3] else 'Length ratio (dimensionless)')
    ax=axes[1,2]
    for key,label,color,marker in [('angle_at_J3_deg','At J3','#166b8f','o'),('angle_at_J4_deg','At J4','#a65e24','s')]:ax.scatter(x,[r[key] for r in rows],label=label,color=color,marker=marker)
    ax.set_title('Interior joint angles',loc='left');ax.set_ylabel('Angle (degrees)');ax.legend(frameon=False)
    for ax in axes.flat:
        ax.set_xticks(x,names,rotation=35);ax.set_xlabel('Photo (IMG_…HEIC)');ax.grid(axis='y',alpha=.2);ax.ticklabel_format(axis='y',useOffset=False);ax.margins(y=.25)
    fig.subplots_adjust(top=.9,bottom=.17,hspace=.45,wspace=.35)
    save(fig,args.output,'geometry-consistency','Source: '+args.review.name+' · 7 complete J2–J5 photos · operator reports unchanged robot pose.\nDashed lines: cross-photo means. Ratios and angles are independent of uniform scale; remaining variation can include projection and fitting effects.\nMean bolt diameter is used as a relative unit; no physical millimeter calibration or perspective correction is applied.')
    provenance=dict(source=args.review.name,source_sha256=hashlib.sha256(args.review.read_bytes()).hexdigest(),
        order=['subtract original J2','rotate by negative original J2→J3 angle','divide by arithmetic mean of J2–J5 fitted bolt diameters'],
        formula='p_scaled = R(-atan2(J3_y-J2_y,J3_x-J2_x)) @ (p-J2) / mean(2*r_J2,2*r_J3,2*r_J4,2*r_J5)',
        original_images_modified=False,unit='mean-bolt-diameter units',positive_y='downward',photo_count=len(normalized),
        excluded=['IMG_1425.HEIC','IMG_1426.HEIC'],transforms=factors,metric_spreads=spreads,center_spreads=center_spreads,
        checks='J2 origin; J3 positive X / zero Y; all distances divided by mean diameter; all aligned slopes, interior angles and length ratios preserved')
    (args.output/'provenance.json').write_text(json.dumps(provenance,indent=2))
    print(json.dumps(spreads,indent=2))


if __name__=='__main__':main()
