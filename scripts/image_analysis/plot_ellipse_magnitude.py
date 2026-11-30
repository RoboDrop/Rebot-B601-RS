"""Display ellipse flattening numerically and with explicitly exaggerated glyphs."""
import argparse
import json
from pathlib import Path
import numpy as np
from PIL import Image
from analyze_bolt_patterns import plt, save, write_csv
from matplotlib.patches import Ellipse, Circle


def axial_difference(a,b):
    return float(abs((a-b+90)%180-90))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('selections',type=Path);p.add_argument('--review',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    args.output.mkdir(parents=True,exist_ok=True);out=args.output
    data=json.loads(args.selections.read_text());photos=json.loads((args.review/'source-metadata.json').read_text())
    paths={p['name']:args.review/p['image'] for p in photos};names=sorted(paths)
    rows=[];pairs=[];lookup={}
    for r in data:
        f=r['central_ellipse'];q=f['minor_major_ratio']
        minor=[g['minor_major_ratio'] for g in r['candidates']]
        weights=1-np.array(minor)
        # Axial orientation is modulo 180. More circular fits contribute less.
        z=np.sum(weights*np.exp(2j*np.deg2rad([g['major_axis_angle_deg'] for g in r['candidates']])))
        theta=float(np.rad2deg(np.angle(z))/2%180)
        row=dict(photo=r['photo'],joint=r['joint'],central_flattening_pct=100*(1-q),
                 central_eccentricity=float(np.sqrt(1-q*q)),central_major_axis_deg=f['major_axis_angle_deg'],
                 surrounding_mean_flattening_pct=float(100*np.mean(weights)),
                 surrounding_sd_flattening_pct=float(100*np.std(weights,ddof=1)),
                 surrounding_weighted_major_axis_deg=theta,
                 surrounding_axial_coherence=float(abs(z)/sum(weights)))
        rows.append(row);lookup[r['photo'],r['joint']]=row
    for name in names:
        for a,b in [('J2','J5'),('J3','J4')]:
            ra,rb=lookup[name,a],lookup[name,b]
            pairs.append(dict(photo=name,pair=a+'/'+b,
                         surrounding_axis_difference_deg=axial_difference(ra['surrounding_weighted_major_axis_deg'],rb['surrounding_weighted_major_axis_deg']),
                         central_axis_difference_deg=axial_difference(ra['central_major_axis_deg'],rb['central_major_axis_deg'])))
    write_csv(out/'ellipse-magnitude.csv',rows);write_csv(out/'paired-directions.csv',pairs)
    fig,axes=plt.subplots(2,2,figsize=(13,8),sharey=True)
    for ax,j in zip(axes.flat,['J2','J3','J4','J5']):
        rr=[lookup[n,j] for n in names];x=np.arange(len(rr))
        ax.bar(x-.19,[r['central_flattening_pct'] for r in rr],width=.36,color='#166b8f',label='Central feature')
        ax.bar(x+.19,[r['surrounding_mean_flattening_pct'] for r in rr],width=.36,color='#a65e24',label='Surrounding bolts: mean ± SD',yerr=[r['surrounding_sd_flattening_pct'] for r in rr],capsize=3)
        for xx,r in zip(x,rr):
            ax.text(xx-.19,r['central_flattening_pct']+.3,f"{r['central_flattening_pct']:.1f}",ha='center',fontsize=8)
            ax.text(xx+.19,r['surrounding_mean_flattening_pct']+r['surrounding_sd_flattening_pct']+.3,f"{r['surrounding_mean_flattening_pct']:.1f}",ha='center',fontsize=8)
        ax.set(title=j,xlabel='Image number',ylabel='Flattening = 100 × (1 − minor/major) [%]',ylim=(0,16))
        ax.set_xticks(x,[n[4:8] for n in names]);ax.grid(axis='y',alpha=.2);ax.legend(fontsize=8,frameon=False)
    fig.suptitle('How far each fitted ellipse departs from a circle')
    fig.text(.06,.01,'Source: seven J2–J5 photos; existing ellipse fits, no refitting or correction. All panels use the same scale.\n0% = circle; 10% = minor axis is 90% of major axis. Error bars are bolt-to-bolt SD, not uncertainty in the mean.',fontsize=9)
    fig.tight_layout(rect=[0,.07,1,.96]);save(fig,out,'flattening-magnitude')
    for name in names:
        im=np.asarray(Image.open(paths[name]));fig,axes=plt.subplots(2,4,figsize=(16,8),gridspec_kw={'height_ratios':[3,1.5]})
        for col,j in enumerate(['J2','J3','J4','J5']):
            r=next(r for r in data if r['photo']==name and r['joint']==j);f=r['central_ellipse'];row=lookup[name,j]
            ax=axes[0,col];x,y,w,h=r['roi'];ax.imshow(im[y:y+h,x:x+w],extent=(x,x+w,y+h,y));ax.set_xlim(x,x+w);ax.set_ylim(y+h,y);ax.axis('off')
            for i,g in enumerate(r['candidates']+[f]):
                c=np.array(g['center_px']);major=max(g['diameters_px']);minor=min(g['diameters_px']);theta=g['major_axis_angle_deg']
                ax.add_patch(Ellipse(c,major,minor,angle=theta,fill=False,edgecolor='#55ee88',lw=1))
                v=np.array([np.cos(np.deg2rad(theta)),np.sin(np.deg2rad(theta))])*major/2
                ax.plot([c[0]-v[0],c[0]+v[0]],[c[1]-v[1],c[1]+v[1]],color='#45bfff',lw=1)
                ax.text(c[0],c[1],f"{g['flattening_pct']:.1f}%",color='white',ha='center',va='center',fontsize=8,
                        bbox=dict(facecolor='black',alpha=.72,edgecolor='none',pad=1))
            ax.set_title(f"{j}  central flattening {row['central_flattening_pct']:.1f}%\nSurrounding mean {row['surrounding_mean_flattening_pct']:.1f}%",fontsize=11)
            ax=axes[1,col];ax.add_patch(Circle((0,0),1,fill=False,edgecolor='#999999',ls='--'))
            q=f['minor_major_ratio'];theta=f['major_axis_angle_deg']
            ax.add_patch(Ellipse((0,0),2,2*q,angle=theta,fill=False,edgecolor='#166b8f',lw=2,label='Actual shape'))
            ax.add_patch(Ellipse((0,0),2,2*(1-5*(1-q)),angle=theta,fill=False,edgecolor='#a65e24',lw=2,label='5× flattening'))
            ax.set(xlim=(-1.25,1.25),ylim=(1.25,-1.25));ax.set_aspect('equal');ax.axis('off')
            ax.set_title(f"Central axis ratio {q:.3f} · e = {row['central_eccentricity']:.3f}",fontsize=10)
        fig.suptitle(name+' — numbers show measured flattening (%)',fontsize=16)
        fig.text(.06,.015,'Top: original image geometry, true fitted ellipses; blue lines show major-axis direction. Bottom: central ellipse only, major diameter normalized.\nDashed gray = circle; blue = actual shape; orange = 5× flattening, direction preserved (visual aid only). e = √(1 − (minor/major)²).\nFlattening and mathematical eccentricity are different quantities. Apparent shape does not uniquely determine camera tilt or lens distortion.',fontsize=10)
        fig.tight_layout(rect=[0,.10,1,.95]);fig.subplots_adjust(hspace=.30);save(fig,out,name[:8]+'-magnitude-overlay')
    print(json.dumps(pairs,indent=2))


if __name__=='__main__':main()
