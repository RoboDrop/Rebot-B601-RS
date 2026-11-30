"""Plot line-axis and interior angles from the complete, mean-bolt-normalized photo set."""
import argparse
import json
from pathlib import Path
import numpy as np
from plot_review import extract, write_csv, save, plt
from compare_bolt_scale import analyze
from normalize_review import normalize, metrics


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('review',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if args.output.exists():raise ValueError('Choose a new output directory')
    data=json.loads(args.review.read_text());_,stats=analyze(data);frames=normalize(extract(data),stats)
    args.output.mkdir(parents=True)
    plt.rcParams.update({'font.family':'DejaVu Sans','axes.spines.top':False,'axes.spines.right':False,'font.size':11})
    names=[f['name'].replace('IMG_','').replace('.HEIC','') for f in frames];x=np.arange(1,len(frames)+1)
    line_rows=[];joint_rows=[]
    for f in frames:
        for name,points in f['lines'].items():
            dx,dy=points[1]-points[0];a=float((np.degrees(np.arctan2(dy,dx))+90)%180-90)
            line_rows.append(dict(photo=f['name'],line=name,line_axis_angle_deg=a))
        m=metrics(f)
        for j in (3,4):joint_rows.append(dict(photo=f['name'],joint=f'J{j}',interior_angle_deg=m[f'angle_at_J{j}_deg']))
    write_csv(args.output/'line-angles.csv',line_rows);write_csv(args.output/'joint-angles.csv',joint_rows)
    for kind,labels,rows,key,title,ylabel in [
        ('line', ['J2–J3','J3–J4','J4–J5'],line_rows,'line_axis_angle_deg','Link directions relative to horizontal','Line-axis angle (degrees)'),
        ('joint',['J3','J4'],joint_rows,'interior_angle_deg','Interior angles between neighboring links','Interior angle (degrees)')]:
        fig,axes=plt.subplots(len(labels),1,figsize=(13,9 if kind=='line' else 7.5),squeeze=False)
        fig.suptitle(title,fontsize=18,y=.98)
        for label,ax,color in zip(labels,axes.flat,['#166b8f','#a65e24','#16816f']):
            series=[r[key] for r in rows if r[kind]==label];mean=np.mean(series)
            ax.scatter(x,series,color=color,s=60,zorder=3);ax.axhline(mean,color='#717b87',linestyle='--',linewidth=1,label=f'Mean {mean:.3f}°')
            ax.set_title(label,loc='left',fontweight='bold');ax.set_xticks(x,[f'{i}\n{n}' for i,n in zip(x,names)]);ax.set_xlabel('Image index / photo number (IMG_…HEIC)');ax.set_ylabel(ylabel)
            ax.grid(axis='y',alpha=.2);ax.ticklabel_format(axis='y',useOffset=False);ax.margins(y=.3);ax.legend(loc='best',frameon=False,fontsize=10)
            if label=='J2–J3':ax.set_ylim(-.1,.1)
        caption=f'Source: {args.review.name} · seven complete J2–J5 photos · J2 at origin; J2→J3 horizontal; mean-bolt scaling.\n'
        caption+=('Unoriented line axes, modulo 180°, shown in [−90°, 90°). Positive rotation is clockwise because image Y points down.\nJ2–J3 is 0° by alignment. Uniform scaling does not change these angles.' if kind=='line' else 'Interior angles are 0–180° at the labeled middle joint: J2–J3–J4 and J3–J4–J5.\nThese are projected photo angles, not yet mapped to model motor rotations; scaling and alignment preserve them.')
        fig.subplots_adjust(top=.9,bottom=.18,hspace=.65)
        save(fig,args.output,kind+'-angles',caption)
    print(json.dumps({label:{'min':min(r['line_axis_angle_deg'] for r in line_rows if r['line']==label),'max':max(r['line_axis_angle_deg'] for r in line_rows if r['line']==label)} for label in ['J2–J3','J3–J4','J4–J5']},indent=2))


if __name__=='__main__':main()
