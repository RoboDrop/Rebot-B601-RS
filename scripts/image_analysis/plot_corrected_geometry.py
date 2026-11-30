"""Dedicated X/Y and angle plots after shared projective correction and alignment."""
import argparse,json,hashlib
from pathlib import Path
import numpy as np
from joint_schema import SCHEMA
from analyze_bolt_patterns import plt,save,write_csv


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('analysis',type=Path);p.add_argument('--output',type=Path,required=True);p.add_argument('--exclude',nargs='*',default=[]);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    source=json.loads(a.analysis.read_text());assert source.get('label_schema')==SCHEMA, 'Rebuild analysis with current joint schema';records=source['photos'];frames=[r['methods']['shared_projective'] for r in records];points=np.array([f['centers'] for f in frames]);names=[r['photo'][4:8] for r in records];x=np.arange(1,len(names)+1);joints=['J2','J3','J4'];colors=['#56616e','#166b8f','#a65e24','#16816f']
    excluded=set(a.exclude);unknown=excluded-{r['photo'] for r in records}
    if unknown:raise ValueError(f'Unknown exclusions: {unknown}')
    keep=np.array([r['photo'] not in excluded for r in records]);n=int(keep.sum())
    if n<3:raise ValueError('At least three retained images required')
    assert np.allclose(points[:,0],0,atol=1e-10)
    assert np.allclose(points[:,1,1],0,atol=1e-10) and np.all(points[:,1,0]>0)
    points[:,0]=0;points[:,1,1]=0 # display-only roundoff cleanup
    angles=np.array([f['line_angles_deg'] for f in frames]);angles=(angles+90)%180-90;angles[:,0]=0
    rows=[];stats=[]
    for i,r in enumerate(records):
        row={'photo':r['photo'],'image_index':i+1,'retained':bool(keep[i])}
        for k,j in enumerate(joints):row[j+'_x']=points[i,k,0];row[j+'_y']=points[i,k,1]
        for k,line in enumerate(['J2_J3','J3_J4']):row[line+'_axis_deg']=angles[i,k];row[line+'_slope']=0. if k==0 else frames[i]['slopes'][k]
        row['J3_interior_deg']=frames[i]['J3'];rows.append(row)
    write_csv(a.output/'aligned-projective-measurements.csv',rows)
    for key in list(rows[0])[3:]:
        v=np.array([r[key] for r in rows if r['retained']],dtype=float);stats.append(dict(metric=key,mean=float(v.mean()),sample_sd=float(v.std(ddof=1)),min=float(v.min()),max=float(v.max())))
    write_csv(a.output/'aligned-projective-summary.csv',stats)
    def decorate(ax,series,unit,color,constrained=False):
        series=np.asarray(series);retained=series[keep];mean=float(retained.mean());std=float(retained.std(ddof=1))
        ax.plot(x,np.where(keep,series,np.nan),'o-',color=color,ms=5,lw=1);ax.scatter(x[~keep],series[~keep],marker='x',color='#a3a8b0',s=55,zorder=4)
        ax.axhline(mean,color='#58616a',ls='--',lw=1.2)
        if not constrained:
            ax.axhspan(mean-std,mean+std,color=color,alpha=.07)
            for boundary in [mean-std,mean+std]:ax.axhline(boundary,color=color,ls=':',lw=1.2)
        low,high=float(series.min()),float(series.max());pad=max((high-low)*.35,.001);ax.set_ylim(min(low,mean-std)-pad,max(high,mean+std)+pad)
        ax.set_xticks(x,[f'{i}\n{n}' for i,n in zip(x,names)]);ax.set_xlabel('Image index / photo number');ax.set_ylabel(unit);ax.grid(alpha=.2);ax.ticklabel_format(axis='y',useOffset=False);ax.margins(y=.3)
        ax.text(.02,.95,'Fixed by alignment' if constrained else f'Mean {mean:.4f}  |  SD {std:.4f}  |  n={n}',transform=ax.transAxes,va='top',fontsize=10,bbox=dict(facecolor='white',alpha=.8,edgecolor='none'))
        if constrained:ax.set_ylim(-.01,.01)
    footer=f"Retained n={n}/7; excluded: {', '.join(sorted(excluded)) or 'none'}. Dashed: retained mean; dotted/shading: ±1 sample SD; gray ×: excluded.\n"+' Shared projective correction → J2 translation → J2–J3 horizontal rotation → corrected mean J2–J4 bolt scaling.\nCoordinates use mean corrected central-bolt diameters, not mm. Positive Y points down. POR common-plane geometry; not motor angles.'
    fig,axes=plt.subplots(3,2,figsize=(14,11));fig.suptitle('Joint X and Y after projective correction and J2/J3 alignment',fontsize=17)
    for k,j in enumerate(joints):
        for d,label in enumerate(['X','Y']):
            ax=axes[k,d];ax.set_title(j+' — '+label,loc='left',weight='bold');decorate(ax,points[:,k,d],'Corrected bolt diameters',colors[k],k==0 or (k==1 and d==1))
    fig.tight_layout(rect=[0,.07,1,.96]);fig.text(.035,.02,footer,fontsize=10);save(fig,a.output,'joint-xy-by-image')
    fig,axes=plt.subplots(2,2,figsize=(12,10));fig.suptitle('Individual joint positions — close-up of each coordinate cluster',fontsize=16)
    for k,(j,ax) in enumerate(zip(joints,axes.flat)):
        ax.scatter(points[keep,k,0],points[keep,k,1],c=x[keep],cmap='viridis',vmin=1,vmax=7,s=45)
        ax.scatter(points[~keep,k,0],points[~keep,k,1],marker='x',color='#a3a8b0',s=55)
        mean=points[keep,k].mean(axis=0);std=points[keep,k].std(axis=0,ddof=1)
        for v in [mean[0]-std[0],mean[0]+std[0]]:ax.axvline(v,color=colors[k],ls=':',lw=1)
        for v in [mean[1]-std[1],mean[1]+std[1]]:ax.axhline(v,color=colors[k],ls=':',lw=1)
        ax.plot(*mean,'+',color=colors[k],ms=10)
        for i,pt in enumerate(points[:,k]):
            if k==0 and i:continue
            ax.annotate(f'all {n} retained' if k==0 else names[i],pt,xytext=(5,5),textcoords='offset points',fontsize=9)
        ax.set(title=j+(' (fixed origin)' if k==0 else ''),xlabel='X / bolt diameter',ylabel='Y / bolt diameter');ax.ticklabel_format(useOffset=False);ax.grid(alpha=.2);ax.margins(.25)
        if k==0:ax.set_xlim(-.01,.01);ax.set_ylim(.01,-.01)
        else:ax.invert_yaxis()
        ax.set_aspect('equal',adjustable='box')
    axes[1,1].axis('off')
    fig.tight_layout(rect=[0,.08,1,.96]);fig.text(.035,.02,footer,fontsize=9);save(fig,a.output,'joint-position-clusters')
    fig,axes=plt.subplots(2,2,figsize=(14,9));fig.suptitle('Angles after shared projective correction and J2/J3 alignment',fontsize=17)
    for k,line in enumerate(['J2–J3','J3–J4']):
        ax=axes[k,0];ax.set_title(line+' line direction',loc='left',weight='bold');decorate(ax,angles[:,k],'Axis angle (degrees)',colors[k+1],k==0)
    for k,j in enumerate(['J3']):
        ax=axes[k,1];ax.set_title('Interior angle at '+j,loc='left',weight='bold');decorate(ax,np.array([f[j] for f in frames]),'Interior angle (degrees)',colors[k+1])
    axes[1,1].axis('off');axes[1,1].text(0,1,'Line directions: modulo 180°, in [−90°, 90°).\nPositive angle is clockwise (image Y down).\n\nInterior angles: between the two neighboring links.\nJ3: J2–J3–J4. J4 motor angle is not observable.\n\nJ2–J3 is exactly horizontal by construction.',va='top',fontsize=12)
    fig.tight_layout(rect=[0,.07,1,.96]);fig.text(.035,.02,footer,fontsize=10);save(fig,a.output,'joint-and-line-angles')
    fig,axes=plt.subplots(2,1,figsize=(12,7));fig.suptitle('Link slopes after shared projective correction',fontsize=16)
    for k,line in enumerate(['J2–J3','J3–J4']):
        v=np.array([0. if k==0 else f['slopes'][k] for f in frames]);axes[k].set_title(line,loc='left');decorate(axes[k],v,'Slope ΔY / ΔX',colors[k+1],k==0)
    fig.tight_layout(rect=[0,.08,1,.96]);fig.text(.035,.02,footer,fontsize=9);save(fig,a.output,'link-slopes')
    (a.output/'provenance.json').write_text(json.dumps(dict(source=str(a.analysis),sha256=hashlib.sha256(a.analysis.read_bytes()).hexdigest(),method='shared_projective',photos=len(records),retained=n,excluded=sorted(excluded),sd='sample SD (n-1); not standard error or confidence interval',alignment='J2=(0,0), J3=(positive X,0)',units='mean area-equivalent diameter of corrected original central-circle boundaries',roundoff_cleanup_only=['J2 coordinates','J3 Y','J2-J3 direction and slope']),indent=2))
    html='<!doctype html><meta charset="utf-8"><title>Aligned projective plots</title><style>body{font:18px system-ui;margin:24px;background:#f5f7f9}img{max-width:100%}</style><h1>After projective correction: J2 at origin, J2–J3 horizontal</h1><p>All seven photos. Relative positions use corrected mean-bolt-diameter units; no millimeter calibration.</p><p><a href="aligned-projective-measurements.csv">Measurements CSV</a> · <a href="aligned-projective-summary.csv">Means and standard deviations CSV</a></p>'
    for stem,title in [('joint-xy-by-image','X and Y by image'),('joint-position-clusters','Position clusters'),('joint-and-line-angles','Joint and line angles'),('link-slopes','Link slopes')]:html+=f'<h2>{title}</h2><a href="{stem}.png"><img src="{stem}.png" alt="{title}"></a>'
    html=html.replace('All seven photos.',f'Retained {n} of seven photos; excluded: {", ".join(sorted(excluded)) or "none"}. Dashed mean; dotted ±1 sample SD; gray crosses retain excluded observations for context.')
    (a.output/'index.html').write_text(html);print('Wrote four plot sets, CSV measurements and summaries, gallery and provenance')


if __name__=='__main__':main()
