"""Successive exclusion plots from fixed projectively corrected measurements."""
import argparse,json,hashlib,os,subprocess,sys
from pathlib import Path
import numpy as np
from analyze_bolt_patterns import write_csv,plt,save


def rank_stages(values, names):
    values=np.asarray(values);scales=1.4826*np.median(abs(values-np.median(values,axis=0)),axis=0)
    if np.any(scales<1e-9):raise ValueError('Cannot rank with vanishing full-set angle MAD')
    keep=list(range(len(values)));removed=[];stages=[]
    for stage in range(3):
        current=values[keep];scores=np.linalg.norm((current-np.median(current,axis=0))/scales,axis=1)
        stages.append(dict(stage=stage,retained=[names[i] for i in keep],excluded=removed.copy(),candidates=[dict(photo=names[i],score=float(s)) for i,s in zip(keep,scores)]))
        if stage<2:
            victim=keep.pop(int(np.argmax(scores)));removed.append(names[victim])
    return scales,stages


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('analysis',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    data=json.loads(a.analysis.read_text());records=data['photos'];names=[r['photo'] for r in records];v=np.array([[r['methods']['shared_projective'][j] for j in ['J3','J4']] for r in records]);scales,stages=rank_stages(v,names);summaries=[];links=[]
    for s in stages:
        keep=np.array([n in s['retained'] for n in names]);pts=np.array([r['methods']['shared_projective']['centers'] for r in records])[keep];selected=v[keep]
        summary=dict(stage=s['stage'],n=int(keep.sum()),excluded='; '.join(s['excluded']),J3_mean_deg=float(selected[:,0].mean()),J3_sd_deg=float(selected[:,0].std(ddof=1)),J4_mean_deg=float(selected[:,1].mean()),J4_sd_deg=float(selected[:,1].std(ddof=1)),J5_rms_diameters=float(np.sqrt(np.mean(np.sum((pts[:,3]-pts[:,3].mean(axis=0))**2,axis=1)))))
        summaries.append(summary)
        folder=a.analysis.parent/'aligned-plots' if s['stage']==0 else a.output/f"remove-{s['stage']}-n{keep.sum()}"
        subprocess.run([sys.executable,str(Path(__file__).with_name('plot_corrected_geometry.py')),str(a.analysis),'--output',str(folder),'--exclude',*s['excluded']],check=True)
        links.append((s,os.path.relpath(folder,a.output)))
    write_csv(a.output/'stage-summary.csv',summaries)
    (a.output/'analysis.json').write_text(json.dumps(dict(source=str(a.analysis),source_sha256=hashlib.sha256(a.analysis.read_bytes()).hexdigest(),rule='Sequential largest Euclidean distance of J3/J4 angle pair from retained coordinate-wise medians, standardized by frozen full-set 1.4826*MAD',frozen_scales_deg=scales.tolist(),stages=stages,summary=summaries,interpretation='Sensitivity trimming, not statistical rejection. Selecting on the reported angles tends to reduce their SD and can shift their means. Per-photo projective corrections and scales are not refitted.'),indent=2))
    fig,axes=plt.subplots(1,3,figsize=(15,5));x=range(3);labels=['All '+str(len(names)) if not s['excluded'] else 'Remove '+' + '.join(n[4:8] for n in s['excluded']) for s in stages]
    for ax,key,title in zip(axes,['J3_sd_deg','J4_sd_deg','J5_rms_diameters'],['J3 interior-angle SD','J4 interior-angle SD','J5 position RMS']):
        y=[s[key] for s in summaries];ax.plot(x,y,'o-',color='#166b8f');ax.set_xticks(list(x),labels,rotation=12);ax.set_title(title);ax.set_ylabel('Degrees' if key!='J5_rms_diameters' else 'Corrected bolt diameters');ax.grid(alpha=.2);ax.set_ylim(0,max(y)*1.2)
        for i,z in enumerate(y):ax.annotate(f'{z:.4f}',(i,z),xytext=(0,8),textcoords='offset points',ha='center')
    fig.suptitle('Projective correction: sensitivity to successive angle-based exclusions');fig.tight_layout(rect=[0,.12,1,.93]);fig.text(.04,.015,'Transforms remain fixed. Exclusions are chosen from the same angles whose SD is reported; reduced scatter is not proof of improved accuracy.\nEvery detailed plot retains excluded points as gray crosses. Dashed lines = retained mean; dotted lines = mean ±1 sample SD (n−1).',fontsize=10);save(fig,a.output,'exclusion-summary')
    html='<!doctype html><meta charset="utf-8"><title>Projective outlier sensitivity</title><style>body{font:18px system-ui;margin:24px;background:#f5f7f9}img{max-width:100%}td,th{padding:10px;text-align:left}nav{position:sticky;top:0;background:#f5f7f9;padding:12px}</style><h1>Projective correction: all images / remove one / remove two</h1><p>Dashed: retained mean. Dotted and shading: mean ±1 sample standard deviation. Gray crosses: excluded photos. These are sensitivity exclusions, not proven bad photos.</p><nav>'+' · '.join(f'<a href="{path}/index.html">{len(s["retained"])} retained ({s["stage"]} removed)</a>' for s,path in links)+'</nav><img src="exclusion-summary.png" alt="Exclusion sensitivity summary">'
    for s,path in links:
        html+=f'<h2>{len(s["retained"])} retained — excluded: {", ".join(s["excluded"]) or "none"}</h2><p><a href="{path}/index.html">All plots and CSVs for this set</a></p><a href="{path}/joint-and-line-angles.png"><img src="{path}/joint-and-line-angles.png" alt="Angle plots, {len(s["retained"])} retained"></a>'
    (a.output/'index.html').write_text(html);print(json.dumps(summaries,indent=2))


if __name__=='__main__':main()
