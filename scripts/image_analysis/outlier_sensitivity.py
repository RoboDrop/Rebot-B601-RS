"""Successive angle-based exclusion sensitivity; never edit source annotations."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from plot_review import extract, plot_set, write_csv, save, plt
from compare_bolt_scale import analyze
from normalize_review import normalize, metrics


def summarize(frames):
    rows=[metrics(f) for f in frames]
    result={}
    for k in ('angle_at_J3_deg','angle_at_J4_deg','J2–J3','J3–J4','J4–J5'):
        v=np.array([r[k] for r in rows]);mean=float(v.mean())
        result[k+'_mean']=mean;result[k+'_sample_sd']=float(v.std(ddof=1));result[k+'_cv_pct']=float(v.std(ddof=1)/abs(mean)*100)
    directions=[]
    for f in frames:
        d=f['centers']['J5']-f['centers']['J4'];directions.append((np.degrees(np.arctan2(d[1],d[0]))+90)%180-90)
    result['J4–J5_direction_sample_sd_deg']=float(np.std(directions,ddof=1))
    for joint in ('J3','J4','J5'):
        p=np.array([f['centers'][joint] for f in frames]);mean=p.mean(axis=0)
        result[joint+'_position_rms_bolt_diameters']=float(np.sqrt(np.mean(np.sum((p-mean)**2,axis=1))))
        result[joint+'_max_pairwise_bolt_diameters']=float(np.linalg.norm(p[:,None]-p[None,:],axis=2).max())
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('review',type=Path);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if args.output.exists():raise ValueError('Choose a new output directory')
    data=json.loads(args.review.read_text());_,sizes=analyze(data);frames=normalize(extract(data),sizes)
    raw=[metrics(f) for f in frames]
    angles=np.array([[r['angle_at_J3_deg'],r['angle_at_J4_deg']] for r in raw])
    scales=1.4826*np.median(np.abs(angles-np.median(angles,axis=0)),axis=0)
    if np.any(scales<1e-9):raise ValueError('Insufficient robust angular spread for ranking')
    keep=list(range(len(frames)));removed=[];stages=[];ranking=[];subsets=[]
    while True:
        subset=[frames[i] for i in keep];subsets.append(subset)
        stages.append(dict(stage=len(removed),n=len(keep),removed='; '.join(removed),retained='; '.join(f['name'] for f in subset),**summarize(subset)))
        if len(keep)<=4:break
        values=angles[keep];center=np.median(values,axis=0);z=(values-center)/scales;score=np.linalg.norm(z,axis=1)
        local=int(np.argmax(score));victim=keep[local]
        ranking.append(dict(stage=len(removed)+1,removed=frames[victim]['name'],score=float(score[local]),
                            candidates=[dict(photo=frames[i]['name'],score=float(v)) for i,v in zip(keep,score)]))
        removed.append(frames[victim]['name']);keep.pop(local)
    args.output.mkdir(parents=True)
    write_csv(args.output/'stage-summary.csv',stages)
    method=dict(source=args.review.name,source_sha256=hashlib.sha256(args.review.read_bytes()).hexdigest(),
                scope='Seven complete J2–J5 views only; unchanged per-photo transforms and mean-bolt scaling',
                score='Euclidean distance of the J3/J4 interior-angle pair from current coordinate-wise median, divided by frozen full-set 1.4826*MAD for each angle',
                frozen_angle_scales_deg=scales.tolist(),ranking=ranking,stages=stages,
                interpretation='A ranking sensitivity study, not a hypothesis-test rejection or accuracy estimate. Later removals are conditional trims, not established bad images. Selection uses the same angles whose SD is reported; tighter SD is expected and can bias mean angles.',
                stopping_rule='Stop at four retained photos; do not force agreement by shrinking to two or three.',source_modified=False)
    (args.output/'analysis.json').write_text(json.dumps(method,indent=2))
    plt.rcParams.update({'font.family':'DejaVu Sans','axes.spines.top':False,'axes.spines.right':False,'font.size':10})
    for stage,subset in zip(stages[1:],subsets[1:]):
        folder=args.output/f'stage-{stage["stage"]}-n{stage["n"]}';folder.mkdir()
        plot_set(subset,folder,True,args.review.name,normalized=True)
        # Dedicated interior-angle plots retain removed observations as gray crosses.
        fig,axes=plt.subplots(2,1,figsize=(12,8))
        retained={f['name'] for f in subset};x=np.arange(1,len(frames)+1)
        for k,ax in enumerate(axes):
            mask=np.array([f['name'] in retained for f in frames]);v=angles[:,k]
            ax.scatter(x[~mask],v[~mask],marker='x',color='#a0a8b0',s=65,label='Excluded in this sensitivity stage')
            ax.scatter(x[mask],v[mask],color='#166b8f',s=55,label='Retained')
            ax.axhline(v[mask].mean(),color='#5f6e79',linestyle='--',label=f'Retained mean {v[mask].mean():.3f}°; SD {v[mask].std(ddof=1):.3f}°')
            ax.set_title(f'Interior angle at J{k+3}',loc='left');ax.set_ylabel('Angle (degrees)');ax.set_xlabel('Photo (IMG_…HEIC)')
            ax.set_xticks(x,[f['name'].replace('IMG_','').replace('.HEIC','') for f in frames]);ax.grid(axis='y',alpha=.2);ax.legend(frameon=False,fontsize=8,loc='best')
        fig.suptitle(f'Stage {stage["stage"]}: {stage["n"]} retained views',fontsize=17)
        fig.subplots_adjust(top=.9,bottom=.17,hspace=.45)
        save(fig,folder,'interior-angles','Source: '+args.review.name+' · excluded: '+stage['removed']+'\nAll source observations remain visible; exclusion is a sensitivity choice, not proof an image is wrong. Sample SD uses n−1.')
    fig,axes=plt.subplots(2,2,figsize=(14,10));x=np.arange(len(stages));labels=['All seven']+['−'+r['removed'].replace('IMG_','').replace('.HEIC','') for r in ranking]
    for key,label,color in [('angle_at_J3_deg_sample_sd','Interior J3','#166b8f'),('angle_at_J4_deg_sample_sd','Interior J4','#a65e24'),('J4–J5_direction_sample_sd_deg','J4–J5 line direction','#16816f')]:axes[0,0].plot(x,[s[key] for s in stages],'o-',label=label,color=color)
    axes[0,0].set_title('Angle sample standard deviations',loc='left');axes[0,0].set_ylabel('Sample SD (degrees)');axes[0,0].legend(frameon=False)
    axes[0,1].plot(x,[s['J5_position_rms_bolt_diameters'] for s in stages],'o-',color='#166b8f')
    axes[0,1].set_title('J5 position spread around retained mean',loc='left');axes[0,1].set_ylabel('RMS distance (bolt diameters)')
    for key,color in zip(('J2–J3','J3–J4','J4–J5'),('#166b8f','#a65e24','#16816f')):axes[1,0].plot(x,[s[key+'_cv_pct'] for s in stages],'o-',label=key,color=color)
    axes[1,0].set_title('Normalized link-length variation',loc='left');axes[1,0].set_ylabel('Sample SD / mean (%)');axes[1,0].legend(frameon=False)
    for j,color in [(3,'#166b8f'),(4,'#a65e24')]:
        key=f'angle_at_J{j}_deg_mean';axes[1,1].plot(x,[s[key]-stages[0][key] for s in stages],'o-',label=f'Interior J{j}',color=color)
    axes[1,1].set_title('Mean-angle shift caused by exclusions',loc='left');axes[1,1].set_ylabel('Change from seven-view mean (degrees)');axes[1,1].legend(frameon=False)
    for ax in axes.flat:ax.set_xticks(x,[f'{label}\nn={s["n"]}' for label,s in zip(labels,stages)]);ax.set_xlabel('Cumulative exclusion stage');ax.grid(axis='y',alpha=.2);ax.margins(y=.2)
    fig.suptitle('Successive angular-outlier sensitivity',fontsize=19)
    fig.subplots_adjust(top=.91,bottom=.18,hspace=.42,wspace=.3)
    save(fig,args.output,'successive-exclusions','Source: '+args.review.name+' · complete J2–J5 photos only · original observations preserved.\nEach step removes the largest robustly standardized J3/J4 angle-pair residual; scales stay fixed to the full seven-image set.\nLater steps are conditional trimming, not validated outlier rejections. Lower SD after selecting on those same angles is not an accuracy claim.')
    print(json.dumps([{k:s[k] for k in ('stage','n','removed','angle_at_J3_deg_sample_sd','angle_at_J4_deg_sample_sd','J4–J5_direction_sample_sd_deg','J5_position_rms_bolt_diameters')} for s in stages],indent=2))


if __name__=='__main__':main()
