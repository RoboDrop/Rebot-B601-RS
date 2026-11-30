"""Show the evidence and application of shared-plane rectification side by side."""
import argparse,json
from pathlib import Path
import numpy as np
from joint_schema import migrate_records, JOINTS
from PIL import Image
from analyze_bolt_patterns import plt,save,project,fit_geometry
from matplotlib.patches import Ellipse


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--analysis',type=Path,required=True);p.add_argument('--boundaries',type=Path,required=True);p.add_argument('--ellipses',type=Path,required=True);p.add_argument('--review',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    analysis=json.loads(a.analysis.read_text());bolts=migrate_records(json.loads(a.boundaries.read_text())['records']);ellipses=migrate_records(json.loads(a.ellipses.read_text()));photos=json.loads((a.review/'source-metadata.json').read_text());colors=['#22e4d1','#ffd23f','#ff8bd1','#a2ed62'];links=[]
    for record in analysis['photos']:
        name=record['photo'];photo=next(p for p in photos if p['name']==name);rr=sorted([r for r in ellipses if r['photo']==name and r['joint'] in JOINTS],key=lambda r:r['joint']);im=Image.open(a.review/photo['image']).convert('RGB');centers=np.array([r['center'] for r in rr]);h=np.array(record['methods']['shared_projective']['H_pixels_to_rectified'])
        lo=np.maximum(0,centers.min(axis=0)-300);hi=np.minimum(im.size,centers.max(axis=0)+300);corners=np.array([lo,[hi[0],lo[1]],hi,[lo[0],hi[1]]]);rc=project(h,corners);rlo=rc.min(axis=0);rhi=rc.max(axis=0);factor=1400/(rhi[0]-rlo[0]);canvas=np.array([[factor,0,-rlo[0]*factor],[0,factor,-rlo[1]*factor],[0,0,1.]])@h;size=(1400,int(np.ceil((rhi[1]-rlo[1])*factor)));inv=np.linalg.inv(canvas);inv/=inv[2,2];warped=im.transform(size,Image.Transform.PERSPECTIVE,tuple(inv.ravel()[:8]),Image.Resampling.BICUBIC,fillcolor='#15202d');warped.save(a.output/(name[:8]+'-rectified-crop.jpg'),quality=94)
        fig,axes=plt.subplots(1,2,figsize=(18,9),facecolor='#121b26');fig.subplots_adjust(left=.02,right=.98,top=.85,bottom=.23,wspace=.03)
        axes[0].imshow(im);axes[0].set_xlim(lo[0],hi[0]);axes[0].set_ylim(hi[1],lo[1]);axes[1].imshow(warped)
        for ax in axes:ax.axis('off')
        axes[0].set_title('BEFORE — observed centers + fitted pattern grid',color='white',fontsize=15,pad=12);axes[1].set_title('AFTER — the same image and centers, rectified',color='white',fontsize=15,pad=12)
        for ai,ax in enumerate(axes):
            pts=centers if ai==0 else project(canvas,centers);ax.plot(pts[:,0],pts[:,1],color='#ffffff',lw=2,alpha=.85)
            for i,(r,col) in enumerate(zip(rr,colors)):
                q=pts[i];ax.plot(*q,'+',color=col,ms=14,mew=2);ax.text(q[0]+20,q[1]-20,r['joint'],color=col,fontsize=13,weight='bold',bbox=dict(facecolor='#121b26',alpha=.8,edgecolor='none',pad=3))
                br=[b for b in bolts if b['photo']==name and b['joint']==r['joint']];src=np.array([b['source_center'] for b in br]);order=np.argsort(np.arctan2(*(src-r['center']).T[::-1]));n=len(br);ideal=np.c_[np.cos(np.arange(n)*2*np.pi/n),np.sin(np.arange(n)*2*np.pi/n)];mapping={br[k]['bolt_index']:ideal[k2] for k2,k in enumerate(order)};selected=[b for b in br if b.get('bolt_head')]
                if r['joint'] not in record['patterns']:continue
                observed=np.array([b['bolt_head']['center_px'] for b in selected]);normalized=project(h,observed);fit=fit_geometry(np.array([mapping[b['bolt_index']] for b in selected]),normalized,'similarity')
                # A regular pattern in rectified coordinates is projected back
                # through the SAME global H for the before overlay.
                t=np.linspace(0,2*np.pi,181);circle=np.c_[np.cos(t),np.sin(t)];ring=project(fit,circle);ring=project(np.linalg.inv(h),ring)
                ring=ring if ai==0 else project(canvas,ring);obs=observed if ai==0 else project(canvas,observed)
                ax.plot(ring[:,0],ring[:,1],color=col,lw=1.7);ax.scatter(obs[:,0],obs[:,1],s=16,facecolors='none',edgecolors=col,linewidths=1.2)
                for u in np.linspace(-.65,.65,3):
                    for line in [np.array([[u,-.8],[u,.8]]),np.array([[-.8,u],[.8,u]])]:
                        grid=project(np.linalg.inv(h),project(fit,line));grid=grid if ai==0 else project(canvas,grid);ax.plot(grid[:,0],grid[:,1],color=col,lw=.7,alpha=.65)
        base=record['methods']['baseline'];corrected=record['methods']['shared_projective']
        fig.suptitle(name+'  |  One shared perspective correction from the bolt patterns',color='white',fontsize=21,y=.98)
        fig.text(.035,.91,f"J3 angle {base['J3']:.2f}°",color='white',fontsize=14)
        fig.text(.525,.91,f"J3 angle {corrected['J3']:.2f}°",color='white',fontsize=14)
        fig.text(.035,.17,'1  FIND EVIDENCE',color='#3af2de',weight='bold',fontsize=13);fig.text(.035,.125,'Small rings: observed bolt-head centers.\nColored curves/grid: predicted regular patterns.',color='white',fontsize=11)
        fig.text(.365,.17,'2  FIT ONE TRANSFORM',color='#3af2de',weight='bold',fontsize=13);fig.text(.365,.125,'One homography makes all usable patterns regular.\nEach pattern may have its own size and orientation.',color='white',fontsize=11)
        fig.text(.695,.17,'3  APPLY, THEN MEASURE',color='#3af2de',weight='bold',fontsize=13);fig.text(.695,.125,'Warp image + transform original joint centers.\nThen set J2 origin, J2–J3 horizontal, and rescale.',color='white',fontsize=11)
        note='Calibration patterns: '+', '.join(record['patterns'])+'.'
        missing=[r['joint'] for r in rr if r['joint'] not in record['patterns']]
        if missing:note+=' '+', '.join(missing)+' corrected from other patterns; no usable local pattern validation.'
        fig.text(.035,.065,note,color='#ffdc8a',fontsize=11)
        fig.text(.035,.025,'POR common-plane geometry, not a whole-robot 3D pose. No lens correction or forced agreement across photos.\nImage crops are shown at independent display scales; grids are not exaggerated. Photo joint labels are not validated motor IDs.',color='#b7c5d4',fontsize=10)
        stem=name[:8]+'-before-after';save(fig,a.output,stem);links.append((name,stem+'.png'))
    html='<!doctype html><meta charset="utf-8"><title>Shared perspective correction</title><style>body{background:#121b26;color:white;font:17px system-ui;margin:24px}img{max-width:100%}a{color:#3af2de}nav{position:sticky;top:0;background:#121b26;padding:12px}</style><h1>How the shared perspective correction works</h1><p>Before/after overlays for all seven photos. Bolt patterns determine the correction; joint angles do not enter its fit.</p><nav>'+' · '.join(f'<a href="#{n[:8]}">{n[4:8]}</a>' for n,f in links)+'</nav>'
    for name,path in links:html+=f'<h2 id="{name[:8]}">{name}</h2><a href="{path}"><img src="{path}" alt="Before and after perspective correction for {name}"></a>'
    (a.output/'index.html').write_text(html);print('Wrote seven before/after overlays and gallery')


if __name__=='__main__':main()
