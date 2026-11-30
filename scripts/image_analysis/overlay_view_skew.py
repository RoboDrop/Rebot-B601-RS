"""Overlay conditional face-tilt estimates on original photo previews."""
import argparse,csv,json
from pathlib import Path
import numpy as np
from PIL import Image
from analyze_bolt_patterns import plt,save,fit_geometry
from matplotlib.patches import Ellipse,Circle,Arc


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--boundaries',type=Path,required=True)
    p.add_argument('--ellipses',type=Path,required=True)
    p.add_argument('--review',type=Path,required=True)
    p.add_argument('--estimates',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    rows=list(csv.DictReader(a.estimates.open()));originals=json.loads(a.ellipses.read_text());bolts=json.loads(a.boundaries.read_text())['records'];photos=json.loads((a.review/'source-metadata.json').read_text())
    colors={'J2':'#3af2de','J3':'#ffd34e','J4':'#ff93dc','J5':'#a4ec69'}
    outputs=[]
    for photo in photos:
        fig=plt.figure(figsize=(16,10),facecolor='#121b26');ax=fig.add_axes([.025,.20,.70,.71]);ax.imshow(Image.open(a.review/photo['image']));ax.axis('off')
        fig.text(.035,.95,photo['name']+'  |  How oblique is each measured joint face?',color='white',fontsize=20,weight='bold')
        for ji,j in enumerate(colors):
            color=colors[j];r=next(r for r in originals if r['photo']==photo['name'] and r['joint']==j);c=np.array(r['center']);R=r['roi'][2]*.40
            found=next((z for z in rows if z['photo']==photo['name'] and z['joint']==j and z['source']=='bolt_head'),None)
            card=fig.add_axes([.75,.76-ji*.145,.23,.13]);card.set_facecolor('#1f2d3d');card.set_xticks([]);card.set_yticks([])
            for sp in card.spines.values():sp.set_visible(False)
            card.text(.05,.78,j+'  —  '+(f"{float(found['tilt_equivalent_deg']):.1f}° from face-on" if found else 'tilt unresolved'),color=color,fontsize=14,weight='bold',transform=card.transAxes)
            if found:
                br=[b for b in bolts if b['photo']==photo['name'] and b['joint']==j];src=np.array([b['source_center'] for b in br]);order=np.argsort(np.arctan2(*(src-c).T[::-1]));n=len(br)
                ideal=np.c_[np.cos(np.arange(n)*2*np.pi/n),np.sin(np.arange(n)*2*np.pi/n)];mapping={br[i]['bolt_index']:ideal[k] for k,i in enumerate(order)};selected=[b for b in br if b.get('bolt_head')]
                h=fit_geometry(np.array([mapping[b['bolt_index']] for b in selected]),np.array([b['bolt_head']['center_px'] for b in selected]),'affine');u,s,v=np.linalg.svd(h[:2,:2]);c=h[:2,2];R=s[0]
                major=float(np.degrees(np.arctan2(u[1,0],u[0,0])))
                ax.add_patch(Circle(c,R,fill=False,ls='--',lw=1.6,color='white',alpha=.85))
                ax.add_patch(Ellipse(c,2*s[0],2*s[1],angle=major,fill=False,lw=2.8,color=color))
                d=u[:,1]*(R+28)
                ax.annotate('',xy=c+d,xytext=c-d,arrowprops=dict(arrowstyle='<->',color=color,lw=2.5))
                for b in selected:
                    q=b['bolt_head']['center_px'];ax.plot(*q,'o',ms=4,color=color)
                card.text(.05,.48,f"{float(found['compression_pct']):.1f}% apparent shortening",color='white',fontsize=12,transform=card.transAxes)
                card.text(.05,.20,'Arrow = shortening axis; sign unknown',color='#d0d8e0',fontsize=10,transform=card.transAxes)
            else:
                ax.add_patch(Circle(c,R,fill=False,ls=':',lw=2.5,color=color))
                card.text(.05,.45,'Not enough reviewed metal-head centers',color='white',fontsize=10,transform=card.transAxes)
                card.text(.05,.20,'No central-ellipse fallback used',color='#d0d8e0',fontsize=10,transform=card.transAxes)
            ax.text(c[0],c[1]-R-55,j,color=color,fontsize=15,weight='bold',ha='center',bbox=dict(facecolor='#121b26',alpha=.9,edgecolor='none',pad=4))
        # Side-view schematic explains the angle; it is not a recovered 3D pose.
        side=fig.add_axes([.76,.075,.21,.20]);side.set_xlim(-.5,1.5);side.set_ylim(-.8,1.0);side.set_aspect('equal');side.axis('off')
        side.text(-.45,.85,'Side-view example (20°)',color='white',fontsize=11)
        side.annotate('',xy=(1.2,0),xytext=(0,0),arrowprops=dict(arrowstyle='->',color='white',lw=2))
        t=np.deg2rad(20);side.annotate('',xy=(1.1*np.cos(t),1.1*np.sin(t)),xytext=(0,0),arrowprops=dict(arrowstyle='->',color='#3af2de',lw=2))
        side.plot([-.5*np.sin(t),.5*np.sin(t)],[.5*np.cos(t),-.5*np.cos(t)],color='#ffd34e',lw=4)
        side.add_patch(Arc((0,0),1.2,1.2,theta1=0,theta2=20,color='#ff93dc',lw=2))
        side.text(.65,.11,'θ',color='#ff93dc',fontsize=14);side.text(.53,.48,'Face normal',color='#3af2de',fontsize=10)
        side.text(.36,-.19,'Viewing axis',color='white',fontsize=10);side.text(-.45,-.65,'θ = 0° means looking straight at the face.',color='#d0d8e0',fontsize=9)
        fig.text(.035,.155,'Solid ellipse: fitted bolt-center pattern   •   White dashed circle: same major radius, no shortening',color='white',fontsize=12)
        fig.text(.035,.118,'Double arrow: apparent compression direction; either tilt sign is possible. Ellipse shapes are NOT exaggerated.',color='white',fontsize=11)
        fig.text(.035,.077,'Approximation: regular planar bolt pattern + weak perspective. Different faces need not share a normal.\nNo lens correction. These are local tilt equivalents, not camera yaw/pitch/roll or a reconstructed arm pose.',color='#b7c5d4',fontsize=11)
        name=photo['name'][:8]+'-perspective-overlay';save(fig,a.output,name);outputs.append((photo['name'],name+'.png'))
    html='<!doctype html><meta charset="utf-8"><title>Perspective overlays</title><style>body{background:#121b26;color:white;font:18px system-ui;margin:24px}img{max-width:100%}a{color:#3af2de}</style><h1>Local face-tilt overlays</h1><p>Approximate tilt from face-on; not full camera pose. The labels preserve existing J2–J5 annotations. No separate J6 is identified.</p>'
    for name,path in outputs:html+=f'<h2>{name}</h2><a href="{path}"><img src="{path}" alt="Perspective overlay for {name}"></a>'
    (a.output/'index.html').write_text(html)
    print(f'Wrote {len(outputs)} overlays and gallery to {a.output}')


if __name__=='__main__':main()
