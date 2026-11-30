"""Experimental shared-plane metric rectification from independent regular bolt patterns.

Fits each image separately; never fits to agreement of joint angles across photos.
The plane assumption is tested by leave-one-pattern-out prediction, not certified.
"""
import argparse,json,hashlib
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from analyze_bolt_patterns import fit_geometry,project,write_csv,save,plt


def rectify_matrix(v, projective=True):
    a,b=v[:2];p,q=v[2:4] if projective else (0.,0.)
    return np.array([[np.exp(a),b,0.],[0.,np.exp(-a),0.],[p,q,1.]])


def similarity(v,x):
    a,b,c,d=v
    return x@np.array([[a,b],[-b,a]])+np.array([c,d])


def fit_shared(patterns, projective=True):
    # Optimize observed-coordinate residuals to prevent a shrinking transform
    # from winning merely by reducing the residual's coordinate scale.
    ng=4 if projective else 2
    init=np.zeros(ng+4*len(patterns))
    for i,r in enumerate(patterns):
        h=fit_geometry(r['ideal'],r['points'],'similarity')
        init[ng+4*i:ng+4*i+4]=[h[0,0],h[1,0],h[0,2],h[1,2]]
    lower=np.full(len(init),-np.inf);upper=-lower
    lower[:ng]=[-.35,-.7,-.55,-.55][:ng];upper[:ng]=[.35,.7,.55,.55][:ng]
    def residual(v):
        inv=np.linalg.inv(rectify_matrix(v[:ng],projective))
        return np.concatenate([(project(inv,similarity(v[ng+4*i:ng+4*i+4],r['ideal']))-r['points']).ravel() for i,r in enumerate(patterns)])
    opt=least_squares(residual,init,bounds=(lower,upper),max_nfev=800,xtol=1e-11,ftol=1e-11,gtol=1e-11)
    return rectify_matrix(opt.x[:ng],projective),dict(success=bool(opt.success),cost=float(opt.cost),nfev=opt.nfev,
        at_bound=bool(np.any(np.abs(opt.x[:ng]-lower[:ng])<1e-4)|np.any(np.abs(opt.x[:ng]-upper[:ng])<1e-4)),parameters=opt.x[:ng].tolist())


def pattern_error(h,r):
    # Fit only the held-out pattern's similarity; do not refit the correction.
    inv=np.linalg.inv(h);transformed=project(h,r['points']);init=fit_geometry(r['ideal'],transformed,'similarity')
    v0=[init[0,0],init[1,0],init[0,2],init[1,2]]
    opt=least_squares(lambda v:(project(inv,similarity(v,r['ideal']))-r['points']).ravel(),v0)
    return float(np.sqrt(np.mean(np.sum(opt.fun.reshape(-1,2)**2,axis=1))))


def angle(a,b,c):
    u=a-b;v=c-b
    return float(np.degrees(np.arccos(np.clip(u@v/np.linalg.norm(u)/np.linalg.norm(v),-1,1))))


def measure(centers,diameter):
    c=np.array(centers);p=c-c[0];theta=np.arctan2(*(p[1])[::-1]);rot=np.array([[np.cos(theta),np.sin(theta)],[-np.sin(theta),np.cos(theta)]])
    c=p@rot.T/diameter
    return dict(centers=c.tolist(),J3=angle(c[0],c[1],c[2]),J4=angle(c[1],c[2],c[3]),
        line_angles_deg=np.degrees(np.arctan2(np.diff(c,axis=0)[:,1],np.diff(c,axis=0)[:,0])).tolist(),
        slopes=[float(d[1]/d[0]) if abs(d[0])>1e-10 else None for d in np.diff(c,axis=0)])


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--boundaries',type=Path,required=True);p.add_argument('--ellipses',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    records=json.loads(a.boundaries.read_text())['records'];originals=json.loads(a.ellipses.read_text());names=sorted({r['photo'] for r in originals});results=[];validation=[];metrics=[]
    for name in names:
        rr=sorted([r for r in originals if r['photo']==name],key=lambda r:r['joint']);frame=np.array([rr[0]['width'],rr[0]['height']]);mid=frame/2;scale=frame[0]/2;patterns=[]
        for r in rr:
            br=[b for b in records if b['photo']==name and b['joint']==r['joint']];src=np.array([b['source_center'] for b in br]);order=np.argsort(np.arctan2(*(src-r['center']).T[::-1]));n=len(br);t=np.arange(n)*2*np.pi/n;ideal=np.c_[np.cos(t),np.sin(t)];mapping={br[i]['bolt_index']:ideal[k] for k,i in enumerate(order)}
            selected=[b for b in br if b.get('bolt_head')]
            if len(selected)<(4 if n==4 else 5):continue
            patterns.append(dict(joint=r['joint'],ideal=np.array([mapping[b['bolt_index']] for b in selected]),points=(np.array([b['bolt_head']['center_px'] for b in selected])-mid)/scale))
        c=(np.array([r['center'] for r in rr])-mid)/scale
        t=np.linspace(0,2*np.pi,720,endpoint=False);circle=np.c_[np.cos(t),np.sin(t)]
        boundaries=[(np.array(r['center'])+r['radius']*circle-mid)/scale for r in rr]
        transform_to_norm=np.array([[1/scale,0,-mid[0]/scale],[0,1/scale,-mid[1]/scale],[0,0,1.]])
        entry=dict(photo=name,patterns=[r['joint'] for r in patterns],methods={})
        for method in ['baseline','shared_affine','shared_projective']:
            h,info=(np.eye(3),{}) if method=='baseline' else fit_shared(patterns,method=='shared_projective')
            for r in patterns:
                loo=np.eye(3) if method=='baseline' else fit_shared([p for p in patterns if p is not r],method=='shared_projective')[0]
                validation.append(dict(photo=name,joint=r['joint'],method=method,fit_rms_px=pattern_error(h,r)*scale,held_out_rms_px=pattern_error(loo,r)*scale))
            # Use area-equivalent diameter of each transformed ORIGINAL circle,
            # so comparison isolates correction, not redetection of centers.
            sizes=[]
            for pts in boundaries:
                q=project(h,pts);area=.5*abs(np.sum(q[:,0]*np.roll(q[:,1],-1)-q[:,1]*np.roll(q[:,0],-1)));sizes.append(2*np.sqrt(area/np.pi))
            # Analytic original sizes avoid polygon discretization in baseline.
            diameter=float(np.mean([2*r['radius']/scale for r in rr])) if method=='baseline' else float(np.mean(sizes))
            value=measure(project(h,c),diameter)
            corners=np.array([[-1,-frame[1]/frame[0]],[1,-frame[1]/frame[0]],[-1,frame[1]/frame[0]],[1,frame[1]/frame[0]]]);den=np.c_[corners,np.ones(4)]@h[2]
            entry['methods'][method]=dict(**value,rectified_mean_diameter=diameter,H_normalized=h.tolist(),H_pixels_to_rectified=(h@transform_to_norm).tolist(),fit=info,frame_denominator_range=[float(min(den)),float(max(den))])
            row=dict(photo=name,method=method,J3_deg=value['J3'],J4_deg=value['J4'])
            for i,j in enumerate(['J2','J3','J4','J5']):row[j+'_x']=value['centers'][i][0];row[j+'_y']=value['centers'][i][1]
            for i in range(3):row[f'line{i+2}_{i+3}_angle_deg']=value['line_angles_deg'][i];row[f'line{i+2}_{i+3}_slope']=value['slopes'][i]
            metrics.append(row)
        results.append(entry)
    summary=[]
    for method in ['baseline','shared_affine','shared_projective']:
        rr=[r['methods'][method] for r in results];pts=np.array([r['centers'] for r in rr]);vr=[r for r in validation if r['method']==method]
        summary.append(dict(method=method,n=len(rr),J3_mean_deg=float(np.mean([r['J3'] for r in rr])),J3_sd_deg=float(np.std([r['J3'] for r in rr],ddof=1)),J4_mean_deg=float(np.mean([r['J4'] for r in rr])),J4_sd_deg=float(np.std([r['J4'] for r in rr],ddof=1)),J5_rms_diameters=float(np.sqrt(np.mean(np.sum((pts[:,3]-pts[:,3].mean(axis=0))**2,axis=1)))),median_held_out_pattern_rms_px=float(np.median([r['held_out_rms_px'] for r in vr]))))
    write_csv(a.output/'corrected-measurements.csv',metrics);write_csv(a.output/'pattern-validation.csv',validation);write_csv(a.output/'summary.csv',summary)
    payload=dict(source_sha256=hashlib.sha256(a.boundaries.read_bytes()).hexdigest(),status='Experimental common-plane correction; no robot motor pose or physical accuracy claim',assumptions=['Reviewed head-center patterns regular and coplanar; plane assumption may fail','No lens correction','No cross-photo agreement term in optimization','Original central-circle centers transformed as point proxies; ellipse-center perspective bias remains','Finite baseline circle boundaries transformed for mean area-equivalent relative scale','J2 translation and J2-to-J3 rotation applied AFTER perspective correction'],summary=summary,photos=results)
    (a.output/'analysis.json').write_text(json.dumps(payload,indent=2))
    fig,axes=plt.subplots(2,2,figsize=(13,9));colors=['#56616e','#16816f','#a25380']
    for method,color in zip(['baseline','shared_affine','shared_projective'],colors):
        rr=[r['methods'][method] for r in results];label=method.replace('_',' ')
        axes[0,0].plot(range(7),[r['J3'] for r in rr],'o-',color=color,label=label);axes[0,1].plot(range(7),[r['J4'] for r in rr],'o-',color=color,label=label)
        for i,j in [(1,'J3'),(2,'J4'),(3,'J5')]:
            pts=np.array([r['centers'][i] for r in rr]);axes[1,0].scatter(pts[:,0],pts[:,1],color=color,label=label if i==1 else None)
            if method=='shared_projective':axes[1,0].text(*(pts.mean(axis=0)+[.2,.18]),j)
        vv=[r for r in validation if r['method']==method];axes[1,1].plot(range(len(vv)),[r['held_out_rms_px'] for r in vv],'.',color=color,label=label)
    for ax,j in zip(axes[0],['J3','J4']):ax.set(title=f'Interior angle at {j}',ylabel='Degrees',xticks=range(7),xticklabels=[n[4:8] for n in names]);ax.legend();ax.grid(alpha=.2)
    axes[1,0].set(title='Aligned centers after each correction',xlabel='X / corrected mean bolt diameter',ylabel='Y / corrected mean bolt diameter');axes[1,0].invert_yaxis();axes[1,0].set_aspect('equal');axes[1,0].legend()
    axes[1,1].set(title='Held-out pattern prediction error',xlabel='Image / joint pattern observation',ylabel='RMS pixels');axes[1,1].legend();axes[1,1].grid(alpha=.2)
    fig.suptitle('Shared-plane rectification experiment — all seven photos, no angle-agreement fitting')
    fig.tight_layout(rect=[0,.07,1,.95]);fig.text(.04,.01,'Regular metal-head patterns calibrate each image independently. Baseline and corrections use the same original central centers.\nHeld-out pattern errors test generalization. Coplanarity and motor-label identity are unverified; results are not validated robot poses.',fontsize=10);save(fig,a.output,'correction-comparison');print(json.dumps(summary,indent=2))


if __name__=='__main__':main()
