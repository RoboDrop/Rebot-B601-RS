"""Offline diagnostics from reviewed cyclic bolt selections; not a calibration."""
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
from scipy.optimize import least_squares


def project(h, points):
    q = np.c_[points, np.ones(len(points))] @ h.T
    return q[:, :2] / q[:, 2, None]


def fit_geometry(x, y, kind='projective'):
    """Fit in centered/scaled target coordinates for conditioning."""
    center = y.mean(axis=0)
    scale = np.sqrt(np.mean(np.sum((y-center)**2, axis=1)))
    z = (y-center)/scale
    if kind == 'similarity':
        m = np.zeros((2*len(x), 4));v=z.ravel()
        for i,(a,b) in enumerate(x):
            m[2*i]=[a,-b,1,0];m[2*i+1]=[b,a,0,1]
        a,b,tx,ty=np.linalg.lstsq(m,v,rcond=None)[0]
        h=np.array([[a,-b,tx],[b,a,ty],[0,0,1.]])
    else:
        a=np.linalg.lstsq(np.c_[x,np.ones(len(x))],z,rcond=None)[0].T
        h=np.vstack([a,[0,0,1.]])
        if kind=='projective':
            def unpack(v):return np.r_[v,1.].reshape(3,3)
            opt=least_squares(lambda v:(project(unpack(v),x)-z).ravel(),h.ravel()[:8],
                              xtol=1e-10,ftol=1e-10,gtol=1e-10,max_nfev=100)
            h=unpack(opt.x)
    return np.array([[scale,0,center[0]],[0,scale,center[1]],[0,0,1]])@h


def jacobian(h,p):
    p=np.asarray(p);den=h[2,:2]@p+h[2,2];q=project(h,p[None])[0]
    return (h[:2,:2]-np.outer(q,h[2,:2]))/den


def undistort(q,k):
    return q*(1+k*np.sum(q*q,axis=1))[:,None]


def redistort(u,k):
    # Inverse of the exploratory, dimensionless one-term inverse radial map.
    ru=np.linalg.norm(u,axis=1);rd=ru.copy()
    for _ in range(20):rd-=(rd+k*rd**3-ru)/(1+3*k*rd**2)
    return u*(rd/np.maximum(ru,1e-12))[:,None]


def radial_residual(row,k):
    q=(row['points']-row['frame_center'])/row['frame_scale']
    u=undistort(q,k);h=fit_geometry(row['ideal'],u)
    # Refit in observed pixel metric, so changing k cannot win by shrinking residual units.
    def unpack(v):return np.r_[v,1.].reshape(3,3)
    h=h/h[2,2]
    def residual(v):return ((redistort(project(unpack(v),row['ideal']),k)-q)*row['frame_scale']).ravel()
    result=least_squares(residual,h.ravel()[:8],max_nfev=60,ftol=1e-8,xtol=1e-8,gtol=1e-8)
    return float(np.sum(result.fun**2))


def write_csv(path,rows):
    with path.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)


def save(fig,out,name):
    fig.savefig(out/(name+'.png'),dpi=170,bbox_inches='tight')
    fig.savefig(out/(name+'.svg'),bbox_inches='tight');plt.close(fig)


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('selections',type=Path);ap.add_argument('--output',type=Path,required=True)
    args=ap.parse_args();args.output.mkdir(exist_ok=False,parents=True);out=args.output
    data=json.loads(args.selections.read_text());rows=[];details=[];bolts=[]
    for r in data:
        n=4 if r['joint']=='J4' else 6
        fs=r['candidates'];assert len(fs)==n
        y=np.array([f['center_px'] for f in fs]);angle=np.arctan2(*(y-np.array(r['center'])).T[::-1])
        order=np.argsort(angle);y=y[order];fs=[fs[i] for i in order]
        t=np.arange(n)*2*np.pi/n;x=np.c_[np.cos(t),np.sin(t)]
        hs={kind:fit_geometry(x,y,kind) for kind in ['similarity','affine','projective']}
        h=hs['projective'];pc=project(h,np.zeros((1,2)))[0]
        sv=np.linalg.svd(jacobian(h,[0,0]),compute_uv=False)
        diam=np.array([2*f['radius_px'] for f in fs])
        frame=np.array([r['width'],r['height']]);fc=frame/2
        radial=np.linalg.norm((y-fc)/(frame[0]/2),axis=1)
        border=(np.any((y/frame<.2)|(y/frame>.8),axis=1))
        z=dict(photo=r['photo'],joint=r['joint'],n=n,
               similarity_rms_px=float(np.sqrt(np.mean(np.sum((project(hs['similarity'],x)-y)**2,axis=1)))),
               affine_rms_px=float(np.sqrt(np.mean(np.sum((project(hs['affine'],x)-y)**2,axis=1)))),
               projective_rms_px=float(np.sqrt(np.mean(np.sum((project(h,x)-y)**2,axis=1)))),
               directional_scale_ratio=float(sv[0]/sv[1]),
               pattern_center_dx_px=float(pc[0]-r['center'][0]),pattern_center_dy_px=float(pc[1]-r['center'][1]),
               center_difference_px=float(np.linalg.norm(pc-r['center'])),
               small_bolt_mean_diameter_px=float(diam.mean()),small_bolt_diameter_cv_pct=float(diam.std(ddof=1)/diam.mean()*100),
               small_bolt_diameter_range_pct=float(np.ptp(diam)/diam.mean()*100),
               pattern_radius_px=float(np.sqrt(np.mean(np.sum((y-y.mean(axis=0))**2,axis=1)))),
               central_diameter_px=2*r['radius'],radial_position_halfwidth=float(np.linalg.norm((np.array(r['center'])-fc)/(frame[0]/2))),
               bolts_in_outer_20pct_band=int(border.sum()))
        rows.append(z)
        details.append(dict(**r,points=y,ideal=x,H=h,pattern_center=pc,frame_center=fc,frame_scale=frame[0]/2))
        for i,f in enumerate(fs):
            bolts.append(dict(photo=r['photo'],joint=r['joint'],cyclic_index=i,x_px=float(y[i,0]),y_px=float(y[i,1]),
                              diameter_px=2*f['radius_px'],outer20=bool(border[i]),radial_halfwidth=float(radial[i]),
                              method=f.get('method','Canny contour circle, outer candidate; visually reviewed')))
    write_csv(out/'pattern-metrics.csv',rows);write_csv(out/'bolt-measurements.csv',bolts)
    # Hexagons only: four corners have no independent projective residual.
    hexes=[r for r in details if r['joint']!='J4']
    grid=np.unique(np.r_[np.linspace(-.20,1.0,81),0,1/3])
    costs=np.array([[radial_residual(r,float(k)) for r in hexes] for k in grid])
    best=int(np.argmin(costs.sum(axis=1)));base=int(np.where(grid==0)[0][0]);two=int(np.where(grid==1/3)[0][0])
    loo=[]
    for name in sorted({r['photo'] for r in hexes}):
        train=np.array([r['photo']!=name for r in hexes]);ix=int(np.argmin(costs[:,train].sum(axis=1)))
        loo.append(dict(held_out=name,best_k=float(grid[ix]),held_out_rms_zero_px=float(np.sqrt(costs[base,~train].sum()/18)),
                        held_out_rms_fitted_px=float(np.sqrt(costs[ix,~train].sum()/18))))
    write_csv(out/'radial-profile.csv',[dict(k=float(k),rms_px=float(np.sqrt(v.sum()/(len(hexes)*6)))) for k,v in zip(grid,costs)])
    write_csv(out/'radial-held-out.csv',loo)
    by_joint=[]
    for joint in ['J2','J3','J5']:
        mask=np.array([r['joint']==joint for r in hexes]);ix=int(np.argmin(costs[:,mask].sum(axis=1)))
        by_joint.append(dict(joint=joint,best_grid_k=float(grid[ix]),best_at_grid_boundary=bool(ix in (0,len(grid)-1)),
                             zero_rms_px=float(np.sqrt(costs[base,mask].sum()/42)),best_rms_px=float(np.sqrt(costs[ix,mask].sum()/42))))
    write_csv(out/'radial-by-joint.csv',by_joint)
    summary=dict(source=str(args.selections),sha256=hashlib.sha256(args.selections.read_bytes()).hexdigest(),
                 patterns=len(rows),bolts=len(bolts),outer20_bolts=sum(b['outer20'] for b in bolts),
                 radial_halfwidth_range=[min(b['radial_halfwidth'] for b in bolts),max(b['radial_halfwidth'] for b in bolts)],
                 best_grid_k=float(grid[best]),rms_zero_px=float(np.sqrt(costs[base].sum()/(len(hexes)*6))),
                 rms_best_px=float(np.sqrt(costs[best].sum()/(len(hexes)*6))),
                 rms_twofold_radial_at_side_px=float(np.sqrt(costs[two].sum()/(len(hexes)*6))),
                 held_out=loo,by_joint=by_joint,best_at_grid_boundary=bool(best in (0,len(grid)-1)),
                 model='u=d*(1+k*|d|^2); d centered at image midpoint, normalized by half image width; independent H per pattern',
                 twofold_test='k=1/3 gives radial correction derivative 2 at side midpoint r=1; tangential derivative 4/3, not isotropic 2x',
                 limitations=['Exploratory inverse radial coefficient, NOT OpenCV k1 or camera calibration.',
                              'Assumes common residual distortion across photos and fixed image-midpoint distortion center.',
                              'Finite bolt ellipse/circle centers approximate projected point centers; rim/glare selection introduces systematic error.',
                              'Small local patterns let projective transforms absorb much of distortion; no global arm plane assumed.',
                              'No source annotations or camera/controller calibration modified.'])
    (out/'analysis.json').write_text(json.dumps(summary,indent=2))
    (out/'fitted-patterns.json').write_text(json.dumps([dict(photo=r['photo'],joint=r['joint'],points=r['points'].tolist(),ideal=r['ideal'].tolist(),H=r['H'].tolist(),pattern_center=r['pattern_center'].tolist()) for r in details],indent=2))
    names=sorted({r['photo'] for r in rows});colors=['#166b8f','#a65e24','#16816f','#84549b']
    fig,axes=plt.subplots(2,2,figsize=(13,9))
    for j,color in zip(['J2','J3','J4','J5'],colors):
        rr=[r for r in rows if r['joint']==j]
        for ax,key,label in zip(axes.flat,['directional_scale_ratio','projective_rms_px','center_difference_px','small_bolt_diameter_cv_pct'],
                ['Local maximum / minimum magnification','Projected regular-polygon fit residual','Pattern center vs selected central circle','Surrounding-bolt diameter variation']):
            ax.plot(range(1,8),[r[key] for r in rr],'o-',label=j,color=color)
            ax.set_title(label,loc='left');ax.set_xticks(range(1,8),[n[4:8] for n in names]);ax.set_xlabel('Image number');ax.grid(alpha=.2)
    for ax,unit in zip(axes.flat,['Ratio (1 = isotropic)','RMS distance (pixels)','Center displacement (pixels)','Sample SD / mean (%)']):ax.set_ylabel(unit);ax.legend(frameon=False)
    fig.suptitle('Surrounding bolt patterns: perspective and fitting diagnostics')
    fit_note = ('All surrounding features use ellipse fits; J5 uses dark-recess contours.'
                if all(f['kind']=='ellipse' for r in data for f in r['candidates'])
                else 'J5 uses dark-recess ellipse fits; J2–J4 use circle contours.')
    fig.text(.08,.01,'Seven unchanged-pose views; visually reviewed selections. J4: four-point fit is exact by construction.\n'+fit_note+' Directional ratio is not a calibrated camera tilt.',fontsize=9)
    fig.tight_layout(rect=[0,.065,1,.96]);save(fig,out,'pattern-diagnostics')
    fig,axes=plt.subplots(1,2,figsize=(13,5))
    for j,color in zip(['J2','J3','J4','J5'],colors):
        bb=[b for b in bolts if b['joint']==j];axes[0].scatter([b['x_px'] for b in bb],[b['y_px'] for b in bb],s=12,label=j,color=color)
    axes[0].add_patch(plt.Rectangle((.2*4032,.2*3024),.6*4032,.6*3024,fill=False,ls='--',color='gray'))
    axes[0].set(xlim=(0,4032),ylim=(3024,0),xlabel='Oriented image X (pixels)',ylabel='Oriented image Y (pixels)',title='Where the 154 measured bolts lie');axes[0].set_aspect('equal');axes[0].legend()
    axes[1].plot(grid,np.sqrt(costs.sum(axis=1)/(len(hexes)*6)),color=colors[0]);axes[1].axvline(0,color='gray',ls='--',label='No added distortion correction');axes[1].axvline(1/3,color=colors[1],ls=':',label='2× radial correction at side midpoint')
    axes[1].set(xlabel='Exploratory inverse-radial coefficient k (dimensionless)',ylabel='Reprojection RMS in original pixels',title='Radial-model sensitivity: 21 hexagons');axes[1].legend(fontsize=8);axes[1].grid(alpha=.2)
    fig.text(.05,.01,'Dashed rectangle marks central 60% width/height (outer 20% margins outside). Each pattern gets its own perspective fit.\nThis profile is a sensitivity study, not a validated lens calibration; the 2× test is directional, not isotropic.',fontsize=9)
    fig.tight_layout(rect=[0,.08,1,1]);save(fig,out,'distortion-and-coverage')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':main()
