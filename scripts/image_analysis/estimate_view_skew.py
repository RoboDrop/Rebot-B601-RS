"""Conditional local tilt equivalents; not calibrated camera pose or rectification."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from analyze_bolt_patterns import fit_geometry, write_csv, plt, save


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--boundaries',type=Path,required=True)
    p.add_argument('--ellipses',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    boundaries=json.loads(a.boundaries.read_text())['records']
    originals=json.loads(a.ellipses.read_text());rows=[]
    for r in originals:
        e=r['central_ellipse'];q=min(e['diameters_px'])/max(e['diameters_px'])
        rows.append(dict(photo=r['photo'],joint=r['joint'],source='central_ellipse',n=1,axis_ratio=q,
                         tilt_equivalent_deg=float(np.degrees(np.arccos(q))),
                         compression_pct=100*(1-q),short_axis_direction_deg=(e['major_axis_angle_deg']+90)%180,
                         affine_residual_px=None,notes='Weak-perspective circular planar feature assumption; center boundary remains a proxy'))
        br=[b for b in boundaries if b['photo']==r['photo'] and b['joint']==r['joint']]
        points=np.array([b['source_center'] for b in br]);order=np.argsort(np.arctan2(*(points-r['center']).T[::-1]));n=len(br)
        ideal=np.c_[np.cos(np.arange(n)*2*np.pi/n),np.sin(np.arange(n)*2*np.pi/n)]
        mapping={br[i]['bolt_index']:ideal[k] for k,i in enumerate(order)}
        for key in ['hole_mouth','bolt_head']:
            selected=[b for b in br if b.get(key)]
            if len(selected)<(4 if n==4 else 5):continue
            x=np.array([mapping[b['bolt_index']] for b in selected]);y=np.array([b[key]['center_px'] for b in selected]);h=fit_geometry(x,y,'affine')
            u,s,v=np.linalg.svd(h[:2,:2]);q=s[1]/s[0]
            residual=np.sqrt(np.mean(np.sum((x@h[:2,:2].T+h[:2,2]-y)**2,axis=1)))
            rows.append(dict(photo=r['photo'],joint=r['joint'],source=key,n=len(selected),axis_ratio=float(q),
                             tilt_equivalent_deg=float(np.degrees(np.arccos(q))),compression_pct=float(100*(1-q)),
                             short_axis_direction_deg=float(np.degrees(np.arctan2(u[1,1],u[0,1]))%180),
                             affine_residual_px=float(residual),notes='Regular planar pattern and weak perspective assumed; no lens correction'))
    write_csv(a.output/'local-view-skew.csv',rows)
    names=sorted({r['photo'] for r in rows});joints=['J2','J3','J4','J5'];summary=[]
    for name in names:
        out={'photo':name}
        for source in ['central_ellipse','hole_mouth','bolt_head']:
            rr=[r for r in rows if r['photo']==name and r['source']==source]
            out[source]={'joints':len(rr),'tilt_range_deg':[min(r['tilt_equivalent_deg'] for r in rr),max(r['tilt_equivalent_deg'] for r in rr)],'max_compression_pct':max(r['compression_pct'] for r in rr)}
        summary.append(out)
    (a.output/'summary.json').write_text(json.dumps({'source_sha256':hashlib.sha256(a.boundaries.read_bytes()).hexdigest(),'assumption':'theta=acos(minor/major) under local weak perspective; not recovered camera pose','images':summary},indent=2))
    fig,axes=plt.subplots(1,3,figsize=(14,5),sharey=True)
    for ax,source,title in zip(axes,['central_ellipse','hole_mouth','bolt_head'],['Central ellipse (boundary proxy)','Opening-rim pattern','Metal-head pattern']):
        m=np.full((7,4),np.nan)
        for r in rows:
            if r['source']==source:m[names.index(r['photo']),joints.index(r['joint'])]=r['tilt_equivalent_deg']
        im=ax.imshow(m,vmin=0,vmax=30,cmap='YlOrRd',aspect='auto');ax.set_title(title);ax.set_xticks(range(4),joints);ax.set_yticks(range(7),[n[4:8] for n in names])
        for y in range(7):
            for x in range(4):ax.text(x,y,'—' if np.isnan(m[y,x]) else f'{m[y,x]:.1f}°',ha='center',va='center',color='black')
    axes[0].set_ylabel('Image');fig.suptitle('Apparent local tilt equivalents — assumptions, not calibrated camera poses')
    fig.text(.04,.02,'Assumes circular planar features / regular planar bolt patterns and local weak perspective. No added lens correction.\nDifferent faces can have different tilts. Missing cells lack reviewed coverage. Recess occlusion is not a tilt measurement.',fontsize=10)
    fig.tight_layout(rect=[0,.12,1,.94]);save(fig,a.output,'local-view-skew')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':main()
