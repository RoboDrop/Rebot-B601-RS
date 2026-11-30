"""Separate joint close-ups with a clearly synthetic 5x BEFORE distortion view.

Local display alignment removes translation, rotation and uniform scale only.
Actual metric rectification is unchanged. Exaggerated mapping is G=F+5(I-F),
where F is the locally display-aligned correction; it is visualization only.
"""
import argparse,json
from pathlib import Path
import numpy as np
from joint_schema import migrate_records, JOINTS
from scipy.ndimage import map_coordinates
from PIL import Image,ImageDraw,ImageFont
from analyze_bolt_patterns import project,jacobian,fit_geometry


def exaggerate(points,f,multiplier=5):
    return multiplier*points+(1-multiplier)*project(f,points)


def inverse_exaggeration(target,f,multiplier=5):
    x=target.copy()
    for _ in range(12):
        den=x@f[2,:2]+f[2,2];fx=project(f,x)
        error=multiplier*x+(1-multiplier)*fx-target
        j=(f[:2,:2][None]-fx[:,:,None]*f[2,:2][None,None,:])/den[:,None,None]
        j=(1-multiplier)*j+multiplier*np.eye(2)[None]
        det=j[:,0,0]*j[:,1,1]-j[:,0,1]*j[:,1,0]
        if np.any(det<=.05):raise ValueError('Exaggeration folds or is poorly conditioned; reduce multiplier')
        delta=np.c_[(j[:,1,1]*error[:,0]-j[:,0,1]*error[:,1])/det,(-j[:,1,0]*error[:,0]+j[:,0,0]*error[:,1])/det]
        x-=delta
        if np.max(np.abs(delta))<1e-5:break
    residual=np.max(np.linalg.norm(exaggerate(x,f,multiplier)-target,axis=1))
    if residual>1e-3:raise ValueError(f'Inverse warp did not converge: {residual}')
    return x,float(residual)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ['analysis','boundaries','ellipses','review','output']:p.add_argument('--'+name,type=Path,required=True)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    records=json.loads(a.analysis.read_text())['photos'];bolts=migrate_records(json.loads(a.boundaries.read_text())['records']);ellipses=migrate_records(json.loads(a.ellipses.read_text()));photos=json.loads((a.review/'source-metadata.json').read_text());fontpath='/System/Library/Fonts/Helvetica.ttc';font=ImageFont.truetype(fontpath,19);big=ImageFont.truetype(fontpath,25);small=ImageFont.truetype(fontpath,16);audit=[];links=[]
    tile_size=500;panel_width=520
    for record in records:
        name=record['photo'];photo=next(p for p in photos if p['name']==name);im=np.asarray(Image.open(a.review/photo['image']).convert('RGB'));h=np.array(record['methods']['shared_projective']['H_pixels_to_rectified']);sheets=[]
        for r in sorted([r for r in ellipses if r['photo']==name and r['joint'] in JOINTS],key=lambda r:r['joint']):
            c=np.array(r['center']);jh=jacobian(h,c);u,s,vt=np.linalg.svd(jh);rotation=u@vt;uniform=np.sqrt(np.linalg.det(jh));linear=rotation.T/uniform
            display=np.eye(3);display[:2,:2]=linear;display[:2,2]=c-linear@project(h,c[None])[0];f=display@h
            br=[b for b in bolts if b['photo']==name and b['joint']==r['joint']];source=np.array([b['source_center'] for b in br]);radius=np.max(np.linalg.norm(source-c,axis=1));extent=radius*1.9
            yy,xx=np.indices((tile_size,tile_size));targets=c+np.c_[xx.ravel()-(tile_size-1)/2,yy.ravel()-(tile_size-1)/2]*(2*extent/tile_size)
            inv_points=project(np.linalg.inv(f),targets);extra_points,residual=inverse_exaggeration(targets,f,5)
            sheet=Image.new('RGB',(1560,665),'#121b26');d=ImageDraw.Draw(sheet)
            d.text((12,8),name+'  |  '+r['joint']+'  |  same center and local display scale',font=big,fill='white')
            titles=['BEFORE: original perspective','AFTER: actual correction','BEFORE distortion ×5 — SYNTHETIC']
            for col,coords in enumerate([targets,inv_points,extra_points]):
                channels=[map_coordinates(im[:,:,ch], [coords[:,1],coords[:,0]],order=1,mode='constant',cval=18).reshape(tile_size,tile_size) for ch in range(3)];tile=Image.fromarray(np.stack(channels,axis=-1).astype('uint8'));td=ImageDraw.Draw(tile)
                # Fixed crosshair/grid makes matched display registration visible.
                for v in [tile_size/2-100,tile_size/2,tile_size/2+100]:
                    td.line([(v,0),(v,tile_size)],fill='#777777',width=1);td.line([(0,v),(tile_size,v)],fill='#777777',width=1)
                def pixels(points):return (points-c)*(tile_size/(2*extent))+(tile_size-1)/2
                actual=[b for b in br if b.get('bolt_head')]
                if r['joint'] in record['patterns']:
                    order=np.argsort(np.arctan2(*(source-c).T[::-1]));n=len(br);t=np.arange(n)*2*np.pi/n;ideal=np.c_[np.cos(t),np.sin(t)];mapping={br[i]['bolt_index']:ideal[k] for k,i in enumerate(order)}
                    points=np.array([b['bolt_head']['center_px'] for b in actual]);fit=fit_geometry(np.array([mapping[b['bolt_index']] for b in actual]),project(f,points),'similarity');t=np.linspace(0,2*np.pi,181);corrected_ring=project(fit,np.c_[np.cos(t),np.sin(t)]);raw_ring=project(np.linalg.inv(f),corrected_ring)
                    ring=[raw_ring,corrected_ring,exaggerate(raw_ring,f)][col];pts=pixels(ring);td.line([tuple(q) for q in pts],fill='#32eed4',width=2)
                    # Reference curve remains identical in all panels.
                    ref=pixels(corrected_ring)
                    for k in range(0,len(ref)-2,6):td.line([tuple(q) for q in ref[k:k+3]],fill='white',width=1)
                td.line([(tile_size/2-9,tile_size/2),(tile_size/2+9,tile_size/2)],fill='#ffdb55',width=2);td.line([(tile_size/2,tile_size/2-9),(tile_size/2,tile_size/2+9)],fill='#ffdb55',width=2)
                sheet.paste(tile,(col*panel_width+10,86));d.text((col*panel_width+10,51),titles[col],font=font,fill='#ffdb55' if col==2 else 'white')
            note='Cyan: predicted bolt-pattern outline. White dashed: corrected outline (identical reference in every panel).'
            if r['joint'] not in record['patterns']:note='No usable local pattern: this joint uses the correction fitted to other joints; no circle guide is drawn.'
            d.text((12,600),note,font=small,fill='white');d.text((12,627),'5× magnifies BEFORE-to-AFTER shape displacement, not the inferred tilt angle. Center/roll/uniform zoom removed for display only.',font=small,fill='#b7c5d4')
            filename=name[:8]+'-'+r['joint']+'-closeup-5x.png';sheet.save(a.output/filename);sheets.append(sheet);audit.append(dict(photo=name,joint=r['joint'],local_display_H=f.tolist(),display_uniform_scale_removed=float(uniform),exaggeration=5,inverse_max_error_px=residual,output=filename))
        contact=Image.new('RGB',(1560,665*3));
        for i,sheet in enumerate(sheets):contact.paste(sheet,(0,i*665))
        filename=name[:8]+'-all-joints-closeups.png';contact.save(a.output/filename);links.append((name,filename))
    (a.output/'provenance.json').write_text(json.dumps(dict(exaggeration_formula='G(x)=F(x)+5*(x-F(x)); F is the actual shared correction after local display-only similarity alignment',warning='Synthetic visualization only; not used for measurements. Original images and previous outputs preserved.',crops=audit),indent=2))
    html='<!doctype html><meta charset="utf-8"><title>Joint close-ups and exaggerated distortion</title><style>body{background:#121b26;color:white;font:18px system-ui;margin:24px}img{max-width:100%}a{color:#32eed4}nav{position:sticky;top:0;background:#121b26;padding:12px}</style><h1>Joint close-ups: original / corrected / original distortion ×5</h1><p>The third panel is deliberately exaggerated and never used for measurement. All previous overlays are preserved.</p><nav>'+' · '.join(f'<a href="#{name[:8]}">{name[4:8]}</a>' for name,path in links)+'</nav>'
    for name,path in links:
        html+=f'<h2 id="{name[:8]}">{name}</h2><p>Individual close-ups: '+' · '.join(f'<a href="{name[:8]}-{j}-closeup-5x.png">{j}</a>' for j in JOINTS)+f'</p><a href="{path}"><img src="{path}" alt="Three joint closeups for {name}"></a>'
    (a.output/'index.html').write_text(html);print('Saved 21 joint closeups, 7 sheets, gallery and provenance; previous files untouched')


if __name__=='__main__':main()
