"""Build offline method toggles from reviewed boundaries; never change raw annotations."""
import argparse,json,hashlib,os
from pathlib import Path
import numpy as np
from joint_schema import migrate_records, JOINTS, SCHEMA
from analyze_bolt_patterns import fit_geometry,project,write_csv


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('boundaries',type=Path);p.add_argument('--ellipses',type=Path,required=True);p.add_argument('--review',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--rectification',type=Path);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
 records=migrate_records(json.loads(a.boundaries.read_text())['records']);ellipses=migrate_records(json.loads(a.ellipses.read_text()));photos=json.loads((a.review/'source-metadata.json').read_text());result=[];quality=[];pairs=[]
 for photo in photos:
  name=photo['name'];rr=[r for r in ellipses if r['photo']==name and r['joint'] in JOINTS];variants={'central_circle':{},'central_ellipse':{}};details={};circles=[];areas=[]
  for r in rr:
   j=r['joint'];variants['central_circle'][j]=r['center'];variants['central_ellipse'][j]=r['central_ellipse']['center_px'];circles.append(2*r['radius']);areas.append(float(np.sqrt(np.prod(r['central_ellipse']['diameters_px']))))
   br=[b for b in records if b['photo']==name and b['joint']==j];by_index={b['bolt_index']:b for b in br}
   source=np.array([b['source_center'] for b in br]);theta=np.arctan2(*(source-np.array(r['center'])).T[::-1]);order=np.argsort(theta);n=len(br);ideal=np.c_[np.cos(np.arange(n)*2*np.pi/n),np.sin(np.arange(n)*2*np.pi/n)]
   mapping={br[i]['bolt_index']:ideal[k] for k,i in enumerate(order)}
   for source_name,key in [('hole','hole_mouth'),('head','bolt_head'),('drive','drive_hex')]:
    for shape in (['hex'] if source_name=='drive' else ['circle','ellipse']):
     for kind in ['similarity','affine','projective']:
      label=f'{source_name}_{shape}_{kind}';variants.setdefault(label,{});xs=[];ys=[]
      for b in br:
       f=b.get(key)
       if not f:continue
       if key=='drive_hex':
        t=np.arange(6)*np.pi/3;hx=np.c_[np.cos(t),np.sin(t)];hh=fit_geometry(hx,np.array(f['vertices_px']),kind);center=project(hh,np.zeros((1,2)))[0]
       else:center=f['center_px'] if shape=='ellipse' else f['circle_fit']['center_px']
       xs.append(mapping[b['bolt_index']]);ys.append(center)
      # A hexagonal bolt layout needs 5/6 points, a square all 4. No hidden fallback.
      minimum=4 if n==4 else 5
      info=dict(photo=name,joint=j,variant=label,available=len(xs),required=minimum,used=False)
      if len(xs)>=minimum:
       h=fit_geometry(np.array(xs),np.array(ys),kind);center=project(h,np.zeros((1,2)))[0]
       if np.isfinite(center).all() and np.linalg.norm(center-np.array(r['center']))<r['radius']:
        variants[label][j]=center.tolist();info['used']=True
      quality.append(info)
   details[j]=dict(roi=r['roi'],central_circle=dict(kind='circle',center_px=r['center'],radius_px=r['radius']),central_ellipse=r['central_ellipse'],bolts=[])
   for b in br:
    item={k:b.get(k) for k in ['roi','source_center','bolt_index','review_notes','drive_status','occlusion','partial_drive']}
    for key in ['hole_mouth','bolt_head','drive_hex']:
     f=b.get(key);item[key]={k:v for k,v in f.items() if k not in ['edge_points','hex_candidates']} if f else None
    details[j]['bolts'].append(item)
    if b['hole_mouth'] and b['bolt_head']:
     h,bh=b['hole_mouth'],b['bolt_head'];delta=np.array(bh['center_px'])-h['center_px']
     pairs.append(dict(photo=name,joint=j,bolt_index=b['bolt_index'],hole_flattening_pct=h['flattening_pct'],head_flattening_pct=bh['flattening_pct'],hole_diameter_px=2*h['area_radius_px'],head_diameter_px=2*bh['area_radius_px'],center_dx_px=float(delta[0]),center_dy_px=float(delta[1]),center_offset_px=float(np.linalg.norm(delta)),axis_difference_deg=float(abs((h['major_axis_angle_deg']-bh['major_axis_angle_deg']+90)%180-90))))
  result.append(dict(name=name,width=photo['width'],height=photo['height'],image=os.path.relpath(a.review/photo['image'],a.output),variants=variants,scales=dict(circle=float(np.mean(circles)),ellipse=float(np.mean(areas))),details=details))
 if a.rectification:
  rectified=json.loads(a.rectification.read_text())
  for photo in result:
   fit=next(r for r in rectified['photos'] if r['photo']==photo['name']);photo['rectifications']={}
   for method in ['shared_affine','shared_projective']:
    h=np.diag([photo['width']/2,photo['width']/2,1])@np.array(fit['methods'][method]['H_pixels_to_rectified']);scales={}
    for shape in ['circle','ellipse']:
     sizes=[]
     for j,d in photo['details'].items():
      t=np.linspace(0,2*np.pi,720,endpoint=False);f=d['central_'+shape]
      if shape=='circle':points=np.c_[np.cos(t),np.sin(t)]*f['radius_px']+f['center_px']
      else:
       ang=np.deg2rad(f['angle_deg']);rot=np.array([[np.cos(ang),-np.sin(ang)],[np.sin(ang),np.cos(ang)]])
       points=(np.c_[np.cos(t),np.sin(t)]*np.array(f['diameters_px'])/2)@rot.T+f['center_px']
      points=project(h,points);area=.5*abs(np.sum(points[:,0]*np.roll(points[:,1],-1)-points[:,1]*np.roll(points[:,0],-1)));sizes.append(2*np.sqrt(area/np.pi))
     scales[shape]=float(np.mean(sizes))
    photo['rectifications'][method]=dict(H=h.tolist(),scales=scales)
 payload=dict(label_schema=SCHEMA,photos=result,source_sha256=hashlib.sha256(a.boundaries.read_bytes()).hexdigest(),rectification_sha256=hashlib.sha256(a.rectification.read_bytes()).hexdigest() if a.rectification else None,counts={key:sum(r.get(key) is not None for r in records if r['joint'] in JOINTS) for key in ['hole_mouth','bolt_head','drive_hex']},records=sum(r['joint'] in JOINTS for r in records),auxiliary_records=sum(r['joint'] not in JOINTS for r in records))
 (a.output/'comparison-data.json').write_text(json.dumps(payload,indent=2));write_csv(a.output/'pattern-coverage.csv',quality);write_csv(a.output/'boundary-pairs.csv',pairs)
 root=Path(__file__).parent;html=(root/'boundary_comparison.html').read_text().replace('/*DATA*/',json.dumps(payload).replace('<','\\u003c')).replace('/*MATH*/',(root/'comparison_math.js').read_text().replace('export function','function'))
 (a.output/'index.html').write_text(html);print(json.dumps(dict(counts=payload['counts'],pairs=len(pairs),photos=len(result))))


if __name__=='__main__':main()
