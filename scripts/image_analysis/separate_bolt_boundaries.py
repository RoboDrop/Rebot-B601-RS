"""Propose separate hole-mouth and bolt-head ellipses; require visual review."""
import argparse,json,hashlib
from pathlib import Path
import cv2
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from analyze import load_image,detect


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('selections',type=Path);p.add_argument('--images',type=Path,required=True);p.add_argument('--output',type=Path,required=True);args=p.parse_args()
 args.output.mkdir(parents=True,exist_ok=False);out=args.output;source=json.loads(args.selections.read_text());records=[]
 font=ImageFont.truetype('/System/Library/Fonts/Helvetica.ttc',14)
 for name in sorted({r['photo'] for r in source}):
  im=load_image(args.images/name);sheet=Image.new('RGB',(1200,920),'#202020');d=ImageDraw.Draw(sheet)
  for row in [r for r in source if r['photo']==name]:
   for i,seed in enumerate(row['candidates']):
    c=np.array(seed['center_px']);radius=np.sqrt(np.prod(seed['diameters_px']))/2
    a=np.maximum(0,np.floor(c-1.55*radius)).astype(int);b=np.minimum(im.shape[1::-1],np.ceil(c+1.55*radius)).astype(int)
    candidates=[]
    for fit,points in detect(im,[*a,*(b-a)],'ellipse'):
     rr=np.sqrt(np.prod(fit['diameters_px']))/2;dist=np.linalg.norm(np.array(fit['center_px'])-c)
     if .42*radius<rr<1.3*radius and dist<.45*radius:
      candidates.append(dict(fit,area_radius_px=float(rr),seed_distance_px=float(dist),edge_points=points.tolist()))
    holes=[f for f in candidates if .88*radius<f['area_radius_px']<1.25*radius and f['seed_distance_px']<.2*radius]
    hole=min(holes,key=lambda f:abs(f['area_radius_px']/radius-1)+f['seed_distance_px']/radius) if holes else None
    heads=[f for f in candidates if .48*radius<f['area_radius_px']<.86*(hole['area_radius_px'] if hole else radius)]
    head=max(heads,key=lambda f:f['area_radius_px']) if heads else None
    rec=dict(photo=name,joint=row['joint'],bolt_index=i,source_center=c.tolist(),source_radius_px=float(radius),roi=[*map(int,a),*map(int,b-a)],
             hole_mouth=hole,bolt_head=head,status='unreviewed proposals',candidates=candidates)
    records.append(rec)
    crop=im[a[1]:b[1],a[0]:b[0]].copy()
    for f,color in [(hole,(70,230,60)),(head,(0,150,255))]:
     if f:cv2.ellipse(crop,(tuple(np.array(f['center_px'])-a),tuple(f['diameters_px']),f['angle_deg']),color,1)
    tile=Image.fromarray(cv2.cvtColor(crop,cv2.COLOR_BGR2RGB)).resize((200,200))
    x=i*200;y=(int(row['joint'][1])-2)*230;sheet.paste(tile,(x,y+30))
    d.text((x+5,y+5),f"{row['joint']} b{i}: H{'+' if hole else '-'} B{'+' if head else '-'}",font=font,fill='white')
  sheet.save(out/(name[:8]+'-proposals.jpg'))
 (out/'proposals.json').write_text(json.dumps(dict(source=str(args.selections),source_sha256=hashlib.sha256(args.selections.read_bytes()).hexdigest(),records=records),indent=2))
 print('Wrote',len(records),'bolt proposals; none yet physically classified by review.')


if __name__=='__main__':main()
