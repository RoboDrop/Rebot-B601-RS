"""Propose six-corner drive fits without treating unresolved sockets as hexagons."""
import argparse,json
from pathlib import Path
import cv2,numpy as np
from PIL import Image,ImageDraw,ImageFont
from analyze import load_image


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('boundaries',type=Path);p.add_argument('--images',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
 data=json.loads(a.boundaries.read_text());last=None;font=ImageFont.truetype('/System/Library/Fonts/Helvetica.ttc',14)
 for row in data['records']:
  if row['photo']!=last:im=load_image(a.images/row['photo']);gray=cv2.GaussianBlur(cv2.cvtColor(im,cv2.COLOR_BGR2GRAY),(3,3),.5);last=row['photo']
  ref=row['bolt_head'] or row['hole_mouth'];row['drive_hex']=None;row['hex_candidates']=[]
  if ref is None:continue
  c=np.array(ref['center_px']);R=ref['area_radius_px']*(1 if row['bolt_head'] else .78)
  lo=np.floor(c-R).astype(int);hi=np.ceil(c+R).astype(int);patch=gray[lo[1]:hi[1],lo[0]:hi[0]]
  threshold,_=cv2.threshold(patch,0,255,cv2.THRESH_BINARY_INV+cv2.THRESH_OTSU)
  for mult in np.linspace(.45,1.8,16):
   _,mask=cv2.threshold(patch,threshold*mult,255,cv2.THRESH_BINARY_INV)
   contours,_=cv2.findContours(mask,cv2.RETR_LIST,cv2.CHAIN_APPROX_NONE)
   for contour in contours:
    contour=cv2.convexHull(contour)
    area=cv2.contourArea(contour);perim=cv2.arcLength(contour,True)
    if not(.12*np.pi*R*R<area<.58*np.pi*R*R):continue
    for eps in [.015,.02,.025,.03,.04,.05,.06,.07]:
     poly=cv2.approxPolyDP(contour,eps*perim,True).reshape(-1,2)
     if len(poly)!=6 or not cv2.isContourConvex(poly):continue
     pts=poly.astype(float)+lo;center=pts.mean(axis=0)
     if np.linalg.norm(center-c)>.24*R:continue
     pts=pts[np.argsort(np.arctan2(*(pts-center).T[::-1]))]
     lengths=np.linalg.norm(np.roll(pts,-1,axis=0)-pts,axis=1)
     if min(lengths)<2 or max(lengths)/min(lengths)>2.3:continue
     t=np.arange(6)*np.pi/3;ideal=np.c_[np.cos(t),np.sin(t)]
     H,_=cv2.findHomography(ideal,pts,0);projected=cv2.perspectiveTransform(ideal[None].astype('float64'),H)[0]
     residual=float(np.sqrt(np.mean(np.sum((projected-pts)**2,axis=1))))
     score=residual/R+np.linalg.norm(center-c)/R*.3+np.std(lengths)/np.mean(lengths)*.12
     f=dict(kind='drive_hex',vertices_px=pts.tolist(),center_px=(H[:2,2]/H[2,2]).tolist(),H=H.tolist(),residual_rms_px=residual,
            native_min_side_px=float(min(lengths)),threshold=float(threshold*mult),approx_epsilon_px=float(eps*perim),score=float(score),review_status='unreviewed six-corner candidate')
     if not any(np.linalg.norm(np.array(g['vertices_px'])-pts)<1 for g in row['hex_candidates']):row['hex_candidates'].append(f)
  if row['hex_candidates']:row['drive_hex']=min(row['hex_candidates'],key=lambda f:f['score'])
 for name in sorted({r['photo'] for r in data['records']}):
  im=load_image(a.images/name);sheet=Image.new('RGB',(1200,920),'#202020');d=ImageDraw.Draw(sheet)
  for r in [r for r in data['records'] if r['photo']==name]:
   x,y,w,h=r['roi'];crop=im[y:y+h,x:x+w].copy();f=r['drive_hex']
   if f:
    pts=np.rint(np.array(f['vertices_px'])-[x,y]).astype('int32');cv2.polylines(crop,[pts],True,(255,200,20),1)
   col=r['bolt_index'];line=int(r['joint'][1])-2;sheet.paste(Image.fromarray(cv2.cvtColor(crop,cv2.COLOR_BGR2RGB)).resize((200,200)),(col*200,line*230+30))
   d.text((col*200+5,line*230+5),f"{r['joint']} b{col} "+('hex proposal' if f else 'unresolved'),fill='white',font=font)
  sheet.save(a.output/(name[:8]+'-hex-proposals.jpg'))
 (a.output/'proposals.json').write_text(json.dumps(data,indent=2));print('Hex proposals',sum(r['drive_hex'] is not None for r in data['records']))


if __name__=='__main__':main()
