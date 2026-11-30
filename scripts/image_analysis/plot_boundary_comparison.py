"""Export reviewed separate-boundary overlays and matched-method scatter charts."""
import argparse,json,csv
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from analyze_bolt_patterns import plt,save,write_csv


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('comparison',type=Path);p.add_argument('--partial',action='store_true',help='Show diagnostic supported partial-drive sides');a=p.parse_args();out=a.comparison
 data=json.loads((out/'comparison-data.json').read_text());font=ImageFont.truetype('/System/Library/Fonts/Helvetica.ttc',16);large=ImageFont.truetype('/System/Library/Fonts/Helvetica.ttc',22)
 for photo in data['photos']:
  im=Image.open(out/photo['image']).convert('RGB');sheet=Image.new('RGB',(1440,1210),'#222222');d=ImageDraw.Draw(sheet)
  d.text((12,8),photo['name']+(' | magenta: partial edge hypotheses (NOT measurements)' if a.partial else ' | green: opening rim proxy | orange: metal head | cyan: drive hex'),font=large,fill='white')
  for j,detail in photo['details'].items():
   for b in detail['bolts']:
    ref=b['hole_mouth'] or b['bolt_head'];center=ref['center_px'] if ref else next(r['source_center'] for r in json.load(open(out.parent/'reviewed-with-hex.json'))['records'] if r['photo']==photo['name'] and r['joint']==j and r['bolt_index']==b['bolt_index'])
    # Use the same fixed original crop for consistent visual comparisons.
    original=next(r for r in json.load(open(out.parent/'reviewed-with-hex.json'))['records'] if r['photo']==photo['name'] and r['joint']==j and r['bolt_index']==b['bolt_index']);x,y,w,h=original['roi'];tile=im.crop((x,y,x+w,y+h)).resize((240,240));td=ImageDraw.Draw(tile)
    for key,color in [('hole_mouth','#42ed8e'),('bolt_head','#ffab42'),('drive_hex','#42cfff')]:
     f=b[key]
     if not f:continue
     if key=='drive_hex':points=np.array(f['vertices_px'])
     else:
      t=np.linspace(0,2*np.pi,120);ang=np.deg2rad(f['angle_deg']);rot=np.array([[np.cos(ang),-np.sin(ang)],[np.sin(ang),np.cos(ang)]])
      points=np.c_[np.cos(t)*f['diameters_px'][0]/2,np.sin(t)*f['diameters_px'][1]/2]@rot.T+f['center_px']
     points=(points-[x,y])*[240/w,240/h];td.line([tuple(q) for q in points]+[tuple(points[0])],fill=color,width=2)
    if a.partial and b.get('partial_drive'):
     f=b['partial_drive'];pts=(np.array(f['vertices_px'])-[x,y])*[240/w,240/h]
     for side in f['supported_sides']:td.line([tuple(pts[side]),tuple(pts[(side+1)%6])],fill='#ee74ff',width=3)
    xx=b['bolt_index']*240;yy=(int(j[1])-2)*280+45;sheet.paste(tile,(xx,yy+38))
    htext=f"H {b['hole_mouth']['flattening_pct']:.1f}%" if b['hole_mouth'] else 'H unresolved'
    btext=f"B {b['bolt_head']['flattening_pct']:.1f}%" if b['bolt_head'] else 'B unresolved'
    d.text((xx+5,yy),f"{j} b{b['bolt_index']} | {htext}",font=font,fill='#42ed8e');d.text((xx+5,yy+18),btext+(' | hex' if b['drive_hex'] else ''),font=font,fill='#ffab42')
  d.text((10,1175),'Labels = ellipse flattening %. Unresolved/occluded edges are omitted; no hidden-edge completion.',font=font,fill='white');sheet.save(out/(photo['name'][:8]+('-partial-edges.png' if a.partial else '-separate-boundaries.png')))
 pairs=list(csv.DictReader(open(out/'boundary-pairs.csv')));summary=[]
 for j in ['J2','J3','J4','J5']:
  rr=[r for r in pairs if r['joint']==j];summary.append(dict(joint=j,paired_bolts=len(rr),median_center_offset_px=float(np.median([float(r['center_offset_px']) for r in rr])),median_axis_difference_deg=float(np.median([float(r['axis_difference_deg']) for r in rr])),mean_hole_flattening_pct=float(np.mean([float(r['hole_flattening_pct']) for r in rr])),mean_head_flattening_pct=float(np.mean([float(r['head_flattening_pct']) for r in rr]))))
 write_csv(out/'boundary-summary.csv',summary)
 comparisons=json.loads((out/'matched-comparisons.json').read_text());matched=next(c for c in comparisons if len(c['methods'])==4)
 fig,axes=plt.subplots(1,3,figsize=(13,5));names=['Central\ncircle','Central\nellipse','Opening\npattern','Head\npattern']
 for ax,key,title,unit in zip(axes,['J3sd','J4sd','rms'],['J3 interior-angle scatter','J4 interior-angle scatter','J5 position scatter'],['Sample SD (degrees)','Sample SD (degrees)','RMS distance (bolt diameters)']):
  vals=[m['centerStats']['J5']['rms'] if key=='rms' else m[key] for m in matched['methods']];ax.bar(names,vals,color=['#56616e','#a25380','#16816f','#ad641e']);ax.set(title=title,ylabel=unit,xlabel='Center-estimation method');ax.set_ylim(0,max(vals)*1.22)
  for i,v in enumerate(vals):ax.text(i,v,f'{v:.4f}',ha='center',va='bottom');ax.grid(axis='y',alpha=.15)
 fig.suptitle('Matched comparison: same four images, same original mean-bolt scaling')
 fig.text(.05,.01,'Images: 1433, 1434, 1435, 1437. Ellipse boundary fits; local projective pattern centers; J2 origin / J2–J3 horizontal.\nNo fallback, no automatic outlier removal. Coverage determines the shared subset. Lower scatter is not proof of improved accuracy.',fontsize=9)
 fig.tight_layout(rect=[0,.1,1,.94]);save(fig,out,'matched-method-scatter');print(json.dumps(summary,indent=2))


if __name__=='__main__':main()
