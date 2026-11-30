"""Export reviewed separate-boundary overlays and matched-method scatter charts."""
import argparse,json,csv,subprocess
from pathlib import Path
import numpy as np
from joint_schema import JOINTS, SCHEMA
from PIL import Image,ImageDraw,ImageFont
from analyze_bolt_patterns import plt,save,write_csv


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('comparison',type=Path);p.add_argument('--partial',action='store_true',help='Show diagnostic supported partial-drive sides');a=p.parse_args();out=a.comparison
 data=json.loads((out/'comparison-data.json').read_text());assert data.get('label_schema')==SCHEMA, 'Rebuild current comparison first';font=ImageFont.truetype('/System/Library/Fonts/Helvetica.ttc',16);large=ImageFont.truetype('/System/Library/Fonts/Helvetica.ttc',22)
 for photo in data['photos']:
  im=Image.open(out/photo['image']).convert('RGB');sheet=Image.new('RGB',(1440,930),'#222222');d=ImageDraw.Draw(sheet)
  d.text((12,8),photo['name']+(' | magenta: partial edge hypotheses (NOT measurements)' if a.partial else ' | green: opening rim proxy | orange: metal head | cyan: drive hex'),font=large,fill='white')
  for j,detail in photo['details'].items():
   for b in detail['bolts']:
    x,y,w,h=b['roi'];tile=im.crop((x,y,x+w,y+h)).resize((240,240));td=ImageDraw.Draw(tile)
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
  d.text((10,895),'Labels = ellipse flattening %. Unresolved/occluded edges are omitted; no hidden-edge completion.',font=font,fill='white');sheet.save(out/(photo['name'][:8]+('-partial-edges.png' if a.partial else '-separate-boundaries.png')))
 pairs=list(csv.DictReader(open(out/'boundary-pairs.csv')));summary=[]
 for j in JOINTS:
  rr=[r for r in pairs if r['joint']==j];summary.append(dict(joint=j,paired_bolts=len(rr),median_center_offset_px=float(np.median([float(r['center_offset_px']) for r in rr])),median_axis_difference_deg=float(np.median([float(r['axis_difference_deg']) for r in rr])),mean_hole_flattening_pct=float(np.mean([float(r['hole_flattening_pct']) for r in rr])),mean_head_flattening_pct=float(np.mean([float(r['head_flattening_pct']) for r in rr]))))
 write_csv(out/'boundary-summary.csv',summary)
 module=Path(__file__).with_name('comparison_math.js').resolve().as_uri()
 code="import {evaluateComparison} from "+json.dumps(module)+";let raw='';for await(const c of process.stdin)raw+=c;const d=JSON.parse(raw);console.log(JSON.stringify(evaluateComparison(d,{photos:d.photos.map(p=>p.name),methods:['central_circle','central_ellipse','hole','head'],shape:'ellipse',pattern:'projective',correction:'shared_projective',scale:'circle',align:true,common:true,fallback:false})));"
 matched=json.loads(subprocess.run(['node','--input-type=module','-e',code],input=json.dumps(data),text=True,capture_output=True,check=True).stdout)
 fig,axes=plt.subplots(1,2,figsize=(11,5));names=['Central\ncircle','Central\nellipse','Opening\npattern','Head\npattern']
 for ax,key,title,unit in zip(axes,['J3sd','rms'],['J3 interior-angle scatter','J4 position scatter'],['Sample SD (degrees)','RMS distance (bolt diameters)']):
  vals=[m['centerStats']['J4']['rms'] if key=='rms' else m[key] for m in matched['methods']];ax.bar(names,vals,color=['#56616e','#a25380','#16816f','#ad641e']);ax.set(title=title,ylabel=unit,xlabel='Center-estimation method');ax.set_ylim(0,max(vals)*1.22)
  for i,v in enumerate(vals):ax.text(i,v,f'{v:.4f}',ha='center',va='bottom');ax.grid(axis='y',alpha=.15)
 fig.suptitle('Matched J2–J4 comparison: shared projective POR; corrected three-bolt scaling')
 fig.text(.05,.01,'Images: '+', '.join(matched['shared'])+'. Ellipse boundaries; J2 origin / J2–J3 horizontal.\nNo fallback or automatic exclusions. Common coverage; scatter is not accuracy.',fontsize=9)
 fig.tight_layout(rect=[0,.1,1,.94]);save(fig,out,'matched-method-scatter');print(json.dumps(summary,indent=2))


if __name__=='__main__':main()
