"""R5 top-side pad and wiring schedule for isolated two-sided 2.54 mm perfboard."""
from pathlib import Path
import collections,csv,math,json
root=Path(__file__).resolve().parents[1]
pads={}; nets=collections.defaultdict(list)
def add(i,j,ref,pin,net):
    assert 0<=i<=38 and 0<=j<=22 and (i,j) not in pads,(i,j,ref,pin)
    x=1.74+2.54*i;y=2.06+2.54*j
    assert all(math.hypot(x-a,y-b)>=4.1 for a in [4,96] for b in [4,56]),(ref,i,j)
    assert not (65<x<83 and 15<y<45),(i,j,ref,'guide')
    pads[i,j]=(ref,str(pin),net)
    if net!='NC':nets[net].append(f'{ref}.{pin} [{i},{j}]')
pico={1:'TX',2:'RX',3:'0V',4:'DE',8:'0V',9:'PSTEP',10:'PDIR',11:'PEN_N',12:'ESTEP',13:'0V',14:'EDIR',15:'EEN_N',16:'PHALL',17:'EHALL',18:'0V',21:'PRST_N',22:'ERST_N',23:'0V',28:'0V',36:'3V3',38:'0V',39:'VSYS'}
for i in range(20):
    for j,pin in [(9,i+1),(2,40-i)]:add(i+4,j,'Pico',pin,pico.get(pin,'NC'))
for i,n in enumerate(['RX','DE','DE','TX','0V','A','B','3V3']):
    add(25+i if i<4 else 32-i,4 if i<4 else 1,'MAX',i+1,n)
for i,n in enumerate(['NC','12V','0V','5V']):add(i+33,8,'Buck',['SHDN','VIN','GND','VOUT'][i],n)
for a,base in [('P',17),('E',4)]:
    # Rotate Pololu component face clockwise 90 degrees.
    for k,(n,u) in enumerate(zip(['DIR','STEP','SLP','RST','MS3','MS2','MS1','EN'],['GND','VDD','1B','1A','2A','2B','GND2','VMOT'])):
        add(k+base,15,a,n,[a+'DIR',a+'STEP','3V3',a+'RST_N','3V3','3V3','3V3',a+'EN_N'][k])
        add(k+base,20,a,u,['0V','3V3',a+'1B',a+'1A',a+'2A',a+'2B','0V','12V'][k])
    for off,power in [(1,'3V3'),(5,'12V')]:
        add(base+off,22,'C'+a+power,'1',power);add(base+off+2,22,'C'+a+power,'2','0V')
    add(base+10,19,'C'+a+'100','+','12V');add(base+10,20,'C'+a+'100','-','0V')
for i,j,ref,pwr in [(30,1,'CMAX','3V3'),(34,10,'CBuck','12V')]:
    add(i,j,ref,1,pwr);add(i+2,j,ref,2,'0V')
add(36,16,'C47','+','12V');add(36,18,'C47','-','0V')
for i in [0,1]:
    for k,n in enumerate(['EN_N','STEP','DIR','RST_N']):
        a='PE'[i];x=2+i*12+3*k
        add(x,11,'R'+a+n,1,a+n)
        add(x,13,'R'+a+n,2,'0V' if k==3 else '3V3')
for x,ref,n,u in [(4,'RHP','PHALL','3V3'),(10,'RHE','EHALL','3V3'),(16,'RDE1','DE','0V'),(22,'RDE2','DE','0V')]:
    add(x,11,ref,1,n)
    add(x,13,ref,2,u)
for j,n in [(12,'VSYS'),(13,'3V3'),(14,'5V'),(15,'12V')]:
    add(34,j,'RB'+n,1,n);add(38,j,'RB'+n,2,'0V')
add(1,12,'D',1,'5V');add(1,16,'D','K','VSYS')
add(29,0,'RT',1,'A');add(25,0,'RT',2,'B')
for j,n in enumerate(['12V','0V','A','B']):add(38,3+j,'M8',[1,3,4,5][j],n)
for j,a in [(4,'P'),(8,'E')]:
    for k,n in enumerate(['5V','0V',a+'HALL']):add(1,j+k,a+'Hall',k+1,n)
for a,leads in [('P',['red','yellow','grey','blue']),('E',['pin 2','pin 1','pin 3','pin 4'])]:
    # Motor terminations share the corresponding solder tails, no second hole.
    for name,lead in zip(['1B','1A','2A','2B'],leads):nets[a+name].append('motor '+a+' '+lead)
for a in ['P','E']:
    for pin,net in [(1,'5V'),(2,'0V'),(3,a+'HALL')]:nets[net].append(a+' US5881 '+str(pin))
for n,d in [('A','M8 robot 4'),('B','M8 robot 5')]:nets[n].append(d)
assert all(len(v)>=2 for v in nets.values())
with (root/'Pads.csv').open('w',newline='') as f:
    w=csv.writer(f);w.writerow(['Column','Row','Reference','Pin','Net','X from left mm','Y from top mm'])
    for (i,j),(ref,pin,n) in sorted(pads.items(),key=lambda r:r[1][0]):w.writerow([i,j,ref,pin,n,round(1.74+2.54*i,2),round(2.06+2.54*j,2)])
with (root/'Nets.csv').open('w',newline='') as f:
    w=csv.writer(f);w.writerow(['Net','All endpoints. Brackets show column and row'])
    for n,term in sorted(nets.items()):w.writerow([n,' / '.join(term)])
print(len(pads),'assigned pads',len(nets),'net groups')
page="""<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>V6 R5 controller pad map</title>
<style>body{max-width:1340px;margin:2vw auto;padding:0 2vw;color:#103549;background:#f5f7fa;font:15px system-ui}h1{letter-spacing:-1px;margin:5px 0}b{color:#03786d}svg{width:100%;max-height:67vh;display:block;margin:15px 0}select,button{font:inherit;background:white;border:1px solid #659592;border-radius:6px;padding:5px 9px;color:#00373a}text{font-family:monospace;pointer-events:none;text-anchor:middle}section{background:white;border-radius:10px;padding:10px 16px}#detail{font-size:17px;line-height:1.7}circle{cursor:pointer}#info{line-height:1.5;overflow-wrap:anywhere}a{color:#026c62}</style>
<b>V6 R5　 /　 POINT-TO-POINT WIRING　 /　 UNPOWERED REVIEW</b>
<h1>Controller perfboard</h1>
<p>Click a pad or choose a net. The solder view mirrors left to right. Bracketed positions always use the component side. Verify orientation against the marks on each carrier.</p>
<select id="sel" aria-label="Select net"></select>　<label><input id="flip" type="checkbox"> Solder side</label>　<button id="reset">Show all</button>　<a href="Pads.csv">All holes</a>　<a href="Nets.csv">Wires</a>
<svg id="map" viewBox="-1 -1.4 40 24.8"></svg>
<section><b id="detail"></b><div id="info"></div></section>
<p>Grid pitch 2.54 mm. White holes are unused. Orange marks a selected net. Gray shading reserves the guide. Each orange group needs an insulated connection. Matching colors on the all-pads view identify parts only. No copper strips are assumed. The two remote Hall bypass capacitors mount at the sensors.</p>
<script>
const pads=__PADS__,groups=__NETS__,s=document.querySelector('#sel'),label=document.querySelector('#detail'),info=document.querySelector('#info'),board=document.querySelector('#map'),flip=document.querySelector('#flip');
s.add(new Option('All pads',''));for(const k of Object.keys(groups).sort())s.add(new Option(k,k));s.add(new Option('Leave isolated','NC'));
function draw(){
 let html='<rect x="-.68" y="-.8" width="39.36" height="23.6" rx=".45" fill="#c9dfda"/>';
 const x=i=>flip.checked?38-i:i;
 const text=(a,b,c,w=.42,color='#133950')=>'<text x="'+a+'" y="'+b+'" font-size="'+w+'" fill="'+color+'">'+c+'</text>';
 for(let i=0;i<39;i++)html+=text(x(i),-1,i,.38);
 for(let j=0;j<23;j++)html+=text(-.83,j+.12,j,.34);
 html+='<rect x="'+(flip.checked?2.27:25.89)+'" y="8.12" width="9.84" height="5.51" fill="#a3b3b4"/>'+text(x(29),11,'E GUIDE');
 for(let i of [.89,37.11])for(let j of [.76,21.24])html+='<circle cx="'+i+'" cy="'+j+'" r=".84" fill="#aab8bf"/>';
 for(let j=0;j<=22;j++)for(let i=0;i<=38;i++){
   if(Math.min(Math.abs(i-.89),Math.abs(i-37.11))**2+Math.min(Math.abs(j-.76),Math.abs(j-21.24))**2<1.25)continue;
   let p=pads[i+','+j],a=x(i),color='#eff6f6',t='';
   if(p){let [r,pin,n]=p;
    color=s.value?(s.value===n?'#bc4713':'#adc0bd'):r==='Pico'?'#006d67':r==='P'||r==='E'?'#774229':r.startsWith('R')?'#56567c':r.startsWith('C')?'#205485':'#133946';
    t=pin.length<=3?pin:pin.slice(0,3);
   }
   html+='<circle data-key="'+i+','+j+'" cx="'+a+'" cy="'+j+'" r="'+(p?.446:.114)+'" fill="'+color+'"/>';
   if(p)html+=text(a,j+.12,t,t.length>2?.31:.39,'#fff');
 }
 board.innerHTML=html;
 label.textContent=s.value||'Component view · Pico USB on left';
 info.textContent=groups[s.value]?.join('   ·   ')||(s.value==='NC'?'Leave all highlighted pins unconnected.':'Choose a net to see every termination. EN, RST and SLP on the drivers refer to active-low inputs. Read pin numbers in the hole schedule.');
}
board.onclick=e=>{let k=e.target.dataset.key,v=pads[k];if(!v)return;s.value=v[2];draw();label.textContent=v[0]+'  /  pin '+v[1]+'  /  ['+k+']  /  '+v[2]};
s.onchange=draw;flip.onchange=draw;document.querySelector('#reset').onclick=()=>{s.value='';draw()};draw()
</script></html>"""
page=page.replace('p?.446:.114','p ? .446 : .114').replace('t.length>2?.31:.39','t.length>2 ? .31 : .39').replace("s.value||'Component view · Pico USB on left'","s.value||(flip.checked?'Solder side · Pico USB on right':'Component view · Pico USB on left')")
(root/'Pads.html').write_text(page.replace('__PADS__',json.dumps({f'{i},{j}':v for (i,j),v in pads.items()})).replace('__NETS__',json.dumps(nets)))
