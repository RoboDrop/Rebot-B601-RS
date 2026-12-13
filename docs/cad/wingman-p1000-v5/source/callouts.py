"""Add drawing callouts to the 1520 x 899 Explorer export using SVG in a browser.
Regenerate leaders if camera or model is changed."""
from pathlib import Path
from base64 import b64encode
root=Path(__file__).resolve().parents[1]
for image,items in [
 ('explode',[(515,80,'01   Wingman mount',1,77),(512,181,'02   Spine',0,140),(380,255,'03   Receiver',0,230),(578,239,'04   Motor bridge',1,241),(531,295,'05   Piston ram',1,307),(472,250,'06   Eject finger',0,367),(630,205,'Two drives',1,171),(235,305,'Donor envelope',0,300),(459,327,'Perfboard',0,418),(580,376,'07   Cover',1,402)]),
 ('drive',[(330,211,'03   Threaded receiver',0,118),(473,185,'05   Piston ram',0,46),(470,254,'06   Eject finger',0,372),(263,228,'Sleeve latch',0,330),(592,180,'P   Metering drive',1,93),(585,262,'E   Ejector drive',1,385),(538,197,'04   Motor bridge',1,48),(416,168,'Guide rail',0,81)])]:
    k=850/760 if image=='drive' else 1
    label='Exploded assembly' if image=='explode' else 'Drive layout   /   cover and electronics removed'
    svg=['<svg xmlns="http://www.w3.org/2000/svg" width="1700" height="1100" viewBox="0 0 850 550">',
         '<rect width="850" height="550" fill="#163444"/>',
         '<text x="23" y="30" fill="white" font-family="Helvetica" font-size="16" font-weight="bold">V5.2    /    '+label+'</text>',
         '<image x="0" y="47" width="850" height="503" href="data:image/png;base64,'+b64encode((root/(image+'.png')).read_bytes()).decode()+'"/>']
    for x,y,t,right,yy in items:
        x*=k;y*=k
        xx=673 if right else 186; elbow=xx-26 if right else xx+26
        svg+=['<g transform="translate(0 47)">',f'<path d="M{x} {y} L{elbow} {yy} H{xx}" stroke="#296477" stroke-width="1.1" fill="none"/>',
              f'<circle cx="{x}" cy="{y}" r="3.3" fill="#007e78" stroke="white"/>',
              f'<text x="{xx+7 if right else 19}" y="{yy+4}" font-family="Helvetica" font-weight="bold" font-size="12" fill="#14394a">{t}</text></g>']
    svg+=['</svg>']
    (root/(image+'-key.svg')).write_text(''.join(svg))
