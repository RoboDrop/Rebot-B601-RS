"""Board keep-outs in the component-face view. Coordinates match build.py."""
from pathlib import Path
svg=['''<svg xmlns="http://www.w3.org/2000/svg" width="1180" height="870">
<style>text{font:18px Helvetica,Arial;fill:#163447} .white{fill:white;font-weight:600}.h{font-size:29px;font-weight:bold}</style>
<rect width="1180" height="870" fill="white"/>
<text x="88" y="54" class="h">V6   /   Component side, looking into the open cover</text>
<text x="88" y="88">100 × 60 mm   ·   Local origin at top left   ·   Station increases right   ·   +Y toward top</text>
<rect x="90" y="125" width="1000" height="600" rx="6" fill="#e6efec" stroke="#326b67" stroke-width="2"/>''']
for i in range(-19,20):
    for j in range(-11,12):
        svg.append(f'<circle cx="{590+i*25.4}" cy="{425+j*25.4}" r="4.5" fill="#aacabf"/>')
for x in [130,1050]:
    for y in [165,685]:
        svg.append(f'<circle cx="{x}" cy="{y}" r="26" fill="#c4d2de"/><circle cx="{x}" cy="{y}" r="15" fill="white" stroke="#49617b"/>')
for name,x,y,w,h,color in [
 ('Pico 2    ·    USB left',85.03,13.97,51,21,'#166e63'),('MAX',116.88,20.5,10.36,10,'#253e55'),
 ('E guide',129,.325,25,14,'#786d61'),('5 V',138,13,14,14,'#008581'),('E   /   1182',69.79,-16.51,21,16,'#aa4b24'),
 ('P   /   1182',102.81,-16.51,21,16,'#aa4b24')]:
    X=590+(x-99)*10;Y=425-y*10
    svg.append(f'<rect x="{X-w*5}" y="{Y-h*5}" width="{w*10}" height="{h*10}" rx="7" fill="{color}"/><text class="white" text-anchor="middle" x="{X}" y="{Y+6}">{name}</text>')
for x,y,r,t in [(86.3,-20.32,4.1,'100'),(119.32,-20.32,4.1,'100'),(142.18,-15.24,3.5,'47')]:
    X=590+(x-99)*10;Y=425-y*10
    svg.append(f'<circle cx="{X}" cy="{Y}" r="{r*10}" fill="#3d546b"/><text class="white" text-anchor="middle" x="{X}" y="{Y+6}">{t}</text>')
svg.append('''<text x="90" y="770">Capacitance in µF. Gray shows the guide below the board. Leave 2.3 mm below the regulator.</text>
<text x="90" y="804">Centers shown on a proposed 2.54 mm grid. Check edge offsets on the actual board before drilling.</text>
<text x="90" y="838">See Pads.html for the solder lands. Confirm wire routing, service slack and mounted heights.</text></svg>''')
(Path(__file__).resolve().parents[1]/'Board.svg').write_text('\n'.join(svg))
