"""Run against a directory of reference Cura absolute-E .gcode files named as plates."""
from pathlib import Path
import math,sys,re,json
ROOT=Path(__file__).resolve().parents[1]
def estimate(src):
    start=False;spent=peak=e=elapsed=0;support=False
    for line in src.open():
        if line.startswith(';LAYER:'):
            start=True;layer=int(line.split(':')[-1]);continue
        if not start:continue
        if line.startswith(';TYPE:SUPPORT'):support=True
        if line.startswith(';TIME_ELAPSED:'):elapsed=float(line.split(':')[1]);continue
        if line.startswith('G92 E0'):spent+=e;e=0
        elif line.startswith(('G0 ','G1 ')) and ' E' in line:
            e=float(line.split(' E')[-1].split()[0]);peak=max(peak,spent+e)
    assert elapsed>0 and peak>0
    return dict(layers=layer+1,includes_support=support,minutes=round(elapsed/60,1),
                m=round(peak/1000,2),PLA_g=round(1.24*math.pi*.875**2*peak/1000,1))
if __name__=='__main__':
    row={p.stem:estimate(Path(sys.argv[1])/(p.stem+'.gcode')) for p in sorted((ROOT/'MK3S').glob('*.3mf'))}
    print(row)
    (ROOT/'evidence/slices.json').write_text(json.dumps(row,indent=2)+'\n')
