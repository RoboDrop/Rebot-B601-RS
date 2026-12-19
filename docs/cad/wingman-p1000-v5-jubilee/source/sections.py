"""Draw actual longitudinal STL sections. Requires the archived V5.2 mesh beside this directory."""
from plates import ROOT,raw,tm
from shapely.geometry import Polygon,box
out=['''<svg xmlns="http://www.w3.org/2000/svg" width="1160" height="548" viewBox="0 0 1160 548">
<rect width="1160" height="548" fill="#f2f6f6"/>
<style>text{font-family:Helvetica,Arial,sans-serif;fill:#1a3445;font-size:19px}.t{font-weight:bold;font-size:30px}.tag{font-weight:bold;font-size:20px}.sub{font-size:17px;fill:#486172}.n{font-weight:bold;font-size:23px}</style>
<text x="36" y="47" class="t">Where the barrel starts</text>
<text x="36" y="79" class="sub">Sections through the two STL files at the same scale. The white area is the opening. Each view shows one side of the bore.</text>''']
for i,(m,x,y,name,tag,fc,inner,outer) in enumerate([
    (raw('body'),3.7,-3.6,'Jubilee  /  body.stl','USE','#007e79',14.90,17.50),
    (tm.load_mesh(ROOT.parent/'wingman-p1000-v5/parts/03_receiver.stl'),22,27,'V5.2  /  03_receiver.stl','RETIRED','#a54d34',14.10,15.40)]):
    a=35+554*i
    out.append(f'''<g transform="translate({a},106)">
    <rect width="535" height="392" rx="14" fill="white"/>
    <text x="22" y="42" class="n">{name}</text>
    <text class="tag" x="510" text-anchor="end" y="41" style="fill:{fc}">{tag}</text>
    <text x="28" y="94" class="sub">Entry</text><path stroke="#94a6ab" stroke-dasharray="5 5" d="M59 102V287"/>
    <text x="498" y="94" class="sub" text-anchor="end">Deeper into body →</text>''')
    for l in m.section((0,1,0),(0,y,0)).discrete:
        poly=Polygon([(48-z if i else z,u-x) for u,v,z in l])
        cut=poly.intersection(box(-.02,5.6,13.2,10.5))
        if cut.is_empty:continue
        pts=' '.join(f'{59+33*d:.3f},{119+33*(10.5-r):.3f}' for d,r in cut.exterior.coords)
        out.append(f'<polygon points="{pts}" fill="{fc}"/>')
    out.append(f'''<path d="M23 296H512" stroke="#e1e8e9"/>
    <text class="sub" x="24" y="326">Across inner thread crests</text><text class="sub" x="293" y="326">Across thread grooves</text>
    <text class="n" x="24" y="363">Ø {inner:.2f} mm</text><text class="n" x="293" y="363">Ø {outer:.2f} mm</text></g>''')
out.append('<text x="36" y="530" class="sub">Nominal diameters from CAD. This comparison does not establish the fit of a printed thread on your barrel.</text></svg>')
(ROOT/'thread-section.svg').write_text('\n'.join(out))
