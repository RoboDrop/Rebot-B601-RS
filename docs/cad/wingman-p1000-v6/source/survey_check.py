"""Conservative filled paddle sensitivity, including the volume between the blue ribs."""
from validate import *
design()
paddle=B(A+U['rib_start']-U['e_travel'],A+(b-gap),ey-9,ey+9,L+28,L+48)
ob=solid(paddle,'filled')
report={}
for n,sh in {**parts,**{k:o for k,(o,col) in refs.items()}}.items():
    if n in ('SPACE_button','07_E_slider'):continue
    s=solid(sh,n)
    # Relative E motion against the button ends after the 1 mm approach.
    # The prism already includes 3.5 mm of button motion towards the receiver.
    travel={'P':pmax,'tube':pmax-pgap,'E':gap,'button':0,'':0}[motion[n]]
    if travel and s.bounding_box()[0]-travel<=ob.bounding_box()[3]+6:
        s=s.minkowski_sum(mf.Manifold.cube((travel,.002,.002)).translate((-travel,-.001,-.001)))
    g=ob.min_gap(s,6.)
    if g<6: report[n]=round(g,4)
    assert common(s,ob)<.001,n
data=dict(station_range=[U['rib_start']-U['e_travel'],(b-gap)],width=18,depth=[28,48],
    exclusions='actual tab and intended E pusher contact',gap_under_6mm=report,
    assumed_face_s_to_park_clearance={j:round(b-j,3) for j in [103,104,105,106,106.209,107,108,109]})
print(data)
(ROOT/'evidence/rib_check.json').write_text(json.dumps(data,indent=2)+'\n')
