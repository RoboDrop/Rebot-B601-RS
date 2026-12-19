// ONiLAB on Jubilee, bench geometry study only. No export for manufacture.
// s along tool, z above deck. See README.md for measurements vs assumptions.
// Stroke inputs represent a hypothesis about the donor. No robot connection.
$fn = 64;
p_state = 0; // [0:Released,1:Contact,2:First,3:Second]
e_state = 0; // [0:Released,1:Contact,2:Ejected]
show_motors = true;
show_mounts = true;
show_receiver_space = true;
show_clearance = false;
compare_old_axis = false;

// Measured at the fitted print and at the original buttons respectively.
projection = 22.8;
tube_od = 8.5;
first = 17;
second = 21.5;
eject = 3.5;
// Provisional datums, excluding the original handle.
face = 60.91;
// The receiver thread and the original motor pilots imply different axes.
// Center on the thread estimate pending a measured tube center.
p = compare_old_axis ? [-0.255,20.83] : [0.225,20.60];
b = [0.325,35.5505]; e = [4.325,43.33];
button_s = 103; button_r = 9; button_depth = 8;
p_face = 118; e_face = 162; tilt = 34;
gap = 1; e_park_reach = 32; guard_end = 212;
p_load = [0,0,first,second][p_state];
e_load = [0,0,eject][e_state];
p_run = p_load + (p_state==0 ? 0 : gap);
e_run = e_load + (e_state==0 ? 0 : gap);
p_tip = face + projection + gap - p_run;
e_tip = button_s + gap - e_run;
shaft_start = p_tip+4;
e_end = e_face-e_park_reach-e_run;
pc = "#087d83"; ec = "#be6723"; metal = "#647386"; frame = "#475467";
assert(projection-second >= 1, "Receiver end margin under 1 mm");
assert(norm(b-p)-button_r-4.5 >= 1, "Insufficient button clearance");
assert(p_face-14.2-(face+projection+gap+16) >= 1, "P nose interference");
assert(guard_end-(face+projection+gap+4+120.2) >= 1,"Guard too short");
assert(e_face-e_park_reach-eject-gap > 124, "E guide runs off stem");
assert(e_park_reach-30.5 >= 1 && e_park_reach+gap+eject <= 43-1, "E end reserve");
assert(e[1]-5.75-p[1]-14.9 >= 1, "Guide and P flange");
assert(e_face-4.5-(p_face+31.1+6.6) >= 1,"E bracket and P hub");
echo("Assumed remaining projection", projection-p_load, "Screw rear nominal",shaft_start+120);
module bar(a,h,y,w,z,d) { translate([a,y,z]) cube([h-a,w,d]); }
module rod(a,h,r,c) { translate([a,c[0],c[1]]) rotate([0,90,0]) cylinder(h=h-a,r=r); }
module at_axis(c,t=0) { translate([0,c[0],c[1]]) rotate([t,0,0]) children(); }
module flange(s,c,t,pitch,r,outer,hole,thickness) {
    at_axis(c,t) difference() {
        hull() {
            for (i=[-1,1]) rod(s,s+thickness,r,[i*pitch/2,0]);
            rod(s,s+thickness,outer,[0,0]);
        }
        for (i=[-1,1]) rod(s-1,s+thickness+1,hole,[i*pitch/2,0]);
        rod(s-1,s+thickness+1,2.1,[0,0]);
    }
}
module donor() {
    if(show_receiver_space) color([.62,.67,.70,.24]) {
        bar(40,face,-17,34,0,40);
    }
    color("#c2cbd6") rod(face,face+projection-p_load,tube_od/2,p);
    color("#b6a78e") {
        rod(button_s-button_depth-e_load,button_s-e_load,button_r,b);
        // Straight aft portion only. The spring, hook and seat remain open.
        bar(face,button_s-button_depth-e_load,b[0]-3.6,7.2,b[1]-1.5,3);
    }
}
module plunger() {
    color(metal) rod(shaft_start,shaft_start+120,1.75,p);
    color(pc) difference() {
        union() {
            rod(p_tip,p_tip+16,4.5,p);
            bar(p_tip+4,p_tip+16,p[0]-3,6,7.5,p[1]-7.5);
        }
        // Blind thrust seat. Split clamp and fasteners require retention tests.
        rod(shaft_start,shaft_start+13,1.8,p);
    }
    if(show_motors) color(pc) {
        flange(p_face,p,tilt,46,5.6,14.9,2.2,4);
        difference() {
            union() {
                rod(p_face,p_face+10,14.9,p);
                rod(p_face+10,p_face+31.1,14.1,p);
                rod(p_face-14.2,p_face,7.2,p);
                rod(p_face+31.1,p_face+37.7,6.8,p);
            }
            rod(p_face-15,p_face+39,1.9,p);
        }
        at_axis(p,tilt) bar(p_face+16.6,p_face+23.2,-7,14,12,9.4);
    }
    if(show_clearance) color([.85,.55,.1,.38])
        at_axis(p,tilt) bar(p_face+14,p_face+26,-7,14,21.4,12.6);
}
module ejector() {
    color(ec) difference() {
        union() {
            // A centered foot steps up to a straight rectangular slider.
            rod(e_tip,e_tip+6,3.5,b);
            bar(e_tip+2,e_tip+6,b[0]-3.5,e[0]-b[0]+7,b[1]-3.5,e[1]-b[1]+7);
            bar(e_tip+2,e_end+5,e[0]-3.5,7,e[1]-3.5,7);
        }
        rod(e_end-0.2,e_end+5.1,1.3,e);
    }
    color(metal) {
        rod(e_end,e_end+5,1.25,e);
        rod(e_end+5,e_face-10,1.75,e);
    }
    if(show_motors) color(ec) {
        flange(e_face,e,0,34.9,3.98,12.65,1.65,.8);
        rod(e_face-11,e_face,7,e);
        rod(e_face,e_face+14.3,12.65,e);
        rod(e_face+14.3,e_face+25.1,6.1,e);
    }
}
module supports() {
    color(frame) {
        // Approximate support volumes only, without threads, braces or tooling access.
        difference() {
            union() {
                bar(p_face-4.5,p_face,-27,54,0,36.7);
                at_axis(p,tilt) for (i=[-1,1])
                    rod(p_face-4.5,p_face,5.6,[i*23,0]);
            }
            rod(p_face-5,p_face+1,8,p);
            at_axis(p,tilt) for (i=[-1,1])
                rod(p_face-5,p_face+1,2.2,[i*23,0]);
        }
        difference() {
            bar(e_face-4.5,e_face,-24,52,0,51);
            rod(e_face-5,e_face+1,7.6,e);
            rod(e_face-5,e_face+1,5.5,p);
            for (i=[-1,1]) rod(e_face-5,e_face+1,1.65,[e[0]+i*17.45,e[1]]);
        }
        for (i=[-1,1]) bar(63,102,p[0]+i*4.25-1,2,0,10);
        difference() {
            bar(112,123,e[0]-5.75,11.5,e[1]-5.75,11.5);
            bar(111,124,e[0]-3.75,7.5,e[1]-3.75,7.5);
        }
        // Guide bridge lands on the front plate only.
        bar(p_face-4.5,p_face,e[0]-5.75,11.5,36.7,e[1]-5.75-36.7);
        difference() {
            rod(193,guard_end+2,6,p);
            rod(192,guard_end,4,p);
        }
    }
}
donor(); plunger(); ejector();
if(show_mounts) supports();
if(show_clearance) {
    color([.8,.2,.1,.24]) bar(195,197,-37,74,0,69); // old wall
    color([.3,.45,.65,.22]) bar(49,149,-30,60,64,1.6);
    color([.35,.4,.45,.22]) bar(40,197,-39,78,-8,8);
}
