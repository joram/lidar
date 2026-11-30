// Printable drag chain. Link frame: x = u along the chain, y = v (the chain
// bends toward -v), z = w across the width. Rear pivot (holes, outer walls) at
// u = 0, front pivot (pins, inner walls) at u = CH_P.
//
// Straight stop, in the outer-wall layer: the next link's square top-rear
// corner hits this link's front edge, so the chain can't bend toward +v and
// the runs stay straight. Toward -v it bends freely. The loop size is set by
// the spacing of the two chain ends.

include <params.scad>

_h  = CH_H / 2;
_wo = CH_W / 2;                    // outer wall outer face
_wi = _wo - CH_T - CH_C;           // inner wall outer face
_wc = _wi - CH_T;                  // cable space half width
_cu = CH_P - _h - CH_G;            // front edge of the outer walls
_body0 = _h + CH_C;                // where the solid body starts (clear of previous link)

module ch_outer2d() difference() {
    union() {
        // top half: square rear corner (straight stop) to the front edge
        translate([-_h, 0]) square([CH_P - CH_G, _h]);
        // bottom half: rounded rear so the chain bends freely toward -v
        translate([0, -_h]) square([CH_P - _h - CH_G, _h]);
        intersection() { circle(r = _h); translate([-_h, -_h]) square(_h); }
    }
    circle(d = CH_PIN_D + 0.4);
}

module ch_inner2d() hull() {
    translate([_body0, -_h]) square([CH_P - _body0, CH_H]);
    translate([CH_P, 0]) circle(r = _h);
}

module ch_link() {
    for (m = [0, 1]) mirror([0, 0, m]) {
        translate([0, 0, _wo - CH_T]) linear_extrude(CH_T) ch_outer2d();
        translate([0, 0, _wi - CH_T]) linear_extrude(CH_T) ch_inner2d();
        translate([_body0, -_h, _wi - CH_T]) cube([_cu - _body0, CH_H, _wo - _wi + CH_T]);
        translate([CH_P, 0, _wi - 0.01]) cylinder(d1 = CH_PIN_D, d2 = CH_PIN_D - 1, h = CH_PIN_L);
    }
    for (v = [_h - CH_BAR, -_h]) translate([_body0, v, -_wc - 0.01]) cube([_cu - _body0, CH_BAR, 2 * _wc + 0.02]);
}

module _ch_block(u0) difference() {
    translate([u0, -_h, -_wo]) cube([CH_BLOCK, CH_H, CH_W]);
    translate([u0 - 1, -_h + CH_BAR, -_wc]) cube([CH_BLOCK + 2, CH_H - 2 * CH_BAR, 2 * _wc]);  // cable way
}

// Fixed end: pins at u = 0, block behind it with two M3 pilot holes in its end face.
module ch_end_male() {
    u0 = _body0 - CH_P - CH_BLOCK;
    translate([-CH_P, 0, 0]) intersection() {
        ch_link();
        translate([_body0, -50, -50]) cube(100);
    }
    difference() {
        _ch_block(u0);
        for (s = [-1, 1]) translate([u0 - 1, 0, s * (_wc + _wo) / 2]) rotate([0, 90, 0]) cylinder(d = 2.6, h = CH_BLOCK - 1);
    }
}

// Moving end: pivot holes at u = 0, block in front.
module ch_end_female() {
    u0 = _body0 + 2;
    intersection() {
        ch_link();
        translate([-50, -50, -50]) cube([50 + u0, 100, 100]);
    }
    _ch_block(u0);
}
