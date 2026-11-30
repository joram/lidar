// Orbiting lidar gantry. See params.scad for the coordinate frames.
//
//   openscad gantry.scad                                   -> assembly preview
//   openscad -D 'part="rail_seg"' -o x.stl gantry.scad     -> one part, print pose

include <params.scad>
use <lib/gears.scad>
use <chain.scad>

part = "assembly";

// =========================================================================
// helpers

module hex_pocket(af, h) cylinder(d = af / cos(30) + 0.3, h = h, $fn = 6);
module cyl_y(d, h, center = false) rotate([-90, 0, 0]) cylinder(d = d, h = h, center = center);
module cyl_x(d, h, center = false) rotate([0, 90, 0]) cylinder(d = d, h = h, center = center);

// Arc-plane frame at angle a on radius r: the bend is built flat in XY with
// its centre at the origin. x_l radial, y_l = -z, z_l tangent toward +angle.
// This is the rail-local frame carried round the bend.
module arc_frame(a, r = R_BEND) {
    c = cos(a); s = sin(a);
    multmatrix([[c, 0, -s, r * c],
                [s, 0,  c, r * s],
                [0, -1, 0, 0],
                [0, 0, 0, 1]]) children();
}

// arc plane -> world (bend centre on the axis at z = ZC, arm along +x)
module arc_to_world() translate([0, 0, ZC]) rotate([90, 0, 0]) children();
module rail_to_world(z = 0) translate([R_BEND, 0, z]) children();

// rail-local frame at path coordinate s
module at_path(s) {
    if (s <= RAIL_LEN) rail_to_world(s) children();
    else arc_to_world() arc_frame((s - RAIL_LEN) / R_BEND * 180 / PI) children();
}

// =========================================================================
// joints: local frame whose +z points from the lower piece into the upper

module tenon_g(t) translate([-t[0]/2, -t[1]/2, -0.01]) cube([t[0], t[1], t[2]]);
module mortise_g(t) translate([-t[0]/2 - CL, -t[1]/2 - CL, -0.01])
    cube([t[0] + 2*CL, t[1] + 2*CL, t[2] + 0.6]);
module bolts_g(xs, zl, sec_y, d, head_d, head_h, nut_af, nut_h)
    for (x = xs) translate([x, 0, zl]) {
        cyl_y(d, sec_y + 2, center = true);
        translate([0, sec_y/2 - head_h, 0]) cyl_y(head_d, 10);
        translate([0, -sec_y/2 + nut_h, 0]) rotate([90, 0, 0]) hex_pocket(nut_af, 10);
    }

TEN = [TEN_X, TEN_Y, TEN_L];
module tenon()   tenon_g(TEN);
module mortise() mortise_g(TEN);
module joint_bolts() bolts_g([-JOINT_BOLT_X, JOINT_BOLT_X], TEN_L/2, SEC_Y, M4_CL, M4_HEAD_D, 4.2, M4_NUT_AF, 3.4);
module jbolts() bolts_g([0], J_TEN[2]/2, J_SY, M3_CL, M3_HEAD_D, 3.2, M3_NUT_AF, 2.6);

// =========================================================================
// arm: bend segments (arc plane), rack teeth continue round the outer face

module arc_body(a1, a2, r = R_BEND, sx = SEC_X, sy = SEC_Y) rotate([0, 0, a1])
    rotate_extrude(angle = a2 - a1, $fn = 720)
        translate([r - sx/2, -sy/2]) square([sx, sy]);

module arc_rack(a1, a2) {
    n = round((a2 - a1) / ARC_TOOTH);
    for (i = [0:n - 1]) rotate(a1 + (i + 0.5) * ARC_TOOTH)
        translate([R_BEND + SEC_X/2, 0, -(RACK_Y0 + RACK_W)])
            linear_extrude(RACK_W) rotate(-90) rack_tooth2d(MOD, PA, BACKLASH);
}

module bend_seg(a1, a2) difference() {
    union() {
        arc_body(a1, a2);
        arc_rack(a1, a2);
        arc_frame(a2) tenon();
    }
    arc_frame(a1) { mortise(); joint_bolts(); }
    arc_frame(a2) joint_bolts();
}

// =========================================================================
// arm: straight rail segment (rail-local frame, z 0..SEG_LEN)

module rack_teeth(n) multmatrix([[0, 1, 0, SEC_X/2],
                                  [0, 0, 1, RACK_Y0],
                                  [1, 0, 0, 0],
                                  [0, 0, 0, 1]])
    linear_extrude(RACK_W) rack2d(n, MOD, PA, BACKLASH);

module rail_seg() difference() {
    union() {
        translate([-SEC_X/2, -SEC_Y/2, 0]) cube([SEC_X, SEC_Y, SEG_LEN]);
        rack_teeth(SEG_TEETH);
        translate([0, 0, SEG_LEN]) tenon();
    }
    mortise();
    joint_bolts();
    translate([0, 0, SEG_LEN]) joint_bolts();
}

// =========================================================================
// base frame (rail-local): bottom stop for the carriage, plugs into the
// lowest rail segment, and carries the J-rail foot below the chain loop.

module base_frame() difference() {
    union() {
        translate([-SEC_X/2 - 6, -SEC_Y/2 - 6, BASE_Z0]) cube([SEC_X + 12, SEC_Y + 12, -BASE_Z0]);
        tenon();
        hull() {
            translate([-SEC_X/2 - 6, -SEC_Y/2 - 6, BASE_Z0]) cube([SEC_X + 12, SEC_Y + 12, 12]);
            translate([J_X - J_SX/2 - 4, J_Y - J_SY/2 - 4, BASE_Z0]) cube([J_SX + 8, J_SY + 8, 12]);
        }
        translate([J_X - J_SX/2 - 4, J_Y - J_SY/2 - 4, BASE_Z0]) cube([J_SX + 8, J_SY + 8, J_BOT - BASE_Z0]);
        translate([J_X, J_Y, J_BOT]) tenon_g(J_TEN);
    }
    joint_bolts();
    translate([J_X, J_Y, J_BOT]) jbolts();
    // microswitch (9.5 mm hole spacing) on the top face beside the rail
    for (x = [-4.75, 4.75]) translate([x, SEC_Y/2 + 3, -9]) cylinder(d = 2, h = 10);
    // lighten the pillar
    translate([-SEC_X/2 + 2, -SEC_Y/2 + 2, BASE_Z0 + 12]) cube([SEC_X - 4, SEC_Y - 4, -BASE_Z0 - 12 - 15 - 6]);
}

// =========================================================================
// J-rail: light second arm in the plane y = J_Y, J-local frame like the rail

module jrail_seg() difference() {
    union() {
        translate([-J_SX/2, -J_SY/2, 0]) cube([J_SX, J_SY, J_SEG_LEN]);
        translate([0, 0, J_SEG_LEN]) tenon_g(J_TEN);
    }
    mortise_g(J_TEN);
    jbolts();
    translate([0, 0, J_SEG_LEN]) jbolts();
}

module jarc_body(a1, a2) arc_body(a1, a2, J_R, J_SX, J_SY);
// J-local arc plane: x = world x, y = world z - ZC, z = J_Y - world y
function jz(y_world) = J_Y - y_world;
module jarc_seg(a1, a2) difference() {
    fx = R_BEND + CH_FIX_X;
    sh = CH_SHELF_TOP - ZC;
    shelf = CH_FIX_A > a1 && CH_FIX_A < a2;
    union() {
        jarc_body(a1, a2);
        arc_frame(a2, J_R) tenon_g(J_TEN);
        // horizontal shelf the chain's fixed end hangs from
        if (shelf) translate([fx - 12, sh - 8, jz(CH_Y + CH_W/2)]) cube([24, 8, J_SY/2 - jz(CH_Y + CH_W/2)]);
    }
    arc_frame(a1, J_R) { mortise_g(J_TEN); jbolts(); }
    arc_frame(a2, J_R) jbolts();
    if (shelf) {
        // cable way, and two M3 screws down into the chain end block
        wc = CH_W/2 - 2*CH_T - CH_C;
        translate([fx - 6, sh - 20, jz(CH_Y + wc)]) cube([12, 30, 2 * wc]);
        for (s = [-1, 1]) translate([fx, sh - 20, jz(CH_Y + s * 9.85)]) rotate([-90, 0, 0]) {
            cylinder(d = M3_CL, h = 30);
            translate([0, 0, 17]) cylinder(d = M3_HEAD_D, h = 10);  // head recess, top 3 mm
        }
    }
}

// J-rail top bracket (arc plane): socket for the J-rail end plus a plate
// bolted to the -y face of the hub stub.
module jrail_top_bracket() {
    ja = J_ARC_SPLITS[len(J_ARC_SPLITS) - 1];
    jz = -J_Y;                                       // J-rail centre in arc-plane z
    difference() {
        hull() {
            intersection() {
                rotate(82) rotate_extrude(angle = 5, $fn = 720)
                    translate([R_BEND - SEC_X/2, SEC_Y/2]) square([SEC_X, 6]);
            }
            rotate(ja) rotate_extrude(angle = 3.5, $fn = 720)
                translate([J_R - J_SX/2 - 4, jz - J_SY/2 - 4]) square([J_SX + 8, J_SY + 8]);
        }
        translate([0, 0, jz]) arc_frame(ja, J_R) { mortise_g(J_TEN); jbolts(); }
        // the hull reaches back over the J-rail before its end: cut it clear
        translate([0, 0, jz]) rotate(ja - 15) rotate_extrude(angle = 15, $fn = 720)
            translate([J_R - J_SX/2 - CL, -J_SY/2 - CL]) square([J_SX + 2*CL, J_SY + 2*CL]);
        for (a = J_TOP_BOLTS) rotate(a) translate([R_BEND, 0, 0]) {
            cylinder(d = M4_CL, h = 40, center = true);
            translate([0, 0, SEC_Y/2 + 6 - 3.4]) hex_pocket(M4_NUT_AF, 10);
        }
    }
}

// =========================================================================
// hub: rides the fixed axle, carries the arm, orbit motor and Pi tray

module hub() difference() {
    union() {
        translate([0, 0, HUB_BOT]) cylinder(r = HUB_R, h = HUB_TOP - HUB_BOT);
        arc_to_world() arc_body(HUB_JOINT, 90);
        // outrigger tube socket, opposite the arm, under the orbit motor
        translate([SOCK_X1, -SOCK_W/2, TUBE_Z - SOCK_W/2]) cube([-SOCK_X1, SOCK_W, SOCK_W]);
    }
    translate([0, 0, HUB_BOT - 1]) cylinder(d = 18.6, h = HUB_TOP - HUB_BOT + 2);
    translate([0, 0, HUB_BOT - 1]) cylinder(d = B_SEAT, h = B_W + 1);
    translate([0, 0, UB_TOP - B_W]) cylinder(d = B_SEAT, h = B_W + 0.01);
    translate([0, 0, UB_TOP]) cylinder(d = 26, h = 20);
    // outrigger tube: cavity and two M5 cross bolts
    translate([SOCK_X1 - 1, -TUBE/2 - CL, TUBE_Z - TUBE/2 - CL]) cube([SOCK_X0 - SOCK_X1 + 1, TUBE + 2*CL, TUBE + 2*CL]);
    for (x = TUBE_BOLTS_X) translate([x, 0, TUBE_Z]) cyl_y(M5_CL, SOCK_W + 2, center = true);
    // joint to the last bend segment
    arc_to_world() arc_frame(HUB_JOINT) { mortise(); joint_bolts(); }
    // J-rail top bracket bolts, heads recessed in the +y face
    arc_to_world() for (a = J_TOP_BOLTS) rotate(a) translate([R_BEND, 0, 0]) {
        cylinder(d = M4_CL, h = 40, center = true);
        translate([0, 0, -SEC_Y/2 - 1]) cylinder(d = M4_HEAD_D, h = 5.2);
    }
}

module axle_spacer() difference() {
    cylinder(d = 12, h = (UB_TOP - B_W) - (HUB_BOT + B_W));
    translate([0, 0, -1]) cylinder(d = SHAFT_D + 0.3, h = 200);
}

// =========================================================================
// outrigger parts (world frame, ride the 20x20 tube along -x)

TUBE_CL = TUBE + 2*CL + 0.2;
module tube_collar(x0, len, wall = 4) difference() {
    translate([x0, -TUBE_CL/2 - wall, TUBE_Z - TUBE_CL/2 - wall]) cube([len, TUBE_CL + 2*wall, TUBE_CL + 2*wall]);
    translate([x0 - 1, -TUBE_CL/2, TUBE_Z - TUBE_CL/2]) cube([len + 2, TUBE_CL, TUBE_CL]);
}
// M4 lock screw from -y into the tube, nut slotted in from below
module collar_lock(x, wall = 4) translate([x, 0, TUBE_Z]) {
    translate([0, -TUBE_CL/2 - wall - 1, 0]) cyl_y(M4_CL, wall + 2);
    hull() for (z = [0, -20]) translate([0, -TUBE_CL/2 - wall/2 - 1.7, z]) rotate([-90, 0, 0]) rotate(30) hex_pocket(M4_NUT_AF, 3.4);
}

// Pi 4 (+y face) and driver board (-y face) on a plate hanging under the tube
TRAY_TOP = TUBE_Z - TUBE_CL/2 - 4;          // underside of the collars
TRAY_CX = (TRAY_X0 + TRAY_X1) / 2;
module pi_tray() {
    bot = TRAY_TOP - TRAY_H;
    pi_x0 = TRAY_CX - PI_BOARD[0] / 2;
    pi_top = TRAY_TOP - 3;
    drv_cz = TRAY_TOP - 3 - DRV_BOARD[1] / 2;
    difference() {
        union() {
            for (x0 = [TRAY_X0, TRAY_X1 - 15]) tube_collar(x0, 15);
            translate([TRAY_X0, -TRAY_T/2, bot]) cube([TRAY_X1 - TRAY_X0, TRAY_T, TRAY_H + 0.01]);
            for (h = PI_HOLES) translate([pi_x0 + h[0], TRAY_T/2 - 0.01, pi_top - h[1]]) cyl_y(6, PI_STANDOFF);
            for (sx = [-1, 1], sz = [-1, 1]) translate([TRAY_CX + sx * DRV_HOLES[0]/2, -TRAY_T/2 + 0.01, drv_cz + sz * DRV_HOLES[1]/2])
                rotate([90, 0, 0]) cylinder(d = 6, h = PI_STANDOFF);
        }
        for (h = PI_HOLES) translate([pi_x0 + h[0], -1, pi_top - h[1]]) cyl_y(PI_HOLE_D, 20);
        for (sx = [-1, 1], sz = [-1, 1]) translate([TRAY_CX + sx * DRV_HOLES[0]/2, -20, drv_cz + sz * DRV_HOLES[1]/2]) cyl_y(PI_HOLE_D, 19);
        for (x = [TRAY_X0 + 7.5, TRAY_X1 - 7.5]) collar_lock(x);
        // zip-tie / vent slots between the boards' standoffs
        for (x = [-40, -25, -10, 10, 25, 40]) translate([TRAY_CX + x - 2, -5, bot + 14]) cube([4, 10, 20]);
    }
}

// orbit motor stands on the tube, face up, pulley at belt height. Slide it
// along the tube to tension the belt, then lock.
MM_FACE = GEAR_Z0 - 12;                     // motor face height (pulley teeth line up with the fixed pulley)
module orbit_motor_mount() {
    x = ORBIT_MOTOR_X;
    collar_top = TUBE_Z + TUBE_CL/2 + 4;
    difference() {
        union() {
            tube_collar(x - 15, 30);
            // top plate the motor hangs from
            translate([x - N17_W/2 - 3, -N17_W/2 - 5, MM_FACE]) cube([N17_W + 6, N17_W + 10, 5]);
            // side walls from the collar up to the plate, outside the motor body
            for (sy = [-1, 1]) hull() {
                translate([x - 15, sy > 0 ? TUBE_CL/2 : -TUBE_CL/2 - 4, collar_top - 6]) cube([30, 4, 6]);
                translate([x - 15, sy > 0 ? N17_W/2 + 1 : -N17_W/2 - 5, MM_FACE]) cube([30, 4, 5]);
            }
        }
        translate([x, 0, MM_FACE - 1]) cylinder(d = N17_BOSS + 0.6, h = 10);
        for (sx = [-1, 1], sy = [-1, 1]) translate([x + sx * N17_HOLE/2, sy * N17_HOLE/2, MM_FACE - 1]) cylinder(d = M3_CL, h = 10);
        collar_lock(x);
        // keep the motor body clear
        translate([x - N17_W/2 - 0.5, -N17_W/2 - 0.5, MM_FACE - N17_LEN - 1]) cube([N17_W + 1, N17_W + 1, N17_LEN + 1]);
    }
}

// sliding weight: a collar with a bolting plate underneath ...
module cw_sleeve() {
    x0 = CW_X - CW_LEN/2;
    plate_z = TUBE_Z - TUBE_CL/2 - 4;
    difference() {
        union() {
            tube_collar(x0, CW_LEN);
            translate([x0, -CW_BOX[1]/2, plate_z - 5]) cube([CW_LEN, CW_BOX[1], 5.01]);
        }
        for (x = [CW_X - 25, CW_X + 25]) collar_lock(x);
        for (sx = [-1, 1], sy = [-1, 1]) translate([CW_X + sx * (CW_BOX[0]/2 - CW_WALL - 5), sy * (CW_BOX[1]/2 - CW_WALL - 5), plate_z - 6])
            cylinder(d = M4_CL, h = 10);
    }
}
// ... and an open-top box for steel shot that bolts up under it
module cw_box() {
    z1 = TUBE_Z - TUBE_CL/2 - 4 - 5;
    z0 = z1 - CW_BOX[2];
    difference() {
        union() {
            difference() {
                translate([CW_X - CW_BOX[0]/2, -CW_BOX[1]/2, z0]) cube(CW_BOX);
                translate([CW_X - CW_BOX[0]/2 + CW_WALL, -CW_BOX[1]/2 + CW_WALL, z0 + CW_WALL]) cube(CW_BOX - [2*CW_WALL, 2*CW_WALL, 0]);
            }
            for (sx = [-1, 1], sy = [-1, 1]) translate([CW_X + sx * (CW_BOX[0]/2 - CW_WALL - 5), sy * (CW_BOX[1]/2 - CW_WALL - 5), z0])
                translate([-5 - (sx > 0 ? 0 : CW_WALL), -5 - (sy > 0 ? 0 : CW_WALL), 0]) cube([10 + CW_WALL, 10 + CW_WALL, CW_BOX[2]]);
        }
        for (sx = [-1, 1], sy = [-1, 1]) translate([CW_X + sx * (CW_BOX[0]/2 - CW_WALL - 5), sy * (CW_BOX[1]/2 - CW_WALL - 5), z1 - INSERT_M4_L])
            cylinder(d = INSERT_M4_D, h = INSERT_M4_L + 1);
    }
}

// =========================================================================
// fixed parts: orbit gear on a column, ceiling plate (world frame)

// GT2 tooth gaps cut into a disc of the belt's pitch circle less 0.254 mm
module gt2_pulley2d(teeth) {
    od = teeth * GT2_PITCH / PI - 0.508;
    difference() {
        circle(d = od, $fn = teeth * 4);
        for (i = [0:teeth - 1]) rotate(i * 360 / teeth)
            hull() for (r = [od/2 - 0.75 + 0.555, od/2 + 1]) translate([r, 0]) circle(r = 0.555, $fn = 12);
    }
}

module orbit_pulley() difference() {
    fl = 1.5;
    union() {
        translate([0, 0, GEAR_Z0]) cylinder(d = P_FIX_PD + 6, h = fl);
        translate([0, 0, GEAR_Z0 + fl - 0.01]) linear_extrude(ORBIT_W - 2*fl + 0.02) gt2_pulley2d(P_FIX_T);
        translate([0, 0, GEAR_Z0 + ORBIT_W - fl]) cylinder(d = P_FIX_PD + 6, h = fl);
        translate([0, 0, GEAR_Z0]) cylinder(r = COL_R, h = COL_TOP - GEAR_Z0);
        translate([0, 0, COL_TOP - (FLANGE_R - COL_R)]) cylinder(r1 = COL_R, r2 = FLANGE_R, h = FLANGE_R - COL_R);
        translate([0, 0, COL_TOP]) cylinder(r = FLANGE_R, h = FLANGE_T);
    }
    translate([0, 0, GEAR_Z0 - 1]) cylinder(d = SHAFT_FIT, h = 200);
    for (i = [0:5]) rotate(i * 60 + 30) translate([21, 0, GEAR_Z0 - 1]) cylinder(d = 10, h = ORBIT_W + 2);
    for (i = [0:2]) rotate(i * 120) translate([FLANGE_BOLT_R, 0, 0]) {
        translate([0, 0, COL_TOP - 1]) cylinder(d = M4_CL, h = FLANGE_T + 2);
        translate([0, 0, COL_TOP - 40]) cylinder(d = M4_HEAD_D + 0.5, h = 40);
    }
}

module ceiling_plate() difference() {
    translate([-PLATE_W/2, -PLATE_W/2, PLATE_Z0]) cube([PLATE_W, PLATE_W, PLATE_T]);
    translate([0, 0, PLATE_Z0 - 1]) cylinder(d = SHAFT_FIT, h = PLATE_T + 2);
    translate([0, 0, PLATE_Z0 + 1]) cylinder(d = COLLAR_D + 0.6, h = PLATE_T);   // top shaft collar
    for (i = [0:2]) rotate(i * 120) translate([FLANGE_BOLT_R, 0, PLATE_Z0 - 1])
        cylinder(d = INSERT_M4_D, h = INSERT_M4_L + 1);
    for (sx = [-1, 1], sy = [-1, 1]) translate([sx * (PLATE_W/2 - 10), sy * (PLATE_W/2 - 10), PLATE_Z0]) {
        translate([0, 0, -1]) cylinder(d = 5, h = PLATE_T + 2);
        translate([0, 0, -0.01]) cylinder(d1 = 10.5, d2 = 4.5, h = 3);
    }
}


// boom mic stand clamp: base bolts to the orbit-gear flange, cap squeezes the
// boom tube (line it with a strip of rubber). The tube runs along x. A 5/8"-27
// nut on the boom's tip stud, against the +x end face, stops it pulling out.
module boom_bore() translate([-BOOM_L/2 - 1, 0, BOOM_BC]) cyl_x(BOOM_D + 0.4, BOOM_L + 2);
module boom_bolts() for (sx = [-1, 1], sy = [-1, 1]) translate([sx * (BOOM_L/2 - 9), sy * (BOOM_D/2 + 7), 0]) children();

module boom_base() difference() {
    translate([-BOOM_L/2, -BOOM_W/2, PLATE_Z0]) cube([BOOM_L, BOOM_W, BOOM_BC - 0.75 - PLATE_Z0]);
    boom_bore();
    translate([0, 0, PLATE_Z0 - 1]) cylinder(d = SHAFT_FIT, h = 30);
    translate([0, 0, PLATE_Z0 + 3]) cylinder(d = COLLAR_D + 0.6, h = 20);   // top shaft collar, dropped in from the bore
    for (i = [0:2]) rotate(i * 120) translate([FLANGE_BOLT_R, 0, PLATE_Z0 - 1])
        cylinder(d = INSERT_M4_D, h = INSERT_M4_L + 1);
    boom_bolts() {
        translate([0, 0, PLATE_Z0 - 1]) cylinder(d = M4_CL, h = 60);
        translate([0, 0, PLATE_Z0 - 1]) rotate(30) hex_pocket(M4_NUT_AF, 4.5);
    }
    // stud nut seat on the +x end
    translate([BOOM_L/2 - 0.01, 0, BOOM_BC]) rotate([0, 90, 0]) rotate(30) hex_pocket(MIC_NUT_AF, 2);
}

module boom_cap() difference() {
    translate([-BOOM_L/2, -BOOM_W/2, BOOM_BC + 0.75]) cube([BOOM_L, BOOM_W, BOOM_D/2 + 8 - 0.75]);
    boom_bore();
    boom_bolts() {
        translate([0, 0, BOOM_BC - 1]) cylinder(d = M4_CL, h = 40);
        translate([0, 0, BOOM_BC + BOOM_D/2 + 8 - 3.5]) cylinder(d = M4_HEAD_D, h = 10);
    }
}

// =========================================================================
// pinions (teeth-down on z = 0, hub above, D bore, grub + nut slot)

module pinion(teeth, w, hub_l) difference() {
    union() {
        linear_extrude(w) gear2d(teeth, MOD, PA, BACKLASH);
        cylinder(d = PINION_HUB_D, h = w + hub_l);
    }
    translate([0, 0, -1]) intersection() {
        cylinder(d = N17_SHAFT + 0.2, h = 100);
        translate([-5, -5, 0]) cube([5 + N17_FLAT + 0.15, 10, 100]);
    }
    gz = w + hub_l * 0.4;
    translate([0, 0, gz]) cyl_x(M3_CL - 0.4, 10);
    translate([3.2, -(M3_NUT_AF + 0.3)/2, gz - (M3_NUT_AF + 0.3)/2]) cube([2.6, M3_NUT_AF + 0.3, 20]);
}

module lift_pinion()  pinion(LIFT_TEETH, LIFT_W, LIFT_HUB_L);

// =========================================================================
// carriage (rail-local frame centred on z = 0), two halves split at y = 0

SL_YC = (SL_Y0 + SL_Y1) / 2;

module carriage_body() difference() {
    translate([CAR_X0, -CAR_Y, -CAR_Z]) cube([CAR_X1 - CAR_X0, 2*CAR_Y, 2*CAR_Z]);

    // rail + rack channel, with extra room on the subject side for the bend
    translate([-SEC_X/2 - CURVE_CL, -SEC_Y/2 - 0.6, -CAR_Z - 1])
        cube([SEC_X + CURVE_CL + RACK_H + 0.8, SEC_Y + 1.2, 2*CAR_Z + 2]);

    // inner bearing (single, centred so it fits straight and bend alike);
    // its M8 axle also clamps the halves
    translate([X_IN, 0, 0]) {
        cyl_y(B_OD + 4, B_W + 2, center = true);
        cyl_y(M8_CL, 2*CAR_Y + 2, center = true);
        translate([0, -CAR_Y - 1, 0]) cyl_y(M8_HEAD_D, 8);
        translate([0, CAR_Y - 7, 0]) rotate([-90, 0, 0]) hex_pocket(M8_NUT_AF, 8);
    }

    for (s = [-1, 1]) translate([0, 0, s * Z_IO]) {
        // outer bearing on a spring slider: pocket covers the slider travel
        hull() for (dx = [-SL_IN, SL_OUT]) translate([X_OUT + dx, OUT_Y, 0]) cyl_y(B_OD + 4, B_W + 2, center = true);
        hull() for (dx = [-SL_IN, SL_OUT]) translate([X_OUT + dx, -4.5, 0]) cyl_y(M8_NUT_AF / cos(30) + 2, 13);
        // slider channel, open to the -y face
        translate([X_OUT - SL_W/2 - SL_IN, -CAR_Y - 1, -SL_H/2])
            cube([SL_W + SL_IN + SL_OUT, SL_Y1 + CL + CAR_Y + 1, SL_H]);
        // spring bore, preload screw, nut slot
        translate([X_OUT + SL_W/2, SL_YC, 0]) {
            cyl_x(SPR_D, SPR_L);
            cyl_x(M4_CL, CAR_X1 - X_OUT);
        }
        hull() for (y = [SL_YC, -CAR_Y - 1]) translate([CAR_X1 - 8, y, 0]) rotate([0, 90, 0]) rotate(30) hex_pocket(M4_NUT_AF, 3.6);
    }

    // side bearings, axis along x: bolt from the -x face, nut slid in from the split face
    for (s = [-1, 1], sy = [-1, 1]) translate([0, sy * Y_SIDE, s * Z_SIDE]) {
        cube([B_W + 2, B_OD + 4, B_OD + 4], center = true);
        translate([CAR_X0 - 1, 0, 0]) cyl_x(M8_CL, 15 - CAR_X0 + 1);
        translate([CAR_X0 - 1, 0, 0]) cyl_x(M8_HEAD_D, 9);
        hull() for (y = [0, -sy * Y_SIDE]) translate([8, y, 0]) rotate([0, 90, 0]) rotate(30) hex_pocket(M8_NUT_AF, 7);
    }

    // M4 ties along y
    for (p = CAR_TIES) translate([p[0], 0, p[1]]) {
        cyl_y(M4_CL, 2*CAR_Y + 2, center = true);
        translate([0, -CAR_Y - 1, 0]) cyl_y(M4_HEAD_D, 5);
        translate([0, CAR_Y - 3.5, 0]) rotate([-90, 0, 0]) hex_pocket(M4_NUT_AF, 5);
    }

    // lift pinion pocket, motor body, boss, screws
    translate([X_PIN, PIN_Y0 - 3, 0]) cyl_y(LIFT_TEETH * MOD + 3 * MOD + 4, MOTOR_FACE_Y - 5.5 - PIN_Y0 + 3);
    translate([X_PIN - N17_W/2 - 0.5, MOTOR_FACE_Y, -N17_W/2 - 0.5]) cube([100, 100, N17_W + 1]);
    translate([X_PIN, 0, 0]) cyl_y(N17_BOSS + 0.6, 30);
    for (sx = [-1, 1], sz = [-1, 1]) translate([X_PIN + sx * N17_HOLE/2, 0, sz * N17_HOLE/2]) {
        cyl_y(M3_CL, 30);
        translate([0, -1, 0]) cyl_y(M3_HEAD_D, MOTOR_FACE_Y - 5.5 + 1);
    }

    // heat-set inserts: lidar mount (-x face), chain mount (-y face)
    for (p = LIDAR_INSERTS) translate([CAR_X0 - 1, p[0], p[1]]) cyl_x(INSERT_M4_D, INSERT_M4_L + 1);
    for (p = CHAIN_INSERTS) translate([p[0], -CAR_Y - 1, p[1]]) cyl_y(INSERT_M4_D, INSERT_M4_L + 1);
}

module carriage_half(side) intersection() {
    carriage_body();
    translate([-200, side < 0 ? -100 : 0, -200]) cube([400, 100, 400]);
}

// spring slider for an outer bearing (carriage-local, centred on z = 0)
module slider() difference() {
    translate([X_OUT - SL_W/2 + CL, SL_Y0, -SL_H/2 + CL]) cube([SL_W - 2*CL, SL_Y1 - SL_Y0, SL_H - 2*CL]);
    translate([X_OUT, 0, 0]) cyl_y(M8_CL, 100, center = true);
    translate([X_OUT, SL_Y0 - 1, 0]) cyl_y(M8_HEAD_D, 7);
    translate([X_OUT + SL_W/2 - 2, SL_YC, 0]) cyl_x(SPR_D, 5);
}

// =========================================================================
// lidar mount: LD06 on its side, scan plane = y 0 plane (contains the axis)

module lidar_mount() {
    base_y = -LD06_PLANE_H;
    difference() {
        union() {
            translate([CAR_X0 - 6, base_y - 6, -CAR_Z + 4]) cube([6, CAR_Y - base_y + 4, 2*CAR_Z - 8]);
            translate([LIDAR_X - LD06_W/2 - 4, base_y - 6, -LD06_W/2 - 6])
                cube([CAR_X0 - 6 - (LIDAR_X - LD06_W/2 - 4) + 0.01, 6, LD06_W + 12]);
            for (z = [LD06_W/2 + 0.5, -LD06_W/2 - 6]) hull() {
                translate([CAR_X0 - 7, base_y - 6, z]) cube([1, 26, 5.5]);
                translate([LIDAR_X - 10, base_y - 6, z]) cube([1, 6, 5.5]);
            }
        }
        for (p = LIDAR_INSERTS) translate([CAR_X0 - 10, p[0], p[1]]) cyl_x(M4_CL, 20);
        for (h = LD06_HOLES) translate([LIDAR_X + h[0], base_y - 10, h[1]]) cyl_y(LD06_HOLE_D, 20);
        translate([LIDAR_X, base_y - 10, 0]) cyl_y(16, 20);
    }
}

// =========================================================================
// drag chain placement

// chain coords (u along chain, v, w) -> rail-local
module chain_fixed_frame() multmatrix([[0, -1, 0, CH_FIX_X], [0, 0, 1, CH_Y], [-1, 0, 0, CH_FIX_Z], [0, 0, 0, 1]]) children();
module chain_moving_frame() multmatrix([[0, 1, 0, CH_MOV_X], [0, 0, 1, CH_Y], [1, 0, 0, CH_MOV_Z], [0, 0, 0, 1]]) children();

// moving end fused to a plate that bolts to the carriage's -y face (carriage-local)
module chain_mount_carriage() difference() {
    union() {
        chain_moving_frame() ch_end_female();
        translate([-8, -CAR_Y - 4.5, CH_MOV_Z - CH_H/2]) cube([25, 4.5, -5 - (CH_MOV_Z - CH_H/2)]);
    }
    for (p = CHAIN_INSERTS) translate([p[0], -CAR_Y - 10, p[1]]) {
        cyl_y(M4_CL, 20);
        cyl_y(M4_HEAD_D, 10 - 4.5 + 1.5);
    }
}

// links from the fixed end; n1 straight, CH_LOOP bent, rest straight
module chain_links(i, n1) {
    color(i % 2 ? "DimGray" : "Gray") ch_link();
    if (i < CH_N - 1) translate([CH_P, 0, 0])
        rotate([0, 0, (i + 1 >= n1 && i + 1 < n1 + CH_LOOP_N) ? -180 / CH_LOOP_N : 0]) chain_links(i + 1, n1);
}

// =========================================================================
// assembly

module ghost_bearing_y() %cyl_y(B_OD, B_W, center = true);
module ghost_bearing_x() %cyl_x(B_OD, B_W, center = true);
module ghost_nema17(len = N17_LEN) %translate([-N17_W/2, -N17_W/2, 0]) cube([N17_W, N17_W, len]);

module carriage_assembly() {
    color("SteelBlue") carriage_half(-1);
    color("LightSteelBlue") carriage_half(1);
    for (s = [-1, 1]) color("Tomato") translate([0, 0, s * Z_IO]) slider();
    color("DarkOrange") lidar_mount();
    color("Gray") chain_mount_carriage();
    %translate([LIDAR_X - LD06_W/2, -LD06_PLANE_H, -LD06_W/2]) cube([LD06_W, 33.5, LD06_W]);
    translate([X_IN, 0, 0]) ghost_bearing_y();
    for (s = [-1, 1]) {
        translate([X_OUT, OUT_Y, s * Z_IO]) ghost_bearing_y();
        for (sy = [-1, 1]) translate([0, sy * Y_SIDE, s * Z_SIDE]) ghost_bearing_x();
    }
    color("Gold") translate([X_PIN, PIN_Y0, 0]) rotate([-90, 0, 0]) lift_pinion();
    translate([X_PIN, MOTOR_FACE_Y, 0]) rotate([-90, 0, 0]) ghost_nema17();
}

module arm_assembly() {
    color("Silver") hub();
    // outrigger: tube, Pi tray, counterweight
    %translate([SOCK_X0 - TUBE_L, -TUBE/2, TUBE_Z - TUBE/2]) cube([TUBE_L, TUBE, TUBE]);
    color("Wheat") pi_tray();
    %translate([TRAY_CX - PI_BOARD[0]/2, TRAY_T/2 + PI_STANDOFF, TRAY_TOP - 3 - PI_BOARD[1]]) cube([PI_BOARD[0], 1.6, PI_BOARD[1]]);
    %translate([TRAY_CX - DRV_BOARD[0]/2, -TRAY_T/2 - PI_STANDOFF - 1.6, TRAY_TOP - 3 - DRV_BOARD[1]]) cube([DRV_BOARD[0], 1.6, DRV_BOARD[1]]);
    // orbit motor, its pulley and the belt
    color("Silver") orbit_motor_mount();
    translate([ORBIT_MOTOR_X, 0, MM_FACE]) mirror([0, 0, 1]) ghost_nema17();
    %translate([ORBIT_MOTOR_X, 0, GEAR_Z0]) cylinder(d = P_MOT_PD + 3, h = ORBIT_W);
    %translate([0, 0, GEAR_Z0 + (ORBIT_W - BELT_W)/2]) linear_extrude(BELT_W) difference() {
        hull() { circle(d = P_FIX_PD + 1.6); translate([ORBIT_MOTOR_X, 0]) circle(d = P_MOT_PD + 1.6); }
        hull() { circle(d = P_FIX_PD); translate([ORBIT_MOTOR_X, 0]) circle(d = P_MOT_PD); }
    }
    color("DarkKhaki") { cw_sleeve(); cw_box(); }
    color("Gainsboro") arc_to_world()
        for (i = [0:N_BEND - 1]) bend_seg(BEND_SPLITS[i], BEND_SPLITS[i + 1]);
    for (i = [0:N_SEGS - 1]) color(i % 2 ? "Gainsboro" : "LightGray") rail_to_world(i * SEG_LEN) rail_seg();
    color("DimGray") rail_to_world() base_frame();
    // J-rail
    color("Tan") {
        for (i = [0:J_SEGS - 1]) translate([R_BEND + J_X, J_Y, J_BOT + i * J_SEG_LEN]) jrail_seg();
        arc_to_world() translate([0, 0, -J_Y]) for (i = [0:len(J_ARC_SPLITS) - 2]) jarc_seg(J_ARC_SPLITS[i], J_ARC_SPLITS[i + 1]);
        arc_to_world() jrail_top_bracket();
    }
    // carriage and chain
    at_path(CAR_S) carriage_assembly();
    rail_to_world() chain_fixed_frame() {
        color("Gray") ch_end_male();
        if (CAR_S + CH_MOV_Z <= RAIL_LEN)
            chain_links(0, max(0, round(((CH_N - CH_LOOP_N) - (CAR_S + CH_MOV_Z - CH_FIX_Z) / CH_P) / 2)));
    }
    // orbit drive
    color("White") translate([0, 0, HUB_BOT + B_W]) axle_spacer();
    for (z = [HUB_BOT + B_W/2, UB_TOP - B_W/2]) %translate([0, 0, z]) cylinder(d = B_OD, h = B_W, center = true);
    %translate([0, 0, HUB_BOT - COLLAR_W - 1]) cylinder(d = COLLAR_D, h = COLLAR_W);
}


// =========================================================================
// scale figure: roughly a 50th-percentile adult, seated, facing +x

module human() {
    head_c = HUMAN_CROWN - 115;
    sh = HUMAN_CROWN - 280;                  // top of the shoulders
    translate([0, 0, head_c]) scale([100, 78, 115]) sphere(1, $fn = 48);       // head 200 deep, 155 wide, 230 tall
    translate([0, 0, head_c - 95]) scale([60, 55, 30]) sphere(1, $fn = 32);    // jaw / chin
    translate([0, 0, sh - 30]) cylinder(r = 55, h = head_c - sh - 20, $fn = 32);  // neck
    translate([95, 0, head_c - 5]) scale([22, 14, 35]) sphere(1, $fn = 16);   // nose, so you can tell which way it faces
    hull() {                                                                   // torso: 460 across the shoulders
        for (sy = [-1, 1]) translate([0, sy * 175, sh - 45]) sphere(r = 55, $fn = 32);
        translate([0, 0, sh - 20]) scale([90, 120, 25]) sphere(1, $fn = 32);
        translate([0, 0, sh - 420]) scale([115, 165, 30]) sphere(1, $fn = 32);
    }
    for (sy = [-1, 1]) hull() {                                               // upper arms
        translate([0, sy * 185, sh - 55]) sphere(r = 45, $fn = 24);
        translate([0, sy * 200, sh - 330]) sphere(r = 38, $fn = 24);
    }
}

module assembly() {
    color("DarkSlateGray") orbit_pulley();
    if (MOUNT == "boom") {
        color("SaddleBrown") { boom_base(); boom_cap(); }
        %translate([-BOOM_L/2 - 500, 0, BOOM_BC]) cyl_x(BOOM_D, 500 + BOOM_L + 15);
    } else color("SaddleBrown") ceiling_plate();
    %translate([0, 0, HUB_BOT - 12]) cylinder(d = SHAFT_D, h = PLATE_Z0 + 12 - HUB_BOT + 12);
    rotate(ORBIT_ANGLE) arm_assembly();
    if (SHOW_HUMAN) rotate(90) color("PeachPuff", 0.75) human();
}

// =========================================================================
// print poses

module print_arc(a1, a2, r = R_BEND, h = SEC_Y)
    translate([-r, 0, h/2]) rotate(-(a1 + a2) / 2) children();

if (part == "assembly")           assembly();
else if (part == "ceiling_plate") translate([0, 0, -PLATE_Z0]) ceiling_plate();
else if (part == "boom_base")     translate([0, 0, -PLATE_Z0]) boom_base();
else if (part == "boom_cap")      translate([0, 0, BOOM_BC + BOOM_D/2 + 8]) rotate([180, 0, 0]) boom_cap();
else if (part == "orbit_pulley")  translate([0, 0, -GEAR_Z0]) orbit_pulley();
else if (part == "orbit_motor_mount") translate([-ORBIT_MOTOR_X, 0, MM_FACE + 5]) rotate([180, 0, 0]) orbit_motor_mount();
else if (part == "lift_pinion")   lift_pinion();
else if (part == "hub")           translate([0, 0, HUB_TOP]) rotate([180, 0, 0]) hub();
else if (part == "axle_spacer")   axle_spacer();
else if (part == "pi_tray")       translate([-TRAY_CX, 0, TUBE_Z + TUBE_CL/2 + 4]) rotate([180, 0, 0]) pi_tray();
else if (part == "cw_sleeve")     translate([-CW_X, 0, TUBE_Z + TUBE_CL/2 + 4]) rotate([180, 0, 0]) cw_sleeve();
else if (part == "cw_box")        translate([-CW_X, 0, -(TUBE_Z - TUBE_CL/2 - 9 - CW_BOX[2])]) cw_box();
else if (part == "bend_1")        print_arc(BEND_SPLITS[0], BEND_SPLITS[1]) bend_seg(BEND_SPLITS[0], BEND_SPLITS[1]);
else if (part == "bend_2")        print_arc(BEND_SPLITS[1], BEND_SPLITS[2]) bend_seg(BEND_SPLITS[1], BEND_SPLITS[2]);
else if (part == "bend_3")        print_arc(BEND_SPLITS[2], BEND_SPLITS[3]) bend_seg(BEND_SPLITS[2], BEND_SPLITS[3]);
else if (part == "rail_seg")      translate([0, 0, SEC_Y/2]) rotate([90, 0, 0]) rail_seg();
else if (part == "base_frame")    translate([0, 0, -BASE_Z0]) base_frame();
else if (part == "jrail_seg")     translate([0, 0, J_SY/2]) rotate([90, 0, 0]) jrail_seg();
else if (part == "jarc_1")        print_arc(J_ARC_SPLITS[0], J_ARC_SPLITS[1], J_R, J_SY) jarc_seg(J_ARC_SPLITS[0], J_ARC_SPLITS[1]);
else if (part == "jarc_2")        translate([-J_R, 0, J_SY/2]) rotate([180, 0, 0]) rotate(-(J_ARC_SPLITS[1] + J_ARC_SPLITS[2]) / 2) jarc_seg(J_ARC_SPLITS[1], J_ARC_SPLITS[2]);  // shelf up
else if (part == "jarc_3")        print_arc(J_ARC_SPLITS[2], J_ARC_SPLITS[3], J_R, J_SY) jarc_seg(J_ARC_SPLITS[2], J_ARC_SPLITS[3]);
else if (part == "jrail_top_bracket") translate([-R_BEND * cos(85), -R_BEND * sin(85), -SEC_Y/2]) jrail_top_bracket();
else if (part == "carriage_a")    rotate([-90, 0, 0]) carriage_half(-1);
else if (part == "carriage_b")    rotate([90, 0, 0]) carriage_half(1);
else if (part == "slider")        translate([0, 0, -SL_Y0]) rotate([90, 0, 0]) slider();
else if (part == "lidar_mount")   translate([0, 0, LD06_PLANE_H + 6]) rotate([90, 0, 0]) lidar_mount();
else if (part == "chain_link")    translate([0, 0, CH_H/2]) rotate([0, -90, 0]) ch_link();
else if (part == "chain_end_fixed") translate([0, 0, CH_P - CH_H/2 - CH_C + CH_BLOCK]) rotate([0, -90, 0]) ch_end_male();
else if (part == "chain_mount_carriage") translate([0, 0, -(CH_MOV_Z - CH_H/2)]) chain_mount_carriage();
