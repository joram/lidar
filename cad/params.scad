// Orbiting lidar gantry - all dimensions in one place. Units: mm, degrees.
//
// World frame: z up, origin on the orbit axis at the bottom of the straight
// rail. The arm lies along +x: it hangs from the hub on the axis, bends down
// through a quarter circle of radius R_BEND (centred on the axis at z = ZC),
// and becomes a vertical rail at x = R_BEND running from z = ZC down to 0.
//
// Rail-local frame (rail, carriage, anything riding the arm): x radial
// (+ = away from the subject), y tangential (= world y), z along the path.
// On the bend the same frame is carried by arc_frame().
//
// Carriage position is a path coordinate s: s = z on the straight, and
// s = RAIL_LEN + R_BEND * angle on the bend.

$fn = 64;

// ---- print tolerances
CL       = 0.2;
HOLE_CL  = 0.2;

// ---- arm / rail section
SEC_X    = 40;      // radial depth
SEC_Y    = 24;      // tangential width
R_BEND   = 450;     // bend radius (sized so a head-and-shoulders bust fits)

// ---- gears
MOD      = 1.5;
PA       = 20;
BACKLASH = 0.15;
PITCH    = PI * MOD;

// ---- straight rail: whole number of teeth per segment keeps pitch across joints
SEG_TEETH = 32;
SEG_LEN   = SEG_TEETH * PITCH;      // 150.8
N_SEGS    = 2;
RAIL_LEN  = N_SEGS * SEG_LEN;       // 301.6 (~1 ft)
RACK_Y0   = -4;     // rack tooth band on the outer face, y from RACK_Y0 ...
RACK_W    = 12;     // ... to RACK_Y0 + RACK_W
RACK_H    = 2.25 * MOD;

// ---- bend: the rack continues round it. Teeth are spaced on the pitch
// circle, and each segment holds a whole number of them.
RACK_RP_ARC = R_BEND + SEC_X/2 + 1.25 * MOD;
ARC_TOOTH   = PITCH / RACK_RP_ARC * 180 / PI;          // deg per tooth (0.572)
BEND_TEETH  = 46;                                      // per segment (26.3 deg)
N_BEND      = 3;
BEND_SPLITS = [for (i = [0:N_BEND]) i * BEND_TEETH * ARC_TOOTH];
HUB_JOINT   = BEND_SPLITS[N_BEND];                     // ~79 deg, hub stub beyond
ZC          = RAIL_LEN;
ARM_TOP     = ZC + R_BEND + SEC_X/2;

// ---- segment joints (main arm)
TEN_X = 28; TEN_Y = 12; TEN_L = 16;
JOINT_BOLT_X = 9;

// ---- fasteners
M8_CL = 8 + 2*HOLE_CL;  M8_HEAD_D = 14.5; M8_NUT_AF = 13;
M4_CL = 4 + 2*HOLE_CL;  M4_HEAD_D = 8;    M4_NUT_AF = 7;
M3_CL = 3 + 2*HOLE_CL;  M3_HEAD_D = 6.5;  M3_NUT_AF = 5.5;
INSERT_M4_D = 5.4; INSERT_M4_L = 8;

// ---- 608ZZ
B_ID = 8; B_OD = 22; B_W = 7;
B_SEAT = B_OD + 0.15;

// ---- NEMA17
N17_W = 42.3; N17_HOLE = 31; N17_BOSS = 22; N17_LEN = 40;
N17_SHAFT = 5; N17_SHAFT_L = 24; N17_FLAT = 2.0;

// ---- pinions
PINION_HUB_D = 16;
LIFT_TEETH = 24; LIFT_W = 10; LIFT_HUB_L = 7;

// ---- orbit drive: GT2 belt from a motor out on the counterweight tube to a
// fixed printed pulley on the column. 100T / 20T = 5:1.
GT2_PITCH = 2;
P_FIX_T   = 100;                                   // printed, fixed to the column
P_MOT_T   = 20;                                    // stock GT2 20T, 5 mm bore
P_FIX_PD  = P_FIX_T * GT2_PITCH / PI;              // 63.7
P_MOT_PD  = P_MOT_T * GT2_PITCH / PI;              // 12.7
BELT_W    = 6;
ORBIT_W   = 11;                                    // fixed pulley: flange + 8 teeth + flange

// ---- axle: 8 mm hardened shaft. It carries the arm's unbalanced moment, so no
// plain threaded rod. Clamp-type shaft collars hold it (set screws slip on
// hardened shafts).
SHAFT_D   = 8;
SHAFT_FIT = 8.15;   // bore in the gear column / mount, snug so they share the bending
COLLAR_D  = 16; COLLAR_W = 9;

// ---- hub: tall, so its two bearings sit ~80 mm apart to resist the moment
HUB_R       = 20;
HUB_TOP     = ARM_TOP + 11;
HUB_BOT     = ARM_TOP - 85;
UB_TOP      = ARM_TOP + 4;
ORBIT_MOTOR_X = -400;      // orbit motor on the tube (it slides to tension the belt)

// ---- fixed orbit gear + column + ceiling plate
GEAR_Z0  = HUB_TOP + 6;   // fixed pulley bottom
COL_R    = 13;
COL_TOP  = GEAR_Z0 + ORBIT_W + 30;
FLANGE_R = 28; FLANGE_T = 6; FLANGE_BOLT_R = 21;
PLATE_Z0 = COL_TOP + FLANGE_T;
PLATE_W  = 120; PLATE_T = 10;

// ---- carriage (rail-local frame, centred on z = 0)
// One inner bearing at the centre, two spring-loaded outer bearings at +-Z_IO
// (the rail curves away from them on the bend), four side bearings.
CAR_X0 = -46; CAR_X1 = 64; CAR_Y = 38; CAR_Z = 60;
X_IN   = -(SEC_X/2 + B_OD/2);
X_OUT  =   SEC_X/2 + B_OD/2;
OUT_Y  = -8;
Y_SIDE =   SEC_Y/2 + B_OD/2;
Z_IO   = 42;
Z_SIDE = 30;
CURVE_CL = CAR_Z * CAR_Z / (2 * (R_BEND - SEC_X/2)) + 0.6;  // rail sag at carriage ends
SL_W = 18; SL_H = 20; SL_Y0 = -CAR_Y + 1; SL_Y1 = -SEC_Y/2 - 1.4;  // slider block
SL_IN  = 3;         // inward travel (bend needs ~1.9)
SL_OUT = 1.5;       // outward travel
SPR_D  = 8.6; SPR_L = 12;   // compression spring bore (8 mm OD spring)
X_PIN  = SEC_X/2 + 1.25*MOD + LIFT_TEETH*MOD/2;
PIN_Y0 = RACK_Y0 + 1;
MOTOR_FACE_Y = 19.5;
LIDAR_INSERTS = [[25, 45], [-25, 45], [25, -45], [-25, -45]];  // (y, z) on -x face
CAR_TIES = [[-40, 52], [-40, -52], [60, 26], [60, -26]];      // M4 ties along y (x, z)

// ---- LD06 lidar (on its side, scan plane = y 0 plane)
LD06_W  = 38.6;
LD06_PLANE_H = 26;  // base to laser plane - MEASURE
LIDAR_X = CAR_X0 - 6 - 2 - LD06_W/2;
// PLACEHOLDER - measure your unit with calipers before printing the lidar mount.
LD06_HOLES = [[-14, -14], [14, -14], [14, 14], [-14, 14]];
LD06_HOLE_D = 2.7;

// ---- carriage travel along the path
CAR_S_MIN = CAR_Z;                               // sits on the base frame
CAR_S_MAX = RAIL_LEN + R_BEND * (HUB_JOINT - 10) * PI / 180;  // stays clear of the hub stub

// ---- counterweight outrigger: a 20x20 aluminium square tube in a socket on
// the hub, opposite the arm. It carries the Pi tray and a sliding box of steel
// shot. Slide the box to balance the arm with the carriage mid-travel.
TUBE      = 20;             // square tube outer size
TUBE_L    = 500;
TUBE_Z    = HUB_TOP - 62;   // tube centre height: under the orbit motor
SOCK_X0   = -14;            // tube stop (keeps a wall round the hub bore)
SOCK_X1   = -86;            // socket mouth
SOCK_W    = TUBE + 10;
TUBE_BOLTS_X = [-35, -70];  // M5 through socket and tube
M5_CL = 5 + 2*HOLE_CL; M5_HEAD_D = 9.5; M5_NUT_AF = 8;
CW_X      = SOCK_X0 - TUBE_L + 45;  // weight box at the tube end (-469)
CW_LEN    = 90;             // along the tube
CW_BOX    = [90, 70, 100];  // outer x, y, z (~410 cm3 inside: ~1.9 kg steel shot, ~2.7 kg lead)
CW_WALL   = 5;

// ---- Raspberry Pi 4 tray: hangs under the tube, Pi on +y face, drivers on -y face
PI_BOARD   = [85, 56];
PI_HOLES   = [[3.5, 3.5], [61.5, 3.5], [3.5, 52.5], [61.5, 52.5]];  // from SD-card corner
PI_HOLE_D  = 2.2;           // M2.5 self-tapping
PI_STANDOFF = 6;
DRV_BOARD  = [70, 50];
DRV_HOLES  = [64, 44];      // CHECK against your driver board
TRAY_X0    = -380; TRAY_X1 = -270;   // hangs under the tube, inboard of the motor
TRAY_T     = 5;
TRAY_H     = 66;            // plate height below the collars
TRAY_CX    = (TRAY_X0 + TRAY_X1) / 2;

// ---- drag chain (links in chain.scad)
CH_P   = 28; CH_H = 16; CH_W = 24; CH_T = 2; CH_C = 0.3; CH_G = 0.3;
CH_ALPHA = 36;
CH_PIN_D = 5; CH_PIN_L = 1.8; CH_BAR = 2; CH_BLOCK = 10;
CH_R    = CH_P / (2 * sin(CH_ALPHA / 2));      // 45.3
CH_LOOP = round(180 / CH_ALPHA);
CH_Y    = -CAR_Y - 4 - CH_W/2;                 // -54
CH_MOV_X = 14;                                 // moving end (rail-local x)

CH_MOV_Z = -45;                                // moving pivot, carriage-local z
CHAIN_INSERTS = [[-2, -10], [-2, -47]];        // (x, z) inserts on carriage -y face

// ---- J-rail: a light second arm in the plane y = J_Y that carries the chain's
// fixed end. It's bolted to the hub stub at the top and the base frame at the
// bottom, both outside the carriage's travel.
J_SX = 20; J_SY = 16;
J_X  = CH_MOV_X - 2 * CH_R;                    // -76.6
J_R  = R_BEND + J_X;
J_Y  = CH_Y - CH_W/2 - 2 - J_SY/2;             // -76
J_SEGS = 2;
J_ARC_SPLITS = [0, 28, 56, 84];
J_TEN = [10, 6, 12];
// The chain's fixed end hangs from a shelf on the J-rail's bend, about mid-travel,
// so one chain length suits both ends of the carriage's travel.
CH_FIX_A = 32;                                 // J-rail angle of the shelf (on jarc_2)
CH_FIX_X = J_R * cos(CH_FIX_A) - R_BEND;       // fixed run (rail-local x, -133)
CH_SHELF_TOP = ZC + J_R * sin(CH_FIX_A) + 4;
CH_FIX_Z = CH_SHELF_TOP - 8 - (CH_P - CH_H/2 - CH_C + CH_BLOCK);  // fixed pivot
J_TOP_BOLTS = [84, 87];                        // hub-stub bolt angles (deg)

// chain length: long enough with the carriage at the bottom and at the top
CH_SEP  = CH_MOV_X - CH_FIX_X;                 // run spacing = loop diameter
_mp_a   = (CAR_S_MAX + CH_MOV_Z - RAIL_LEN) / R_BEND * 180 / PI;   // moving pivot at the top
_mp     = [(R_BEND + CH_MOV_X) * cos(_mp_a), ZC + (R_BEND + CH_MOV_X) * sin(_mp_a)];
_len_bot = CH_FIX_Z - (CAR_S_MIN + CH_MOV_Z) + PI * CH_SEP / 2;
_len_top = CH_P + PI * CH_SEP / 2 + 1.05 * norm([R_BEND + CH_FIX_X + CH_SEP - _mp[0], _mp[1] - (CH_FIX_Z - CH_P)]);
CH_N    = ceil(max(_len_bot, _len_top) / CH_P);
CH_LOOP_N = round(180 / (2 * asin(CH_P / CH_SEP)));   // links in the U (display)
// lowest point of the loop, carriage at the bottom of travel
CH_LOOP_LOW = (CH_FIX_Z + CAR_S_MIN + CH_MOV_Z + PI * CH_SEP / 2 - CH_N * CH_P) / 2 - CH_SEP / 2 - CH_H / 2;

// ---- base frame (bottom stop + J-rail foot)
BASE_Z0 = min(-86, floor(CH_LOOP_LOW) - 17);   // beam passes under the chain loop
J_BOT   = BASE_Z0 + 12;
J_SEG_LEN = (RAIL_LEN - J_BOT) / J_SEGS;

// ---- assembly pose
ORBIT_ANGLE = 0;
CAR_S = 300;

// ---- mounting: "boom" (clamps a boom mic stand's tube) or "ceiling"
MOUNT   = "boom";
BOOM_D  = 19;       // boom tube diameter at the clamp - MEASURE yours
BOOM_L  = 70;       // clamp length along the boom
BOOM_W  = 56;
BOOM_BC = PLATE_Z0 + 12 + BOOM_D/2;   // boom axis height
MIC_NUT_AF = 23.8;  // 5/8"-27 UNS nut (15/16" AF) for the boom's tip stud

// closed GT2 loop for the nominal motor position (slide the motor to fit what you buy)
BELT_L = 2 * abs(ORBIT_MOTOR_X) + PI * (P_FIX_PD + P_MOT_PD) / 2 + pow(P_FIX_PD - P_MOT_PD, 2) / (4 * abs(ORBIT_MOTOR_X));

// ---- scale figure (assembly only): seated adult, crown 150 mm above the bend start
SHOW_HUMAN = true;
HUMAN_CROWN = ZC + 150;
