# Orbiting lidar gantry

A 3D-printed arm that orbits the LD06 lidar around a seated person to scan a head-and-shoulders bust.

The arm hangs from a fixed 8 mm shaft clamped to the tip of a **boom mic stand** (or a ceiling plate). It bends down through a 450 mm radius quarter circle into 302 mm (1 ft) of straight vertical rail. A module-1.5 rack runs the full length, round the bend included. The lidar carriage climbs the rack on a NEMA17 from the bottom of the rail up around the bend to about 69°, so it also sees the top of the head.

The hub turns on two 608s about 80 mm apart, on an 8 mm hardened shaft. Opposite the arm, a 500 mm 20×20 aluminium tube carries everything that can act as counterweight:
- the orbit NEMA17, which drives a GT2 belt round a fixed 100T pulley on the shaft column, turning the whole arm 5:1 around the subject;
- the Raspberry Pi 4 and stepper drivers;
- a box of steel shot at the far end, to balance the rest. A printed drag chain carries the lidar and lift-motor leads to the carriage. Its fixed end hangs from a light second rail (the J-rail) alongside the arm.

```
make            # export every part to stl/ and check it fits a 256 mm bed
make preview    # assembly.png
openscad gantry.scad   # interactive; set CAR_S / ORBIT_ANGLE / MOUNT in params.scad
```

All dimensions are in `params.scad`. Each `part="..."` export comes out in its print orientation.

## Key numbers

| | |
|---|---|
| Lidar orbit radius | 377 mm on the straight. On the bend it follows a 377 mm arc |
| Subject envelope | ≤ 353 mm from the axis hits the lidar mount. Keep the subject within ~300 mm. Shoulders up to ~600 mm wide fit |
| Lidar travel | Rail bottom + 60 mm, up the straight and round the bend to 69° (≈ 350 mm above the bend start). Most of the travel is on the bend |
| Arm sweep radius | 515 mm on the arm side, ~470 mm on the counterweight side. **The stand's pole must be at least ~560 mm from the axis** |
| Lift | 24T pinion, 113 mm/rev, 0.035 mm per 1/16 microstep |
| Orbit | GT2 belt, 100T printed / 20T stock = 5:1. Closed loop ≈ 920 mm (`BELT_L`); the motor slides along the tube to tension it |
| Height | Boom axis 857 mm above the rail bottom. The base frame hangs 93 mm below the rail bottom |

Rough setup for a seated person: put the crown of the head about 150 mm above the top of the straight rail, as the scale figure in the assembly shows (`SHOW_HUMAN`). The bend then sweeps over the top of the head and the straight covers the face and neck. The lidar's lowest position is about 390 mm below the crown, around mid-chest. For a typical seated crown height of ~1.3 m, the rail bottom sits ~0.85 m off the floor and the boom ~1.7 m up. Check your stand reaches that with the boom level.

The lidar scans only the plane through the axis (y = 0). The drag chain, its brackets and the J-rail all sit 42–84 mm to one side of that plane, so they never block it. Inside the scan plane, the lidar sees only the arm behind it and the counterweight side beyond the subject, so set `crop.radius_mm` to ~350 mm to drop those points.

## Mounting on a mic stand

You need a **boom** stand: the hub has to hang over the sitter's head while the pole stays outside the arm's swing. Set the boom about 600 mm out from the pole, and level it, because the orbit axis is square to the boom. A bubble level on the `boom_cap` helps.

Measure your boom tube where the clamp will go and set `BOOM_D` (default 19 mm). Line the clamp with a strip of rubber. If the boom ends in a 5/8"-27 mic stud, run a 5/8"-27 nut onto it against the clamp's +x end so it can't pull out.

- **Safety: a person sits under this.** The rig is roughly 2.5–3 kg on the end of a boom. Use a heavy-duty boom stand, extend its counterweight, sandbag or weight the legs, and tighten every clutch. If in doubt, run a safety line from the hub to the ceiling or a second stand.
- **Balance the arm with the counterweight.** The arm side overhangs by ~0.9–1.2 kg·m depending on carriage height. The orbit motor, Pi and tube on the other side cancel about half of that. On a boom any leftover moment turns with the arm and tilts the axis, by 0.5–1° unbalanced: about 9–16 mm at the lidar. The shot box takes care of the rest:
  1. Park the carriage about 45° round the bend (s ≈ 655). That is the balance point between its two extremes.
  2. Fill `cw_box` with steel shot or BBs, ~0.9 kg to start. Lead shot works too and leaves room to trim.
  3. With the box at the tube end, add or remove shot until the hub hangs level as you turn the arm by hand. To fine-tune, slide the box inward, then lock both M4 screws.

  The carriage still moves the balance by ±0.15 kg·m between the ends of its travel, five to six times less than before. If that shows up in scans, an IMU on the hub can measure the leftover tilt for correction later.
- **All in, about 4.1 kg turns on the boom tip**: ~2.6 kg of arm and carriage, ~0.9 kg of shot, plus the tube, motor and tray. Check your stand's rating at your boom extension.
- The orbit motor's reaction torque twists the boom. Ramp the orbit gently (`ramp_seconds` in `scanner.toml`).

`MOUNT = "ceiling"` switches back to the ceiling plate.

## Parts

| STL | Qty | Notes |
|---|---|---|
| boom_base, boom_cap | 1 each | Boom clamp. 4× M4 squeeze it. 3 heat-set inserts take the gear flange |
| ceiling_plate | (1) | Only if `MOUNT = "ceiling"` |
| orbit_pulley | 1 | Fixed GT2 100T pulley on the shaft column. Print pulley-down |
| orbit_motor_mount | 1 | Clamps onto the tube. The orbit motor hangs face-up under its plate. Print upside down |
| lift_pinion | 1 | D-bore, M3 grub + nut |
| hub | 1 | 96 mm tall: two 608s ~80 mm apart, plus the outrigger tube socket. Print upside down (plate on bed) with tree supports under the arm stub and socket |
| axle_spacer | 1 | 75 mm, between the hub bearings' inner races |
| pi_tray | 1 | Hangs under the tube, inboard of the orbit motor. Pi 4 on the +y face, 70×50 driver perfboard on the −y face (check `DRV_HOLES`). Print upside down |
| cw_sleeve, cw_box | 1 each | Sliding counterweight. The box is open-topped and fills with steel shot. The sleeve bolts on as its lid |
| bend_1, bend_2, bend_3 | 1 each | 46 rack teeth each. Printed flat |
| rail_seg | 2 | 32 teeth each (2 × 150.8 = 301.6 mm). Printed on its side |
| base_frame | 1 | Bottom stop, microswitch holes, J-rail foot |
| jrail_seg | 2 | J-rail straights |
| jarc_1, jarc_2, jarc_3 | 1 each | J-rail bend. `jarc_2` carries the chain's fixed-end shelf at 32° and prints shelf-up |
| jrail_top_bracket | 1 | Joins the J-rail to the hub stub. Needs supports |
| carriage_a, carriage_b | 1 each | Halves split at the rail centreline |
| slider | 2 | Spring-loaded outer bearing blocks |
| lidar_mount | 1 | **Measure `LD06_HOLES` / `LD06_PLANE_H` first** |
| chain_link | 25 | Print upright. Snap together |
| chain_end_fixed | 1 | Screws up into the J-rail shelf |
| chain_mount_carriage | 1 | Chain end plus plate, bolts to the carriage's −y face |

### Print plates

`make plates` (needs `numpy` and `scipy`) packs every part onto four 256 mm beds, one subsystem per bed, so each can be printed in its own colour:

| Plate | Parts |
|---|---|
| `plate_1_arm` | `bend_1..3`, `rail_seg` ×2 |
| `plate_2_jrail_chain` | `base_frame`, `jrail_seg` ×2, `jarc_1..3`, `jrail_top_bracket`, `chain_link` ×25, `chain_end_fixed`, `chain_mount_carriage` |
| `plate_3_carriage` | `carriage_a`, `carriage_b`, `slider` ×2, `lift_pinion`, `lidar_mount` |
| `plate_4_hub_drive` | `hub`, `axle_spacer`, `orbit_pulley`, `orbit_motor_mount`, `boom_base`, `boom_cap`, `pi_tray`, `cw_sleeve`, `cw_box` |

Parts are packed by their real outlines, 2 mm apart and 2 mm from the bed edge. Every part is a separate object in the `.3mf`, so you can set supports per object in Bambu Studio. `hub` (plate 4) and `jrail_top_bracket` (plate 2) need tree supports; skip brims at this spacing. Re-run `make stl plates` after measuring `LD06_HOLES` so the lidar mount on plate 3 is correct.

Suggested material: PETG. Use 4 walls and 30–40% gyroid for the rail, bends, J-rail and hub.

## Hardware

- 9× 608ZZ: 2 in the hub, 1 inner, 2 outer and 4 side in the carriage
- 2× NEMA17 (5 mm D-shaft ≥ 24 mm) and 2 STEP/DIR drivers (TMC2209 recommended, they run quiet)
- Raspberry Pi 4 and 4× M2.5×6 self-tapping screws. 4 more for the driver board
- 2× compression springs, 8 mm OD × ~12 mm, for the carriage sliders
- Axle: 8 mm hardened (linear-bearing) shaft, 170 mm, and 2 **clamp-type** 8 mm shaft collars (set-screw collars slip on hardened shafts). Washers to shim
- Outrigger: 20×20×1.5 mm aluminium square tube, 500 mm. 2× M5×35 + nuts through the hub socket. 5× M4×12 lock screws + nuts (2 tray, 1 motor mount, 2 counterweight)
- Orbit belt: GT2 6 mm closed loop, ~920 mm (anything ~880–950 works, by sliding the motor), and a GT2 20T pulley with a 5 mm bore
- Counterweight: ~1 kg of steel shot or BBs (or lead shot). 4× M4×12 + 4 heat-set inserts (sleeve to box)
- Carriage:
  - 1× M8×70 (inner bearing, clamps the halves)
  - 4× M8×55 (side bearings)
  - 2× M8×35 (slider bearings)
  - 7 M8 nuts and washers
  - 4× M4×75 ties and nuts
  - 2× M4×20 slider preload screws and nuts
- Arm joints: 12× M4×20 + nuts. J-rail joints: 6× M3×16 + nuts
- J-rail top bracket: 2× M4×30 through the hub stub
- Heat-set M4 inserts: 4 (carriage, lidar mount) + 2 (carriage, chain mount) + 3 (boom base or ceiling plate)
- Mounting screws: 4× M4×12 (lidar mount), 2× M4×12 (chain mount), 3× M4×12 (gear flange), 2× M3×16 (chain end)
- Clamps: 4× M4×40 (boom clamp)
- Motor screws: 4× M3×10 (lift), 4× M3×8 (orbit)
- Optional microswitch on the base frame (9.5 mm hole spacing)
- 5/8"-27 nut for the boom stud. Rubber strip for the boom clamp. M8 washers as counterweight

## Assembly

1. **Mount and pulley.** Bolt `orbit_pulley` under `boom_base`. Drop a shaft collar into the pocket in the base (through the bore, before the boom goes in), push the 8 mm shaft up through the pulley column into it, and clamp the collar. The shaft now hangs from the collar. Clamp `boom_base` and `boom_cap` onto the boom.
2. **Hub.**
   - Press the 608s in, with the 75 mm spacer between their inner races.
   - Slide the hub onto the shaft and lock it with a washer and a clamp collar underneath, snug against the lower inner race.
   - Shim with washers between the upper inner race and the pulley column so the stack is tight but turns freely.
3. **Outrigger.**
   - Push the aluminium tube into the hub socket and bolt it with 2× M5. Drill the tube through the socket holes.
   - Slide on `pi_tray`, `orbit_motor_mount` (motor hung face-up under its plate, 20T pulley level with the fixed pulley) and `cw_sleeve`. Fill `cw_box` and bolt it under the sleeve.
   - Loop the belt round both pulleys. Slide the motor mount outward until the belt is taut, then lock it.
   - Balance the arm as described under *Mounting on a mic stand*.
4. **Arm.** Join `bend_3` → hub, `bend_2`, `bend_1`, the two rail segments, then `base_frame`. Each joint is a tenon plus 2× M4. Sand the seams flush on all four faces: every face is a bearing track now.
5. **J-rail.** Join the foot on `base_frame` → 2× `jrail_seg` → `jarc_1..3` → `jrail_top_bracket`. Bolt the bracket to the hub stub.
6. **Carriage.**
   - Drop the side-bearing M8 nuts into their slots from the split face, and press the side bearings onto their M8×55 bolts.
   - Fit the inner bearing, close the halves around the rail, and fit the M8×70 and M4 ties.
   - Push each slider, with its bearing on an M8×35, into its slot from the −y face, spring behind it. Tighten the preload screws until the carriage has no play but still rolls freely by hand, **at the top of the bend as well as on the straight**.
   - Mount the lift motor and pinion.
7. **Lidar and chain.**
   - Bolt on `lidar_mount` and `chain_mount_carriage`.
   - Snap the chain together, thread the leads through, and screw `chain_end_fixed` up into the J-rail shelf.
   - Run the leads up the J-rail to the hub with zip ties.
8. **Power.** One lead from the stand down to the hub. Scan one orbit, then reverse to unwind.

## Not yet done

`scan3d.py` / `scanner.toml` still assume a turntable with a fixed lidar.

- The orbit is the same relative motion, so the geometry carries over: `distance_mm ≈ 377`.
- The lift axis is new. On the bend, the lidar's position *and tilt* change with the carriage, so `Geometry.to_object` needs the carriage's path coordinate. That means the arc frame from `at_path()`.
