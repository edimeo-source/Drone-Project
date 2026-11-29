ELC275 SEESAW v2  -  backup one-axis rig for the PID demo
Ethan DiMeo, Nov 29 2026

WHAT IT IS
  - Arms 225 mm from the axle to each motor (same as the drone).
  - ESCs strap ON TOP of the arms; every wire runs to the middle; nothing hangs.
  - The axle runs on 2 x 608 skateboard bearings in the hub, so the beam has no wobble or play.
  - IMU seat on top of the hub, right over the axle.
  - 4 cable shafts drop straight down through the hub onto the PIC32 kit, which sits in a bay on
    the base directly underneath.
  - Hard stops at +/-30 deg (orange posts). Inside that, the props stay 25 mm over the table.
  - 4 weight pockets in the base corners, each with a tie-down slot and a screw hole.

PRINT  (PLA, 0.2 mm layers, 4 walls, 15-20 % gyroid infill, no supports anywhere)
  file                              qty  how it sits on the bed
  1_hub.stl                          1   on its side (a bearing pocket faces up); 30 % infill
  2_arm_left.stl / 3_arm_right.stl   1+1 upside down; on a 220 mm bed lay them corner to corner
  4_upright_x2.stl                   2   flat (the same file works for both sides)
  5_base.stl                         1   flat
  6_stop_post_x2.stl                 2   standing up
  7_spacer_x2.stl                    2   (tiny)
  8_bushing_x2_ONLY_if_no_608.stl    2   only if you have no 608 bearings
  9_axle_pin_ONLY_if_no_M8_bolt.stl  1   only if you have no M8 bolt (on its flat)
  About 430 g of PLA. Roughly 12-16 h on a K1 SE / K2 Pro in total.
  Print order: hub, arms, uprights, base, posts.

HARDWARE
  - 1 x M8 x 100 bolt + nut + 2 washers (axle). It is clamped in the uprights and does not turn.
  - 2 x 608 bearings (22 x 8 x 7: skateboards, inline skates, fidget spinners), pressed into the hub.
  - About 20 x M3 x 10 screws. Every joint is sized for M3 x 10:
      4 for the arms, 6 for the uprights, 2 for the posts, 4 for the IMU, 4 for the PDB.
  - Zip ties (up to 3.6 mm wide), 1 Velcro strap (20 mm) for the battery.
  - The 2 motors' own M3 screws.

ASSEMBLE
  1. Press a 608 into each side of the hub. If it is loose, add a layer of tape; if tight, sand.
  2. Slide each arm's tongue into the hub and screw it with 2 x M3 x 10 from the top (deep counterbores).
     The arm marked "L  ESC 1 = pin 11" goes on the +Y side (hub letter L).
  3. Screw both uprights to the base (3 x M3 x 10 each, from underneath). Their tabs drop into the base slots.
  4. Hub between the uprights, a spacer between each bearing and upright. Push the M8 bolt through
     and tighten the nut snug: the bolt is clamped and the bearings do the turning.
  5. Screw the stop posts on from underneath (M3 x 10). A bit of foam tape in their cups softens the stop.
  6. Motors on the pads: the motors' own M3 screws in the slots (fits 16 mm and 19 mm patterns).
  7. ESCs on top of the arms, between the hub and the props: 2 zip ties through the slot pairs.
     Run the motor wires out along the arm and the ESC wires in to the hub, zip-tied flat on the way.
  8. IMU on the seat with 4 x M3 x 10. ITS X ARROW MUST POINT THE SAME WAY AS THE ENGRAVED ARROW
     (along the axle). Then the beam angle is the IMU's ROLL, and roll + = LEFT arm up.
  9. Drop all the wires down the hub's cable shafts to the PIC32 kit in the bay below. Leave a soft
     loop between the hub and the kit so the cables don't fight the beam.
 10. Battery in its bay (Velcro). PDB and Bluefruit on their posts. Put weights in the corner pockets
     (coins, bolts, a bag of sand) or tie the base down through the slots.

WIRING  (same J12 pins as the drone, only 2 ESCs)
  ESC 1  LEFT arm  (+Y): signal J12 pin 11 (OC1), ground pin 14
  ESC 2  RIGHT arm (-Y): signal J12 pin 12 (OC2), ground pin 20
  IMU: 3V3 pin 1, GND 6, SCL 23, SDA 37, SDO 7, CS 16
  Bluefruit: VIN pin 17 (+3.3 V), GND, SCK 23, MOSI 37, MISO 7, CS 40
  Battery -> both ESCs (PDB or a splitter). PIC on the laptop's USB.
  Firmware: Seesaw.X v2 (same commands as the drone; seesaw app and PC tuner).

CHECKS  (out/check_seesaw_v2.txt)
  - 0 overlap anywhere, assembled.
  - Beam free from -29.5 to +29.5 deg; it lands only on the stop posts at +/-30.5 deg.
  - Prop tips 24.6 mm over the table at the stops.
  - The beam's center of mass is 2.4 mm under the axle (estimate with the motors, ESCs and props).
    So it hangs, and rights itself a little. Ballast pocket under the hub to lower it more.
  - Every part fits a 220 mm bed (the arms corner to corner) and is watertight.

FILES
  print/   STL, already turned the way they print
  step/    STEP of every part + the assembly (with stand-ins for the bolt, bearings, IMU, motors,
           ESCs, PIC32 kit, battery, PDB, Bluefruit)
  renders/ pictures
  src/     seesaw_v2.py (all the numbers at the top), check_seesaw_v2.py, render_seesaw_v2.py,
           export_seesaw_v2.py
