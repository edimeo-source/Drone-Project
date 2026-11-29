# 3D-printed parts, every version

Every part folder has the same layout:

| Folder | What is in it |
|---|---|
| `print/` | STL files to slice. |
| `step/` | STEP files to open in Fusion 360. |
| `renders/` | Pictures. |
| `src/` | The CadQuery (Python) source. Every size is a parameter. |
| `README.txt` | The original notes, with print settings and fit checks. |

Parts up to Nov 20 were printed on a Creality K1 SE (Hyper PLA, 0.4 mm nozzle); later ones on a Creality K2 Pro (standard PLA).

**Print now:**

- tray v5 (`07_box_v5_honeycomb_tray_CURRENT/print/tray_v5.stl`, floor down, no supports);
- collar v3.1 (`04_box_v3_tray_and_collar/print/collar_v3_1.stl`);
- sensor deck v3.1 (`sensor_deck/v3_1_CURRENT/print/`, pick the snug / normal / loose fit);
- (landing legs are off since Nov 25; the leg model stays in `landing_leg/v1_CURRENT` if they go back on);
- backup rig: the seesaw v2 (`08_seesaw_v2_CURRENT/print/`, 9 parts, no supports, about 430 g; assembly steps in its README.txt).

Frame axes in the models: +X = true right, +Y = true front, z = 0 = the underside of the bottom plate.
Coordinates differ in the early case v0, so see its README.

| Folder | Part | Date | Status |
|---|---|---|---|
| [`01_case_v0`](01_case_v0) | Electronics case v0 + top-plate IMU mount | 2026-11-18 | Superseded (sat on the arm screws; replaced by box rev 1) |
| [`02_box_rev1`](02_box_rev1) | Electronics box rev 1 | 2026-11-18 | Superseded - sits on the arm screw heads, do not print |
| [`03_box_v2`](03_box_v2) | Electronics box v2 | 2026-11-18 | Superseded by v3 |
| [`04_box_v3_tray_and_collar`](04_box_v3_tray_and_collar) | Box v3: tray + collar (collar v3.1) | 2026-11-19 | Tray v3 superseded by v4/v4.1. COLLAR v3.1 is still the collar to print |
| [`05_box_v4_tray`](05_box_v4_tray) | Box v4 tray (relay bay, 45 deg roof) | 2026-11-24 | Superseded by v4.1 (battery leads) |
| [`06_box_v4_1_tray`](06_box_v4_1_tray) | Box v4.1 tray (relay in back lobe, bullet-lead slot) | 2026-11-24 | Superseded by v5 (bigger honeycomb tray, flat bottom). Never printed |
| [`07_box_v5_honeycomb_tray_CURRENT`](07_box_v5_honeycomb_tray_CURRENT) | Box v5 tray (honeycomb walls, flat bottom, 35% more room) | 2026-11-25 | CURRENT tray - print with collar v3.1. Landing legs off: the box bottom is the landing face. Fit check 0 overlap with the collar, plate, kit, proto board, relay, leads and bullets; no supports. Not yet printed |
| [`imu_adapter/v1`](imu_adapter/v1) | IMU slot adapter v1 | 2026-11-18 | Superseded by v2 |
| [`imu_adapter/v2`](imu_adapter/v2) | IMU slot adapter v2 | 2026-11-18 | Superseded by the sensor deck |
| [`sensor_deck/v3`](sensor_deck/v3) | Sensor deck v3 (IMU + Bluefruit + hub strip) | 2026-11-18 | Superseded by v3.1 |
| [`sensor_deck/v3_1_CURRENT`](sensor_deck/v3_1_CURRENT) | Sensor deck v3.1 | 2026-11-22 | CURRENT |
| [`08_seesaw_v2_CURRENT`](08_seesaw_v2_CURRENT) | Seesaw v2 (backup one-axis rig: 225 mm arms, 608 bearings, IMU seat over the axle, cable shafts, stops at 30 deg, weight pockets) | 2026-11-29 | CURRENT seesaw. Checked in CAD: 0 overlap assembled, beam free to +/-29.5 deg and only the posts stop it at +/-30.5 deg, props 24.6 mm over the table at the stops, every part fits a 220 mm bed and is watertight. Not yet printed |
| [`landing_leg/v1_CURRENT`](landing_leg/v1_CURRENT) | F450 replacement landing leg v1 | 2026-11-25 | Not needed since Nov 25 (legs removed, the box is the landing face). Fits collar v3.1 / tray v4.1 / the plate (0 overlap at all 4 corners), prints without supports, about 20.8 g. Bracket from calipers; height, lean and weight from listings until checked on a good leg |
