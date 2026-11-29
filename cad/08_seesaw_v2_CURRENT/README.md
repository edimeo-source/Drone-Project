# Seesaw v2 (backup one-axis rig: 225 mm arms, 608 bearings, IMU seat over the axle, cable shafts, stops at 30 deg, weight pockets)

| | |
|---|---|
| **Date** | 2026-11-29 |
| **Status** | CURRENT seesaw. Checked in CAD: 0 overlap assembled, beam free to +/-29.5 deg and only the posts stop it at +/-30.5 deg, props 24.6 mm over the table at the stops, every part fits a 220 mm bed and is watertight. Not yet printed |

![Seesaw v2 (backup one-axis rig: 225 mm arms, 608 bearings, IMU seat over the axle, cable shafts, stops at 30 deg, weight pockets)](renders/1_seesaw_v2.png)

Printer used: Creality K2 Pro, standard PLA, 0.4 mm nozzle, 0.2 mm layers (print settings in README.txt).

### **STL files to slice and print**

- [`print/1_hub.stl`](print/1_hub.stl)
- [`print/2_arm_left.stl`](print/2_arm_left.stl)
- [`print/3_arm_right.stl`](print/3_arm_right.stl)
- [`print/4_upright_x2.stl`](print/4_upright_x2.stl)
- [`print/5_base.stl`](print/5_base.stl)
- [`print/6_stop_post_x2.stl`](print/6_stop_post_x2.stl)
- [`print/7_spacer_x2.stl`](print/7_spacer_x2.stl)
- [`print/8_bushing_x2_ONLY_if_no_608.stl`](print/8_bushing_x2_ONLY_if_no_608.stl)
- [`print/9_axle_pin_ONLY_if_no_M8_bolt.stl`](print/9_axle_pin_ONLY_if_no_M8_bolt.stl)

### STEP files (open/edit in Fusion 360)

- [`step/seesaw_v2_ASSEMBLY.step`](step/seesaw_v2_ASSEMBLY.step)
- [`step/seesaw_v2_arm_left.step`](step/seesaw_v2_arm_left.step)
- [`step/seesaw_v2_arm_right.step`](step/seesaw_v2_arm_right.step)
- [`step/seesaw_v2_base.step`](step/seesaw_v2_base.step)
- [`step/seesaw_v2_hub.step`](step/seesaw_v2_hub.step)
- [`step/seesaw_v2_stop_post_l.step`](step/seesaw_v2_stop_post_l.step)
- [`step/seesaw_v2_upright_nx.step`](step/seesaw_v2_upright_nx.step)
- [`step/seesaw_v2_upright_px.step`](step/seesaw_v2_upright_px.step)

### Pictures of the part

- [`renders/1_seesaw_v2.png`](renders/1_seesaw_v2.png)
- [`renders/2_tilted_on_stop.png`](renders/2_tilted_on_stop.png)
- [`renders/3_exploded.png`](renders/3_exploded.png)
- [`renders/4_hub.png`](renders/4_hub.png)
- [`renders/4b_hub_bare.png`](renders/4b_hub_bare.png)
- [`renders/4c_hub_under.png`](renders/4c_hub_under.png)
- [`renders/5_arm.png`](renders/5_arm.png)
- [`renders/5b_arm_under.png`](renders/5b_arm_under.png)
- [`renders/6_base_top.png`](renders/6_base_top.png)
- [`renders/6b_base.png`](renders/6b_base.png)
- [`renders/7_side_at_stop.png`](renders/7_side_at_stop.png)
- [`renders/8_print_arm_left.png`](renders/8_print_arm_left.png)
- [`renders/8_print_base.png`](renders/8_print_base.png)
- [`renders/8_print_hub.png`](renders/8_print_hub.png)
- [`renders/8_print_stop_post_l.png`](renders/8_print_stop_post_l.png)
- [`renders/8_print_upright_px.png`](renders/8_print_upright_px.png)

### CadQuery (Python) source - every size is a parameter

- [`src/check_seesaw_v2.py`](src/check_seesaw_v2.py)
- [`src/export_seesaw_v2.py`](src/export_seesaw_v2.py)
- [`src/render_seesaw_v2.py`](src/render_seesaw_v2.py)
- [`src/seesaw_v2.py`](src/seesaw_v2.py)

### Original README / fit-check notes

- [`README.txt`](README.txt)

### out

- [`out/check_seesaw_v2.txt`](out/check_seesaw_v2.txt)
