# ==============================================================================================
#  ELC275 DRONE PROJECT  -  Ethan DiMeo
#  File    : cad/08_seesaw_v2_CURRENT/src/export_seesaw_v2.py
#  Part    : 08_seesaw_v2_CURRENT
#  What    : CadQuery model source (every size is in the PARAMETERS block at the top). Run it to
#            re-make the STL/STEP files.
# ==============================================================================================

# Export the seesaw v2: STL for printing (each part turned the way it prints), STEP for CAD. Ethan DiMeo
# Run: python export_seesaw_v2.py OUT_DIR   ->  OUT_DIR/print/*.stl, OUT_DIR/step/*.step
import sys, os
import cadquery as cq
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import seesaw_v2 as S

out = sys.argv[1] if len(sys.argv) > 1 else ".."
pdir, sdir = os.path.join(out, "print"), os.path.join(out, "step")
os.makedirs(pdir, exist_ok=True); os.makedirs(sdir, exist_ok=True)
P = S.make_all()
O = S.make_others()

prints = {
    "1_hub": ("hub", P["hub"]),
    "2_arm_left": ("arm_left", P["arm_left"]),
    "3_arm_right": ("arm_right", P["arm_right"]),
    "4_upright_x2": ("upright_px", P["upright_px"]),          # print 2 (the other one is its mirror; this one works on both sides)
    "5_base": ("base", P["base"]),
    "6_stop_post_x2": ("stop_post", P["stop_post_l"].translate((0, -S.POST_Y, 0))),
    "7_spacer_x2": ("spacer", S.make_spacer()),
    "8_bushing_x2_ONLY_if_no_608": ("bushing", S.make_bushing()),
    "9_axle_pin_ONLY_if_no_M8_bolt": ("axle_pin", S.make_axle_pin()),
}
for fname, (key, solid) in prints.items():
    pp = S.print_pose(key, solid)
    cq.exporters.export(pp, os.path.join(pdir, fname + ".stl"), tolerance=0.02, angularTolerance=0.1)
    print("stl ", fname)

for k in ["hub", "arm_left", "arm_right", "upright_px", "upright_nx", "base", "stop_post_l"]:
    cq.exporters.export(P[k], os.path.join(sdir, f"seesaw_v2_{k}.step"))
asm = cq.Assembly(name="seesaw_v2")
for k, s in P.items():
    asm.add(s, name=k)
for k in ("bolt", "bearings", "imu", "motors", "escs", "kit", "battery", "pdb", "ble"):
    asm.add(O[k], name="ref_" + k)
asm.save(os.path.join(sdir, "seesaw_v2_ASSEMBLY.step"))
print("step done")
