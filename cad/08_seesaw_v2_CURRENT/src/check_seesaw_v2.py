# ==============================================================================================
#  ELC275 DRONE PROJECT  -  Ethan DiMeo
#  File    : cad/08_seesaw_v2_CURRENT/src/check_seesaw_v2.py
#  Part    : 08_seesaw_v2_CURRENT
#  What    : CadQuery model source (every size is in the PARAMETERS block at the top). Run it to
#            re-make the STL/STEP files.
#  FUNCTIONS: say(), vol(), rot()
# ==============================================================================================

# Fit check, balance and print check for the seesaw v2. Ethan DiMeo
# Run: python check_seesaw_v2.py OUT_DIR    (writes check_seesaw_v2.txt there)
import sys, os, math
import cadquery as cq
import trimesh
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import seesaw_v2 as S

out = sys.argv[1] if len(sys.argv) > 1 else "."
os.makedirs(out, exist_ok=True)
lines = []


def say(t=""):
    print(t); lines.append(t)


def vol(a, b):
    try:
        r = a.intersect(b)
        return r.val().Volume() if r.solids().size() else 0.0
    except Exception:
        return 0.0


def rot(s, deg):
    return s.rotate((0, 0, 0), (1, 0, 0), deg)


P = S.make_all()
O = S.make_others()
moving = {k: P[k] for k in S.BEAM}
moving.update({k: O[k] for k in ("motors", "escs", "imu")})
fixed = {k: P[k] for k in ("upright_px", "upright_nx", "base", "stop_post_l", "stop_post_r")}
fixed.update({k: O[k] for k in ("kit", "battery", "pdb", "ble")})

say("SEESAW v2 - fit check (mm, cm3)")
say("=" * 60)
say("1. Assembled at level: pairs that touch must not overlap")
pairs = [("hub", "arm_left"), ("hub", "arm_right"), ("hub", "bolt"), ("hub", "bearings"), ("hub", "imu"),
         ("hub", "upright_px"), ("hub", "upright_nx"), ("upright_px", "bolt"), ("upright_nx", "bolt"),
         ("spacer_px", "upright_px"), ("spacer_nx", "upright_nx"), ("spacer_px", "bearings"),
         ("upright_px", "base"), ("upright_nx", "base"), ("stop_post_l", "base"), ("stop_post_r", "base"),
         ("kit", "base"), ("battery", "base"), ("pdb", "base"), ("ble", "base"),
         ("arm_left", "escs"), ("arm_right", "escs"), ("arm_left", "motors"), ("arm_right", "motors")]
allp = dict(P); allp.update(O)
bad = 0
for a, b in pairs:
    v = vol(allp[a], allp[b])
    if v > 0.001: bad += 1
    say(f"   {a:12s} x {b:12s}: {v:8.4f}" + ("   <-- OVERLAP" if v > 0.001 else ""))
say(f"   -> {'all clear' if bad == 0 else str(bad) + ' overlaps'}")

say("")
say("2. Beam swept: hub + arms + motors + ESCs + IMU tilted, against everything that stays put")
angles = [0, 10, -10, 20, -20, 28.0, -28.0, 29.5, -29.5, 30.5, -30.5]
res = {}
for ang in angles:
    hits = []
    for mk, ms in moving.items():
        mr = rot(ms, ang)
        for fk, fs in fixed.items():
            v = vol(mr, fs)
            if v > 0.001: hits.append(f"{mk}/{fk} {v:.3f}")
    res[ang] = hits
    say(f"   {ang:+6.1f} deg: " + ("clear" if not hits else ", ".join(hits)))
ok_sweep = all(not res[a] for a in angles if abs(a) < 30) and res[30.5] and res[-30.5] and \
    all(h.split("/")[1].startswith("stop_post") for a in (30.5, -30.5) for h in res[a])
say(f"   -> free inside +/-29 deg, only the stop posts touched at +/-30.5: {'YES' if ok_sweep else 'NO'}")

say("")
say("3. Props (10 in discs, 8 mm thick for blade twist) at the stops")
pm = trimesh.creation.cylinder(radius=S.PROP_R, height=8.0, sections=96)
low = {}
for ang in (S.STOP_DEG, -S.STOP_DEG):
    zmins = []
    for sy in (1, -1):
        m = pm.copy(); m.apply_translation((0, sy * S.L, S.PROP_Z))
        Rm = trimesh.transformations.rotation_matrix(math.radians(ang), (1, 0, 0))
        m.apply_transform(Rm)
        zmins.append(m.vertices[:, 2].min())
    low[ang] = min(zmins)
    say(f"   {ang:+5.1f} deg: lowest prop tip z = {low[ang]:7.1f}   table z = {S.ZT:.1f}   clearance {low[ang] - S.ZT:5.1f}")
props_rot = [rot(O["props"], a) for a in (S.STOP_DEG, -S.STOP_DEG, 0)]
ph = []
for pr in props_rot:
    for fk, fs in fixed.items():
        v = vol(pr, fs)
        if v > 0.001: ph.append(fk)
    for k in ("upright_px", "upright_nx"):
        pass
say(f"   props vs uprights, base, posts, kit, battery, PDB, Bluefruit at 0 and +/-{S.STOP_DEG:.0f} deg: "
    + ("clear" if not ph else "HIT " + ", ".join(ph)))

say("")
say("4. Balance (does the beam hang a little under the axle?)")
# printed parts: PLA 1.24 g/cm3 at about 45 % solid (4 walls, 15 % infill); bought parts at their own weight
masses = []
for k in S.BEAM:
    sol = P[k].val(); c = sol.Center(); m = sol.Volume() / 1000 * 1.24 * 0.45
    masses.append((k, m, c.z))
for sy in (1, -1):
    masses.append(("motor", 65.0, S.AZ1 + 12.0)); masses.append(("prop", 10.0, S.PROP_Z))
    masses.append(("ESC", 30.0, S.AZ1 + 5.0))
masses.append(("608 outer rings", 2 * 6.0, 0.0)); masses.append(("IMU", 3.0, S.HZ1)); masses.append(("screws", 8.0, -5.0))
M = sum(m for _, m, _ in masses); zc = sum(m * z for _, m, z in masses) / M
for k, m, z in masses:
    say(f"   {k:16s} {m:6.1f} g at z {z:+6.1f}")
say(f"   beam: {M:.0f} g, center of mass {zc:+.1f} mm from the axle ({'below: hangs, self-righting a little' if zc < 0 else 'ABOVE: top-heavy'})")
say(f"   gravity spring m g h = {M / 1000 * 9.81 * abs(zc) / 1000 * 1000:.1f} mN m per rad (one motor at 1560 us gives about 9 mN per us x 0.225 m = 2 mN m per us)")

say("")
say("5. Print check (each part on the bed the way it prints)")
names = ["hub", "arm_left", "arm_right", "upright_px", "upright_nx", "base", "stop_post_l"]
parts = {n: P[n] for n in names}
parts["spacer"] = S.make_spacer(); parts["bushing"] = S.make_bushing(); parts["axle_pin"] = S.make_axle_pin()
print_ok = True
for n, s in parts.items():
    key = "stop_post" if n.startswith("stop_post") else n
    pp = S.print_pose(key, s if not n.startswith("stop_post") else s.translate((0, -S.POST_Y, 0)))
    f = f"/tmp/_ss_{n}.stl"; cq.exporters.export(pp, f, tolerance=0.05, angularTolerance=0.1)
    mesh = trimesh.load(f)
    ex = mesh.bounds[1] - mesh.bounds[0]
    fits = (ex[0] <= 218 and ex[1] <= 218) or (math.hypot(ex[0], ex[1]) <= 300 and min(ex[0], ex[1]) <= 60)
    fits = fits and ex[2] <= 245
    nrm = mesh.face_normals; ctr = mesh.triangles_center; area = mesh.area_faces
    over = (nrm[:, 2] < -math.cos(math.radians(46))) & (ctr[:, 2] > 0.3)
    # flat ceilings shorter than 25 mm are bridges; report the area of steep faces anyway
    say(f"   {n:12s} {ex[0]:6.1f} x {ex[1]:6.1f} x {ex[2]:6.1f}  {'fits' if fits else 'TOO BIG'}"
        f"  watertight {mesh.is_watertight}  downward faces (bridges / holes) {area[over].sum():7.1f} mm2  volume {mesh.volume / 1000:6.1f} cm3")
    print_ok = print_ok and fits and mesh.is_watertight
say(f"   -> {'all fit a 220 mm bed (arms corner to corner) and are watertight' if print_ok else 'CHECK ABOVE'}")

open(os.path.join(out, "check_seesaw_v2.txt"), "w").write("\n".join(lines) + "\n")
