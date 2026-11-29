# ==============================================================================================
#  ELC275 DRONE PROJECT  -  Ethan DiMeo
#  File    : cad/08_seesaw_v2_CURRENT/src/render_seesaw_v2.py
#  Part    : 08_seesaw_v2_CURRENT
#  What    : Makes the preview pictures in renders/.
#  FUNCTIONS: actor_of(), shot(), scene()
# ==============================================================================================

# Pictures of the seesaw v2. Ethan DiMeo
# Run: python render_seesaw_v2.py RENDER_DIR
import sys, os, vtk
import cadquery as cq
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import seesaw_v2 as S

out = sys.argv[1]; os.makedirs(out, exist_ok=True)
P = S.make_all()
O = S.make_others()
BLUE, WHITE, GREY = (0.16, 0.36, 0.86), (0.80, 0.80, 0.82), (0.55, 0.55, 0.58)
COL = {"hub": BLUE, "arm_left": BLUE, "arm_right": BLUE, "upright_px": WHITE, "upright_nx": WHITE,
       "base": (0.62, 0.62, 0.60), "stop_post_l": (0.95, 0.45, 0.10), "stop_post_r": (0.95, 0.45, 0.10),
       "spacer_px": (0.9, 0.8, 0.2), "spacer_nx": (0.9, 0.8, 0.2),
       "bolt": (0.62, 0.62, 0.66), "bearings": (0.75, 0.75, 0.8), "imu": (0.80, 0.10, 0.12),
       "motors": (0.85, 0.15, 0.10), "escs": (0.12, 0.12, 0.14), "props": (0.20, 0.20, 0.22),
       "kit": (0.12, 0.48, 0.23), "motor_l": (0.85, 0.15, 0.10), "esc_l": (0.12, 0.12, 0.14), "battery": (0.83, 0.63, 0.09), "pdb": (0.1, 0.1, 0.1), "ble": (0.15, 0.25, 0.75)}
ALPHA = {"props": 0.25}
SH = dict(P); SH.update(O)
TABLE = cq.Workplane("XY").box(760, 420, 2).translate((0, 0, S.ZT - 1))
SH["table"] = TABLE; COL["table"] = (0.78, 0.70, 0.58)
MOVING = ["hub", "arm_left", "arm_right", "imu", "motors", "escs", "props", "bearings"]


def actor_of(name, solid, color, alpha=1.0, tilt=0.0, offset=(0, 0, 0)):
    s = solid.rotate((0, 0, 0), (1, 0, 0), tilt) if tilt else solid
    s = s.translate(offset)
    p = f"/tmp/_ssr_{name}_{tilt}_{offset[0]}_{offset[1]}_{offset[2]}.stl"
    cq.exporters.export(s, p, tolerance=0.05, angularTolerance=0.1)
    r = vtk.vtkSTLReader(); r.SetFileName(p)
    nm = vtk.vtkPolyDataNormals(); nm.SetInputConnection(r.GetOutputPort()); nm.SetFeatureAngle(35)
    m = vtk.vtkPolyDataMapper(); m.SetInputConnection(nm.GetOutputPort())
    a = vtk.vtkActor(); a.SetMapper(m)
    pr = a.GetProperty(); pr.SetColor(*color); pr.SetOpacity(alpha); pr.SetSpecular(0.15); pr.SetDiffuse(0.85); pr.SetAmbient(0.25)
    return a


def shot(fname, actors, pos, foc, title, zoom=1.2, up=(0, 0, 1), ortho=False, size=(1400, 950)):
    r = vtk.vtkRenderer(); r.SetBackground(0.95, 0.96, 0.99)
    for a in actors: r.AddActor(a)
    c = r.GetActiveCamera(); c.SetPosition(*pos); c.SetFocalPoint(*foc); c.SetViewUp(*up)
    if ortho: c.ParallelProjectionOn()
    r.ResetCamera(); c.Zoom(zoom)
    t = vtk.vtkTextActor(); t.SetInput(title); t.GetTextProperty().SetFontSize(20); t.GetTextProperty().SetColor(.1, .1, .1)
    t.SetPosition(15, size[1] - 35); r.AddActor2D(t)
    w = vtk.vtkRenderWindow(); w.SetOffScreenRendering(1); w.AddRenderer(r); w.SetSize(*size); w.SetMultiSamples(8); w.Render()
    g = vtk.vtkWindowToImageFilter(); g.SetInput(w); g.Update()
    pw = vtk.vtkPNGWriter(); pw.SetFileName(os.path.join(out, fname + ".png")); pw.SetInputConnection(g.GetOutputPort()); pw.Write()


def scene(names, tilt=0.0):
    acts = []
    for n in names:
        tt = tilt if n in MOVING else 0.0
        acts.append(actor_of(n, SH[n], COL[n], ALPHA.get(n, 1.0), tt))
    return acts


ALL = ["hub", "arm_left", "arm_right", "upright_px", "upright_nx", "base", "stop_post_l", "stop_post_r",
       "spacer_px", "spacer_nx", "bolt", "bearings", "imu", "motors", "escs", "props", "kit", "battery", "pdb", "ble"]

shot("1_seesaw_v2", scene(ALL + ["table"]), (520, -430, 260), (0, 0, -70),
     "Seesaw v2: 225 mm arms, ESCs strapped on top, IMU on the hub, axle 185 mm up, PIC32 kit right under the hub", zoom=1.35)
shot("2_tilted_on_stop", scene(ALL + ["table"], tilt=-30.0), (700, 40, -40), (0, 0, -70),
     "Left arm down 30 deg: it lands on the orange stop post; prop tips still 25 mm over the table", zoom=1.45)

# 3. exploded
ex = {"hub": (0, 0, 90), "arm_left": (0, 70, 90), "arm_right": (0, -70, 90), "upright_px": (90, 0, 0),
      "upright_nx": (-90, 0, 0), "base": (0, 0, -60), "stop_post_l": (0, 0, -30), "stop_post_r": (0, 0, -30),
      "spacer_px": (45, 0, 90), "spacer_nx": (-45, 0, 90), "bolt": (0, 0, 90), "bearings": (0, 0, 90), "imu": (0, 0, 120)}
acts = [actor_of(n, SH[n], COL[n], 1.0, 0.0, off) for n, off in ex.items()]
shot("3_exploded", acts, (650, -520, 330), (0, 0, -40),
     "Parts: hub, 2 arms, 2 uprights, base, 2 stop posts, 2 spacers (+ M8 x 100 bolt, 2 x 608 bearings)", zoom=1.3)

# 4. hub close-up
shot("4_hub", scene(["hub", "bearings", "imu", "bolt", "spacer_px", "spacer_nx"]), (150, -170, 150), (0, 0, -5),
     "Hub: IMU seat (X arrow along the axle), 4 cable shafts straight down, 608 pockets, arm sockets with M3 x 10 screws",
     zoom=1.0)
shot("4b_hub_bare", scene(["hub"]), (150, -170, 150), (0, 0, -5),
     "Hub without the IMU: seat with 4 pilot holes and the arrow, cable shafts beside it, counterbored arm screws", zoom=1.0)
shot("4c_hub_under", scene(["hub"]), (140, -160, -170), (0, 0, -10),
     "Hub underneath: cable shafts come out here (right above the PIC32), ballast pocket for nuts / coins", zoom=1.0)

# 5. arm close-up
shot("5_arm", scene(["arm_left", "esc_l", "motor_l"]), (210, 40, 160), (0, 130, -15),
     "Left arm: ESC strapped on top (zip-tie slots every 20 mm), wires to the hub, motor pad at 225 mm", zoom=1.6)
shot("5b_arm_under", scene(["arm_left"]), (160, 60, -170), (0, 130, -20),
     "Arm underneath: open U-channel (zip ties pass inside), stop pad, counterbored motor screw slots", zoom=1.6)

# 6. base
shot("6_base_top", scene(["base", "kit", "battery", "pdb", "ble", "stop_post_l", "stop_post_r", "upright_px", "upright_nx"]),
     (0, 0, 700), (0, 0, -170), "Base from above (+X = front = up): PIC32 kit in the middle, battery right, PDB and Bluefruit left, weight pockets in the corners",
     zoom=1.25, up=(1, 0, 0), ortho=True)
shot("6b_base", scene(["base"]), (330, -300, 220), (0, 0, -175),
     "Base: kit bay, battery bay with Velcro slots, PDB / Bluefruit posts, stop-post seats, weight pockets with tie-down slots", zoom=1.35)

# 7. side view (looking along the axle) at the stop
shot("7_side_at_stop", scene(ALL + ["table"], tilt=30.0), (900, 0, -80), (0, 0, -80),
     "From the front at +30 deg (right arm down on its stop): prop discs (see-through) clear the table", zoom=1.0,
     up=(0, 0, 1), ortho=True)

# 8. print beds
for n in ["hub", "arm_left", "upright_px", "base", "stop_post_l"]:
    key = "stop_post" if n.startswith("stop") else n
    s = SH[n] if not n.startswith("stop") else SH[n].translate((0, -S.POST_Y, 0))
    pp = S.print_pose(key, s)
    if n.startswith("arm"):
        pp = pp.rotate((0, 0, 0), (0, 0, 1), 45)
    bed = cq.Workplane("XY").box(220, 220, 1).translate((0, 0, -0.5))
    acts = [actor_of("bed220", bed, (0.35, 0.35, 0.38)), actor_of("pp_" + n, pp, BLUE)]
    shot(f"8_print_{n}", acts, (260, -260, 260), (0, 0, 20), f"{n}: as it prints on a 220 x 220 bed (no supports)", zoom=1.2)
print("renders done")
