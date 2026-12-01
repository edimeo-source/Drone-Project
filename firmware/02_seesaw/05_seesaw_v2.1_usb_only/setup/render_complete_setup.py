# Seesaw v2.1 (USB only): the whole rig assembled and wired, with labels. Ethan DiMeo
# v2.1: no Bluefruit, no PDB: the battery feeds both ESCs through a plug-in Y lead.
# Run: python3 render_complete.py OUT_DIR
import sys, os, math, vtk
import cadquery as cq
sys.path.insert(0, "/home/claude/drone-project/cad/08_seesaw_v2_CURRENT/src")
import seesaw_v2 as S
from PIL import Image, ImageDraw, ImageFont

OUT = sys.argv[1]
os.makedirs(OUT, exist_ok=True)
P = S.make_all()
O = S.make_others()

# ---------------- colours (0..1) ----------------
C = {
    "print":   (0.30, 0.55, 0.95),   # hub + arms (printed)
    "upright": (0.84, 0.84, 0.87),
    "base":    (0.60, 0.61, 0.63),
    "post":    (0.95, 0.47, 0.10),
    "spacer":  (0.92, 0.80, 0.20),
    "steel":   (0.62, 0.63, 0.68),
    "motor":   (0.82, 0.16, 0.14),
    "esc":     (0.12, 0.12, 0.14),
    "prop":    (0.18, 0.18, 0.20),
    "imu":     (0.88, 0.22, 0.40),
    "kit":     (0.10, 0.52, 0.27),
    "header":  (0.08, 0.08, 0.08),
    "battery": (0.95, 0.74, 0.10),
    "pdb":     (0.30, 0.30, 0.32),
    "ble":     (0.10, 0.20, 0.62),
    "usb":     (0.55, 0.55, 0.58),
    "table":   (0.80, 0.73, 0.62),
}
W_RED, W_BLK = (0.85, 0.08, 0.08), (0.07, 0.07, 0.07)
W_ORG, W_BRN = (1.00, 0.55, 0.05), (0.45, 0.25, 0.10)
J = [(0.85, 0.08, 0.08), (0.07, 0.07, 0.07), (0.98, 0.85, 0.10), (0.10, 0.70, 0.25), (0.15, 0.45, 0.95), (0.96, 0.96, 0.96)]
#     3V3/VIN red        GND black          SCK yellow          MOSI green          MISO blue           CS white

actors = []
NAMED = {}


def solid_actor(name, solid, color, alpha=1.0):
    p = f"/tmp/ssfull/_{name}.stl"
    cq.exporters.export(solid, p, tolerance=0.05, angularTolerance=0.1)
    r = vtk.vtkSTLReader(); r.SetFileName(p)
    nm = vtk.vtkPolyDataNormals(); nm.SetInputConnection(r.GetOutputPort()); nm.SetFeatureAngle(35)
    m = vtk.vtkPolyDataMapper(); m.SetInputConnection(nm.GetOutputPort())
    a = vtk.vtkActor(); a.SetMapper(m)
    pr = a.GetProperty(); pr.SetColor(*color); pr.SetOpacity(alpha)
    pr.SetSpecular(0.2); pr.SetSpecularPower(20); pr.SetDiffuse(0.85); pr.SetAmbient(0.25)
    actors.append(a); NAMED[name] = a


def wire(points, color, r=1.15):
    pts = vtk.vtkPoints()
    for p in points:
        pts.InsertNextPoint(*p)
    sp = vtk.vtkParametricSpline(); sp.SetPoints(pts)
    src = vtk.vtkParametricFunctionSource(); src.SetParametricFunction(sp); src.SetUResolution(240)
    tf = vtk.vtkTubeFilter(); tf.SetInputConnection(src.GetOutputPort()); tf.SetRadius(r); tf.SetNumberOfSides(14); tf.CappingOn()
    m = vtk.vtkPolyDataMapper(); m.SetInputConnection(tf.GetOutputPort())
    a = vtk.vtkActor(); a.SetMapper(m)
    pr = a.GetProperty(); pr.SetColor(*color); pr.SetSpecular(0.3); pr.SetSpecularPower(25); pr.SetDiffuse(0.8); pr.SetAmbient(0.3)
    actors.append(a)


# ---------------- solids ----------------
solid_actor("hub", P["hub"], C["print"])
solid_actor("arm_l", P["arm_left"], C["print"])
solid_actor("arm_r", P["arm_right"], C["print"])
solid_actor("up_p", P["upright_px"], C["upright"])
solid_actor("up_n", P["upright_nx"], C["upright"])
solid_actor("base", P["base"], C["base"])
solid_actor("post_l", P["stop_post_l"], C["post"])
solid_actor("post_r", P["stop_post_r"], C["post"])
solid_actor("sp_p", P["spacer_px"], C["spacer"])
solid_actor("sp_n", P["spacer_nx"], C["spacer"])
solid_actor("bolt", O["bolt"], C["steel"])
solid_actor("brg", O["bearings"], C["steel"])
solid_actor("imu", O["imu"], C["imu"])
solid_actor("motors", O["motors"], C["motor"])
solid_actor("escs", O["escs"], C["esc"])
solid_actor("props", O["props"], C["prop"], 0.28)
kz = S.ZB + S.KIT_POST
board = S.box(-S.KIT_X / 2, S.KIT_X / 2, -S.KIT_Y / 2, S.KIT_Y / 2, kz, kz + S.KIT_T)
header = S.box(S.KIT_X / 2 - 6.0, S.KIT_X / 2 - 1.0, -25.4, 25.4, kz + S.KIT_T, kz + S.KIT_T + 8.5)
solid_actor("kit", board, C["kit"])
solid_actor("hdr", header, C["header"])
solid_actor("bat", O["battery"], C["battery"])
YL = (-46.0, 40.0, S.ZB + 4.0)                 # the Y lead's connector block, on the base floor
ylead = cq.Workplane("XY").box(16, 10, 8).translate(YL)
solid_actor("ylead", ylead, C["esc"])
table = cq.Workplane("XY").box(330, 470, 2).translate((-35, 0, S.ZT - 1))
solid_actor("table", table, C["table"])

# ---------------- wires ----------------
HDR_Z = kz + S.KIT_T + 8.5 + 0.5          # top of J12


def pin(n):
    idx = math.ceil(n / 2)
    y = 25.4 - (idx - 0.5) * 2.54
    x = S.KIT_X / 2 - 4.77 if n % 2 else S.KIT_X / 2 - 2.23
    return (x, y)


PDB = S.PDB_C
for s in (1, -1):                         # s = +1 left arm (ESC 1), -1 right arm (ESC 2)
    # motor phase wires: ESC outer end -> motor (3 wires)
    for k, dx in enumerate((-4.0, 0.0, 4.0)):
        wire([(dx, s * 110, -4), (dx * 1.2, s * 150, -5), (dx * 1.5, s * 190, -5), (dx * 2.5, s * 208, -2)], (0.15, 0.15, 0.17), 1.0)
    # battery power: ESC inner end -> -x cable shaft -> PDB (red + black)
    pad_y = PDB[1] + s * 12.0
    for col, o in ((W_RED, -1.6), (W_BLK, 1.6)):
        wire([(-6 + o, s * 61, -4), (-10 + o, s * 50, 2), (-17.5 + o, s * 38, 13), (-17.5 + o, s * 27, 17),
              (-17.5 + o, s * 25, 6), (-17.5 + o, s * 25, -20), (-17.5 + o, s * 25, -36), (-26 + o, s * 23, -80),
              (-40 + o, 40 + s * 10, -140), (-46 + o, 40 + s * 4, -165), (-46 + o, 40 + s * 2, YL[2] + 4)], col, 1.5)
    # signal + ground: ESC inner end -> +x cable shaft -> J12 (orange signal, brown ground)
    sig, gnd = (11, 14) if s == 1 else (12, 20)
    for col, o, n in ((W_ORG, -1.4, sig), (W_BRN, 1.4, gnd)):
        px, py = pin(n)
        wire([(6 + o, s * 61, -4), (10 + o, s * 50, 2), (17.5 + o, s * 38, 13), (17.5 + o, s * 27, 17),
              (17.5 + o, s * 25, 6), (17.5 + o, s * 25, -20), (17.5 + o, s * 25, -36), (19 + o, s * 22, -90),
              (px, py + s * 6, -150), (px, py, HDR_Z + 3), (px, py, HDR_Z)], col, 1.05)

# IMU: 6 jumpers from the board edge, down the +x / -y shaft, to J12
imu_pins = [1, 6, 23, 37, 7, 16]          # 3V3, GND, SCK, MOSI, MISO, CS
for k, n in enumerate(imu_pins):
    yk = -6.35 + k * 2.54
    px, py = pin(n)
    off = (k - 2.5) * 1.7
    wire([(11.5, yk, 15.0), (15, yk * 0.6 - 10, 19), (17.5 + off * 0.3, -24 + off, 14), (17.5 + off * 0.3, -24 + off, -10),
          (17.5 + off * 0.3, -24 + off, -36), (22 + off * 0.4, -16 + off, -95), (px - 1, py - 4, -150), (px, py, HDR_Z + 3), (px, py, HDR_Z)],
         J[k], 0.9)

# battery -> Y lead (red + black)
for col, o in ((W_RED, -2.0), (W_BLK, 2.0)):
    wire([(66 + o, 53.5, -160), (60 + o, 62, -158), (20 + o, 62, -160), (-25 + o, 56, -163), (-38 + o, 46, -168), (-44 + o, 40, YL[2] + 4)], col, 1.9)

# USB cable: kit -> laptop (off the table edge)
wire([(-25, -10, -169), (-60, -12, -176), (-110, -16, -182), (-160, -20, -184.5), (-198, -22, -190), (-206, -24, -230)], C["usb"], 2.4)

# ---------------- render + labels ----------------
FB = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 25)
FR = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 21)
FT = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 36)
FS = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 23)


def rgb(c):
    return tuple(int(255 * v) for v in c)


LEG = [([W_RED, W_BLK], "Battery power: battery -> plug-in Y lead -> each ESC (no PDB, no relay)"),
       ([W_ORG, W_BRN], "ESC signal + ground -> J12 (11 + 14, 12 + 20); the ESC's red 5 V wire is not used"),
       ([(0.15, 0.15, 0.17)] * 3, "Motor wires: 3 per motor, ESC -> motor"),
       (J, "IMU jumpers: 3V3 red, GND black, SCK yellow, MOSI green, MISO blue, CS white"),
       ([C["usb"]], "USB: laptop -> PIC32 + IMU power and the Seesaw Tuner (plug in first, then the battery)")]


def make_image(fname, campos, focal, bounds, zoom, labels, title, subtitle, RW=1800, RH=1250, hide=()):
    ren = vtk.vtkRenderer(); ren.SetBackground(1.0, 1.0, 1.0)
    for a in actors:
        if not any(a is NAMED.get(h) for h in hide):
            ren.AddActor(a)
    cam = ren.GetActiveCamera()
    cam.SetPosition(*campos); cam.SetFocalPoint(*focal); cam.SetViewUp(0, 0, 1)
    ren.ResetCamera(*bounds); cam.Zoom(zoom)
    lk = vtk.vtkLightKit(); lk.AddLightsToRenderer(ren)
    win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.AddRenderer(ren); win.SetSize(RW, RH); win.SetMultiSamples(8)
    win.Render()
    g = vtk.vtkWindowToImageFilter(); g.SetInput(win); g.Update()
    tmp = "/tmp/ssfull/_shot.png"
    pw = vtk.vtkPNGWriter(); pw.SetFileName(tmp); pw.SetInputConnection(g.GetOutputPort()); pw.Write()
    img = Image.open(tmp).convert("RGB")
    # crop to the drawing (+ padding) so there is no empty band
    bg = Image.new("RGB", img.size, (255, 255, 255))
    from PIL import ImageChops
    bb = ImageChops.difference(img, bg).getbbox()
    pad = 40
    x0, y0 = max(bb[0] - pad, 0), max(bb[1] - pad, 0)
    x1, y1 = min(bb[2] + pad, RW), min(bb[3] + pad, RH)
    img = img.crop((x0, y0, x1, y1))
    mw, mh = img.size

    def to_px(p):
        ren.SetWorldPoint(p[0], p[1], p[2], 1.0); ren.WorldToDisplay()
        x, y, _ = ren.GetDisplayPoint()
        return x - x0, (RH - y) - y0

    ML = MR = 560
    MT, MB = 130, 260
    n_side = max(len(labels) // 2 + 1, 1)
    mh_eff = max(mh, n_side * 68 + 40)
    CW, CH = ML + mw + MR, MT + mh_eff + MB
    canvas = Image.new("RGB", (CW, CH), (255, 255, 255))
    oy = MT + (mh_eff - mh) // 2
    canvas.paste(img, (ML, oy))
    d = ImageDraw.Draw(canvas)
    items = []
    for xyz, t, dt, col in labels:
        x, y = to_px(xyz)
        items.append([x + ML, y + oy, t, dt, col])
    cx = ML + mw / 2
    left = sorted([i for i in items if i[0] < cx], key=lambda i: i[1])
    right = sorted([i for i in items if i[0] >= cx], key=lambda i: i[1])
    GAP = 68

    def place(group):
        ys = [i[1] for i in group]
        for k in range(1, len(ys)):
            ys[k] = max(ys[k], ys[k - 1] + GAP)
        lim = MT + mh_eff - 20
        if ys and ys[-1] > lim:
            ys[-1] = lim
            for k in range(len(ys) - 2, -1, -1):
                ys[k] = min(ys[k], ys[k + 1] - GAP)
        if ys and ys[0] < MT:
            sh = MT - ys[0]
            ys = [y + sh for y in ys]
        return ys

    for side, group in (("L", left), ("R", right)):
        for it, ly in zip(group, place(group)):
            ax, ay, t, dt, col = it
            if side == "L":
                tx = 40
                lx = tx + 30 + max(d.textlength(t, font=FB), d.textlength(dt, font=FR)) + 14
            else:
                tx = CW - MR + 40
                lx = tx - 14
            d.line([(lx, ly + 4), (ax, ay)], fill=(90, 90, 95), width=2)
            d.ellipse([ax - 6, ay - 6, ax + 6, ay + 6], fill=rgb(col), outline=(40, 40, 40), width=2)
            d.rectangle([tx, ly - 10, tx + 20, ly + 10], fill=rgb(col), outline=(40, 40, 40), width=1)
            d.text((tx + 30, ly - 17), t, font=FB, fill=(25, 25, 28))
            d.text((tx + 30, ly + 12), dt, font=FR, fill=(85, 85, 90))
    d.text((40, 30), title, font=FT, fill=(20, 20, 24))
    d.text((40, 78), subtitle, font=FS, fill=(90, 90, 95))
    ly0 = MT + mh_eff + 30
    d.text((40, ly0), "Wires", font=FB, fill=(25, 25, 28))
    for k, (cols, txt) in enumerate(LEG):
        yy = ly0 + 44 + k * 36
        for j, c in enumerate(cols):
            d.rectangle([40 + j * 22, yy, 58 + j * 22, yy + 18], fill=rgb(c), outline=(40, 40, 40), width=1)
        d.text((40 + 6 * 22 + 14, yy - 3), txt, font=FR, fill=(50, 50, 55))
    canvas.save(os.path.join(OUT, fname))
    print("saved", fname, CW, CH)


MAIN = [
    ((0, 0, 15.5), "IMU (LSM6DSO)", "on the hub seat, X arrow to the front", C["imu"]),
    ((-30, 22, 2), "Hub", "2 x 608 bearings on the axle", C["print"]),
    ((-48.5, 0, 0), "M8 x 100 axle bolt", "clamped, does not turn", C["steel"]),
    ((0, 225, 4), "Motor 1 (left arm)", "2212 920KV, CW or CCW", C["motor"]),
    ((0, -225, 4), "Motor 2 (right arm)", "the other spin direction", C["motor"]),
    ((-12.5, 88, 1), "ESC 1", "signal to J12 pin 11", C["esc"]),
    ((-12.5, -88, 1), "ESC 2", "signal to J12 pin 12", C["esc"]),
    ((-95, 300, 22), "Prop 1", "10 x 4.5, blows air down", C["prop"]),
    ((-95, -300, 22), "Prop 2", "10 x 4.5, blows air down", C["prop"]),
    ((-9, 80, -110), "Stop post (left)", "catches the beam at 30 deg", C["post"]),
    ((-9, -80, -110), "Stop post (right)", "catches the beam at 30 deg", C["post"]),
    ((-41.5, -55, -130), "Upright", "x2, screwed to the base", C["upright"]),
    ((-60, -96, -179), "Base", "weights or ties in the 4 corners", C["base"]),
    ((-20, 25, -170.4), "PIC32MZ EF starter kit", "J12 header at the far edge", C["kit"]),
    ((22, 0, HDR_Z), "J12 header", "every wire plugs in here", C["header"]),
    ((66, 8, -153), "3S 2200 mAh battery", "Velcro strap", C["battery"]),
    (YL, "Y lead (plug-in)", "battery -> both ESCs, no PDB", C["esc"]),
    ((-160, -20, -184.5), "USB to the laptop", "PIC32 + IMU power, Seesaw Tuner", C["usb"]),
]
make_image("1_seesaw_v21_complete_setup.png", (-650, -330, 230), (0, 0, -80), (-110, 110, -355, 355, -186, 40), 1.22, MAIN,
           "Seesaw v2.1: complete setup (USB only)",
           "Seen from behind: the left arm (ESC 1) is on the left. No Bluetooth, no PDB, no relay. ELC275, Ethan DiMeo, Dec 1 2026")

BASE = [
    ((-20, 25, -170.4), "PIC32MZ EF starter kit", "on 4 posts in the kit bay", C["kit"]),
    ((22, -20, HDR_Z), "J12 header", "every wire plugs in here", C["header"]),
    ((66, 8, -153), "3S 2200 mAh battery", "Velcro strap through the base", C["battery"]),
    (YL, "Y lead (plug-in)", "battery in, one lead to each ESC", C["esc"]),
    ((-17.5, 25, -36), "ESC 1 power (red + black)", "down the hub's cable shaft to the Y lead", W_RED),
    ((17.5, 25, -36), "ESC 1 signal + ground", "orange to pin 11, brown to pin 14", W_ORG),
    ((17.5, -25, -36), "ESC 2 signal + ground", "orange to pin 12, brown to pin 20", W_ORG),
    ((18.5, -23, -60), "IMU jumpers (6)", "to J12 pins 1, 6, 23, 37, 7, 16", J[3]),
    ((20, 62, -160), "Battery leads", "battery -> Y lead", W_RED),
    ((-110, -16, -182), "USB to the laptop", "PIC32 + IMU power, Seesaw Tuner", C["usb"]),
    ((-71, -84, -165), "Weight pocket", "x4: coins, bolts or sand, or tie it down", C["base"]),
]
make_image("2_seesaw_v21_base_wiring_closeup.png", (-330, -250, 160), (0, 0, -140), (-100, 100, -110, 110, -186, 20), 1.15, BASE,
           "Seesaw v2.1: base and wiring close-up (USB only)",
           "Wires from the arms drop through the hub's 4 cable shafts to the Y lead and the J12 header (props hidden)",
           hide=("props", "table"))
