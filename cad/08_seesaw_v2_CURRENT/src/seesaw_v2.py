# ==============================================================================================
#  ELC275 DRONE PROJECT  -  Ethan DiMeo
#  File    : cad/08_seesaw_v2_CURRENT/src/seesaw_v2.py
#  Part    : 08_seesaw_v2_CURRENT
#  What    : CadQuery model source (every size is in the PARAMETERS block at the top). Run it to
#            re-make the STL/STEP files.
#  FUNCTIONS: post_top(), box(), cylz(), cylx(), text_xy(), text_on_px_face(), text_top_x(),
#    text_on_top(), make_hub(), arm_body(), make_arms(), upright_profile(), make_upright(),
#    make_base(), make_stop_post(), make_spacer(), make_bushing(), make_axle_pin(),
#    make_others(), make_all(), print_pose()
# ==============================================================================================

# ELC275 SEESAW v2 - one-axis test rig for the PID (backup for the demo). Ethan DiMeo, Nov 29 2026
#
# Coordinates (the whole rig, mm): origin = center of the axle.
#   X = along the axle  = the IMU's X arrow ("front")
#   Y = along the beam  = +Y is the LEFT arm (ESC 1, J12 pin 11), -Y the RIGHT arm (ESC 2, pin 12)
#   Z = up
# With the IMU's X arrow along +X, the beam angle is the IMU's ROLL: roll + = left arm up
# (same signs as the drone: imu.h, control.c).
#
# Parts (each fits a 220 x 220 bed; arms go corner to corner on a 220 bed):
#   hub        center block: 2 x 608 bearings, sockets for the arms, IMU seat on top,
#              4 cable shafts straight down, ballast pocket underneath
#   arm_left / arm_right   U-channel arms: ESC strapped on top (zip-tie slots every 20 mm),
#              motor pad at 225 mm (2212 motors: 16 and 19 mm M3 patterns), stop pad underneath
#   upright x2 A-frames that hold the M8 axle 185 mm above the table
#   base       PIC32 kit bay under the cable shafts, battery bay + Velcro slots, PDB and Bluefruit
#              posts, 4 weight pockets with tie-down slots and screw holes
#   stop_post x2   hard stops: an arm lands on them at +/-30 deg (props stay clear of the table)
#   spacer x2, bushing x2 (only if you have no 608 bearings), axle_pin (only if you have no M8 bolt)
# Hardware: M8 x 100 bolt + nut + 2 washers, 2 x 608 bearings, about 20 x M3 x 10 screws, zip ties,
#   one Velcro strap. Every M3 joint is sized for M3 x 10.

import cadquery as cq
import math

# ---------------- numbers ----------------
L = 225.0                   # axle -> motor shaft (same as the drone's motor radius)
H = 185.0                   # axle above the table
BASE_T = 6.0
ZT = -H                     # table
ZB = -H + BASE_T            # top of the base plate (-179)
STOP_DEG = 30.0

# hub
HX, HY = 30.0, 42.0         # half sizes: faces at x = +/-30 (bearings), y = +/-42 (arms)
HZ0, HZ1 = -32.0, 14.0
BRG_R, BRG_W = 22.15 / 2, 7.0   # 608: 22 x 8 x 7 (pocket 0.15 over)
BORE_R = 5.0                # clearance around the M8 bolt inside the hub (the bolt doesn't turn)
GAP = 1.5                   # hub face -> upright (a spacer on the bearing's inner ring fills it)

# arms
AW = 15.0                   # half width (30 wide)
AZ0, AZ1 = -30.0, -8.0      # bottom, top
ATOP, AWALL = 3.0, 2.4
TX = 10.0                   # tongue half width (20 x 19)
TZ0, TZ1 = -27.0, -8.0
TY0 = 16.0                  # tongue end (|y|)
CLR = 0.25                  # socket clearance
PAD_R, PAD_T = 19.0, 4.0
CH_END = L - 14.0           # the U-channel stops here (keeps the motor screw heads free)
SLOT_YS = [56.0 + 20.0 * k for k in range(8)]   # zip-tie slot pairs for the ESC and wires
STOP_PAD = (100.0, 134.0)   # closed bottom where the stop post lands (contact at about 121 mm)

# stop posts: an arm's underside lands on the post's inner edge at exactly STOP_DEG
POST_Y, POST_R = 80.0, 10.0


def post_top():
    s, c = math.sin(math.radians(STOP_DEG)), math.cos(math.radians(STOP_DEG))
    # underside line of an arm tilted down by STOP_DEG: z' = -tan(a) |y'| + AZ0 / cos(a).
    # It drops faster farther out, so it lands on the post's OUTER edge first.
    y_out = POST_Y + POST_R
    return -s / c * y_out + AZ0 / c


POST_TOP = post_top()       # about -86.6

# uprights
UX0, UX1 = HX + GAP, HX + GAP + 10.0     # 31.5 .. 41.5
UB = 17.0                   # boss radius around the axle
FOOT_Y = 85.0
AX_HOLE = 8.4 / 2

# base
BX, BY = 92.0, 105.0

# PIC32MZ EF starter kit and friends (for the bays and the pictures)
KIT_X, KIT_Y, KIT_T = 51.0, 71.5, 1.6
KIT_POST = 7.0              # under-board connectors J1 / J4 need about 5.5 mm
BAT = (34.0, 106.0, 26.0)   # Zeee 3S 2200
BAT_X0 = 48.0               # battery bay x from 48 to 82 (+x side)
PDB_C = (-66.0, 18.0)       # QWinOut PDB XT60 (36 x 50, holes 30.5 square)
BLE_C = (-66.0, -40.0)      # Bluefruit SPI Friend
PROP_R = 127.0              # 10 x 4.5 props
MOTOR_D, MOTOR_H = 28.0, 26.0
PROP_Z = AZ1 + MOTOR_H + 4.0  # prop plane (about +22)


# ---------------- helpers ----------------
def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0).translate(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))


def cylz(r, z0, z1, x=0.0, y=0.0):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))


def cylx(r, x0, x1, y=0.0, z=0.0):
    return cq.Workplane("YZ").circle(r).extrude(x1 - x0).translate((x0, y, z))


def text_xy(txt, size, depth):
    # text lying on z = 0, reading along +x, cut depth downward
    return cq.Workplane("XY").text(txt, size, -depth, halign="left", valign="center", font="Sans", kind="bold")


def text_on_px_face(txt, size, depth, x_face, y_start, z_mid):
    # on a face looking +X: reads along +Y, up = +Z, cuts into -X
    t = text_xy(txt, size, depth).rotate((0, 0, 0), (1, 1, 1), 120)
    return t.translate((x_face, y_start, z_mid))


def text_top_x(txt, size, depth, x, y, z_face):
    # on a top face, reading along +X (readable from the -Y side)
    return text_xy(txt, size, depth).translate((x, y, z_face))


def text_on_top(txt, size, depth, x, y, z_face):
    # on a top face, readable from the front (+X side): reads along +Y, up = -X
    t = text_xy(txt, size, depth).rotate((0, 0, 0), (0, 0, 1), 90)
    return t.translate((x, y, z_face))


# ---------------- hub ----------------
def make_hub():
    h = box(-HX, HX, -HY, HY, HZ0, HZ1)
    h = h.edges("|Z").chamfer(2.0)
    # axle bore and the two 608 pockets
    h = h.cut(cylx(BORE_R, -HX - 1, HX + 1))
    h = h.cut(cylx(BRG_R, HX - BRG_W, HX + 1))
    h = h.cut(cylx(BRG_R, -HX - 1, -HX + BRG_W))
    # arm sockets
    for sy in (1, -1):
        h = h.cut(box(-TX - CLR, TX + CLR, sy * (TY0 - CLR), sy * (HY + 1), TZ0 - CLR, TZ1 + CLR))
        # screws: M3 x 10 from the top, counterbored to 4 mm above the socket
        for yy in (24.0, 34.0):
            h = h.cut(cylz(3.2, TZ1 + CLR + 4.0, HZ1 + 1, 0, sy * yy))
            h = h.cut(cylz(1.7, TZ1 - 1, TZ1 + CLR + 4.0 + 0.1, 0, sy * yy))
        # cable shafts, straight down (both sides of the socket)
        for sx in (1, -1):
            sh = box(sx * 13.0, sx * 22.0, sy * 14.0, sy * 36.0, HZ0 - 1, HZ1 + 1)
            h = h.cut(sh.edges("|Z").fillet(2.0))
    # IMU seat: SparkFun 25.4 mm board, holes on a 20.32 mm square
    h = h.cut(box(-13.0, 13.0, -13.0, 13.0, HZ1 - 1.2, HZ1 + 1))
    for sx in (1, -1):
        for sy in (1, -1):
            h = h.cut(cylz(1.3, HZ1 - 10.0, HZ1, sx * 10.16, sy * 10.16))
    # arrow in the seat floor: the IMU's X arrow must point this way (+X, along the axle)
    arrow = (cq.Workplane("XY").polyline([(-8, -1.6), (3, -1.6), (3, -4.5), (9, 0), (3, 4.5), (3, 1.6), (-8, 1.6)])
             .close().extrude(-0.6).translate((0, 0, HZ1 - 1.2)))
    h = h.cut(arrow)
    h = h.cut(text_on_top("X", 6, 0.6, -2.0, -9.0, HZ1 - 1.2))
    h = h.cut(text_on_top("L", 6, 0.6, -6.0, 37.0, HZ1))
    h = h.cut(text_on_top("R", 6, 0.6, -6.0, -40.0, HZ1))
    # ballast pocket underneath (nuts / coins lower the center of mass)
    h = h.cut(box(-10.0, 10.0, -11.0, 11.0, HZ0 - 1, HZ0 + 10.0))
    return h


# ---------------- arms ----------------
def arm_body():
    # the LEFT arm (+Y). The right arm is its mirror image.
    a = box(-AW, AW, HY + CLR, CH_END, AZ0, AZ1)
    a = a.cut(box(-AW + AWALL, AW - AWALL, 50.0, CH_END - 4.0, AZ0 - 1, AZ1 - ATOP))     # U-channel, open below
    a = a.union(box(-TX, TX, TY0, 50.0, TZ0, TZ1))                                       # tongue
    for yy in (24.0, 34.0):
        a = a.cut(cylz(1.3, TZ1 - 10.0, TZ1 + 1, 0, yy))                                 # M3 pilots
    a = a.union(box(-AW + AWALL, AW - AWALL, STOP_PAD[0], STOP_PAD[1], AZ0, AZ0 + 3.0))  # stop pad
    for yy in SLOT_YS:                                                                    # zip-tie slots
        for sx in (1, -1):
            a = a.cut(box(sx * 9.3, sx * 11.5, yy - 2.3, yy + 2.3, AZ1 - ATOP - 1, AZ1 + 1))
    # motor pad
    pad = cylz(PAD_R, AZ1 - PAD_T, AZ1, 0, L)
    a = a.union(pad)
    for sx in (1, -1):                                                                    # side ribs to the channel
        a = a.union(box(sx * (AW - AWALL), sx * AW, CH_END - 4.0, L - 11.0, AZ1 - PAD_T - 4.0, AZ1))
    a = a.cut(cylz(5.5, AZ1 - PAD_T - 1, AZ1 + 1, 0, L))                                 # shaft clip
    for k in range(4):                                                                    # 16 / 19 mm slots at 45 deg
        ang = math.radians(45 + 90 * k)
        slot = box(7.6, 10.0, -1.7, 1.7, AZ1 - PAD_T - 1, AZ1 + 1).union(
            cylz(1.7, AZ1 - PAD_T - 1, AZ1 + 1, 7.6, 0)).union(cylz(1.7, AZ1 - PAD_T - 1, AZ1 + 1, 10.0, 0))
        cb = box(7.6, 10.0, -3.2, 3.2, AZ1 - PAD_T - 1, AZ1 - PAD_T + 1.5).union(
            cylz(3.2, AZ1 - PAD_T - 1, AZ1 - PAD_T + 1.5, 7.6, 0)).union(cylz(3.2, AZ1 - PAD_T - 1, AZ1 - PAD_T + 1.5, 10.0, 0))
        s = slot.union(cb).rotate((0, 0, 0), (0, 0, 1), math.degrees(ang)).translate((0, L, 0))
        a = a.cut(s)
    return a


def make_arms():
    left = arm_body()
    right = left.mirror("XZ")
    left = left.cut(text_on_px_face("L  ESC 1 = pin 11", 6.5, 0.6, AW, 62.0, -19.0))
    right = right.cut(text_on_px_face("R  ESC 2 = pin 12", 6.5, 0.6, AW, -160.0, -19.0))
    return left, right


# ---------------- uprights ----------------
def upright_profile():
    # in the YZ plane (local x = Y, local y = Z), extruded along +X later
    outer = (cq.Workplane("YZ").polyline([(-14.0, -8.0), (-FOOT_Y, ZB), (FOOT_Y, ZB), (14.0, -8.0)]).close()
             .extrude(10.0))
    boss = cq.Workplane("YZ").circle(UB).extrude(10.0)
    window = (cq.Workplane("YZ").polyline([(-7.0, -38.0), (-62.0, ZB + 25.0), (62.0, ZB + 25.0), (7.0, -38.0)]).close()
              .extrude(12.0).translate((-1, 0, 0)))
    window = window.edges("|X").fillet(5.0)
    return outer.union(boss).cut(window)


def make_upright(side):
    # side +1 = the +X upright, -1 = its mirror at -X
    u = upright_profile().translate((UX0, 0, 0))
    u = u.cut(cylx(AX_HOLE, UX0 - 1, UX1 + 1))
    for yy in (-40.0, 40.0):                                                   # locating tabs into the base
        u = u.union(box(UX0 + 2.0, UX1, yy - 8.0, yy + 8.0, ZB - 4.0, ZB))
    for yy in (-75.0, 0.0, 75.0):                                              # M3 x 10 from under the base
        u = u.cut(cylz(1.3, ZB - 5, ZB + 10.0, (UX0 + UX1) / 2, yy))
    for yy in (-70.0, 70.0):                                                   # inner fins
        fin = (cq.Workplane("XZ").polyline([(UX0, ZB), (UX0 - 14.0, ZB), (UX0, ZB + 50.0)]).close()
               .extrude(2.5, both=True).translate((0, yy, 0)))
        u = u.union(fin)
    if side < 0:
        u = u.mirror("YZ")
    return u


# ---------------- base ----------------
def make_base():
    b = box(-BX, BX, -BY, BY, ZT, ZB).edges("|Z").fillet(8.0)
    # upright tabs + screws (counterbored from below)
    for sx in (1, -1):
        for yy in (-40.0, 40.0):
            b = b.cut(box(sx * (UX0 + 1.8), sx * (UX1 + 0.2), yy - 8.3, yy + 8.3, ZB - 4.2, ZB + 1))
        for yy in (-75.0, 0.0, 75.0):
            xx = sx * (UX0 + UX1) / 2
            b = b.cut(cylz(1.7, ZT - 1, ZB + 1, xx, yy)).cut(cylz(3.2, ZT - 1, ZT + 3.0, xx, yy))
    # PIC32 kit bay (centered under the hub's cable shafts): 4 posts + 4 corner brackets
    kx, ky = KIT_X / 2 + 0.4, KIT_Y / 2 + 0.4
    for sx in (1, -1):
        for sy in (1, -1):
            b = b.union(cylz(3.5, ZB, ZB + KIT_POST, sx * (kx - 5.0), sy * (ky - 6.0)))
            b = b.union(box(sx * kx, sx * (kx + 2.4), sy * (ky - 10.0), sy * (ky + 2.4), ZB, ZB + 13.0))
            b = b.union(box(sx * (kx - 10.0), sx * (kx + 2.4), sy * ky, sy * (ky + 2.4), ZB, ZB + 13.0))
    # zip-tie slots to hold the cable bundle beside the bay
    for sy in (1, -1):
        for xx in (-14.0, -6.0, 6.0, 14.0):
            b = b.cut(box(xx - 1.1, xx + 1.1, sy * 44.0, sy * 48.6, ZT - 1, ZB + 1))
    # battery bay (+x): corner stops + Velcro slots, groove underneath so the strap lies flat
    bx0, bx1, byh = BAT_X0, BAT_X0 + BAT[0] + 0.8, BAT[1] / 2 + 0.6
    for sy in (1, -1):
        for xx in (bx0 - 2.4, bx1):
            b = b.union(box(xx, xx + 2.4, sy * (byh - 12.0), sy * (byh + 2.4), ZB, ZB + 8.0))
        b = b.union(box(bx0 - 2.4, bx1 + 2.4, sy * byh, sy * (byh + 2.4), ZB, ZB + 8.0))
    for yy in (-28.0, 28.0):
        for x0 in (bx0 - 6.5, bx1 + 2.5):
            b = b.cut(box(x0, x0 + 4.0, yy - 11.5, yy + 11.5, ZT - 1, ZB + 1))
        b = b.cut(box(bx0 - 6.5, bx1 + 6.5, yy - 11.5, yy + 11.5, ZT - 1, ZT + 1.5))
    # PDB posts (30.5 mm square) and Bluefruit posts (-x side)
    for sx in (1, -1):
        for sy in (1, -1):
            b = b.union(cylz(3.5, ZB, ZB + 6.0, PDB_C[0] + sx * 15.25, PDB_C[1] + sy * 15.25))
            b = b.cut(cylz(1.3, ZB, ZB + 6.1, PDB_C[0] + sx * 15.25, PDB_C[1] + sy * 15.25))
        b = b.union(cylz(3.0, ZB, ZB + 5.0, BLE_C[0] + sx * 8.89, BLE_C[1]))
        b = b.cut(cylz(1.05, ZB, ZB + 5.1, BLE_C[0] + sx * 8.89, BLE_C[1]))
    # stop post seats
    for sy in (1, -1):
        b = b.cut(cylz(POST_R + 0.2, ZB - 1.5, ZB + 1, 0, sy * POST_Y))
        b = b.cut(cylz(1.7, ZT - 1, ZB, 0, sy * POST_Y)).cut(cylz(3.2, ZT - 1, ZT + 3.0, 0, sy * POST_Y))
    # weight pockets in the 4 corners: tie-down slot + screw hole in each floor
    for sx in (1, -1):
        for sy in (1, -1):
            x0, x1, y0, y1 = sx * 56.0, sx * 87.0, sy * 66.0, sy * 102.0
            outer = box(x0, x1, y0, y1, ZB, ZB + 14.0)
            inner = box(x0 + sx * 2.4, x1 - sx * 2.4, y0 + sy * 2.4, y1 - sy * 2.4, ZB, ZB + 15.0)
            b = b.union(outer.cut(inner))
            b = b.cut(box(sx * 61.0, sx * 81.0, sy * 93.0, sy * 98.0, ZT - 1, ZB + 1))
            b = b.cut(cylz(2.25, ZT - 1, ZB + 1, sx * 66.0, sy * 76.0))
    b = b.cut(text_top_x("LEFT  ESC 1", 6, 0.6, -24.0, 59.0, ZB))
    b = b.cut(text_top_x("RIGHT  ESC 2", 6, 0.6, -26.0, -59.0, ZB))
    b = b.cut(text_top_x("SEESAW v2", 6, 0.6, -87.0, 52.0, ZB))
    return b


# ---------------- small parts ----------------
def make_stop_post():
    h = POST_TOP - (ZB - 1.5)
    p = cylz(POST_R, 0, h).cut(cylz(7.0, h - 2.0, h + 1))          # cup for a foam / rubber pad
    p = p.cut(cylz(1.3, -1, 10.0))
    return p.translate((0, 0, ZB - 1.5))                             # (assembly z; posts at y = +/-POST_Y)


def make_spacer():
    return cylx(5.75, 0, GAP).cut(cylx(4.2, -1, GAP + 1))


def make_bushing():
    return cylx(11.0, 0, BRG_W).cut(cylx(4.15, -1, BRG_W + 1))


def make_axle_pin():
    # printed stand-in for the M8 bolt: D-shaped, head at -X, cotter-pin hole at +X
    length = 2 * UX1 + 8.0
    shaft = cylx(3.95, -UX1, -UX1 + length).cut(box(-UX1 - 1, -UX1 + length + 1, -10, 10, -10, -3.3))
    head = cylx(8.0, -UX1 - 4.0, -UX1).cut(box(-UX1 - 5, -UX1 + 1, -10, 10, -10, -3.3))
    return shaft.union(head).cut(cylz(1.0, -10, 10, UX1 + 4.0, 0))


# ---------------- stand-ins for the pictures and the fit check ----------------
def make_others():
    o = {}
    o["bolt"] = cylx(4.0, -UX1 - 1.6, UX1 + 9.0).union(cylx(6.5, -UX1 - 7.0, -UX1 - 1.6)).union(
        cylx(7.5, UX1 + 1.6, UX1 + 8.1).cut(cylx(4.0, UX1, UX1 + 9)))
    o["bearings"] = (cylx(11.0, HX - BRG_W, HX).cut(cylx(4.0, HX - 8, HX + 1))
                     .union(cylx(11.0, -HX, -HX + BRG_W).cut(cylx(4.0, -HX - 1, -HX + 8))))
    o["imu"] = box(-12.7, 12.7, -12.7, 12.7, HZ1 - 1.2, HZ1 + 0.4).union(box(-1.5, 1.5, -1.25, 1.25, HZ1 + 0.4, HZ1 + 1.3))
    mot, esc, prop = [], [], []
    for sy in (1, -1):
        mot.append(cylz(MOTOR_D / 2, AZ1, AZ1 + MOTOR_H, 0, sy * L).union(cylz(2.5, AZ1 + MOTOR_H, AZ1 + MOTOR_H + 14, 0, sy * L)))
        esc.append(box(-12.5, 12.5, sy * 60.0, sy * 110.0, AZ1, AZ1 + 10.0))
        prop.append(cylz(PROP_R, PROP_Z - 4.0, PROP_Z + 4.0, 0, sy * L))
    o["motors"] = mot[0].union(mot[1])
    o["escs"] = esc[0].union(esc[1])
    o["props"] = prop[0].union(prop[1])
    o["motor_l"], o["esc_l"] = mot[0], esc[0]
    kz = ZB + KIT_POST
    o["kit"] = (box(-KIT_X / 2, KIT_X / 2, -KIT_Y / 2, KIT_Y / 2, kz, kz + KIT_T)
                .union(box(KIT_X / 2 - 6.0, KIT_X / 2 - 1.0, -25.4, 25.4, kz + KIT_T, kz + KIT_T + 8.5)))
    o["battery"] = box(BAT_X0 + 0.4, BAT_X0 + 0.4 + BAT[0], -BAT[1] / 2, BAT[1] / 2, ZB, ZB + BAT[2])
    o["pdb"] = box(PDB_C[0] - 18.0, PDB_C[0] + 18.0, PDB_C[1] - 25.0, PDB_C[1] + 25.0, ZB + 6.0, ZB + 7.6)
    o["ble"] = box(BLE_C[0] - 11.43, BLE_C[0] + 11.43, BLE_C[1] - 12.7, BLE_C[1] + 12.7, ZB + 5.0, ZB + 6.6)
    return o


def make_all():
    left, right = make_arms()
    P = {"hub": make_hub(), "arm_left": left, "arm_right": right,
         "upright_px": make_upright(1), "upright_nx": make_upright(-1), "base": make_base()}
    post = make_stop_post()
    P["stop_post_l"] = post.translate((0, POST_Y, 0))
    P["stop_post_r"] = post.translate((0, -POST_Y, 0))
    P["spacer_px"] = make_spacer().translate((HX, 0, 0))
    P["spacer_nx"] = make_spacer().translate((-HX - GAP, 0, 0))
    return P


BEAM = ["hub", "arm_left", "arm_right"]


def print_pose(name, s):
    """Each part turned the way it prints (flat face on the bed, z = 0 = bed)."""
    if name == "hub":                      # X up: both bearing pockets come out round
        s = s.rotate((0, 0, 0), (0, 1, 0), -90)
    elif name.startswith("arm"):           # upside down: the U-channel opens upward
        s = s.rotate((0, 0, 0), (1, 0, 0), 180)
        if name == "arm_right":
            s = s.rotate((0, 0, 0), (0, 0, 1), 180)
    elif name == "upright_px":             # lying on its outer face, fins up
        s = s.rotate((0, 0, 0), (0, 1, 0), 90)
    elif name == "upright_nx":
        s = s.rotate((0, 0, 0), (0, 1, 0), -90)
    elif name in ("spacer", "bushing"):
        s = s.rotate((0, 0, 0), (0, 1, 0), -90)
    elif name == "axle_pin":               # on its flat
        pass
    bb = s.val().BoundingBox()
    return s.translate((-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))
