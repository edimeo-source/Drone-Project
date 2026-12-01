import sys, os
out = sys.argv[1]
F = 'font-family="DejaVu Sans, Arial, sans-serif"'


def T(x, y, s, kind="ts", anchor="middle", color=None):
    size = 14 if kind == "th" else 12
    weight = 'font-weight="bold"' if kind == "th" else ''
    col = color or ("#2C2C2A" if kind == "th" else "#5F5E5A")
    return (f'<text x="{x}" y="{y}" {F} font-size="{size}" {weight} fill="{col}" '
            f'text-anchor="{anchor}" dominant-baseline="central">{s}</text>')


RAMP = {"gray": ("#F1EFE8", "#5F5E5A", "#444441", "#5F5E5A"),
        "teal": ("#E1F5EE", "#0F6E56", "#085041", "#0F6E56"),
        "coral": ("#FAECE7", "#993C1D", "#712B13", "#993C1D")}


def R(x, y, w, h, ramp, rx=8):
    f, s, _, _ = RAMP[ramp]
    return f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" fill="{f}" stroke="{s}" stroke-width="0.8"/>'


def box(x, y, w, h, ramp, lines):
    _, _, c1, c2 = RAMP[ramp]
    o = [R(x, y, w, h, ramp)]
    for i, (k, s) in enumerate(lines):
        o.append(T(x + w / 2, y + 18 + 18 * i, s, k, color=c1 if k == "th" else c2))
    return "".join(o)


DEFS = ('<defs><marker id="a" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" '
        'orient="auto-start-reverse"><path d="M2 1L8 5L2 9" fill="none" stroke="context-stroke" '
        'stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round"/></marker></defs>')


def svg(w, h, body, title):
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">'
            f'<title>{title}</title>{DEFS}<rect width="{w}" height="{h}" fill="#FFFFFF"/>{body}</svg>')


def arrow(x1, y1, x2, y2, color):
    # explicit arrowhead (rsvg does not support context-stroke)
    import math
    a = math.atan2(y2 - y1, x2 - x1)
    l = 7
    p1 = (x2 - l * math.cos(a - 0.5), y2 - l * math.sin(a - 0.5))
    p2 = (x2 - l * math.cos(a + 0.5), y2 - l * math.sin(a + 0.5))
    return (f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{color}" stroke-width="1.5"/>'
            f'<polyline points="{p1[0]:.1f},{p1[1]:.1f} {x2},{y2} {p2[0]:.1f},{p2[1]:.1f}" fill="none" '
            f'stroke="{color}" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round"/>')


# ---- 1: front view
b = [T(190, 22, "IMU on the hub", "th"), T(190, 40, "X arrow along axle, L side left"),
     '<line x1="190" y1="50" x2="190" y2="94" stroke="#888780" stroke-width="0.6" stroke-dasharray="3 3"/>',
     T(40, 60, "Left arm", "th", "start"), T(40, 78, "ESC 1 · pin 11", "ts", "start"),
     T(340, 60, "Right arm", "th", "end"), T(340, 78, "ESC 2 · pin 12", "ts", "end")]
for cx in (60, 320):
    b.append(f'<ellipse cx="{cx}" cy="94" rx="40" ry="4" fill="none" stroke="#888780" stroke-width="0.6"/>')
b.append('<path d="M150 220 L190 124 L230 220" fill="none" stroke="#888780" stroke-width="1"/>')
b += [R(50, 114, 280, 8, "gray", 2), R(172, 106, 36, 24, "gray", 3), R(182, 98, 16, 8, "teal", 1),
      R(52, 98, 16, 16, "coral", 2), R(312, 98, 16, 16, "coral", 2)]
for x in (60, 320):
    b.append(arrow(x, 128, x, 158, "#D85A30"))
b += [R(96, 170, 8, 50, "gray", 1), R(276, 170, 8, 50, "gray", 1), R(80, 220, 220, 10, "gray", 2),
      T(190, 248, "Stop posts catch the beam at ±30°"), T(190, 266, "Angle is + when the left arm is up")]
open(os.path.join(out, "1_front_view.svg"), "w").write(svg(380, 290, "".join(b), "Seesaw v2 front view"))

# ---- 2: wiring
b = [box(40, 40, 200, 72, "coral", [("th", "ESC 1 · left arm"), ("ts", "signal 11 · ground 14"), ("ts", "red 5 V wire unused")]),
     box(40, 128, 200, 72, "coral", [("th", "ESC 2 · right arm"), ("ts", "signal 12 · ground 20"), ("ts", "red 5 V wire unused")]),
     R(275, 40, 130, 160, "gray"),
     T(340, 102, "PIC32 kit", "th", color="#444441"), T(340, 120, "J12 header"), T(340, 138, "ESC 3 / 4 unused"),
     box(440, 40, 200, 72, "teal", [("th", "IMU LSM6DSO"), ("ts", "3V3 1 · GND 6 · CS 16"), ("ts", "SCK 23 · MOSI 37 · MISO 7")]),
     box(440, 128, 200, 72, "gray", [("th", "Not used in v2.1"), ("ts", "Bluefruit, relay, PDB"), ("ts", "pins 17, 33, 34, 40 free")])]
for y in (76, 164):
    b.append(arrow(273, y, 244, y, "#D85A30"))
b.append('<line x1="407" y1="76" x2="438" y2="76" stroke="#1D9E75" stroke-width="1.5"/>')
b += [box(40, 232, 200, 56, "coral", [("th", "Y lead (plug-in)"), ("ts", "feeds both ESCs")]),
      box(40, 320, 200, 56, "coral", [("th", "3S battery"), ("ts", "unplug = motors off")]),
      arrow(140, 230, 140, 204, "#D85A30"), arrow(140, 318, 140, 292, "#D85A30"),
      box(275, 232, 130, 56, "gray", [("th", "Laptop USB"), ("ts", "PIC + IMU, tuner")]),
      arrow(340, 230, 340, 204, "#888780"),
      '<rect x="440" y="244" width="12" height="12" rx="2" fill="#D85A30"/>', T(460, 250, "motor power and signals", "ts", "start"),
      '<rect x="440" y="270" width="12" height="12" rx="2" fill="#1D9E75"/>', T(460, 276, "IMU on SPI1", "ts", "start")]
open(os.path.join(out, "2_wiring_J12.svg"), "w").write(svg(680, 400, "".join(b), "Seesaw v2.1 wiring to J12 (USB only)"))
