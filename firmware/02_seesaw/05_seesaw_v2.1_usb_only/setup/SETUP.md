---
title: "Seesaw v2.1 setup: USB only (ELC275 backup rig)"
author: "Ethan DiMeo"
date: "Dec 1, 2026"
---

# What's in this zip

| File | What it is |
|---|---|
| `SETUP.md` / `SETUP.html` | This setup sheet (open the `.html` on any phone or PC) |
| `visuals/0_complete_setup_labeled.png` | The whole rig assembled and wired, every part labeled and colored |
| `visuals/0b_base_wiring_closeup.png` | Close-up of the base: where every wire goes |
| `visuals/1_front_view.png` | Front view: which arm is which, IMU orientation, signs, stop posts |
| `visuals/2_wiring_J12.png` | Wiring map with every J12 pin |
| `visuals/3_render_assembled.png` … `6_render_side_at_stop.png` | CAD renders: assembled, exploded (assembly order), hub with the IMU seat, beam on a stop post |
| `ELC275_Seesaw_v2.1.zip` | Firmware `Seesaw.X` v2.1 (USB only), host tests, full `HOW_TO_RUN.md`, PC Seesaw Tuner 1.1 |
| `Seesaw_v2.zip` | The print: STL files, STEP files, CadQuery source, print settings and assembly notes |

The firmware and the PC tuner run the seesaw: one PID on the beam angle and two motors. The full guide is `HOW_TO_RUN.md` inside `ELC275_Seesaw_v2.1.zip`.

**v2.1 (Dec 1): USB only.** No Bluetooth, no PDB, no relay. The rig is the PIC32 kit and IMU (powered by the laptop's USB), the two ESCs and motors, and the battery feeding both ESCs through a plug-in Y lead. Everything is run from the Seesaw Tuner on the PC.

# 1. Build

![Complete setup](visuals/0_complete_setup_labeled.png)

![Base wiring close-up](visuals/0b_base_wiring_closeup.png)

![Front view](visuals/1_front_view.png)

- **Hardware:**
  - M8 × 100 bolt, nut and 2 washers (the axle)
  - 2 × 608 skateboard bearings
  - about 20 × M3 × 10 screws
  - zip ties and a Velcro strap
- **Motors:** 2 motors and 2 ESCs. Use one CW motor with a CW prop and one CCW motor with a CCW prop.
- **Order:**
  1. Bearings into the hub.
  2. Arms into the hub.
  3. Uprights onto the base.
  4. Hub between the uprights, with the spacers. Tighten the axle bolt snug: the bolt stays still and the bearings turn.
  5. Stop posts.
  6. Motors on the pads.
  7. ESCs zip-tied on top of the arms, wires run to the middle.
- **IMU:** on the hub seat with its **X arrow along the axle** (the same way as the engraved arrow) and its **L side toward the left arm (ESC 1)**.
- **Weigh down or tie down the base.** At `B,1500` the props pull about $2 \times 8\ \text{N} \times 0.5^2 = 4\ \text{N}$ (about 0.9 lb) up, and more at higher throttle.

# 2. Wiring (J12)

![Wiring map](visuals/2_wiring_J12.png)

| Part | Pins |
|---|---|
| ESC 1 (left arm) | signal **11**, ground **14** |
| ESC 2 (right arm) | signal **12**, ground **20** |
| IMU LSM6DSO | 3V3 **1**, GND **6**, SCK **23**, MOSI **37**, MISO **7**, CS **16** |
| Bluefruit | not used (pins 17 and 40 free) |
| ESC red 5 V wires | not connected |
| Motor power | battery → plug-in Y lead → both ESCs (no PDB) |
| PIC32 + IMU power | laptop USB (also the tuner link) |

- **No relay** in the seesaw firmware. Unplugging the battery is the only way to cut motor power, so keep the plug within reach.
- **Plug in the USB first, then the battery.**
- All connections are plug-in or crimped: nothing is cut or soldered.

# 3. Flash and check

1. **Flash:** in MPLAB X, open `Seesaw.X` (v2.1) and use **Make and Program Device**. Don't add `config.bits` as a source file. The banner should say `ELC275 SEESAW v2.1 ... NO RELAY, USB ONLY`.
   Then close PuTTY, open the Seesaw Tuner (`run_seesaw_tuner.bat`), pick the kit's COM port and press **Connect**. Type the commands below into its command box.
2. **Power up with the beam held level and still.** That position becomes 0°.
3. **Sign check, props off:** rest the left arm on its post and it should read about **−30**; rest the right arm on its post and it should read about **+30**.
   - +30 with the left arm down: turn the IMU 180°.
   - The angle stays near 0 while pitch moves: the IMU is turned 90°.
4. **Motor check, props off:** `ARM`, wait 2 s, then `M,1150,1000`: only the left motor should spin. Then `M,1000,1150`: only the right. Then `X`.
5. **Prop check, props on, base weighed down:** `M,1200,1200`. Both must blow air **down**. If one blows up, swap two of that motor's three wires (plugs only) or flip the prop.
6. **PID sign check:** `K,2,0,0`, `S,0`, `ARM`, then `G` with the left arm on its post. The left motor should speed up and lift the arm.

# 4. Settings to type

```
B,1500
U,100
K,4,0,0.8
S,0
ARM        (wait 2 s)
G
R,0,10,3000
```

Then add the integral with `K,4,1.5,0.8` and run the step again. In the simulation of this print, 4 / 1.5 / 0.8 gave 4 % overshoot and settled in 0.49 s. Treat that as the starting point and adjust on the rig:

| What you see | Change |
|---|---|
| Overshoot or wobble | Raise $K_d$. Keep $K_d \ge 0.2\,K_p$ (the drone's roll had 0.11 and was underdamped). |
| Fast wobble that grows | Lower $K_p$. |
| Always sags to one side | `F,10` or `F,-10`, or a little more $K_i$. |
| Stops with "stuck on a stop post" | Wrong IMU sign (section 3), or $T$ or $K_p$ far too low. |

**Run it from the Seesaw Tuner (USB), not plain PuTTY.** Once armed, the seesaw needs a heartbeat every 100 ms. The tuner sends it; PuTTY doesn't, so the motors would stop after 0.5 s.

# 5. Demo

- **Hold any angle:** `S,15`, then `G`. Change `S` while it holds and the beam follows. The limit is ±25°; the posts are at 30°.
- **One-button sequence:** `Q,2000,0,15,-15,10,0`. It goes 0 → +15 → −15 → +10 → 0 at 2 s each, then comes back as a graph with rise time, overshoot and settling time.
- **Step test:** `R,0,10,3000`.

# 6. The math (for the presentation)

One PID (Lynch form) every $\Delta t = 4\ \text{ms}$:

$$e = \theta_{sp} - \theta, \qquad RC = K_p\,e + K_i\!\int e\,dt + K_d\,\frac{de}{dt} + FF, \qquad \frac{de}{dt} = -\omega_{gyro}$$

The two-motor mixer:

$$\text{ESC}_1 = T + RC, \qquad \text{ESC}_2 = T - RC, \qquad 1100\ \mu\text{s} \le \text{ESC}_{1,2} \le 2000\ \mu\text{s}$$

**Sign check:** the left arm low gives $\theta < 0$, so $e > 0$ and $RC > 0$. ESC 1 speeds up and the left arm rises.
