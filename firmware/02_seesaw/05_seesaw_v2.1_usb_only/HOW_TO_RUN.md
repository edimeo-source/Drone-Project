# Seesaw v2.1: how to run it (firmware + PC tuner, USB only)

Ethan DiMeo, Nov 29 2026. This is the backup rig for the PID demo: the seesaw v2 print, one beam on an axle, an ESC and a motor strapped to each arm, and **one PID** on the beam angle. It runs on the same PIC32MZ kit, uses the same J12 pins and the same commands as drone v3.3. It has two motors, one axis, and no auto-tune (auto-tune is only in the drone firmware).

**v2.1 (Dec 1): USB only.** No Bluetooth (`rig.h` `NO_BLE 1`: `bluefruit.c` is empty functions), no relay, no PDB. The rig is the PIC32 kit and IMU (both powered by the laptop's USB), the two ESCs and motors, and the battery feeding both ESCs through a plug-in Y lead. Everything is run from the **Seesaw Tuner 1.1** on the PC, which sends the heartbeat. Nothing else changed from v2.0.

| What | Where |
|---|---|
| Firmware (MPLAB X project) | `Seesaw.X/` (this folder) |
| PC tests of the firmware (gcc) | `host_tests/run_tests.sh` (98 checks) |
| PC tuner, which replaces PuTTY | [`tools/pc_seesaw_tuner/v1.1_usb_2026-12-01_CURRENT`](../../../tools/pc_seesaw_tuner/v1.1_usb_2026-12-01_CURRENT): double-click `run_seesaw_tuner.bat` |
| Phone app | not used with v2.1 (no Bluetooth). The v2.0 app is still in [`tools/android_seesaw_tuner`](../../../tools/android_seesaw_tuner). |
| The print (STL, STEP, assembly steps) | [`cad/08_seesaw_v2_CURRENT`](../../../cad/08_seesaw_v2_CURRENT) |

## 1. Build the rig

Follow the README in the CAD folder: assemble the hub with 608 bearings and the M8 axle, screw the arms in, put the ESCs on top of the arms, and run every wire down the hub shafts to the kit. Weight or tie down the base.

**IMU orientation (most important).** Mount the IMU on the hub seat so that its **X arrow points along the axle** (the same way as the engraved arrow) and its "L" side faces the **left arm (ESC 1)**. The beam angle is then the IMU's **roll**, and roll is positive when the **left arm is up**.

## 2. Wiring (J12 header)

| Part | Pins |
|---|---|
| ESC 1, **left** arm | signal **pin 11** (RD0 to OC1), ground **pin 14** |
| ESC 2, **right** arm | signal **pin 12** (RF2 to OC2), ground **pin 20** |
| ESC 3 / 4 outputs | pins 21 / 19: nothing plugged in (the firmware holds them at 1000 µs) |
| IMU LSM6DSO | 3V3 pin 1, GND pin 6, SCL/SCK 23, SDA/MOSI 37, SDO/MISO 7, CS 16 |
| Bluefruit | **not used in v2.1** (pins 17 and 40 are free; SPI1 only has the IMU) |
| ESC red 5 V wires | not connected |
| Motor power | battery → plug-in Y lead → both ESCs. **No PDB, no relay.** Unplug the battery to cut motor power. |
| PIC power | the laptop's USB (micro-USB on the kit) |

All connections are plug-in or crimped; nothing is cut or soldered. Plug in the USB first, then the battery.

## 3. Flash it

1. MPLAB X: **File → Open Project → `Seesaw.X`** (PIC32MZ2048EFM144, XC32).
2. `config.bits` sits in the project folder and `main.c` #includes it. Do not add it as a source file.
3. **Make and Program Device** (not Debug).
4. Open PuTTY at 115200 baud, or the Seesaw Tuner's Console tab. The banner should read `ELC275 SEESAW v2.1 - one PID on the beam angle, ... NO RELAY, USB ONLY`.

## 4. First power-up and the sign check (props OFF)

1. **Hold the beam level and still** while the PIC starts up. It calibrates for 2 s, and the position you hold becomes 0°. After that, `c` (or Calibrate) recalibrates, and `Z` zeroes the angle wherever the beam is.
2. Watch the `ANGLE` column. Rest the **left** arm on its stop post: it should read about **−30**. Rest the right arm on its post: about **+30**.
   - If it reads +30 with the left arm down, the IMU is turned around. Rotate it 180° on the seat.
   - If `ANGLE` stays near 0 and `pitch` moves instead, the IMU is turned 90°. Line its X arrow up with the axle.
3. Plug in the battery (the ESCs beep).
4. Motor check, props OFF: `ARM`, wait 2 s, then send `M,1150,1000`. Only the **left** motor should spin. Then `M,1000,1150`: only the **right** motor. Then `X`.
5. Prop check, props ON, base weighted: `M,1200,1200`. Both motors must blow air **down**. If one blows up, swap two of that motor's three wires (plugs only) or flip the prop.
6. PID sign check: `K,2,0,0`, `S,0`, `ARM`, then `G` with the left arm resting on its post. When the soft start reaches the throttle, the **left** motor should speed up and lift the left arm. If the PID pushes the beam into the post instead, the firmware stops it after 3 s with "stuck on a stop post". Fix the IMU orientation.

## 5. Tune it (Lynch's order, one gain at a time)

Start at throttle **T = 1500 µs** (`B,1500`) with soft start 100 µs/s, then:

1. **Kp alone** (`K,2,0,0`): step test `R,0,10,3000`. Raise Kp until the beam gets to 10° quickly with a little overshoot.
2. **Kd**: raise it until the overshoot and the wobble are gone.
3. **Ki**, only if the beam stops short of the target. It removes the leftover offset slowly. The alternative is a **lean offset** (`F,us`), which removes it at once: if the beam always sags to the left, try `F,10`; to the right, `F,-10`.

In the PC simulation of the v2 print (`host_tests/seesaw_fly_test.c`), **Kp 4, Ki 1.5, Kd 0.8** at T = 1500 gave a 0 → 10° step with 4 % overshoot, settled within 5 % in 0.49 s. The real motors and props will differ, so treat these as a starting point and verify them on the rig.

## 6. The demo

- **Hold any angle:** set the target with `S,15` (or the target box / quick buttons), then **Hold (G)**. Change the target while it holds and the beam follows. The limits are −25° to +25°; the posts are at 30°.
- **Sequence**, one button with a recording: `Q,2000,0,15,-15,10,0` holds 0°, then goes to +15, −15, +10 and back to 0, 2 s each. When it ends the motors stop and the whole run comes back as a graph, with the staircase target drawn in and the first step's rise time, overshoot and settling time. In the simulation every angle was within 1° by the end of its 2 s (15.6, −15.9, 10.6, 0.0).
- **Step test:** `R,from,to,ms`, for example `R,0,10,3000`.

The professor's rule applies: the seesaw sends nothing while its motors run. Each run is recorded every 4 ms and sent when it ends.

## 7. PC tuner (Seesaw Tuner v1, replaces PuTTY)

Double-click `run_seesaw_tuner.bat`. The first run installs PySide6, pyqtgraph, numpy, pyserial and bleak. Pick the kit's COM port, then **Connect**. Close PuTTY first, because only one program can hold the COM port.

- **PID gains:** sliders and exact numbers, sent as you move them.
- **Target angle:** the box and the −20 / −10 / 0 / +10 / +20 buttons, plus **Hold (G)**.
- **Step test** from → target.
- **Sequence** box with presets (Demo, Small steps, Big, Staircase), up to 5 angles.
- **Lean offset**, **throttle** and **soft start**, **manual** left/right, and **motor adjust** (left / right ±).
- **Runs** tab: every run overlaid, with a table of rise, overshoot, settling time and offset. Double-click a run to put its gains back on the sliders, or export CSV.
- **Console** tab: type any command. The PuTTY keys **c / z / n / x / h** are buttons there too.
- **Demo** mode: a simulated seesaw, no hardware needed.

## 8. Phone app: not used with v2.1

v2.1 has no Bluetooth, so the phone app can't connect. Use the Seesaw Tuner on the PC (USB). The v2.0 app and its notes are still in the repo for the record. With `NO_BLE 0` in `rig.h` and the Bluefruit wired back (VIN pin 17, CS pin 40), it works as in v2.0.

## 9. Commands (PuTTY, PC tuner console, phone)

| Command | What it does |
|---|---|
| `ARM` / `X` | allow a start (wait 2 s) / KILL: both motors to 1000 µs |
| `K,kp,ki,kd` (or `KR,...`) | gains (reply `A,...` / `AR,...`) |
| `S,deg` | target angle, −25..25 (while holding, the beam moves there) |
| `G` | PID on, hold the target |
| `R,from,to,ms` | step test (holds "from" 1 s, steps, records; up to 20 s, 15 s from the phone) |
| `Q,ms,a1,a2,...` | sequence: up to 5 angles, `a1` held 1 s, then each for `ms` (500 ms or more; the whole run up to 20 s, 15 s from the phone) |
| `B,T` / `U,rate` | throttle / soft start (µs per second) |
| `M,t` / `M,left,right` | manual, PID off (motor checks) |
| `O,left,right` | live ± µs per motor (±200), works while running. `O` alone reports. |
| `F,us` | lean offset added to RC (±200) |
| `Z` / `C` | zero the angle here / calibrate (beam level and still) |
| `STATUS`, `A`, `?` | state / `AXIS,1,ROLL` / help |
| PuTTY keys | `c` recalibrate, `z` zero yaw, `n` 60 s noise test, `x` KILL, `h` help |

`AT`, `ATS` and `ATR` answer `ATFAIL,13` here: auto-tune lives in the drone firmware.

## 10. Safety

- **No relay.** KILL, the heartbeat and every stop set both ESCs to 1000 µs. **Only unplugging the battery cuts motor power**, so keep the plug within reach.
- **Heartbeat:** while armed, the PC tuner sends `H` every 100 ms (PuTTY can't, so run the motors from the tuner). If 500 ms pass with no `H`, the motors stop and you must ARM again.
- **Past 40°:** the posts stop the beam at 30°, so a reading past 40° means the IMU came loose or the rig fell over. The motors stop at once.
- **Stuck on a post for 3 s** with the PID on (after the soft start): this means a wrong sign or far too little throttle or Kp. The motors stop.
- **SW1** = KILL, **SW2** = recalibrate. Never press SW3 (it is the serial transmit pin).

## 11. The math

One PID, Lynch form, every $\Delta t = 4\ \text{ms}$:

$$e = \theta_{sp} - \theta, \qquad RC = K_p\,e + K_i\!\int e\,dt + K_d\,\frac{de}{dt} + FF, \qquad \frac{de}{dt} = -\omega_{gyro}$$

with $\left|\int e\,dt\right| \le 20\ ^\circ\!\cdot\text{s}$ and $|RC| \le 500\ \mu\text{s}$. The two-motor mixer:

$$\text{ESC}_1 = T + RC, \qquad \text{ESC}_2 = T - RC, \qquad 1100\ \mu\text{s} \le \text{ESC}_{1,2} \le 2000\ \mu\text{s}$$

Sign check: left arm low gives $\theta < 0$, so $e > 0$ and $RC > 0$. ESC 1 speeds up and the left arm rises.

**Model used in the simulation** (CAD numbers, thrust curve assumed): $F(p) = 8\ \text{N}\left(\frac{p-1000}{1000}\right)^2$, arm $L = 0.225\ \text{m}$, $I = 0.009\ \text{kg·m}^2$. Around $T = 1500$:

$$\frac{dF}{dp} = 0.008\ \frac{\text{N}}{\mu\text{s}}, \qquad \tau = L\cdot 2\,\frac{dF}{dp}\,RC = 0.0036\ \frac{\text{N·m}}{\mu\text{s}}\cdot RC$$

With $RC = K_p e$ and $e$ in degrees, the stiffness is $k = 0.0036 \cdot 57.3\,K_p = 0.206\,K_p\ \text{N·m/rad}$, so

$$\omega_n = \sqrt{\frac{0.206\,K_p}{I}}, \qquad \zeta = \frac{0.206\,K_d}{2\sqrt{0.206\,K_p\,I}}$$

For $K_p = 4$ and $K_d = 0.8$: $\omega_n \approx 9.6\ \text{rad/s}$ ($1.5\ \text{Hz}$) and $\zeta \approx 0.96$. The motor lag and the 50 Hz ESC frames lower the real damping.

**Heavy side.** A steady torque $\tau_L$ needs $RC = \tau_L / 0.0036$. With P only, the beam sags by $e = \frac{\tau_L}{0.0036\,K_p}$. In the simulation, $\tau_L = 0.05\ \text{N·m}$ (about 23 g at the motor) gives $13.9\ \mu\text{s}$: a $3.5^\circ$ sag at $K_p = 4$, removed by $FF = 14\ \mu\text{s}$ or by $K_i$.

**Sequence timing.** With $n$ angles and a step time $T_s$, the target is $a_1$ before $t = 0$ and $a_j$ for $(j-2)\,T_s \le t < (j-1)\,T_s$. The recording holds $50 + (n-1)\,\frac{T_s}{4\ \text{ms}}$ samples, $0.2\ \text{s}$ before the first step.

**Phone thinning.** With $N$ samples the phone gets every $d$-th one: $d = 1$ for $N \le 500$, $d = 2$ for $N \le 1500$, otherwise $d = 4$. Point $j$ is sample $(50 \bmod d) + j\,d$, and its time is exact:

$$t_j = \left(j - \left\lfloor \tfrac{50}{d} \right\rfloor\right) d \cdot 4\ \text{ms}$$

so one point always lands on $t = 0$.

## 12. Tests on the PC (`host_tests/run_tests.sh`, gcc, 98 checks)

- **seesaw_test** (69): every command, the two-motor mixer (ESC 1 = T + RC, ESC 2 = T − RC, ESC 3 / 4 at 1000), the 25° target limit, the 40° cutoff, stuck-on-a-post (3 s, only after the soft start), the integral held during the soft start, manual mode, step tests and sequences (the staircase in the recording), the PC dumps, and Busy / KILL / heartbeat loss during a run.
- **seesaw_fly_test** (14), with the v2 print simulated (motor lag, 50 Hz ESC frames, bearing friction, stop posts, gyro noise):
  - from the left post to level: 0.08°
  - holds 20, −20, 10 and 25
  - step 0 → 10: 3.9 % overshoot, settled in 0.49 s
  - sequence 15.6 / −15.9 / 10.6 / 0.0
  - heavy side: P+D −3.65° → with Ki −0.05° → with F,14 −0.19°
  - IMU turned around: stopped as "stuck on a stop post"
  - writes the real output files that the app and tuner tests read
- **sim_ble** (15): the Bluetooth driver against a simulated Bluefruit, and step tests and sequences to the phone, every number checked.

The Seesaw Tuner (`tests/test_seesaw_tuner.py`) and the app (`test/run_test.sh`) are tested against those files.

## 13. Troubleshooting

| Symptom | Fix |
|---|---|
| `WHO_AM_I = 0xFF` | The IMU isn't answering: check 3V3 pin 1, GND 6, CS 16, SCK 23. |
| `WHO_AM_I = 0x7F` | The SDO/MISO wire (pin 7) isn't connected. |
| `ARM refused` | It needs a good calibration, SW1 up, the beam within 40°, and the motors off. |
| `Start blocked` | Send `ARM`, wait 2 s, and make sure the heartbeat is running (the Seesaw Tuner is connected over USB). |
| Stops with "stuck on a stop post" | Wrong sign (section 4, step 6), or T / Kp far too low. |
| Wobbles faster and faster | Kp too high or Kd too low; lower Kp first. |
| Always sags to one side | Lean offset `F,±10`, or a little Ki. |
| Tuner can't open the COM port | Close PuTTY (only one program can have the port), then Connect again. |
