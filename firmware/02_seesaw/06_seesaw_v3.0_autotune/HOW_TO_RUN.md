# Seesaw v3.0: auto-tune + fine-tune on the seesaw (firmware + PC tuner, USB only)

Ethan DiMeo, Dec 1 2026. This is the seesaw v2 print (one beam on an axle, an ESC and motor strapped to each arm) running the **drone v3.9 code**, built for the seesaw (`rig.h` `RIG_SEESAW 1`). The seesaw now has the drone's **AUTO-TUNE** (`AT`) and **FINE TUNER** (`FT`). The **Seesaw Tuner 2.0** on the PC has a button for each.

| What | Where |
|---|---|
| Firmware (MPLAB X project) | `Seesaw.X/` |
| PC tuner (replaces PuTTY) | [`tools/pc_seesaw_tuner/v2.0_autotune_finetune_2026-12-01_CURRENT`](../../../tools/pc_seesaw_tuner/v2.0_autotune_finetune_2026-12-01_CURRENT): double-click `run_seesaw_tuner.bat` |
| PC tests of the firmware (gcc) | `host_tests/run_tests.sh` (13 suites: the 12 drone suites + the seesaw suite) |
| Test of the PC tuner | `tests/test_seesaw_tuner.py` in the tuner's folder (reads its copy of this firmware's output, `tests/fw_out/`) |

## 1. What is new compared with seesaw v2.1

- **Same wiring and pins**, same commands (`K`, `S`, `G`, `R`, `Q`, `M,left,right`, `O,left,right`, `F`, `B`, `U`, `Z`, `C`), same safety (cutoff now **35°**, was 40°; stuck-on-a-post stop, heartbeat).
- **New: `AT`** (auto-tune). Two relay tests rock the beam around level for about 15–25 s. Then the motors stop, and Kp, Ki, Kd and the lean offset are set.
- **New: `FT`** (fine-tune). It runs step trials (+10°, back, −10°, back) and changes one gain per trial. A change is kept only when two trials prove it better. It stops when the steps land inside ±2 %, or when it can't do any better. It also learns the beam's **gravity pull** (`KG`).
- **New: target smoothing** (`SF`, 0.12 s by default). A new target glides in over about 0.12 s instead of jumping, and the integral holds still while it glides, so a step can't wind it up.
- The code is the drone's: `Seesaw.X` is the drone v3.9 project with `RIG_SEESAW 1`. The pitch and yaw code is still in the files but never runs, because the axis is locked to `A,1` (the beam angle = roll).

## 2. Wiring (J12 header), unchanged from v2.1

| Part | Pins |
|---|---|
| ESC 1, **left** arm | signal **pin 11** (OC1), ground **pin 14** |
| ESC 2, **right** arm | signal **pin 12** (OC2), ground **pin 20** |
| ESC 3 / 4 outputs | pins 21 / 19: leave them empty (the firmware holds them at 1000 µs) |
| IMU LSM6DSO | 3V3 **pin 1**, GND **pin 6**, SCK **23**, MOSI **37**, MISO **7**, CS **16** |
| ESC red 5 V wires | not connected |
| Motor power | battery → plug-in Y lead → both ESCs (no PDB, no relay) |
| PIC32 + IMU power | the laptop's USB (micro-USB on the kit); the same cable carries the tuner's data |

Every connection is a plug or a crimp; nothing is cut or soldered. **Plug in the USB first, then the battery.** Unplugging the battery is the only way to cut motor power, so keep the plug within reach.

**IMU:** on the hub seat with its **X arrow along the axle** and its Y arrow toward the **left arm (ESC 1)**. The beam angle is then roll, and it is **+ when the left arm is up** (`rig.h` `IMU_X_POINTS 'F'`).

## 3. Flash it

1. MPLAB X: **File → Open Project → `Seesaw.X`** (PIC32MZ2048EFM144, XC32).
2. `config.bits` sits in the project folder, and `main.c` `#include`s it. **Do not** add it as a source file.
3. **Make and Program Device** (not Debug).
4. Open the Seesaw Tuner's Console tab (or PuTTY at 115200 baud). The banner should read:
   `ELC275 SEESAW v3.0 - beam PID, AUTO-TUNE + FINE TUNE, ESC 1 left (pin 11) + ESC 2 right (pin 12), USB ONLY`

## 4. First power-up and the sign check (props OFF)

1. **Hold the beam level and still** while the PIC starts: it calibrates for 2 s, and that position becomes 0°.
2. Rest the **left** arm on its post: the angle should read about **−30**. Rest the right arm on its post: about **+30**. If the signs are backwards, turn the IMU 180° on the seat.
3. Plug in the battery. With the props **off**: **ARM**, wait 2 s, then **Manual** left 1150, right 1000. Only the **left** motor should spin. Then left 1000, right 1150: only the right motor. Then **KILL**.
4. Props **on**, base weighted or tied down: Manual 1200 / 1200. Both motors must blow air **down**.

## 5. Seesaw Tuner 2.0 (PC)

Double-click `run_seesaw_tuner.bat` in the tuner's folder. The first run installs PySide6, pyqtgraph, numpy and pyserial. Close PuTTY (only one program can hold the COM port), pick the kit's COM port, then **Connect**. The tuner sends the heartbeat (`H` every 100 ms) while armed. PuTTY can't send it, so run the motors from the tuner.

![Seesaw Tuner 2.0 after an auto-tune and a fine-tune](../../../tools/pc_seesaw_tuner/v2.0_autotune_finetune_2026-12-01_CURRENT/screenshots/seesaw_tuner_v2_autotune_finetune.png)

## 6. AUTO-TUNE (about 30 s)

1. **Throttle T = 1500** (Motors box), soft start 100 µs/s. Base weighted, hands and cables clear of both props.
2. **ARM**, wait 2 s.
3. **Auto-tune** box: rule **2 normal**, d1 **40**, d2 **30** (the defaults). Click **▶ Run auto-tune (AT)**. If the target isn't 0, the tuner sets it to 0 first.
4. Both props spin up over about 5 s (the soft start). Then the beam rocks around level, first fast and small (stage 1, the rate test), then slower (stage 2, the angle test).
5. The motors stop by themselves. The box shows Ku / Tu, the lean offset and the gains for **soft / normal / firm**. The **normal** gains are now on the seesaw and on the sliders, and the recording appears in the Runs tab.
6. To try another rule: **Use soft** or **Use firm** (`ATR`). No new test is needed.

In the simulator (the v2 print's numbers, from resting on the left post): **Kp 7.7, Ki 7.9, Kd 1.17**, lean −1.1 µs. With an 8 mm heavy right arm, it measured a lean offset of **−12.8 µs**.

## 7. FINE-TUNE (1–2 minutes)

1. Right after the auto-tune: **ARM**, wait 2 s.
2. **Fine-tune** box: step **10°**, trials **16** (the defaults). Click **▶ Fine-tune (FT)**.
3. Each trial goes: hold still, target **+10°**, back to 0, **−10°**, back to 0. One line per trial shows in the box: `B` = baseline (the start gains), `T` = trying a change, `C` = the same change once more to confirm it, `K` = the best gains re-checked, `V` = the final check trials.
4. At the end the best gains, the lean offset and the gravity pull (`KG`) are on the seesaw and on the sliders, and the last check trial is in the Runs tab.
   - **PASSED** means both check trials had overshoot ≤ 2 %, landed inside ±2 % within 1.5 s, and finished with a steady error ≤ 1 %.
   - **done (best it found)** means it couldn't prove a better set. It keeps the best gains it found, which are still good. Check them with a step test.
5. **Stop (FTX)** at any time: the motors stop and the best gains so far stay.

In the simulator, after AT + FT (Kp 7.71, Ki 9.82, Kd 1.17, KG +3.1 µs), step tests of +5, +10, +15 and −10° gave **overshoot ≤ 0.9 %** and **steady error ≤ 0.2 %** (the target is ±2 %). With the heavy right arm: overshoot ≤ 0.7 %, error ≤ 0.2 %.

## 8. The demo

- **Hold any angle:** type a target (−25 to +25°) or use the quick buttons, then **Hold (G)**. Change the target while it holds, and the beam follows.
- **Sequence**, recorded as one run: preset **Demo: 0 → 15 → −15 → 10 → 0, 2 s each** (`Q,2000,0,15,-15,10,0`). In the simulator the beam ended each step within 0.3° (14.7 / −14.9 / 10.1 / 0.2).
- **Step test:** from → target, **▶ Step test** (`R,0,10,3000`).
- As before, nothing is sent while the motors run (the professor's rule). Every run is recorded every 4 ms and sent when it ends.

## 9. Commands (Console tab or PuTTY)

| Command | What it does |
|---|---|
| `ARM` / `X` | allow a start (wait 2 s) / KILL: both ESCs to 1000 µs |
| `K,kp,ki,kd` (or `KR,...`) | gains (reply `AR,...`) |
| `S,deg` / `G` | target −25..25 / PID on, hold it |
| `R,from,to,ms` | step test (up to 20 s) |
| `Q,ms,a1,...,a5` | sequence: up to 5 angles, each for `ms` (500 ms or more, 20 s in all) |
| **`AT` / `AT,rule`** | **auto-tune** (1 soft, 2 normal, 3 firm). `ATS,d1,d2,h1,h2` relay sizes, `ATR,rule` use another rule's gains |
| **`FT` / `FT,deg` / `FT,deg,trials`** | **fine-tune** (step 2–20°, kept inside ±25° of level). `FTX` stops it |
| `KG` / `KG,0,0` | show / clear the gravity pull (FT learns it) |
| `SF,s` | target smoothing (0.12 by default; 0 = raw steps) |
| `F,us` | lean offset (+ helps the left arm up) |
| `B,T` / `U,rate` | throttle / soft start (µs per second) |
| `M,t` / `M,left,right` | manual, PID off (motor checks) |
| `O,left,right` | live ± µs per motor, works while running |
| `Z` / `C` | zero the angle here / calibrate (beam level and still) |
| `STATUS`, `?` | state / help |
| PuTTY keys | `c` recalibrate, `z` zero yaw (not used), `n` 60 s noise test, `x` KILL, `h` help |

`A,2`, `A,3` and `A,4` are refused: the seesaw has one axis.

## 10. Safety

- **KILL** (button or Esc), **SW1**, a lost heartbeat (500 ms with no `H`) or any stop: both ESCs go to 1000 µs, and you must ARM again.
- **Past 35°** (Dec 2: was 40°): the posts stop the beam at 30°, so a reading past 35° means the IMU came loose or the beam got past a post. The motors stop at once, and ARM is refused past 35°.
- **Stuck on a post for 3 s** with the PID on (counted after the soft start): this means a wrong IMU sign or far too little Kp / T. The motors stop.
- The auto-tune stops itself if the beam gets **35°** from the target (Dec 2: was 25°). A fine-tune trial ends if the beam gets 35° from its target (or step + 12°, whichever is larger), and the fine-tune stops after two such trials in a row. With the target at 0, the 35° cutoff above stops the motors at the same point.
- No relay: **only unplugging the battery cuts motor power**.

## 11. The math

**PID** (Lynch form), every $\Delta t = 4\ \text{ms}$, on the smoothed target $r$:

$$e = r - \theta, \qquad \dot e = \dot r - \omega_{gyro}, \qquad RC = K_p\,e + K_i\!\int e\,dt + K_d\,\dot e + FF + K_G \sin r$$

with $\left|\int e\,dt\right| \le 20\ ^\circ\!\cdot\text{s}$ and $|RC| \le 500\ \mu\text{s}$. The integral holds still while $|\dot r| > 5\ ^\circ/\text{s}$ (the target is still gliding) and stays at 0 until the soft start reaches T.

**Mixer:**

$$\text{ESC}_1 = T + RC, \qquad \text{ESC}_2 = T - RC, \qquad 1100 \le \text{ESC}_{1,2} \le 2000\ \mu\text{s}, \qquad \text{ESC}_3 = \text{ESC}_4 = 1000\ \mu\text{s}$$

Sign check: left arm low gives $\theta < 0$, so $e > 0$ and $RC > 0$. ESC 1 speeds up and the left arm rises.

**Target smoothing** (`SF`, $\tau = 0.12\ \text{s}$, $w = 1/\tau$), a critically damped glide with no overshoot:

$$\ddot r = w^2\,(\theta_{sp} - r) - 2w\,\dot r$$

**Auto-tune: relay tests.** A relay of size $d$ that makes the beam swing with amplitude $a$ (hysteresis $h$) gives the ultimate gain and period:

$$K_u = \frac{4d}{\pi\sqrt{a^2 - h^2}}, \qquad T_u = \text{swing period}$$

Stage 1 (rate, $d_1 = 40\ \mu\text{s}$) gives $K_{u1}$, $T_{u1}$; stage 2 (angle, $d_2 = 30\ ^\circ/\text{s}$) gives $K_{u2}$, $T_{u2}$. The gains, with the rule's $(c_1, c_2, f)$ = soft $(0.40, 0.30, 4)$, normal $(0.40, 0.40, 3)$, firm $(0.45, 0.50, 2)$:

$$K_d = c_1 K_{u1}, \qquad K_p = K_d \cdot c_2 K_{u2}, \qquad K_i = \frac{K_p}{f\,T_{u2}}$$

Example from the simulated seesaw: $K_{u1} = 3.23\ \mu\text{s}/(^\circ/\text{s})$, $K_{u2} = 16.1\ \text{s}^{-1}$, $T_{u2} = 0.312\ \text{s}$. With the normal rule:

$$K_d = 0.40 \times 3.23 = 1.29, \qquad K_p = 1.29 \times 0.40 \times 16.1 = 8.32, \qquad K_i = \frac{8.32}{3 \times 0.312} = 8.89$$

The lean offset is the average relay push that kept the beam centered.

**Fine-tune: the cost of a trial** (from the trial's four steps):

$$J = \text{ITAE} + OS + 2\sigma_{hold} + 0.5\,|e_{ss}|$$

A change is kept only if the average $J$ of two trials is below $0.95\,J_{best}$.

**Gravity pull.** The center of mass is $h \approx 2.4\ \text{mm}$ below the axle, so gravity pulls the beam back to level with $\tau = m g h \sin\theta$. Around $T = 1500$ each µs of RC gives

$$\frac{dF}{dp} = 16\ \text{N}\cdot\frac{p - 1000}{1000^2} = 0.008\ \frac{\text{N}}{\mu\text{s}}, \qquad \frac{d\tau}{dRC} = 2L\,\frac{dF}{dp} = 2(0.225)(0.008) = 0.0036\ \frac{\text{N·m}}{\mu\text{s}}$$

so the pull is

$$K_G = \frac{m g h}{0.0036} = \frac{0.40 \times 9.81 \times 0.0024}{0.0036} \approx 2.6\ \mu\text{s}$$

The fine-tune measured $+3.1\ \mu\text{s}$.

## 12. Tests on the PC (`host_tests/run_tests.sh`, gcc)

- **The 12 drone suites, 184 checks**, built from this same code with `-DRIG_SEESAW=0`: identical to drone v3.9 (184 / 184). The seesaw changes don't touch the drone.
- **seesaw_test, 38 checks**, the seesaw build (`RIG_SEESAW 1`) flying a simulated v2 print with the real 4 ms loop. The model: motor lag 40 ms, 50 Hz ESC frames, bearing friction, stop posts, gyro noise 0.3 °/s. It checks:
  - the mixer (ESC 3 / 4 at 1000 µs) and the A lock;
  - the ±25° limits, `M`, `O`, `Q` and `R`;
  - AT then FT from K = 0 with the beam on a post (overshoot ≤ 3 %, error ≤ 2 % required);
  - a heavy arm;
  - the FT step cut;
  - the 35° cutoff, the stuck-on-a-post stop with the IMU backwards, and no false stop.
- The Seesaw Tuner test reads the firmware's real output (`fw_out/seesaw_at.txt`, `seesaw_ft.txt`, `seesaw_q.txt`, `seesaw_step.txt`): `python tests/test_seesaw_tuner.py` in the tuner's folder.

## 13. Troubleshooting

| Symptom | Fix |
|---|---|
| `Start blocked` | ARM, wait 2 s; the tuner must be connected (heartbeat). |
| `ATFAIL ... never swung` | T too low (try 1520), or the axle binds. |
| `ATFAIL ... swung too far` (35° from the target) / `swing too big` | Lower d1 (30) or d2 (20): `ATS,30,20`. |
| `ATFAIL ... swing too small` | Raise d1 (50) or d2 (40). |
| `ATFAIL ... too much push just to hold level` | One arm is much heavier: balance it (or move the battery lead). |
| `FTFAIL,13` | No gains yet: run AT first (or set K). |
| `FTWARN ... friction` | Something rubs on the axle: free it and run again. |
| Stops with "stuck on a stop post" | Wrong IMU sign (section 4), or T / Kp far too low. |
| Tuner can't open the COM port | Close PuTTY, then Connect again. |
