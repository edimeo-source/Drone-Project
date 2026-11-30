# ELC275 Drone v3.4: IMU turned on its bracket (plus 3.3's auto-tune, lean offsets, no relay)
Ethan DiMeo, Nov 29 2026

## v3.4 in short: pitch and roll follow the drone again

Directions used everywhere (firmware, phone app, PC tuner, this guide): **front = the end away from the battery, white arms = left, red arms = right.**

- **What was wrong:** the bracket holds the IMU turned 90°, with its **X arrow pointing to the red (right) side**. 3.3 assumed X points to the front, so it read the nose going up and down as **roll**, and the white/red sides as **pitch** (with the sign flipped as well).
- **Why it mattered:** the mixer sends roll to the left/right motor pairs and pitch to the front/back pairs. With the axes swapped, each PID sped up the wrong pair, so nothing pushed back on the axis that was really tipping. That is very likely why it kept falling to one side on the dowel on Nov 28.
- **The fix is software only; the bracket can stay.** `rig.h` now says `#define IMU_X_POINTS 'R'`, and `imu.c` turns the chip's X and Y into the drone's front and left before it works out any angle. A 90° turn only swaps the two readings and flips one sign, so nothing is lost. If a later bracket points X to the front, change the letter to `'F'` (`'L'` and `'B'` work too). The board must still lie flat, chip side up.

| Tilt (motors off) | 3.3 showed | 3.4 shows |
|---|---|---|
| Nose (front) up 20° | roll +20 | **pitch +20** |
| White (left) side up 15° | pitch −15 | **roll +15** |
| Red (right) side up 15° | pitch +15 | **roll −15** |

How the chip's axes become the drone's, for each way the board can sit (seen from above, chip side up, the Y arrow is always 90° counter-clockwise from X):

| `IMU_X_POINTS` | front $=$ | left $=$ | Y arrow points |
|---|---|---|---|
| `'F'` front | $+X$ | $+Y$ | left |
| **`'R'` right (red), the drone now** | $+Y$ | $-X$ | front |
| `'L'` left (white) | $-Y$ | $+X$ | back |
| `'B'` back (battery) | $-X$ | $-Y$ | right |

Then the same formulas as before, in drone axes ($a$ = accelerometer, $\omega$ = gyro):

$$\phi_{acc} = \operatorname{atan2}(a_{left},\, a_z) \qquad \theta_{acc} = \operatorname{atan2}\!\left(a_{front},\, \sqrt{a_{left}^2 + a_z^2}\right) \qquad \dot\phi = \omega_{front} \qquad \dot\theta = -\omega_{left}$$

($\phi$ = roll, + = left side up; $\theta$ = pitch, + = nose up. A turn about the left axis dips the nose, hence the minus.)

### After flashing 3.4 (props OFF)
1. The PuTTY start-up shows `ELC275 drone v3.4` and `Mount: X arrow -> RIGHT (red arms), Y arrow -> front`.
2. Drone still, in the app or PuTTY: lift the **nose** → **pitch goes +**. Lift the **white side** → **roll goes +**. If either one is backwards, stop: the letter in `rig.h` doesn't match the board.
3. Then do the PID sign check in section 4B below (RC and PC must push back).
4. **Old numbers don't carry over.** Gains, lean offsets and auto-tune results from before 3.4 were measured on the other axis. Set the app's lean offsets to 0 (the app sends its saved ones to a freshly powered drone) and run the auto-tune again.
5. **Pick the axis by what moves on the dowel:** front/back tipping is **pitch** (`A,2`), white/red side tipping is **roll** (`A,1`). What 3.3 called "roll" on Nov 28 was really pitch.

Nothing else changed: same commands, same wiring, same phone app 3.2 and PC tuner v9. Neither needs an update: they show whatever the firmware sends, so they are right again too.

## 0. v3.3 in short (all still in 3.4)

- **`AT` (auto-tune):** with the drone on the dowel, it tunes one axis by itself. Two short shake tests, about 15 s after the soft start, then it sets Kp, Ki, Kd **and a lean offset**.
- **Lean offset** per axis (`F`, `FR`, `FP`): the steady push that holds the axis level against a heavy side or a weak motor. We blamed the lean for it always falling to one side; the axis swap fixed in 3.4 was probably the bigger reason.
- **No relay.** The 7805 died, so the battery feeds the ESCs directly and the PIC runs on the laptop's USB. "Motors off" now means 1000 µs to every ESC: `X`, SW1, the heartbeat and the 60° cutoff still stop the motors, but **only unplugging the battery cuts motor power.**
- **Move the Bluefruit's VIN from J12 pin 2 to pin 17 (+3.3 V).** Pin 2 only had power from the 7805. Without this the phone can't connect; PuTTY and the PC tuner still work.

## What is in this folder

| Folder / file | What it is |
|---|---|
| `Drone.X/` | MPLAB X project, firmware 3.4 (XC32, `config.bits`, 120 MHz). New in 3.4: `rig.h` `IMU_X_POINTS 'R'`, and `imu.c` converts the chip's axes (`to_drone()`, `imu_calc()`). From 3.3: `autotune.c/.h` (the auto-tune), `rig.h` `NO_RELAY 1`. |
| `host_tests/` | PC tests (`sh run_tests.sh`): 132 checks. New in 3.4: `imu_mount_test.c` tilts the drone by hand through the real `imu_calc()` with the board turned all four ways (built 4 times), and reproduces 3.3's swap. From 3.3: the auto-tune on a simulated dowel rig, then step tests with the gains it picks, on the dowel and in free flight. `at_grid.c` is the grid search that picked the rules. |
| `HOW_TO_RUN.md` | This file. |

Tools for 3.4 (the same as for 3.3): **phone app 3.2** (`tools/android_drone_tuner/v3.2_autotune_2026-11-29_CURRENT`) and **PC tuner v9** (`tools/pc_pid_tuner/v9_autotune_2026-11-29_CURRENT`). App 3.1 and tuner v8 still work with 3.3 and 3.4, but they have no auto-tune or lean offset controls, and they push their own gains over the drone's on connect.

## 1. Wiring for 3.3

| What | v3.2 | v3.3 |
|---|---|---|
| Battery + | relay COM → NO → plate + pad | **straight to the plate + pad** (ESCs) |
| PIC power | 7805 → J12 pin 2 | **laptop USB** (the debug port, same cable you program with) |
| Bluefruit VIN | J12 pin 2 | **J12 pin 17 (+3.3 V)** (the module takes 3.3-16 V) |
| Relay, 7805 | in | out (the pin 33 wire can stay cut) |
| Ground | | the ESC signal grounds on J12 (pins 14, 20, 25, 30) join the PIC and battery grounds: keep them plugged in |

**Order:** USB first, wait for the banner in PuTTY, then plug the battery in (the ESCs beep), then `ARM`. When you're done: **battery out first.**

## 2. Auto-tune, step by step

1. Drone on the dowel. The axis you tune must be the free one: dowel through the front and back plate edges = roll moves (`A,1`); through the left and right edges = pitch moves (`A,2`). (On Nov 28, 3.3 called the moving axis "roll", but with the IMU turned it was really pitch.)
2. It doesn't have to balance: the auto-tune measures the lean. It only stops if it needs more than 150 µs just to hold the target.
3. In PuTTY (capital letters, Enter after each) or the app 3.2:
   ```
   A,1
   B,1560
   SR,0
   ARM
   AT
   ```
   (`B` = just under liftoff. Wait 2 s after `ARM`. For pitch: `A,2` and `SP,0` instead.)
4. What happens:
   - soft start (about 6 s)
   - about 1.5 s of steady buzzing while it measures the gyro noise
   - about 2 s of fast buzzing: **stage 1**, the rate test (a shake of about ±1°)
   - about 3 s of slow rocking: **stage 2**, the angle test (about ±3°)
   - the motors stop
5. PuTTY then prints, for example:
   `Auto-tune ROLL done (rule 2 normal): Kp +4.05  Ki +3.79  Kd +0.84  lean offset -19.1 us.`
   **These gains and the offset are already in use.**
6. Check it with a step test: `R,0,5,3000`.
7. Too lively? `ATR,1` (soft). Too slow? `ATR,3` (firm). No new run needed.
8. **Pitch:** stop the motors, turn the drone 90° on the dowel (through the left and right plate edges), `A,2`, `SP,0`, `ARM`, `AT`.
9. **Both:** `A,3`, `S,0,0`, `ARM`, `G`. Both sets of gains and both offsets are already set.
10. **Write the numbers down.** The drone forgets everything at power-up. Re-enter them with `KR,kp,ki,kd`, `KP,kp,ki,kd` and `F,roll,pitch`. The app 3.2 saves them for you and sends them again when it connects.

`X` stops it at any time. Every kill still works during an auto-tune.

### From the phone (app 3.2) or the PC tuner (v9)

- **Phone app 3.2** (`DroneTuner_v3.2.apk`, installs over 3.1):
  1. Tap **Roll** (or Pitch), set the throttle, **ARM**, wait 2 s.
  2. In the **Auto-tune** card, pick Soft / Normal / Firm, then **Run auto-tune (AT)**. While it runs the card shows a timer and the stage it should be in. The drone sends nothing while the motors run.
  3. Then the card shows Ku, Tu, the lean offset and the gains for all three rules. The gains and the offset go into the boxes and are saved. **Use soft / normal / firm** switches between them.
  4. The recording appears on the graph as an auto-tune run.
- **PC tuner v9** (`pid_tuner_ble.py`): same **Auto-tune** box, over USB or Bluetooth. The new gains go onto the sliders, and the recording shows up in "Step runs" as an auto-tune run.
- **On connect**, both apps check what the drone has first. They only send their saved gains and offsets if the drone still has its power-up values (Kp 1, Ki 0, Kd 0, offsets 0). So a fresh auto-tune is never overwritten.

## 3. Auto-tune commands

| Command | What it does |
|---|---|
| `AT` / `AT,rule` | Start on the selected axis (`A,1` or `A,2` only). Rule 1 = soft, 2 = normal (default), 3 = firm. |
| `ATS,d1,d2,h1,h2` | Settings (0 or missing = keep). d1 = stage 1 push, µs (40). d2 = stage 2 rate, °/s (30). h1 = stage 1 band, °/s (5; raised to 2.5 × the measured gyro noise if that's bigger). h2 = stage 2 band, ° (0.3). `ATS` alone shows them. |
| `ATR,rule` | Use another rule's gains from the last good run. |
| `F` / `F,r,p` / `FR,us` / `FP,us` | Lean offsets, µs (±200). `F` shows them: `FF,roll,pitch`. |

Replies the apps read: `ATRES,axis,rule,Ku1,Tu1,a1,Ku2,Tu2,a2,bias,chatter`, then `ATG,1|2|3,kp,ki,kd` (all three rules), `AR` or `AP` (what's now in use), `FF,...` and `ATRULE,n,name`. Then the recording, like a step test (`RUN_BEGIN` ... `RUN_END`). The phone gets every 4th sample.

### If it stops early (`ATFAIL,code,text`)

| Code | Means | Do |
|---|---|---|
| 1 | Stopped by `X`, heartbeat, SW1, 60° or the IMU | Fix the cause, run again |
| 2 | Got more than 25° from the target | `ATS,25,20` (smaller pushes) |
| 3 | The rate never swung | Is the dowel on this axis? Is `B` high enough? |
| 4 / 7 | Swing too small | Stage 1: raise d1 (`ATS,60`). Stage 2: raise d2 (`ATS,0,40`) |
| 5 / 8 | Swing too big | Lower d1 / d2 |
| 6 | The angle never swung | Raise d2 |
| 9 | More than 150 µs needed just to hold level | Re-balance: move the dowel loops toward the heavy side |

## 4. How the auto-tune works

The firmware's PID is

$$u = K_p e + K_i \int e\,dt - K_d\,\omega$$

where $e$ is the angle error and $\omega$ the gyro rate. That is exactly a fast **rate loop** inside a slower **angle loop**:

$$u = K_r\,(K_a e - \omega) + K_i \int e\,dt, \qquad K_d = K_r, \quad K_p = K_r K_a$$

The auto-tune measures each loop with a relay test (Åström–Hägglund): a bang-bang push makes the loop swing by itself at its critical frequency.

**Stage 1 (rate):** push $= b \pm d_1$, switched whenever $\omega$ crosses its target (with a band of $\pm h_1$). A weak angle hold keeps the target near: $\omega_{ref} = 1.5\,(\theta_{sp} - \theta)$. From the swing amplitude $a_1$ (°/s) and period $T_{u1}$:

$$K_{u1} = \frac{4 d_1}{\pi\sqrt{a_1^2 - h_1^2}}\ \ \mu s\ \text{per}\ °/s$$

**Stage 2 (angle):** the rate loop is closed with $K_r = c_1 K_{u1}$, and the relay is on the angle: $\omega_{ref} = \pm d_2$. From $a_2$ (°) and $T_{u2}$:

$$K_{u2} = \frac{4 d_2}{\pi\sqrt{a_2^2 - h_2^2}}\ \ \text{s}^{-1}$$

**Gains:**

$$K_d = c_1 K_{u1}, \qquad K_p = K_d \cdot c_2 K_{u2}, \qquad K_i = \frac{K_p}{f\,T_{u2}}$$

| Rule | $c_1$ | $c_2$ | $f$ |
|---|---|---|---|
| 1 soft | 0.40 | 0.30 | 4 |
| 2 normal | 0.40 | 0.40 | 3 |
| 3 firm | 0.45 | 0.50 | 2 |

**Lean offset:** after every swing the bias $b$ moves by $0.6\,d\,(2D - 1)$, where $D$ is the share of time spent on the + side. It stops moving when + and − are equal, so $b$ is exactly the push that holds the axis. It becomes `FR` or `FP`.

### Simulator results (`host_tests/autotune_test.c`)

The model has 50 Hz ESC frames, motor lag, the gyro's 49 Hz filter and noise, and, on the dowel, a pendulum, zip-tie friction and a heavy side. Base case (1.2 kg, 1 cm heavy on the right, 60 ms motors, 1560 µs):

| | Ku1 | Tu1 | Ku2 | Tu2 | Lean offset | Kp | Ki | Kd |
|---|---|---|---|---|---|---|---|---|
| Rule 2 | 2.10 | 0.22 s | 12.1 | 0.36 s | −19 µs (true: about −21) | 4.05 | 3.79 | 0.84 |

The rules were picked by a grid search (`at_grid.c`) over 18 versions of the drone:
- motor lag 30–120 ms
- inertia 0.008–0.020 kg·m²
- the dowel above, at or below the center of mass
- lean ±1.5 cm
- sticky or no friction
- gyro noise up to 4 °/s
- throttle 1480–1620 µs

With rule 2, steps of 5, 10 and −5° settle in about 1.5 s on average, with 12 % overshoot on average (worst 25 %), on the dowel and in free flight. It is a model, not your drone, so check the real result with a step test.

---

*Everything below is the v3.2 guide. It still applies, except the relay parts (see section 1 above).*

Firmware 3.0 follows the professor's PID notes: **PID 1 = roll, PID 2 = pitch**, each motor gets its own pulse, you tune one axis at a time with the other correction at 0 (like the seesaw), then run both together.

**v3.1 adds live + / - buttons for each motor** (and turn CW / turn CCW), for the drone spinning on the tether. See section 5. Everything else is the same as 3.0.


The tools for 3.1 and 3.2:
- **Phone app 3.1:** [`tools/android_drone_tuner/v3.1_motor_adjust_2026-11-25`](../../../tools/android_drone_tuner/v3.1_motor_adjust_2026-11-25) (`DroneTuner.apk`).
- **PC tuner v8:** [`tools/pc_pid_tuner/v8_ble_motor_adjust_2026-11-25`](../../../tools/pc_pid_tuner/v8_ble_motor_adjust_2026-11-25) (USB serial or Bluetooth).

App 3.0 and tuner v7 still work with 3.1, but they have no motor adjust buttons. The 2.0 app and tuner v6 can't select an axis or send roll gains.

**Tests on a PC:** run `sh host_tests/run_tests.sh` first. It writes the real firmware output to `host_tests/fw_out/`, and the tuner and app tests read it:
- tuner, from its folder: `python tests/test_v8.py`
- app, from its folder: `ANDROID_JAR=<SDK>/platforms/android-33/android.jar sh test/run_test.sh`

## 1. What changed from 2.0

| | 2.0 | 3.0 |
|---|---|---|
| Controllers | 1 PID (pitch) | 2 PIDs: roll (RC) and pitch (PC) |
| Motor outputs | 2 groups (front pair, back pair) | 4 different pulses |
| Throttle | base front + base back | one throttle $T$ for all four (`B,T`) |
| Tuning | pitch only | `A,1` roll only, `A,2` pitch only, `A,3` both |
| Gains | `K` | `KR` roll, `KP` pitch (`K` = the selected axis) |
| Targets | `S,deg` | `SR,deg`, `SP,deg`, `S,roll,pitch` in Both |
| Start-up | top limit climbs 4 µs per loop | soft start at `U,rate` µs/s (default 100), also used by manual mode |
| Motor matching | none | per-motor trims in `motors.h` (from bench test 11) |
| Tip cutoff | 75° | 60° |
| Phone step test | up to 5 s | up to 15 s |

## 2. The professor's plan, line by line

### Two PIDs
Each PID is the same Lynch form as before ($e$ = error, $\dot e = -\omega$ so the derivative never kicks at a setpoint step):

$$RC = K_{p,r}\,e_r + K_{i,r}\!\int e_r\,dt + K_{d,r}\,\dot e_r, \qquad e_r = \phi_{sp} - \phi$$

$$PC = K_{p,p}\,e_p + K_{i,p}\!\int e_p\,dt + K_{d,p}\,\dot e_p, \qquad e_p = \theta_{sp} - \theta$$

$\phi$ = roll, $\theta$ = pitch. Each integral is limited to $\pm 20$ and each output to $\pm 500$ µs.

### The mixer (all four pulses different)
ESC 1 = FL (J12 pin 11), ESC 2 = FR (pin 12), ESC 3 = RL (pin 21), ESC 4 = RR (pin 19).

$$
\begin{aligned}
m_{FL} &= T + PC + RC \\
m_{FR} &= T + PC - RC \\
m_{RL} &= T - PC + RC \\
m_{RR} &= T - PC - RC
\end{aligned}
$$

Each pulse is held at 1100 µs or more (props keep turning) and 2000 µs or less, then the motor's trim is applied.

- **Pitch:** front pair $+PC$, back pair $-PC$. The professor's "1 +, 2 −, 3 −, 4 +" is the same thing with motors numbered around the frame (his 1 and 4 are the front).
- **Roll:** left pair $+RC$, right pair $-RC$. The professor drew the minus on the left. Which side gets the plus depends on the IMU's sign, and ours is: **roll + = left side up** (`imu.c`). Check: if the left side is too high, $\phi > \phi_{sp}$, so $e_r < 0$, so $RC < 0$, so the left motors slow down and the left side drops. With the other sign the PID pushes the wrong way and the drone flips (the host test shows this ends at the 60° cutoff). **That is why section 4B checks the signs with the props off.**

### One axis at a time = the seesaw
- **`A,1` Roll only:** $PC = 0$, so $m_{FL} = m_{RL} = T + RC$ and $m_{FR} = m_{RR} = T - RC$. The left pair against the right pair is exactly the seesaw.
- **`A,2` Pitch only:** $RC = 0$, so the front pair against the back pair.
- **`A,3` Both:** both PIDs run, all four pulses differ.

The professor's example: liftoff at 30 %, so 28 % on one pair and 32 % on the other tilts it. In pulses that is $T = 1500$, $RC = -20$: left pair 1480 µs, right pair 1520 µs.

The axis can only change while the motors are off. The idle PID's integral is held at 0, and each integral only runs once the soft start has reached $T$ (no wind-up on the ground).

### Throttle $T$ "slightly above liftoff"
$T$ is the average pulse. Find the suspend point first (section 4C), then set $T$ a little above it. The soft start ramps from 1000 µs to $T$ at the `U` rate, so the time to reach $T$ is

$$t_{ramp} = \frac{T - 1000\ \mu s}{\text{rate}}, \qquad \text{e.g. } \frac{1500 - 1000}{100\ \mu s/s} = 5\ \text{s}.$$

## 3. Commands (PuTTY 115200, PC tuner v8, or phone app 3.1)

| Command | What it does |
|---|---|
| `A,1` / `A,2` / `A,3` | Axis: roll only / pitch only / both. Motors must be off. Reply `AXIS,n,NAME`. |
| `KR,kp,ki,kd` / `KP,kp,ki,kd` | Roll / pitch gains. Reply `AR,...` / `AP,...`. `K,...` sets the selected axis (both in Both). |
| `SR,deg` / `SP,deg` | Roll / pitch target. `S,deg` = the selected axis, `S,r,p` in Both. Reply `SETPOINT,r,p`. |
| `B,T` | Throttle for all four. Reply `BASE,T,T`. |
| `U,rate` | Soft start, 25 to 1000 µs/s. Reply `RAMP,...`. |
| `M,t` / `M,fl,fr,rl,rr` | Manual pulses (no PID), climbing at the `U` rate. Use it to find liftoff. |
| `O,fl,fr,rl,rr` / `O` | **3.1:** live + / - µs on each motor, any time (also while flying), each within ±200. Reply `OFFS,fl,fr,rl,rr`. `O` alone = show them. |
| `G` | PID hold: soft start to $T$, then hold the targets. |
| `R,from,to,ms` | Step test on the selected axis (Both: roll and pitch step together). |
| `ARM`, `H`, `X` | Relay on (needs the heartbeat), heartbeat, KILL. |
| `Z`, `C`, `STATUS`, `?` | Zero both angles, calibrate the gyro, status, help. |

PuTTY keys `c`, `z`, `n`, `x`, `h` work as before.

## 4. Step by step

### A. Flash and check (props OFF)
1. MPLAB X → open `Drone.X` → Build → Program. PuTTY at 115200 shows the banner **ELC275 drone v3.1 - roll PID + pitch PID**, `WHO_AM_I = 0x6C`, `Bluefruit OK`, the 2 s calibration, then `Bluefruit ready`.
2. Install `DroneTuner.apk` **3.1** on the phone. It installs over 3.0 and 2.0 (same signing key) and keeps your Bluetooth permission.
3. Do the relay meter check from the [2.0 guide](../v2.0_phone_app_relay_heartbeat/HOW_TO_RUN.md): hold reset, ESC power pads must read 0 V.

### B. Sign check (props OFF, relay open, no ARM needed)
The PIDs run even with the motors off, and PuTTY shows RC and PC.
1. Send `A,3`, `KR,10,0,0`, `KP,10,0,0` (capitals, Enter after each).
2. Hold the drone level and send `Z` (capital: zeroes roll and pitch).
3. Press lowercase `z` (no Enter). Commands pause the PuTTY lines, and any lowercase key brings them back (`z` only zeroes yaw).
4. **Left side down:** the roll column goes negative and **RC must go positive** (left motors would speed up).
5. **Nose down:** the pitch column goes negative and **PC must go positive** (front motors would speed up).
6. If either is backwards, stop and fix the sign before any props go on.
7. Optional, still props off: `ARM`, wait 2 s, `B,1200`, `G`, then tilt by hand. The low side's motors audibly speed up. `X` to stop.

### C. Liftoff throttle (props ON, tethered)
The professor's first step: all four the same pulse, raised slowly until it just lifts and hangs on the tether.
- **Standalone:** bench test [`12_liftoff_throttle_test`](../../01_bench_tests/12_liftoff_throttle_test) does this with `+` / `-` steps.
- **In 3.1:** `A,3` → `ARM` → wait 2 s → `M,1300` → `M,1350` → ... in 25–50 µs steps. Write down the pulse where it just lifts.
- Set $T$ about 20–40 µs above that: `B,T`.
- If one corner always lifts first, run bench test [`11_motor_calibration_test`](../../01_bench_tests/11_motor_calibration_test) and copy its `#define TRIM_...` lines into `motors.h`.

### D. Tune roll (`A,1`)
1. Motors off. `A,1`. `KR,1,0,0` (P only first, as the professor said). `SR,0`.
2. `ARM`, wait 2 s, then either:
   - **`G`** to hold level and watch, or
   - **step test** `R,0,5,3000`: hold 0° for 1 s after the soft start, step to 5°, record 3 s.
3. Kp too small: slow, never reaches 5°. Too big: oscillates. Raise Kp until it oscillates, back off to about half.
4. Add Kd to stop the overshoot, then a little Ki to remove the steady error.
5. `X` (KILL) any time. The motors stop at the end of every step test, and the data comes back.

### E. Tune pitch (`A,2`)
Same as D with `KP` and `SP`: `A,2`, `KP,1,0,0`, `SP,0`, step test `R,0,10,3000`.

### F. Both (`A,3`)
1. Motors off. `A,3`. Both gain sets are already on the drone. `S,0,0`.
2. `ARM`, wait 2 s, `G`. It should hold level on both axes with all four pulses different.
3. Step test in Both steps roll and pitch together: `R,0,5,3000`.

### G. The demo
Tethered, KILL ready. In Both:
1. **Flat:** `SR,0`, `SP,0`, `G`.
2. **Nose up 10°:** `SP,10`.
3. **Roll 5°:** `SP,0`, `SR,5`.
4. **Both:** `SR,5`, `SP,10`.
5. Cut power as soon as each attitude is shown (`X`). The professor said a free run isn't allowed in the demo room, and a big angle makes it drift on the tether.

On the phone: Axis = Both, then the **Hold angle** card (Set targets) and **PID hold (G)**. On the PC tuner: Axis = Both and the **Hold** row.

## 5. Motor adjust buttons (v3.1): when it spins on the tether

### Why it spins
Each prop pushes air sideways as it turns, and the air twists the frame the other way. Seen from above (motor ID test 10):
- **FL and RR spin CCW**, which twists the frame CW;
- **FR and RL spin CW**, which twists the frame CCW.

At equal speeds the twists cancel. If the drone turns **counterclockwise**, the FR + RL pair is twisting harder than the FL + RR pair: those motors are stronger, or their props drag more.
The professor's plan has no yaw PID (only roll and pitch), so nothing corrects it by itself. The buttons give it a fixed correction.

### Check this first (props OFF)
A fast spin with weak lift usually means a wrong part, not a small mismatch:
- Run `10_motor_id_test`. Each motor must turn the way it prints: FL CCW, FR CW, RL CW, RR CCW.
- Each prop must match its motor's direction. A CW prop on a CCW motor gives almost no lift.
- Make sure the tether line itself isn't twisted and winding up.

### The fix: ↻ turn CW
On the phone: **Motor adjust** card, step **10 µs**, press **↻ turn CW** once, then watch for a few seconds. It sends:

$$\text{FL} + d,\quad \text{FR} - d,\quad \text{RL} - d,\quad \text{RR} + d \qquad (\texttt{O,10,-10,-10,10}\ \text{for}\ d = 10)$$

Each diagonal pair moves together, so the left pair and the front pair keep the same total. That means roll and pitch don't change:

$$(m_{FL} + d) + (m_{RL} - d) = m_{FL} + m_{RL}, \qquad (m_{FL} + d) + (m_{FR} - d) = m_{FL} + m_{FR}$$

- Still turning CCW, but slower: press it again.
- Faster: press **↺ turn CCW** (your props are the other way round).
- When it holds its heading, stop.

### The rest of the card
- **+ / − on each motor:** add or take away the step (5, 10 or 25 µs) on that motor only. With the PID running (`G`), roll and pitch will partly fight a single-motor change, because it tilts the drone. In manual (`M,t`) you see the change directly. For a spin, use the turn buttons.
- **Limits:** each motor ±200 µs. The PID's 1100 µs idle floor still holds, a stopped motor stays stopped, and KILL works as always.
- **Persistence:** the drone starts at 0 at every power-up. The phone (and the PC tuner) saves the values and sends them again on every connect. "on the drone:" shows what it is really using.
- **Permanent:** once it holds, you can copy the four numbers into `TRIM_OFFSET_FL` / `_FR` / `_RL` / `_RR` in `motors.h`, then press **Zero all**.
- **PuTTY:** `O,10,-10,-10,10` does the same, and `O` shows the values.

## 6. How long the step-test data takes over Bluetooth
Samples recorded: $N = 50 + \frac{\text{ms}}{4}$ (the 50 are the 0.2 s before the step). Measured in the host test: 8.4 bytes per sample for one axis, 15.1 for Both. At 100–300 B/s:

$$N = 50 + \frac{3000}{4} = 800, \qquad \text{one axis: } \frac{800 \times 8.4}{300} \approx 22\ \text{s} \;\text{to}\; \frac{800 \times 8.4}{100} \approx 67\ \text{s}$$

$$\text{Both: } \frac{800 \times 15.1}{300} \approx 40\ \text{s} \;\text{to}\; \frac{800 \times 15.1}{100} \approx 121\ \text{s}$$

The phone allows up to 15 s ($N = 3800$), which in Both is about 3 to 10 minutes. Keep step tests at 3 s unless you need more. Over the USB cable (PC tuner, Serial) there is no such wait.

## 7. Safety (unchanged from 2.0 unless noted)
- KILL (`X`), SW1, no heartbeat for 500 ms, phone disconnect, IMU error, or **±60°** tip: motors off, relay open, ARM again.
- ARM needs: calibrated, SW1 up, within 60°, motors off.
- Axis changes are refused while the motors run.
- Every step test ends with the motors off. Tether the drone for every powered test.

## 8. What the host tests show (`sh run_tests.sh`)
- **Mixer signs and isolation:** in Roll only, PC stays 0. In Pitch only, RC stays 0. Each integral only runs on its own axis, and only after the ramp.
- **Simulated flight** (thrust $\propto x^2$, arm 0.159 m, $I = 0.0075\ \text{kg·m}^2$, real 4 ms loop):
  - levels in Roll, Pitch, and Both;
  - Ki corrects a weak FL motor and a 4 mm center-of-mass offset;
  - holds the demo targets (roll 5°, pitch 10°, both);
  - a wrong roll sign flips it into the 60° cutoff.
- **Data:** every Bluetooth sample arrives exactly (one axis and Both). The phone's mixer matches the firmware's four ESC pulses on real samples.
- **Motor adjust (3.1):**
  - `O,10,-10,-10,10` during PID hold gives FL 1510, FR 1490, RL 1490, RR 1510 on the next loop, and RC and PC stay 0.
  - Limits: ±200 µs, the 1100 µs idle floor, and a stopped motor stays stopped. KILL keeps the values.
  - The phone's and the PC tuner's turn CW button sends exactly that command.

The host tests use a physics model, not your drone: real gains come from sections D–F on the tether.
