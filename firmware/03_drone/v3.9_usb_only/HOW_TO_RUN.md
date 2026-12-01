# ELC275 Drone v3.9: USB ONLY (no relay, no Bluetooth) + v3.8's flight plan, v3.7's yaw on the floor, v3.5's fine tuner
Ethan DiMeo, Dec 1 2026

## What's on the drone now

The drone is just the PIC32 kit, the IMU, the 4 ESCs and motors, and the battery. Everything is run from the laptop over USB.

![Drone v3.9 wiring](wiring_v3.9.png)

| Part | How it connects |
|---|---|
| PIC32MZ EF starter kit | the laptop's USB: power, and the PC tuner (UART2, 115200 baud) |
| IMU LSM6DSO | J12: 3V3 **1**, GND **6**, SCK **23**, MOSI **37**, MISO **7**, CS **16** (powered by the kit) |
| ESC 1 front-left | signal **11**, ground **14** |
| ESC 2 front-right | signal **12**, ground **20** |
| ESC 3 back-left | signal **21**, ground **25** |
| ESC 4 back-right | signal **19**, ground **30** |
| ESC red 5 V wires | not connected |
| Battery | straight to the frame's power plate, which feeds the 4 ESCs |

**Removed:** the relay (J12 pins 33 / 34 are free), the Bluefruit (pins 17 and 40 are free; SPI1 only talks to the IMU), the separate PDB, and the phone app.

## What changed in the code

- **Firmware v3.9** (`rig.h`):
  - `NO_RELAY 1`: "motors off" = 1000 µs to every ESC. The relay code stays in, switched off.
  - `NO_BLE 1` (new): `bluefruit.c` becomes empty functions, so nothing is ever sent to a Bluetooth module and pin 40 isn't touched.
  - Commands, the heartbeat and all the data go over USB.
  - Nothing else changed: the PIDs, the tuners and every safety check are the same as v3.8.
- **PC tuner v11:**
  - The Mode list is just **USB serial → PIC32** (now the default) and the demo.
  - New **Nudge T −10 / −5 / +5 / +10** buttons in the motor box (the phone app's throttle buttons, moved to the PC).
  - It no longer installs `bleak`.

## Power-up order

1. **USB first.** The PIC boots and the IMU calibrates for 2 s: keep the drone still and level. The PuTTY / tuner console banner says `ELC275 drone v3.9 ... NO RELAY, USB ONLY`.
2. **Close PuTTY**, open the PC tuner (`run_tuner_ble.bat`), pick the kit's COM port and press **Connect**. Only one program can have the COM port.
3. **Plug in the battery.** The ESCs beep. From now on the motors have power.
4. **`ARM`** in the tuner, wait 2 s, then start (`G`, a step test, `AT`, `FT`, ...).

## Stopping

| How | What happens |
|---|---|
| KILL / Esc in the tuner, `X`, PuTTY key `x` | every ESC to 1000 µs |
| SW1 on the kit | every ESC to 1000 µs |
| Tuner closed or USB pulled | the heartbeat stops: 1000 µs within 0.5 s |
| Past 60° roll or pitch | 1000 µs |
| **Unplugging the battery** | the only way to **cut motor power**. Do it before you touch a prop. |

**Use the PC tuner to run the motors.** Once armed, the drone needs the heartbeat (`H` every 100 ms), which the tuner sends. PuTTY can send every command and the keys `c z n x h`, but not the heartbeat, so with PuTTY alone the motors stop after 0.5 s.

## Tests

- All 12 host test suites pass with `NO_RELAY 1` and `NO_BLE 1`. The Bluetooth driver test now builds a `NO_BLE 0` copy.
- The whole v3.9 firmware also compiles and links on the PC with `NO_BLE 1`.
- PC tuner v11 passes its v10 test on v3.9's real output and the new `test_v11.py` (USB only, nudges).

---

# v3.8: READY TO FLY (updated for v3.9: PC tuner, no relay)
Ethan DiMeo, Nov 30 2026

## Can it lift 2 ft and stay level?

**Level: yes.** That's what the three PIDs do. In the simulator (2.4 lb, gusts, one motor 3 % weak), a hover with the tuned gains stays within 0.5° on roll and pitch and 0.35° on heading.

**At 2 ft: not by itself.** The drone has no height sensor. The throttle T sets the **thrust**, not the height:

- T above hover: the extra thrust keeps it accelerating upward, $h = \tfrac{1}{2} a t^2$. With 5 % extra thrust, $a = 0.05\,g \approx 0.5\ \text{m/s}^2$, so it passes 2 ft (0.6 m) in about 1.6 s and keeps going.
- T below hover: it sinks.
- Hover T also creeps up as the battery drains.

Two ways to hold 2 ft:

1. **A 2 ft tether (do this first).** A string from the frame's center underneath to a heavy weight. Set T a little above hover: it rises until the string is tight and **stays there**. The string limits the height and the sideways drift.
2. **Nudging T** with the PC tuner's **Nudge T −10 / −5 / +5 / +10** buttons (v11, in the motor box; each one sends `B` at once). This is free flight, so try it only after the tethered flights look good.

## What v3.8 fixes for flying

Changing T in flight used to **clear the roll / pitch / yaw integrals for a moment**: the integrals only ran while the soft start was "done", and every new B restarted it. In the simulator, 6 throttle nudges made it wobble **3.6°**. Now the integrals start when the soft start first reaches T and keep running until the motors stop. Result: **0.45°**, the same as hovering without touching T. Nothing else changed.

## Before the first flight

1. **Software:** firmware **v3.9** (the banner says v3.9 ... NO RELAY, USB ONLY) and **PC tuner v11** on USB.
2. **Gains on the drone:**
   - `KR`, `KP` and `KY` (alone, they print the gains) are not 0, and `F` shows the lean offsets from the dowel fine-tunes.
   - `SF` is 0.12.
   - `KG` doesn't matter: it's off in `A,3`.
3. **Level:** put the drone on a level surface (check it with a phone level app) and press `c` in PuTTY. Wherever it sits when you press `c` becomes "level".
4. **Props:**
   - FL and RR spin CCW, FR and RL spin CW (seen from above).
   - All tight, none chipped.
   - Battery charged.
5. **Battery plug:** there is no relay, so the ESCs have power whenever the battery is plugged in. Plug it in last, and unplug it before you touch a prop.
6. **Find hover T** (`T_L`), the point where it just lifts:
   - from the yaw floor runs (where it started to lift), or
   - with the tether on: `A,3`, `S,0,0,0`, `B,1540`, `ARM`, `G`, then Nudge T `+5` until it gets light and lifts, then KILL.

   It may lean a little as it lifts in that run: the integrals were running while it sat on the floor. That's why the real takeoff starts with `B` already at `T_L` + 10.

   In the simulator it lifted at about 1578 µs, but that comes from a guessed thrust curve.

## The tethered flight

1. **Tether:**
   - Strong string tied around the **center** of the frame underneath (around the center plate or the 4 arm roots, close to the middle).
   - The other end goes to something heavy: a full gallon jug is about 8 lb, more than 3 × the drone.
   - Length: the drone should stop about 2 ft up.
   - Tying at the center keeps the string from tipping it.
2. **Area:** 6 ft clear all around, people back, eye protection. One person on the laptop with KILL / Esc ready, one person ready to pull the battery plug.
3. **Set up:**
   - `A,3`, `S,0,0,0`, `SY,0`.
   - `B` = `T_L` + 10.
   - `U,100`: the soft start takes about 6 s to reach 1580.
4. **Fly:** `ARM`, wait 2 s, then `G`.
   - The soft start brings it up and it lifts near the end of it, right when the integrals start.
   - It rises to the string and holds there with the string tight.
   - The heading is held at the direction it started in.
5. **Watch:** the tuner's roll and pitch should stay within a few degrees.
   - **It leans steadily one way, against the string:** the integrals fix that within about 1 s. If it doesn't, land and check `F` and the props.
   - **It wobbles and the wobble grows:** Nudge T `−10` twice to set it down, then `X`. If it's violent: KILL (it drops 2 ft onto its legs).
   - **It turns slowly:** yaw is holding against a twist. That's fine.
   - **It swings back and forth in yaw:** land, then try the yaw gains × 0.7 (`KY`).
6. **Land:** Nudge T `−5` until it settles on its legs, then `X`.

The motors also go to 1000 µs by themselves on: 60° tilt, a lost link (0.5 s without the tuner's heartbeat: tuner closed or USB pulled), SW1, KILL, or yaw going the wrong way. They stay powered until the battery is unplugged.

## Then: free flight (no tether)

Same steps, but in a big clear space. Take off with `B = T_L + 5`. Once it's up, `T −5` until it stops climbing, then hold the height with ±5 taps. Every tap now keeps it level.

**It will drift sideways slowly.** Level isn't exactly level: the IMU's zero and the props differ a little, and there's no position sensor. Re-level with `c` on a truly level surface. If it always drifts the same way, put 0.5° the other way into `SR` / `SP`.

## Not tested yet

- None of this has flown on the real drone.
- The simulator's gains were never compared against the real drone's response in the air.
- Treat the first tethered flights as the real test.

---

*Everything below is the v3.7 guide and older, still true for 3.8.*

# ELC275 Drone v3.7: YAW ON THE FLOOR WITHOUT TIPPING (plus v3.6's relay, v3.5's fine tuner and yaw)
Ethan DiMeo, Nov 30 2026

## Why the yaw tune tipped it over

I added tipping to the simulator's floor model (`sim_model.h`): the legs can only hold a roll / pitch torque up to $(m g - T_{total})\,L_{leg}$, which shrinks to nothing at liftoff. With v3.6 it tipped at 4 of 5 throttles, from 79 % to 98 % of the weight. There were three causes:

1. **Yaw only (`A,4`) set RC and PC to 0, lean offsets included.** On the floor near liftoff the legs hold almost nothing, so the lean you found on the dowel (about 19 µs) or one uneven motor lifted a side.
2. **The yaw auto-tune's second stage pushed up to ±500 µs.** That put two motors at 2000 µs and two at 1100 µs. Thrust grows about as $(p - 1000)^2$, so that one diagonal pair alone made more than the drone's weight: it hopped on two motors and went over.
3. **Even a normal yaw push adds lift.** With $x = T - 1000$ and the push $y$ on each diagonal pair:
$$(x + y)^2 + (x - y)^2 = 2x^2 + 2y^2 > 2x^2$$

## What v3.7 changes

1. **In `A,4`, roll and pitch hold it level.**
   - They use their P and D terms and the lean offsets (FR / FP). The target is **0°**, whatever `SR` / `SP` were left at from the dowel.
   - Their integrals only run while a side is actually lifting (more than 1.5°). Sitting flat, they hold still, so they can't wind up against the floor.
   - RC and PC don't change the diagonal pairs' sums, so the yaw doesn't feel them.
2. **The yaw push no longer adds lift.** All four motors are lowered by
$$\Delta = \frac{y^2}{2x}$$
   which puts the total thrust back where it was. This works in flight too: a yaw turn won't bump the height.
3. **The yaw auto-tune is limited to ±200 µs**, like the yaw PID (it was 500).

**Simulator, after the fix** (with your real weight, 2.4 lb = 1.089 kg with the battery):
- No tip-over in any of 16 runs. The worst tilt was 4.7°.
- Those runs covered two floor grips (0.35 and 0.6), one motor 3 % or 7 % weak, the center of mass 1 or 2 cm off, `SR,15` / `SP,-10` left over from the dowel, and throttle from 1560 to 1605. With the simulator's thrust estimate, liftoff at 2.4 lb is about 1578 µs, so the top runs were already past liftoff.
- One run failed safely: slick floor, a 7 % weak motor, at 1605 (past liftoff). It swung too far (`ATFAIL,2`) and the motors stopped.
- In the air, the yaw gains it found hold the heading within 0.35° and overshoot a 45° turn by 5 %.

## How to tune yaw now

1. **Roll and pitch first, on the dowel** (`AT` then `FT` each). The level hold uses their gains and lean offsets. Check with `KR`, `KP` and `F`: none of them should be 0.
2. **Floor:** a smooth, hard floor or a board, not carpet. Open space, props on.
3. `A,4`, `SY,0`, `B,1560`, `ARM`, `AT`.
   - `ATFAIL,3` ("the rate never swung") means the floor still grips it: `B` + 15 µs and run it again.
   - Stop raising `B` when it starts to lift while it turns, then go back 15 µs. Close to liftoff is now OK: the yaw push no longer adds lift.
4. `ARM`, `FT` (45° turns).
5. If a side still lifts more than a few degrees: KILL, lower `B` 15 µs.

The phone app is **3.3.2**: only the Yaw axis line changed ("roll and pitch hold it level"). The PC tuner v10 is unchanged.

---

*Everything below is the v3.6 guide (relay) and the v3.5 guide (fine tuner, yaw), still true for 3.7, except: in `A,4` roll and pitch now hold it level, and close to liftoff is fine for yaw.*

# ELC275 Drone v3.6: the MOTOR-POWER RELAY is back (plus v3.5's fine tuner and yaw)
Ethan DiMeo, Nov 30 2026

## v3.6 in short

1. **Relay back:** `rig.h` → `NO_RELAY 0`. The relay code never left the firmware (v3.3–3.5 only switched it off), so it works exactly like v3.2:
   - **ARM:** 1000 µs goes to every ESC first, *then* the relay closes (RK4 high), so the ESCs power up seeing "stop". Starts are blocked for 2 s while the ESCs beep.
   - **Every stop opens it** (RK4 low = motor power cut): `X` / KILL, SW1, heartbeat lost or phone disconnected, ±60°, the spin guard, an IMU error.
   - **The end of a run** (step test, `AT`, `FT`, also `FTX`): motors to 1000 µs, the drone **stays armed and the relay stays closed**, so you can start the next one without re-arming (as in v3.2). KILL when you're done.
2. **A second yaw guard.** In the simulator, a backwards yaw on the floor only reached about 220 °/s (the grip holds it), under the 250 °/s guard. Now the yaw error is also counted **without** the ±180° wrap: if the heading runs $\frac{3}{4}$ of a turn (270°) away from its target, the motors go off and the relay opens (`OFF_SPIN`). With the right sign, that error stays small.
3. A yaw `ATFAIL,2` (swung too far) now also says to check the props.
4. **Phone app 3.3.1 and PC tuner v10:** only the safety wording changed. The old text said "no relay: only unplugging the battery cuts power"; now it fits both.
5. Going without the relay again is one line: `NO_RELAY 1`. Pin 33 is driven the same way either way.

## Wiring for 3.6 (crimp / plug only)

| What | v3.3 – 3.5 | v3.6 |
|---|---|---|
| Battery + | straight to the plate + pad | **relay COM → NO → plate + pad** (as in v3.2) |
| Relay CH1 signal | not connected | **J12 pin 33 (RK4)**, relay ground to J12 pin 34 |
| Relay module power | — | as on your fixed relay board |
| PIC power | laptop USB | no change (USB works; so does the 7805 on pin 2 if that's fixed too) |
| Bluefruit VIN | J12 pin 17 (+3.3 V) | no change (pin 17 works either way) |
| IMU, ESC signals, splitter wires | | no change |

## Before the props go on: relay check

1. **Meter check:** hold the kit's reset button and measure the ESC power pads: you must read **0 V**. If you read battery voltage, the battery wire is on the relay's NC contact. Move it to NO, or a crash or reset would leave the motors powered.
2. **Power order:** USB, then the battery. With the relay open the ESCs stay dark until ARM. The PuTTY banner says `ELC275 drone v3.6 ... relay pin 33`.
3. `ARM` → the relay clicks, the ESCs beep, and the reply is `ARMED: relay on, ESCs at 1000 us - wait 2 s, then start`.
4. `X` → the relay clicks open. ARM again, then press SW1 → it opens. ARM from the phone, then turn the phone's Bluetooth off → it opens within about 0.5 s.
5. Then the props, and the tuning below (nothing about tuning changed).

## Simulator (`host_tests`)

Everything from v3.5 still passes. `tune_test.c` has 4 new checks (49 in all):

- the relay stays closed through all of a fine-tune's trials;
- `FTX` ends the fine-tune like any run (motors 1000 µs, relay still closed);
- `X` during a fine-tune opens the relay;
- holding a yaw target with **backwards props** on the floor: the new guard stops it 6.4 s after `G` (5.8 s of that is the soft start), `OFF_SPIN`, relay open.

The older tests (`fw_test`, `sim_ble`, `v12_test`, `fly_test`) already check the relay on ARM, heartbeat loss, phone disconnect and the 60° cutoff.

---

*Everything below is the v3.5 guide. It is still true for 3.6; only the power wiring above is new.*

# ELC275 Drone v3.5: FINE TUNER and YAW (plus 3.4's IMU fix, 3.3's auto-tune, lean offsets, no relay)
Ethan DiMeo, Nov 30 2026

## v3.5 in short

1. **Fine tuner (`FT`).** After the auto-tune (`AT`) gets the gains close, the drone polishes them itself with real step trials on the dowel: up and back, down and back, score it, change **one** gain, and keep the change only if two trials agree it's better. It stops when the response sits on the target (overshoot $\le 2\,\%$, inside $\pm 2\,\%$ by 1.5 s, steady error $\le 1\,\%$) twice in a row, or at the trial limit. That fixes the "bounces around 15°" problem in a repeatable way: every trial is judged by the same numbers, and one lucky trial can't change anything.
2. **Yaw PID.** A third PID holds the heading (so it stops spinning) or turns to a heading you set (`SY`). It drives the diagonal pairs, so roll and pitch don't change. Tune it **on the floor** (`A,4`), untethered, throttle just under liftoff: `AT` then `FT`.
3. **All three together** (`A,3`): roll + pitch + yaw. This is the setting for flying.
4. **Smoothed targets** (`SF`, 0.12 s): a step target glides in instead of jumping, so the PID doesn't kick and the integral doesn't wind up during the jump. This alone cut the auto-tune gains' overshoot in the simulator from 12–27 % to 3–9 % in free flight.
5. **Dowel pull** (`KG`), learned by the fine tuner and used **only on the dowel** (`A,1` / `A,2`): the dowel adds a gravity pull that grows with the angle and that the air doesn't have. Without it, the fine tuner would tune the gains to fight the dowel, and those gains would be wrong in the air.
6. **Calm start:** step tests and fine-tune trials wait until the axis is still before they step, so every trial starts the same way.
7. **Spin guard:** with yaw control on, spinning faster than 250 °/s for 0.3 s turns the motors off (`OFF_SPIN`). v3.6 adds a second check: the heading running 270° away from its target.

Tools for 3.5: **phone app 3.3** (Yaw axis button, yaw gains, Fine-tune card) and **PC tuner v10** (Yaw only in the axis list, Fine-tune box). Everything can also be typed in PuTTY (one command per line, Enter after each). The PuTTY keys `c`, `z`, `n`, `x`, `h` are the same; `z` now also zeroes the heading (motors off only).

### Signs (all the same as 3.4, plus yaw)

Front = the end away from the battery, white arms = left, red arms = right. Pitch $+$ = nose up, roll $+$ = left (white) side up, **heading $+$ = nose turns left** (counter-clockwise seen from above). Props: FL and RR spin CCW, FR and RL spin CW (seen from above).

The mixer (YC = the yaw PID's output):

$$
\begin{aligned}
FL &= T + PC + RC - YC & FR &= T + PC - RC + YC\\
RL &= T - PC + RC + YC & RR &= T - PC - RC - YC
\end{aligned}
$$

$YC > 0$ speeds up the CW props (FR, RL). Their drag twists the frame the other way, counter-clockwise, so the nose turns left and the heading goes up. That is why $e = r - \psi$ with a positive $K_p$ is the right sign. Left pair and front pair sums don't change with $YC$, so roll and pitch don't feel it.

## 1. After flashing 3.5 (props OFF)

1. PuTTY shows `ELC275 drone v3.5 - roll/pitch/yaw PID, AUTO-TUNE + FINE TUNE`.
2. Same checks as 3.4: nose up → pitch $+$, white side up → roll $+$.
3. **Heading:** turn the drone by hand, nose to the left → the yaw column (and the app's "heading") goes **$+$**. Press `z` to zero it.
4. Lean offsets and gains from 3.4 still fit (the axes didn't change), so you can keep them. Yaw starts **off** (`KY` = 0, 0, 0) until you tune it.

## 2. Tune it: the order

| Step | Where | Axis | Commands |
|---|---|---|---|
| 1 | dowel through the front and back edges | roll `A,1` | `B,1560` `SR,0` `ARM` `AT` → wait for the result → `ARM` `FT` |
| 2 | dowel through the left and right edges | pitch `A,2` | `B,1560` `SP,0` `ARM` `AT` → `ARM` `FT` |
| 3 | **floor**, no tether, open space | yaw `A,4` | `B,` just under liftoff, `SY,0` `ARM` `AT` → `ARM` `FT` |
| 4 | tethered first | all `A,3` | `B,` just above liftoff, `S,0,0,0` `ARM` `G` |

`FT` alone = steps of 10° (yaw 45°), at most 16 trials. `FT,15,20` = 15° steps, at most 20 trials. **About 3 minutes** for 16 roll or pitch trials, 4 for yaw. The motors keep running between trials. `FTX` stops it and keeps the best gains so far; KILL / `X` / SW1 stop it too (also keeping the best gains).

After every `AT` and `FT` the new gains (and the lean offset) are **already on the drone**, and the app / PC tuner boxes take them. Power cycling the PIC loses them, but the app and the PC tuner give them back on connect (now the yaw gains too; the app also keeps the dowel pull).

### Finding "just under liftoff" for yaw

Props on, drone on a smooth floor, `A,4`, `M,1400`, then raise `M` in 25 µs steps until the drone gets light (it slides or rocks a little) but doesn't lift. Use 10–30 µs less than that as `B` for yaw. Then `X`.

- Too low: the floor grips too hard and the relay can't turn it → `ATFAIL,3` ("the rate never swung") → 25 µs more.
- Too high: it lifts → KILL, 25 µs less.
- The higher the throttle (the less the floor grips), the closer the yaw gains are to what flying needs. In the simulator, yaw tuned 55 µs under liftoff overshot a 45° turn in the air by 13–17 %; tuned 10–30 µs under liftoff, under 3 %.
- A smooth floor (or a smooth board under the drone) works better than carpet.

### If the yaw sign were backwards

The auto-tune's relay test would push it the wrong way: it swings past 90° and stops with `ATFAIL,2` (which in 3.6 also says to check the props). With the PID on (`G`, `FT`), the spin guard turns the motors off (3.6: also when the heading runs 270° from its target; PuTTY: "Yaw going the wrong way ... Check the props"). Then check the props: FL and RR must spin CCW, FR and RL CW (seen from above). Swapping two ESC motor wires changes a motor's direction. The firmware doesn't need a change.

## 3. Reading the fine tuner

One line per trial (PuTTY, the app's Fine-tune card, the PC tuner's Fine-tune box):

```
FTT,trial,kind,Kp,Ki,Kd,overshoot %,settle s,steady error %,hold band %,cost,what it did
FTT,3,T,+3.7134,+3.2440,+0.9575,+0.4,+2.00,+3.5,+18.1,+0.212,Kd up 25% - looks better, again
FTT,4,C,+3.7134,+3.2440,+0.9575,+0.5,+1.82,+1.8,+18.9,+0.211,Kd up - KEPT
```

Kind: `B` = the start gains (twice), `T` = trying a change, `C` = the second trial of a change that looked better, `K` = the best gains again (every 4 trials), `V` = the 2 check trials at the end.

At the end:

```
FTDONE,axis,pass,Kp,Ki,Kd,overshoot %,settle s,steady error %,hold band %,os spread %,ts spread s,lean us,trials,kept,dowel friction us
```

`pass` = 1 when both check trials met all three targets. "os spread" and "ts spread" = how far apart the 2 check trials were: that's the repeatability. Then `AR` / `AP` / `AY`, `FF` and `KG` (the values now on the drone), then the last check trial's recording (the graph: target $+$step, back, $-$step, back).

| Message | Meaning | What to do |
|---|---|---|
| `FTWARN,dowel friction is high ...` | The same angle held after moving up vs. after moving down differs by more than $2 \times 3$ µs. The dowel's friction damps swinging that the air won't. | Free the dowel (smooth rod, looser ties, a little oil) and tune again. If you can't: fly the first time tethered, with all gains $\times\,0.7$. |
| `FTFAIL,1,stopped ...` | KILL, heartbeat, SW1, 60°, spin or IMU. | The best gains so far are on the drone. |
| `FTFAIL,2,swung too far ...` | Two trials in a row went more than $\max(A + 12°, 25°)$ (yaw $A + 60°$) from the target. | The best gains are kept. Smaller steps (`FT,6`), or check the dowel and the lean. |
| `FTFAIL,3,stopped by FTX` | You stopped it. | The best gains are kept. |
| `FTFAIL,10` / `11` / `12` / `13` | Not A,1 / A,2 / A,4; manual mode on; a run is still busy; no gains yet (run `AT` first). | |

## 4. Commands new in 3.5

| Command | What it does | Reply |
|---|---|---|
| `A,4` | Yaw only (on the floor). `A,3` = all three PIDs (yaw only if its gains aren't 0). | `AXIS,4,YAW` |
| `KY,kp,ki,kd` | Yaw gains (0, 0, 0 = yaw off, the power-up value). | `AY,...` |
| `SY,deg` | Yaw target, from the heading the motors started at ($+$ = nose left). `S,r,p,y` sets all three. | `SETPOINT,r,p,y` |
| `FY,us` / `F,r,p,y` | Yaw offset (a steady twist). `FF` replies now have 3 numbers. | `FF,r,p,y` |
| `FT` / `FT,amp` / `FT,amp,trials` | Fine-tune the selected axis (`A,1`, `A,2`, `A,4`). amp: 2–20° (yaw 10–90°), trials 4–40. | `FTT` lines, `FTDONE` |
| `FTX` | Stop the fine-tune, keep the best gains, motors off. | `FTDONE` + `FTFAIL,3` |
| `SF,tau` | Target smoothing time, s (0 = raw steps as before 3.5; 0.03–1). | `SMOOTH,tau` |
| `KG,r,p` | Dowel pull (µs $\times \sin(\text{target})$), used only with `A,1` / `A,2`. `KG,0,0` clears it. | `KG,r,p` |
| `AT` on `A,4` | Yaw auto-tune. `ATS` while `A,4` is selected sets the yaw relay (150 µs, 40 °/s). | as for roll / pitch |

## 5. How it works

### Smoothed target

A step from you ($s$) becomes a smooth reference $r$ (critically damped, $\omega = 1/\tau$, $\tau$ = 0.12 s by default):

$$\ddot r = \omega^2 (s - r) - 2\,\omega\,\dot r$$

The PID follows $r$: $e = r - \theta$, $\dot e = \dot r - \omega_{gyro}$, and

$$u = K_p\,e + K_i \int e\,dt + K_d\,\dot e$$

(Lynch form, as before). The integral holds still while $|\dot r| > 5$ °/s, so it doesn't wind up while the target is still moving. Yaw uses the same PID on the heading error, wrapped to $\pm 180°$.

### One trial, and its score

A trial holds the base angle $b$, then steps $b \to b + A \to b \to b - A \to b$, 2 s each (yaw 3 s). Up **and** down, so a lean or a sticky spot can't make one direction look good. Each step is scaled so it goes from 0 to 1:

$$y(t) = \frac{\theta(t) - \theta_{from}}{\theta_{to} - \theta_{from}} \quad \text{(averaged over } \pm 4 \text{ samples)}$$

$$OS = \max y - 1 \qquad t_s = \text{last time } |y - 1| > 0.02 \qquad e_{ss} = \overline{y - 1}\ \text{(last 0.6 s)}$$

$$J = \underbrace{\sum t\,|y - 1|\,\Delta t}_{\text{ITAE}} + OS + 2\,\sigma_{hold} + 0.5\,|e_{ss}|$$

ITAE punishes error that is still there late in the step (the bouncing and the slow creep), $\sigma_{hold}$ is the wobble over the last part of the hold. The trial's cost is the average of its 4 steps.

### Which gain it changes

| What the response did | First try | Then |
|---|---|---|
| overshoot $> 3\,\%$ or swinging across the target | $K_d \uparrow$ (damping) | $K_p \downarrow$, $K_i \downarrow$ |
| one slow overshoot with a long creep back | $K_i \downarrow$ | $K_d \uparrow$, $K_p \downarrow$ |
| stops short / creeps in from one side | $K_i \uparrow$ | $K_p \uparrow$, $K_d \uparrow$ |
| clean but slower than 1.5 s | $K_p \uparrow$ | $K_i \uparrow$, $K_d \uparrow$ |
| motor command noisy (gyro noise through $K_d$) | $K_d \downarrow$ | $K_p \downarrow$ |

A change is $\times (1 + s)$ or $\div (1 + s)$, $s$ = 25 % at first. It is **kept** only if two trials with it average

$$\bar J_{new} < 0.95\,\bar J_{best}$$

($K_d \uparrow$ and $K_i \downarrow$, which are safer in the air, only have to be no worse: $\bar J_{new} < 1.02\,\bar J_{best}$). A kept change is tried again 1.5 × bigger; when nothing helps, $s$ is halved, down to 6 %. Every 4 trials the best gains are tested again, so one lucky score can't fool it.

**Limits** (because the dowel's friction hides swinging that the air won't): $K_p, K_d \le 2\times$ their start, $K_i \le 3\times$, $K_d/K_p \ge 0.9\times$ the auto-tune's ratio, and $K_d \le 0.6\,K_{u1}$ (the auto-tune's rate-loop result, which keeps its phase margin).

### Lean offset and dowel pull

After each trial most of the integral's steady push moves into the lean offset (FR / FP), so the next trial starts without a sag. The dowel pull is found from two holds at different angles that were **both reached moving the same way** (so the dowel's friction is the same in both and cancels):

$$k_g = \frac{(u_1 - u_4) + (u_2 - u_3)}{2\left(\sin(b + A) - \sin b\right)}$$

($u_1 \ldots u_4$ = the average motor command in those holds), and it is applied as $k_g \sin(r)$ on the dowel only. The **dowel friction** is half the difference between the same angle reached from below and from above:

$$F = \frac{u_{b,\,\text{from below}} - u_{b,\,\text{from above}}}{2}$$

Yaw learns neither: on the floor the grip holds the drone against small twists, so the push measured there isn't the drone's own. In the air the yaw integral finds the real twist within about a second.

## 6. What the simulator says (`host_tests/tune_test.c`, 45 checks in v3.5)

The real 4 ms loop and real tuner code on simulated drones: motor lag, 50 Hz ESCs, gyro noise, dowel friction (Coulomb, stick-slip), dowel pendulum, floor friction for yaw.

| Test | Result |
|---|---|
| Roll on the dowel (base drone): AT → FT | Kp 3.71, Ki 3.24 → **5.58**, Kd 0.77 → **1.07** |
| ... step tests on the dowel after FT | 10°: overshoot 0.8 %, error 0.4 %. 15°: 1.3 % / 0.5 %. −10°: 0.7 % / 0.5 %. 5°: 0.19° / 0.18° |
| ... the same gains in free flight | overshoot 1.1–5.6 %, error within ±1.3 % |
| Repeatability: 3 complete AT + FT runs, different noise | Kp 3.71 / 4.13 / 3.77, Ki 5.58 / 5.72 / 5.67; 10° step overshoot + error 2.0 / 1.6 / 1.9 % |
| Pitch (more inertia) | dowel: overshoot ≤ 1.3 %, error ≤ 0.7 %; free flight ≤ 4.1 % |
| A lighter, faster, top-heavy drone | dowel ≤ 2.2 % / 1.4 %; free flight ≤ 4.5 % |
| A very sticky dowel (3 × the friction) | friction measured 4.8 µs → **FTWARN** (its gains would not be safe to fly) |
| Yaw on the floor (one motor 3 % weak) | AT then FT: 45° turn 2.5 % overshoot, −45° 0 %, 90° 4.9 %; error under 1 % |
| **All three in the air, with gusts** | 10 s hold: roll within 0.42°, pitch 0.56°, heading 0.35°. `SY,45`: peak 46.1°, 45.1° after 4 s, still level |
| Safety | `FTX`, `X` → motors off, best gains back; gains that swing → stops itself; FT refused when disarmed or on `A,3` |

The simulator isn't the drone: the real dowel, props and floor will differ. What carries over is the method. Read `FTDONE` (the check trials' spread is the real repeatability) and the friction number.

## 7. Flying it (`A,3`)

1. Gains from steps 1–3 on the drone (check: `KR`, `KP`, `KY` alone print them). Lean offsets FR / FP from the dowel fine-tunes. `KG` doesn't matter (it's off in `A,3`).
2. Tethered. `A,3`, `S,0,0,0`, `B` just above liftoff, `ARM`, `G`.
3. The integrals start once the soft start reaches $T$ (`U` sets how fast). Until then only the lean offsets hold it level, so a slow soft start can lean a little just before it lifts.
4. Turn it with `SY,45` (or the app's yaw target). With yaw on it should hold the heading on its own; if it slowly turns, `FY` takes up a steady twist.
5. If it swings in the air although the dowel tune looked perfect: all gains $\times\,0.7$ and fine-tune again on a freer dowel.

## 8. What changed in the files

| File | Change |
|---|---|
| `finetune.c/.h` | **New.** The fine tuner (state machine in the 4 ms interrupt, scoring and decisions in `main()`). |
| `control.c/.h` | Yaw PID and heading, smoothed targets (`ref_step`), dowel pull, calm start, spin guard, `A,4`. |
| `autotune.c/.h` | Yaw auto-tune (its own relay sizes), per-run limits. |
| `tuner.c/.h` | New commands (`FT`, `FTX`, `KY`, `SY`, `FY`, `SF`, `KG`, `A,4`), 3-value `FF` / `SETPOINT`, fine-tune recordings (kind 2), heading in BOTH recordings (`RY` lines to the phone). |
| `main.c` | v3.5 banner, `finetune_service()` / `finetune_report()` in the main loop, heading in the phone's `P` line, `z` zeroes the heading. |
| `host_tests/tune_test.c`, `sim_model.h`, `sim_harness.h` | **New:** the simulator for these tests (dowel, floor, free flight). `sh run_tests.sh` runs everything (the old tests still pass, plus these checks). |

---

*Everything below is the v3.4 guide, still true for 3.5.*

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
