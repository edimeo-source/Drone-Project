# Drone firmware: Drone.X v0.1 to v3.8

Each folder is a complete MPLAB X project (`Drone.X`). v0.2 is source only.
v1.1 and later also have **host tests**: they run the firmware logic on a PC with gcc (`sh host_tests/run_tests.sh`).

**v0.1 to v2.0** use the professor's first-stage plan:

- one PID on **pitch**;
- front pair (ESC 1 + 2) = base + u;
- back pair (ESC 3 + 4) = base - u.

**v3.0** follows his PID notes (Nov 25):

- two PIDs: roll gives RC, pitch gives PC;
- each ESC gets its own pulse: FL = T + PC + RC, FR = T + PC - RC, RL = T - PC + RC, RR = T - PC - RC;
- tune one axis at a time with the other correction at 0, then both.

**v3.1** adds live + / - per motor (the app's motor adjust buttons) to stop a yaw spin.

**v3.3** adds the **auto-tune** (on the dowel the drone finds its own roll or pitch gains and its lean offset) and drops the relay.

**v3.4** handles the IMU sitting turned on its bracket (X arrow to the red side): `rig.h` `IMU_X_POINTS` says which way it points, and
`imu.c` turns the chip's axes into the drone's, so pitch and roll follow the drone again (v3.3 had them swapped).

**v3.5** adds the **fine tuner** (after the auto-tune, step trials on the dowel polish the gains until the drone sits on the
target instead of bouncing around it) and a **yaw PID** (tuned on the floor), so roll, pitch and yaw can fly together (`A,3`).

**v3.6** puts the motor-power relay back (it was fixed): ARM closes it, every stop cuts motor power again.
**v3.7** stops the yaw tune on the floor from tipping the drone over (roll and pitch hold it level; the yaw push adds no lift).
**v3.8** is for flying: changing the throttle in flight no longer upsets the level hold, and the guide starts with the first flight.

See [`v3.8_flight_ready/HOW_TO_RUN.md`](v3.8_flight_ready/HOW_TO_RUN.md).

| Version | Date | What changed | Status |
|---|---|---|---|
| [`v0.1_first_drone_firmware`](v0.1_first_drone_firmware) | 2026-11-18 | SewSaw code moved to the quad: 4 ESCs as a front pair and a back pair, pitch PID, drone orientation, PuTTY keys c z n x h. | Host-checked only; not built in MPLAB as of Nov 18. Base for every later version. |
| [`v0.2_bluetooth_stop_draft`](v0.2_bluetooth_stop_draft) | 2026-11-20 | Partner's draft: adds `bluefruit.c`, phone commands `STOP;` `ARM;` `STATUS`. STOP latches all ESCs at 1000 us. | Draft source only (no MPLAB project files). Merged into v1.0. |
| [`v1.0_ble_integration`](v1.0_ble_integration) | 2026-11-20 | v0.1 and v0.2 merged. Adds the motor-power relay on RK4 (pin 33), the heartbeat and a Bluetooth PC tuner. | Partner's merge of v0.1 + v0.2. Not built with XC32. Replaced by v1.1 the same day. |
| [`v1.1_ble_review_fixes`](v1.1_ble_review_fixes) | 2026-11-20 | 9 review fixes:
- USB sessions can spin the motors.
- The step-test dump no longer blocks.
- An 8-line Bluetooth queue.
- A re-entry guard.
- DISARMED goes to every link. | Host tests pass. Not built with XC32. |
| [`v1.2_tip_cutoff_and_recorded_runs`](v1.2_tip_cutoff_and_recorded_runs) | 2026-11-22 | 75 deg tip cutoff. Every step test is recorded first and sent after the motors stop (the professor's rule). | Host tests pass. Not built with XC32. |
| [`v2.0_phone_app_relay_heartbeat`](v2.0_phone_app_relay_heartbeat) | 2026-11-23 | Phone app over Bluetooth. Simple blocking Bluefruit driver that shares SPI1 IMU-first. Relay kill. 500 ms heartbeat. Step-test arrays go to the phone. | Builds in MPLAB X with XC32 and was flown on the tethered bench (Nov 24). Host tests pass. The copy on the laptop has TIP_LIMIT 60 (this repo copy: 75). Replaced by v3.0 (two PIDs). |
| [`v3.0_two_pid_roll_pitch`](v3.0_two_pid_roll_pitch) | 2026-11-25 | Professor's notes: roll PID + pitch PID, each ESC its own pulse ($T\pm PC\pm RC$), one axis at a time (`A,1` / `A,2` / `A,3`), one throttle, soft start, per-motor trims, 60 deg cutoff. | Builds in MPLAB X with XC32 (built on the laptop Nov 25). The drone spinning counterclockwise on the tether led to v3.1. Host tests pass (78 checks, including a simulated flight with the real 4 ms loop). |
| [`v3.1_motor_adjust_buttons`](v3.1_motor_adjust_buttons) | 2026-11-25 | v3.0 + live + / - per motor (`O,fl,fr,rl,rr`, the app's motor adjust and turn CW / CCW buttons) for a yaw spin on the tether. | Built in MPLAB on the laptop (Nov 25). v3.0 plus the O command. Host tests pass (87 checks). Replaced by v3.2 (same code, Bluefruit CS on pin 40). |
| [`v3.2_ble_cs_pin40`](v3.2_ble_cs_pin40) | 2026-11-26 | v3.1 with the Bluefruit CS moved from J12 pin 13 (RJ13) to pin 40 (RJ3). | v3.1 with the Bluefruit CS moved from pin 13 (RJ13) to pin 40 (RJ3); nothing else changed. Host tests pass (87 checks; the Bluetooth simulation checks CS on RJ3 for every byte). Flown on the dowel Nov 27-28. Replaced by v3.3 (auto-tune, no relay). |
| [`v3.3_autotune_no_relay`](v3.3_autotune_no_relay) | 2026-11-29 | **Auto-tune** (`AT`: two relay tests on the dowel -> Kp, Ki, Kd for 3 rules + the lean offset), lean offsets (`F`), **no relay** (battery straight to the ESCs, PIC on USB, Bluefruit VIN on pin 17). | On the dowel the drone finds its own roll or pitch gains (AT: a rate relay test, then an angle relay test, Astrom-Hagglund) and the lean offset that holds it level. No relay: the 7805 failed, the battery feeds the ESCs directly and the PIC runs on USB. Host tests pass (98 checks, including the auto-tune on a simulated dowel rig over 17 variations). Built and flashed on the laptop Nov 29: the phone link works (after a USB power cycle), but pitch and roll came out swapped because the IMU bracket turns the board 90 deg. Replaced by v3.4. |
| [`v3.4_imu_x_right`](v3.4_imu_x_right) | 2026-11-29 | The IMU sits turned 90 deg on its bracket (X arrow to the red / right side). `rig.h` `IMU_X_POINTS 'R'` and `imu.c` turn the chip's X / Y into front / left, so pitch = nose up/down and roll = white/red side again (v3.3 had them swapped). | The bracket holds the IMU with its X arrow to the red (right) side; v3.3 assumed X = front, so it read the nose going up/down as roll and the sides as pitch, and each PID drove the wrong pair of motors. rig.h IMU_X_POINTS 'R' + imu.c turn the chip's X and Y into the drone's front and left first. Nothing else changed (same commands, phone app 3.2, PC tuner v9). Host tests pass (132 checks, including a hand-tilted drone with the IMU turned all 4 ways). Built and run on the dowel Nov 29-30: pitch and roll right, the auto-tune gains held level, but at a 15 deg target it bounced around the target. Replaced by v3.5 (fine tuner, yaw). |
| [`v3.5_finetune_yaw`](v3.5_finetune_yaw) | 2026-11-30 | **Fine tuner** (`FT`: step trials up / back / down / back, one gain change at a time, kept only if two trials agree, until $\le 2\,\%$ overshoot and error; learns the lean offset and the dowel pull `KG`, reports dowel friction) and a **yaw PID** (`A,4` on the floor, `A,3` = all three, `KY` / `SY` / `FY`, its own auto-tune), smoothed targets (`SF`), calm start, spin guard. | Replaced the same day by v3.6 (the relay was fixed and put back; nothing else changed). FT runs step trials on the dowel (up, back, down, back), changes one gain at a time and keeps it only if two trials agree it is better, until overshoot <= 2 %, settled inside +/-2 % by 1.5 s and steady error <= 1 %. It also learns the lean offset and the dowel's gravity pull (KG, dowel only) and reports the dowel friction (FTWARN when it is high). Yaw PID with its own auto-tune and fine-tune on the floor; smoothed targets (SF); calm start; spin guard. Host tests pass (all earlier checks + 44 in tune_test.c on a new dowel / floor / free-flight simulator; phone app 3.3 and PC tuner v10 tested against its output). Not yet built in MPLAB. |
| [`v3.6_relay_back`](v3.6_relay_back) | 2026-11-30 | v3.5 with the **motor-power relay back** (`rig.h` `NO_RELAY 0`: ARM closes it, every stop opens it), a second yaw guard (heading 270 deg from its target) and a yaw `ATFAIL` that says to check the props. | The same day the yaw tune on the floor was found to tip the drone onto its props (v3.5 and v3.6 alike); v3.7 fixes that. The relay was fixed, so rig.h NO_RELAY = 0: ARM sends 1000 us, then closes the relay (RK4 high); every stop (X, SW1, heartbeat, phone disconnect, 60 deg, spin guard, IMU) opens it. Also a second yaw guard (the heading 270 deg from its target, counted without the +/-180 wrap -> off: a backwards yaw on the floor never reaches 250 deg/s) and a yaw ATFAIL 2 that says to check the props. Fine tuner, yaw PID and everything else as v3.5. Host tests pass (49 in tune_test.c, including the relay through a fine-tune and backwards props). Not yet built in MPLAB. |
| [`v3.7_yaw_floor_level`](v3.7_yaw_floor_level) | 2026-11-30 | **Yaw on the floor without tipping**: in `A,4` roll and pitch hold it level (P, D, lean offsets; integrals only while a side lifts), the yaw push takes $\frac{y^2}{2x}$ off all four motors so it adds no lift, and the yaw auto-tune is limited to 200 µs. | Replaced the same day by v3.8 (changing the throttle in flight no longer clears the integrals); everything below is in v3.8 too. With v3.5 / v3.6 the yaw tune on the floor tipped the drone onto its props. The simulator's floor can now tip (legs hold at most (m g - thrust) x L) and showed why: A,4 zeroed RC and PC (lean offsets too), the yaw auto-tune's stage 2 pushed +/-500 us (two motors at 2000 us), and any yaw push adds lift ((x+y)^2+(x-y)^2 = 2x^2+2y^2). Now: in A,4 roll and pitch hold it level at 0 (P, D, lean offsets; integrals only while a side lifts), all four motors lose y^2/(2x) so the yaw push adds no lift, and the yaw auto-tune is limited to +/-200 us. Simulator: no tip-over in 16 floor runs (worst tilt 3.8 deg). Host tests pass (51 in tune_test.c). Relay as v3.6. Not yet built in MPLAB. |
| [`v3.8_flight_ready`](v3.8_flight_ready) | 2026-11-30 | **Ready to fly**: changing the throttle `B` in flight no longer clears the roll / pitch / yaw integrals (they start when the soft start first reaches T and run until the motors stop), and `HOW_TO_RUN.md` starts with the first-flight plan (2 ft tether, takeoff at liftoff + 10 µs, nudging T, landing). No height sensor: T sets the thrust. **Current.** | CURRENT. For the first flights (lift to about 2 ft and hold level). Up to v3.7 the roll / pitch / yaw integrals only ran while the soft start was done, and every new B restarted it, so each throttle nudge cleared them for a moment: 6 nudges in the simulator tilted it 3.6 deg. Now they start when the soft start first reaches T and keep running until the motors stop: 0.45 deg, the same as hovering without touching T. There is no height sensor: T sets the thrust, not the height, so the guide holds 2 ft with a tether first, then with the app's T -10 / -5 / +5 / +10 buttons (app 3.4). Simulator at 2.4 lb: hover within 0.5 deg roll / pitch, 0.35 deg heading. Host tests pass (52 in tune_test.c). Relay and wiring as v3.6 / v3.7. Not yet built in MPLAB, not yet flown. |
