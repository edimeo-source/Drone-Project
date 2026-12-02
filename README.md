# ELC275 Capstone: Self-Leveling Quadcopter on a PIC32MZ

**Ethan DiMeo, Delaware Tech ELC275 (Microprocessor Systems), Fall 2026. Final demo: Dec 2, 2026.**

An F450 quad frame flown by a **PIC32MZ2048EFM144 EF Starter Kit**. It uses:

- an **LSM6DSO IMU** on SPI;
- four ESCs and 2212/920 KV motors;
- an **Adafruit Bluefruit LE SPI Friend** for the phone link;
- a **motor-power relay** in v1.0 - v3.2 that cut power on a STOP, a failed check or a lost heartbeat (removed in v3.3 after the 7805 failed: the battery feeds the ESCs directly, the PIC runs on USB, and every stop sets the ESCs to 1000 us);
- a **PID tuner** (PC app and Android app) that records step tests and graphs them;
- since v3.3, an **auto-tune**: on the dowel the drone finds its own roll or pitch gains and the lean offset that holds it level;
- since v3.4, the IMU may sit **turned on its bracket**: `rig.h` `IMU_X_POINTS` tells the firmware where the board's X arrow points (now: the red / right side), so pitch and roll always follow the drone;
- since v3.5, a **fine tuner** (`FT`: step trials on the dowel polish the gains until the drone sits on the target, $\le 2\,\%$ overshoot and error) and a **yaw PID** (heading hold and turns, tuned on the floor), so all three axes can fly together;
- since v3.6, the **motor-power relay is back** (fixed): ARM closes it, every stop cuts motor power again;
- since v3.7, the yaw tune on the floor **can't tip it over**: roll and pitch hold it level and the yaw push adds no lift;
- since v3.8, it is **ready for the first flights**: changing the throttle in flight no longer upsets the level hold, and the guide has a tethered first-flight plan (there is no height sensor: the throttle sets the thrust, not the height);
- since v3.9, it is **USB only**: no relay, no Bluetooth, no PDB. The PIC32 and IMU run on the laptop's USB, the battery feeds the ESCs, and the PC tuner runs everything;
- a **backup seesaw rig** (seesaw v2 print + Seesaw.X v3.0 = the drone code with **auto-tune and fine-tune**, USB only, + its own PC tuner) for the demo.

The first stage follows the professor's plan: a tethered drone, two PWM groups (front pair and back pair), and a **pitch-only PID**.

This repo holds **every software version from the first draft to the current firmware**. It also holds every 3D-printed part, version by version.

The firmware is in the order it was written. Every `.c` / `.h` file starts with a comment block that gives:

- what the file is;
- its version and date;
- whether it worked;
- **the J12 pinout for that version**;
- a list of its functions.

**Every function and type has a title block** right above it. The code itself is exactly as it ran: only comments were added.

---

## Start here (current versions)

| What | Where |
|---|---|
| Drone firmware (MPLAB X project) | [`firmware/03_drone/v3.9_usb_only/Drone.X`](firmware/03_drone/v3.9_usb_only/Drone.X) |
| How to run v3.9: **USB-only wiring** (what's on the drone, power-up order, stopping), then the **first flight** (can it hold 2 ft and stay level, the tether, takeoff, nudging T, landing), the v3.7 yaw-on-the-floor guide and the v3.5 guide (tuning order: roll and pitch on the dowel, `AT` then `FT`; yaw on the floor; then all three; the commands, how it works) | [`firmware/03_drone/v3.9_usb_only/HOW_TO_RUN.md`](firmware/03_drone/v3.9_usb_only/HOW_TO_RUN.md) |
| PC PID tuner (USB) | [`tools/pc_pid_tuner/v11_usb_2026-12-01_CURRENT`](tools/pc_pid_tuner/v11_usb_2026-12-01_CURRENT) |
| Android app | not used from v3.9 (no Bluetooth); the last one is [`tools/android_drone_tuner/v3.4_flight_2026-11-30`](tools/android_drone_tuner/v3.4_flight_2026-11-30) |
| **Backup rig: the seesaw** (v3.0: **auto-tune + fine-tune**) - firmware + guide | [`firmware/02_seesaw/06_seesaw_v3.0_autotune`](firmware/02_seesaw/06_seesaw_v3.0_autotune) ([`HOW_TO_RUN.md`](firmware/02_seesaw/06_seesaw_v3.0_autotune/HOW_TO_RUN.md)); setup pictures (same wiring): [`05_seesaw_v2.1_usb_only/setup/SETUP.md`](firmware/02_seesaw/05_seesaw_v2.1_usb_only/setup/SETUP.md) |
| Seesaw PC tuner (USB, auto-tune + fine-tune boxes) | [`tools/pc_seesaw_tuner/v2.0_autotune_finetune_2026-12-01_CURRENT`](tools/pc_seesaw_tuner/v2.0_autotune_finetune_2026-12-01_CURRENT) |
| Seesaw v2 to print | [`cad/08_seesaw_v2_CURRENT`](cad/08_seesaw_v2_CURRENT) |
| Electronics tray to print | [`cad/07_box_v5_honeycomb_tray_CURRENT`](cad/07_box_v5_honeycomb_tray_CURRENT) (+ collar v3.1 from [`cad/04_box_v3_tray_and_collar`](cad/04_box_v3_tray_and_collar)) |
| Sensor deck to print | [`cad/sensor_deck/v3_1_CURRENT`](cad/sensor_deck/v3_1_CURRENT) (puts the IMU's X arrow to the front: set `rig.h` `IMU_X_POINTS 'F'` if you switch to it) |
| Replacement landing leg (legs are off since Nov 25) | [`cad/landing_leg/v1_CURRENT`](cad/landing_leg/v1_CURRENT) |
| Full J12 pinout, every version | [`docs/PINOUT.md`](docs/PINOUT.md) |
| Wiring diagrams | [`docs/wiring`](docs/wiring) |

## I want to...

| ...do this | Open this (single file: copy it into `main.c`, put `config.bits` next to it) |
|---|---|
| **Find which motor is which / check wiring and spin direction** (type `RR 1150` in PuTTY) | [`01_bench_tests/10_motor_id_test`](firmware/01_bench_tests/10_motor_id_test) |
| **Make all 4 motors push the same** (kitchen-scale sweep, prints trims) | [`01_bench_tests/11_motor_calibration_test`](firmware/01_bench_tests/11_motor_calibration_test) |
| **Find the lowest pulse that lifts the drone** (props on, tied down; `ALL 1300` then `+`) | [`01_bench_tests/12_liftoff_throttle_test`](firmware/01_bench_tests/12_liftoff_throttle_test) |
| Spin **one** motor (ESC 1) slowly | [`01_bench_tests/06_motor_spin_test_esc1_only`](firmware/01_bench_tests/06_motor_spin_test_esc1_only) |
| Spin all 4 motors **one at a time** (check directions) | [`01_bench_tests/05_motor_spin_test_one_at_a_time`](firmware/01_bench_tests/05_motor_spin_test_one_at_a_time) |
| Spin all 4 motors **together** | [`01_bench_tests/08_motor_test_all4_together`](firmware/01_bench_tests/08_motor_test_all4_together) |
| **Calibrate the ESCs** (same 1.0-2.0 ms range on all 4; PuTTY only, through the relay) | [`01_bench_tests/13_esc_calibrate_relay`](firmware/01_bench_tests/13_esc_calibrate_relay) |
| Run 2 ESCs to full speed | [`01_bench_tests/01_esc_full_speed`](firmware/01_bench_tests/01_esc_full_speed) |
| Check the IMU wiring (WHO_AM_I = 0x6C) | [`01_bench_tests/04_imu_wiring_test`](firmware/01_bench_tests/04_imu_wiring_test) |
| Read IMU angles | [`01_bench_tests/03_imu_roll_pitch_yaw_spi`](firmware/01_bench_tests/03_imu_roll_pitch_yaw_spi) |
| Click the relay from the phone (START/STOP) | [`01_bench_tests/09_bluefruit_relay_test`](firmware/01_bench_tests/09_bluefruit_relay_test) |
| **Run the seesaw demo** (auto-tune, fine-tune, any angle -25..25, step tests, sequences) | [`02_seesaw/06_seesaw_v3.0_autotune`](firmware/02_seesaw/06_seesaw_v3.0_autotune) |
| **Fly it for the first time** (tethered to about 2 ft, then free) | [`03_drone/v3.9_usb_only/HOW_TO_RUN.md`](firmware/03_drone/v3.9_usb_only/HOW_TO_RUN.md) |
| **Auto-tune the drone on the dowel** (it finds its own gains + lean offset) | [`03_drone/v3.9_usb_only/HOW_TO_RUN.md`](firmware/03_drone/v3.9_usb_only/HOW_TO_RUN.md) |
| **Fine-tune it so it sits on the target** (no bouncing around 15 deg) and **tune yaw on the floor** | [`03_drone/v3.9_usb_only/HOW_TO_RUN.md`](firmware/03_drone/v3.9_usb_only/HOW_TO_RUN.md) |
| **Pitch and roll look swapped / the IMU sits turned** (one letter in `rig.h`) | [`03_drone/v3.4_imu_x_right/HOW_TO_RUN.md`](firmware/03_drone/v3.4_imu_x_right/HOW_TO_RUN.md) |
| Find the liftoff pulse | [`01_bench_tests/12_liftoff_throttle_test`](firmware/01_bench_tests/12_liftoff_throttle_test) |
| Match the 4 motors (trims) | [`01_bench_tests/11_motor_calibration_test`](firmware/01_bench_tests/11_motor_calibration_test) |
| Fly / tune the drone | [`03_drone/v3.9_usb_only`](firmware/03_drone/v3.9_usb_only) |
| **Stop the drone spinning on the tether** (motor adjust buttons) | [`03_drone/v3.2_ble_cs_pin40/HOW_TO_RUN.md`](firmware/03_drone/v3.2_ble_cs_pin40/HOW_TO_RUN.md) section 5 |

## Every version, in order

| Date | Version | What changed | Folder |
|---|---|---|---|
| 2026-11-04 | Flight-controller draft | First multi-file flight controller: I2C IMU, Bluefruit Control Pad, roll/pitch/yaw PID, X mixer | [`firmware/00_flight_controller_draft`](firmware/00_flight_controller_draft) |
| 2026-11-11 | PC tuner v1 | PID tuner GUI: gain sliders, setpoint, live and step-test graphs, demo simulator | [`tools/pc_pid_tuner/v1_serial_2026-11-11`](tools/pc_pid_tuner/v1_serial_2026-11-11) |
| 2026-11-12 | Bench: ESC full speed | Both seesaw ESCs to full speed, ESC calibration mode | [`firmware/01_bench_tests/01_esc_full_speed`](firmware/01_bench_tests/01_esc_full_speed) |
| 2026-11-12 | Bench: IMU over SPI | First SPI IMU test (CS on pin 3) | [`firmware/01_bench_tests/02_imu_spi_test`](firmware/01_bench_tests/02_imu_spi_test) |
| 2026-11-12 | Bench: roll/pitch/yaw | Complementary filter on SPI | [`firmware/01_bench_tests/03_imu_roll_pitch_yaw_spi`](firmware/01_bench_tests/03_imu_roll_pitch_yaw_spi) |
| 2026-11-12 | Seesaw single file | Whole seesaw PID in one file (I2C IMU) | [`firmware/02_seesaw/01_seesaw_pid_single_file`](firmware/02_seesaw/01_seesaw_pid_single_file) |
| 2026-11-12 | PC tuner v2 | Tuner for the seesaw code | [`tools/pc_pid_tuner/v2_serial_seesaw_2026-11-12`](tools/pc_pid_tuner/v2_serial_seesaw_2026-11-12) |
| 2026-11-15 | Bench: IMU wiring test | IMU CS moved to pin 16; full SPI wiring test | [`firmware/01_bench_tests/04_imu_wiring_test`](firmware/01_bench_tests/04_imu_wiring_test) |
| 2026-11-16 | SewSaw.X step 0-1 | Multi-file project: IMU on SPI1 mode 3, filter, PuTTY + tuner link | [`firmware/02_seesaw/02_SewSaw_step0-1`](firmware/02_seesaw/02_SewSaw_step0-1) |
| 2026-11-16 | SewSaw.X step 2-3 | motors.c added: PID drives the 2 seesaw motors | [`firmware/02_seesaw/03_SewSaw_step2-3`](firmware/02_seesaw/03_SewSaw_step2-3) |
| 2026-11-17 | Bench: spin tests | Spin direction of every motor (also 06_..._esc1_only) | [`firmware/01_bench_tests/05_motor_spin_test_one_at_a_time`](firmware/01_bench_tests/05_motor_spin_test_one_at_a_time) |
| 2026-11-18 | Bench: ESC calibrate, all 4 | Calibrate all 4 ESCs, then spin all 4 together (08_...) | [`firmware/01_bench_tests/07_esc_calibrate`](firmware/01_bench_tests/07_esc_calibrate) |
| 2026-11-18 | Drone.X v0.1 | SewSaw code moved to the quad: 4 ESCs, front/back pairs, pitch PID | [`firmware/03_drone/v0.1_first_drone_firmware`](firmware/03_drone/v0.1_first_drone_firmware) |
| 2026-11-18 | PC tuner v3 | Tuner for the drone (front/back pulses) | [`tools/pc_pid_tuner/v3_serial_drone_2026-11-18`](tools/pc_pid_tuner/v3_serial_drone_2026-11-18) |
| 2026-11-18 | CAD: case v0, box rev 1, box v2, IMU adapter v1/v2, sensor deck v3 | First printed parts | [`cad`](cad) |
| 2026-11-19 | CAD: box v3 (tray + collar) | Kit right side up, clears the landing gear | [`cad/04_box_v3_tray_and_collar`](cad/04_box_v3_tray_and_collar) |
| 2026-11-20 | Drone.X v0.2 | Partner's Bluetooth STOP/ARM draft (bluefruit.c) | [`firmware/03_drone/v0.2_bluetooth_stop_draft`](firmware/03_drone/v0.2_bluetooth_stop_draft) |
| 2026-11-20 | Drone.X v1.0 | v0.1 + v0.2 merged: Bluetooth, relay on RK4, heartbeat, BLE PC tuner | [`firmware/03_drone/v1.0_ble_integration`](firmware/03_drone/v1.0_ble_integration) |
| 2026-11-20 | Drone.X v1.1 + PC tuner v5 | 9 review fixes (USB sessions, queue, re-entry, live data routing) | [`firmware/03_drone/v1.1_ble_review_fixes`](firmware/03_drone/v1.1_ble_review_fixes) |
| 2026-11-20 | CAD: collar v3.1 | The collar still in use | [`cad/04_box_v3_tray_and_collar`](cad/04_box_v3_tray_and_collar) |
| 2026-11-22 | Drone.X v1.2 | 75 deg tip cutoff; every run recorded first, sent after | [`firmware/03_drone/v1.2_tip_cutoff_and_recorded_runs`](firmware/03_drone/v1.2_tip_cutoff_and_recorded_runs) |
| 2026-11-22 | CAD: sensor deck v3.1 | IMU + Bluefruit deck, true-front orientation | [`cad/sensor_deck/v3_1_CURRENT`](cad/sensor_deck/v3_1_CURRENT) |
| 2026-11-23 | Bench: Bluefruit + relay | Phone START/STOP switches the relay | [`firmware/01_bench_tests/09_bluefruit_relay_test`](firmware/01_bench_tests/09_bluefruit_relay_test) |
| 2026-11-23 | Drone.X v2.0 | Phone app over Bluetooth, relay kill, 500 ms heartbeat, step-test arrays to the phone | [`firmware/03_drone/v2.0_phone_app_relay_heartbeat`](firmware/03_drone/v2.0_phone_app_relay_heartbeat) |
| 2026-11-23 | PC tuner v6 + Android app 2.0 | Tuners for the v2.0 protocol | [`tools`](tools) |
| 2026-11-24 | CAD: tray v4, tray v4.1 | Relay bay in the back lobe, slot for the battery bullet leads | [`cad/06_box_v4_1_tray`](cad/06_box_v4_1_tray) |
| 2026-11-25 | Bench: motor ID test | PuTTY command spins the motor you name (RR 1150): wiring + direction check | [`firmware/01_bench_tests/10_motor_id_test`](firmware/01_bench_tests/10_motor_id_test) |
| 2026-11-25 | Bench: motor calibration test | Kitchen-scale thrust sweep, prints per-motor pulse trims | [`firmware/01_bench_tests/11_motor_calibration_test`](firmware/01_bench_tests/11_motor_calibration_test) |
| 2026-11-25 | Bench: liftoff throttle test | Full-range (to 2000 us) PuTTY control with +/- steps to find the liftoff pulse | [`firmware/01_bench_tests/12_liftoff_throttle_test`](firmware/01_bench_tests/12_liftoff_throttle_test) |
| 2026-11-25 | Bench: ESC calibrate through the relay | PuTTY-only ESC calibration for the assembled drone: 2.0 ms first, then RK4 powers the ESCs | [`firmware/01_bench_tests/13_esc_calibrate_relay`](firmware/01_bench_tests/13_esc_calibrate_relay) |
| 2026-11-25 | Drone.X v3.0 | Professor's notes: roll PID + pitch PID, 4 different pulses, tune one axis at a time, then both; soft start, motor trims | [`firmware/03_drone/v3.0_two_pid_roll_pitch`](firmware/03_drone/v3.0_two_pid_roll_pitch) |
| 2026-11-25 | PC tuner v7 + Android app 3.0 | Axis select, roll and pitch gains, throttle T, Hold row for the demo | [`tools`](tools) |
| 2026-11-25 | Drone.X v3.1 | The drone spun counterclockwise on the tether: live + / - per motor (O command), turn CW / CCW buttons | [`firmware/03_drone/v3.1_motor_adjust_buttons`](firmware/03_drone/v3.1_motor_adjust_buttons) |
| 2026-11-26 | Drone.X v3.2 | Bluefruit CS moved from J12 pin 13 to pin 40 (RJ3); nothing else changed | [`firmware/03_drone/v3.2_ble_cs_pin40`](firmware/03_drone/v3.2_ble_cs_pin40) |
| 2026-11-25 | PC tuner v8 + Android app 3.1 | Motor adjust buttons for the v3.1 O command | [`tools`](tools) |
| 2026-11-25 | CAD: **tray v5 (current)** | Legs off: bigger honeycomb tray, flat bottom to land on, same collar v3.1 | [`cad/07_box_v5_honeycomb_tray_CURRENT`](cad/07_box_v5_honeycomb_tray_CURRENT) |
| 2026-11-25 | CAD: replacement landing leg v1 | A stock leg broke on the tether: printed copy on the measured bracket, about 20.8 g | [`cad/landing_leg/v1_CURRENT`](cad/landing_leg/v1_CURRENT) |
| 2026-11-29 | Drone.X v3.3 | Auto-tune (two relay tests -> Kp, Ki, Kd + lean offset), lean offsets F, no relay (the 7805 failed: battery straight to the ESCs, PIC on USB, Bluefruit VIN on pin 17) | [`firmware/03_drone/v3.3_autotune_no_relay`](firmware/03_drone/v3.3_autotune_no_relay) |
| 2026-11-29 | PC tuner v9 + Android app 3.2 | Auto-tune box / card, lean offsets, connect never overwrites a fresh auto-tune | [`tools`](tools) |
| 2026-11-29 | CAD: **seesaw v2 (current seesaw)** | Backup rig: 225 mm arms, 608 bearings, ESCs on the arms, IMU seat, cable shafts to the kit, stops at 30 deg, weight pockets | [`cad/08_seesaw_v2_CURRENT`](cad/08_seesaw_v2_CURRENT) |
| 2026-11-29 | Seesaw.X v2.0 | One PID on 2 ESCs from the v3.3 code: any angle -25..25, step tests, sequences (Q), 40 deg cutoff, stuck-on-a-post stop | [`firmware/02_seesaw/04_seesaw_v2`](firmware/02_seesaw/04_seesaw_v2) |
| 2026-11-29 | Seesaw Tuner (PC) v1 + Seesaw Tuner app 1.0 | The seesaw's own PC tuner (replaces PuTTY) and phone app | [`tools`](tools) |
| 2026-11-29 | Drone.X v3.4 | The IMU bracket turns the board 90 deg (X arrow to the red side): v3.3 had pitch and roll swapped, so each PID drove the wrong motor pair. rig.h IMU_X_POINTS + imu.c fix it in software | [`firmware/03_drone/v3.4_imu_x_right`](firmware/03_drone/v3.4_imu_x_right) |
| 2026-11-30 | Drone.X v3.5 | Fine tuner (FT: step trials, one gain change at a time, kept only if two trials agree; learns the lean offset and the dowel pull, reports dowel friction) and a yaw PID with its own auto-tune / fine-tune on the floor; smoothed targets | [`firmware/03_drone/v3.5_finetune_yaw`](firmware/03_drone/v3.5_finetune_yaw) |
| 2026-11-30 | PC tuner v10 + Android app 3.3 | Fine-tune box / card with every trial's line, yaw axis, gains and target, 3 lean offsets, smoothing, dowel pull | [`tools`](tools) |
| 2026-11-30 | Drone.X v3.6 | The relay is fixed and back (rig.h NO_RELAY 0: ARM closes it, every stop opens it); a second yaw guard for a backwards yaw on the floor. App 3.3.1 / tuner v10: relay wording | [`firmware/03_drone/v3.6_relay_back`](firmware/03_drone/v3.6_relay_back) |
| 2026-11-30 | Drone.X v3.7 | The yaw tune on the floor tipped the drone over: in A,4 roll / pitch now hold it level, the yaw push adds no lift (y^2/2x off all motors), the yaw auto-tune is limited to 200 us. App 3.3.2 | [`firmware/03_drone/v3.7_yaw_floor_level`](firmware/03_drone/v3.7_yaw_floor_level) |
| 2026-11-30 | Drone.X v3.8 + app 3.4 | Ready for the first flights: changing the throttle in flight keeps the integrals (each nudge used to wobble it ~3 deg); first-flight plan with a 2 ft tether. App 3.4: T -10 / -5 / +5 / +10 buttons | [`firmware/03_drone/v3.8_flight_ready`](firmware/03_drone/v3.8_flight_ready) |
| 2026-12-01 | **Drone.X v3.9 (current)** + PC tuner v11 | USB only: no relay, no Bluetooth, no PDB. PIC32 + IMU on the laptop's USB, battery to the ESCs, everything from the PC tuner (v11: USB only, Nudge T buttons) | [`firmware/03_drone/v3.9_usb_only`](firmware/03_drone/v3.9_usb_only) |
| 2026-12-01 | Seesaw.X v2.1 + Seesaw Tuner 1.1 | USB only (no Bluetooth, no PDB: a plug-in Y lead feeds both ESCs); setup sheet and labeled pictures in setup/ | [`firmware/02_seesaw/05_seesaw_v2.1_usb_only`](firmware/02_seesaw/05_seesaw_v2.1_usb_only) |
| 2026-12-01 | **Seesaw.X v3.0 (current seesaw)** + Seesaw Tuner 2.0 | The drone v3.9 code built for the seesaw (rig.h RIG_SEESAW 1): the drone's AUTO-TUNE and FINE TUNER on the beam; the PC tuner gets both boxes. Same wiring as v2.1 | [`firmware/02_seesaw/06_seesaw_v3.0_autotune`](firmware/02_seesaw/06_seesaw_v3.0_autotune) |

## Repo layout

```text
Drone-Project/
├── firmware/
│   ├── 00_flight_controller_draft/   Nov 4 practice flight controller (I2C IMU, 400 Hz ESC frame)
│   ├── 01_bench_tests/               one-file test programs: ESCs, motors, IMU, relay, motor ID, calibration, liftoff
│   ├── 02_seesaw/                    the 2-motor seesaw rig (single file, SewSaw.X, then Seesaw.X v2.0 / v2.1 / v3.0 for the v2 print)
│   └── 03_drone/                     Drone.X v0.1 -> v3.9 (each a complete MPLAB X project)
├── tools/
│   ├── pc_pid_tuner/                 PC tuner GUI, v1 -> v10 (which firmware each pairs with)
│   ├── android_drone_tuner/          phone app, v2.0 -> v3.3 (APK + source)
│   ├── pc_seesaw_tuner/              the seesaw's PC tuner (replaces PuTTY)
│   └── android_seesaw_tuner/         the seesaw's phone app (installs next to the drone app)
├── cad/                              every printed part: STL to print, STEP to edit, renders, CadQuery source
└── docs/                             pinout (every version), wiring diagrams, pinout sheets, history
```

## How the files are laid out

- **Single-file tests** (`01_bench_tests`, `02_seesaw/01_...`) are one `.c` file plus `config.bits`.
  Open the `.c` on GitHub and click **Copy raw file**. Paste it into `main.c` in a new MPLAB X project
  (PIC32MZ2048EFM144, XC32). Copy `config.bits` into the project folder.
  Never add `config.bits` as a source file: `main.c` `#include`s it.
- **Projects** (`*.X` folders) open directly in MPLAB X: **File > Open Project**.
- Each folder has a README with:
  - the version, date and status;
  - the J12 pinout;
  - how to build it;
  - what every file is.
- Function title blocks look like this:

```c
// ---------------------------------------------------------------------------------------------
// float pid(float e, float edot, float Kp, float Ki, float Kd, float *eint, float eintmax, float umax)
//   One PID step: u = Kp*e + Ki*integral(e) + Kd*edot, with anti-windup and an output limit.
// ---------------------------------------------------------------------------------------------
```

## Current J12 pinout (v3.9, USB only: the IMU and the 4 ESCs; no relay, no Bluefruit, no PDB)

```text
IMU LSM6DSO (SPI1 mode 3, CS on pin 16)
  3V3 pin 1   GND pin 6   SCL/SCK pin 23 (RD1)   SDA/MOSI pin 37 (RD10)
  SDO/MISO pin 7 (RA14)   CS pin 16 (RK1)
IMU mount (v3.4): flat, chip side up, X arrow -> RED (right) arms, Y arrow -> front (rig.h IMU_X_POINTS 'R')
ESC 1 front-left .. signal J12 pin 11 (RD0 -> OC1)   ground pin 14
ESC 2 front-right . signal J12 pin 12 (RF2 -> OC2)   ground pin 20
ESC 3 back-left ... signal J12 pin 21 (RF4 -> OC3)   ground pin 25
ESC 4 back-right .. signal J12 pin 19 (RF5 -> OC4)   ground pin 30
ESC red 5 V wires . NOT connected (the ESCs are powered by the battery through the frame's power plate)
Motor power ...... NO relay, NO PDB (v3.9): battery -> the frame's power plate -> the 4 ESCs
                   every stop = 1000 us to the ESCs; pull the battery to cut motor power
PIC32 + IMU power  the laptop's USB, which is also the only link (PC tuner v11; no Bluetooth: rig.h NO_BLE 1)
Free J12 pins .... 17 and 40 (old Bluefruit), 33 and 34 (old relay)
PC serial (PuTTY / PID tuner) . UART2 over the J11 USB port, 115200 baud
  pins 8 (RG6) and 10 (RB14) are the PC link: never wire them, never press SW3
Kit LEDs LED1-3 = RH0-RH2   SW1 = RB12   SW2 = RB13
```

The pinout of every older version is in [`docs/PINOUT.md`](docs/PINOUT.md).

## The math in the code

**ESC pulses (Timer2 + OC1-OC4, from the seesaw on).**

$$f_{T2}=\frac{60\ \text{MHz}}{64}=937{,}500\ \text{ticks/s},\qquad T=\frac{(PR2+1)\cdot 64}{60\ \text{MHz}}=\frac{18750\cdot 64}{60\times10^{6}}=20\ \text{ms}\ (50\ \text{Hz})$$

$$\text{ticks}=937.5\cdot t_{\text{pulse}}[\text{ms}]:\qquad 1.00\ \text{ms}\to 938\ (\text{stop}),\quad 1.25\ \text{ms}\to 1172,\quad 2.00\ \text{ms}\to 1875\ (\text{full})$$

The Nov 4 draft used Timer2 at 1:8 instead. Its frame was $T=\frac{18750\cdot 8}{60\ \text{MHz}}=2.5\ \text{ms}$ (400 Hz), so 1 ms = 7500 ticks.

**Control loop (Timer4 interrupt).**

$$T_{\text{loop}}=\frac{(PR4+1)\cdot 64}{60\ \text{MHz}}=\frac{3750\cdot 64}{60\times10^{6}}=4\ \text{ms}\quad(250\ \text{Hz})$$

**Angle from the accelerometer** (gravity only; signs: pitch $+$ = nose up, roll $+$ = left side up; front = the end away from the battery). Up to v3.3 the code assumed the IMU's X arrow points to the front, so $a_{front}=a_x$ and $a_{left}=a_y$. Since v3.4 the chip's readings are first turned into drone axes by `rig.h` `IMU_X_POINTS`; on the drone now the X arrow points to the red (right) side, so $a_{front}=a_y$, $a_{left}=-a_x$ (the gyro the same way):

$$\theta_{\text{roll,acc}}=\operatorname{atan2}(a_{left},\,a_z),\qquad \theta_{\text{pitch,acc}}=\operatorname{atan2}\!\left(a_{front},\ \sqrt{a_{left}^{2}+a_z^{2}}\right),\qquad \dot\theta_{\text{roll}}=\omega_{front},\qquad \dot\theta_{\text{pitch}}=-\omega_{left}$$

**Complementary filter** (98% gyro, 2% gravity; $\Delta t=0.004\ \text{s}$):

$$\theta_k=\alpha\left(\theta_{k-1}+\omega_k\,\Delta t\right)+(1-\alpha)\,\theta_{\text{acc},k},\qquad \alpha=0.98,\qquad \tau=\frac{\alpha\,\Delta t}{1-\alpha}\approx 0.196\ \text{s}$$

**PID, written the way Kevin Lynch writes it** (`pid.c`):

$$e=r-\theta,\qquad \dot e=\dot r-\dot\theta=-\omega_{\text{gyro}},\qquad E_k=\operatorname{clamp}\!\left(E_{k-1}+e_k\,\Delta t,\ \pm E_{\max}\right)$$

$$u_k=\operatorname{clamp}\!\left(K_p\,e_k+K_i\,E_k+K_d\,\dot e_k,\ \pm u_{\max}\right),\qquad E_{\max}=20\ ^{\circ}\!\cdot\text{s},\quad u_{\max}=500\ \mu\text{s}\ (\text{v2.0, v3.0})$$

**Mixer, v0.1 to v2.0 (pitch only, two PWM groups):**

$$\text{front (ESC 1, 2)}=\text{base}_{\text{front}}+u,\qquad \text{back (ESC 3, 4)}=\text{base}_{\text{back}}-u$$

**Mixer, v3.0 (professor's notes: two PIDs, all four pulses different).** The roll PID gives $RC$, the pitch PID gives $PC$, and $T$ is the throttle (slightly above liftoff):

$$
\begin{aligned}
m_{FL}&=T+PC+RC, & m_{FR}&=T+PC-RC,\\
m_{RL}&=T-PC+RC, & m_{RR}&=T-PC-RC.
\end{aligned}
$$

Tuning one axis at a time sets the other correction to 0: roll only ($PC=0$) is the left pair against the right pair, pitch only ($RC=0$) is the front pair against the back pair, the seesaw both times.
The left pair gets $+RC$ because roll $+$ = left side up: if the left is too high, $e_r<0$, so $RC<0$ and the left motors slow down.

In PID mode each pulse is kept at or above $1100\ \mu\text{s}$ so the props keep turning. Every pulse is capped at $2000\ \mu\text{s}$.
In v3.0 each motor's trim from bench test 11 is applied last: $p'=1000+g\,(p-1000)+o$.
v3.1 then adds the live offset $a_n$ from the app's motor adjust buttons ($|a_n|\le 200\ \mu\text{s}$). The turn buttons move diagonal pairs: $a_{FL}=a_{RR}=+d$, $a_{FR}=a_{RL}=-d$. The left pair and the front pair keep the same sum, so only the yaw twist changes.

**Auto-tune, v3.3 (Åström-Hägglund relay method, on the dowel).** A relay of size $d$ with hysteresis $h$ makes the loop swing with amplitude $a$ and period $T_u$, and the critical gain is

$$K_u=\frac{4d}{\pi\sqrt{a^{2}-h^{2}}}$$

Stage 1 switches the motor push $\pm d_1$ on the gyro rate, giving $K_{u1}$ (µs per °/s) and $T_{u1}$. Stage 2 closes that rate loop with $K_r=c_1K_{u1}$ and switches the rate target $\pm d_2$ on the angle, giving $K_{u2}$ (1/s) and $T_{u2}$. The firmware's PID $u=K_pe+K_i\!\int\!e\,dt-K_d\,\omega$ is exactly $u=K_r\,(K_ae-\omega)+K_i\!\int\!e\,dt$, so

$$K_d=c_1K_{u1},\qquad K_p=K_d\,c_2K_{u2}\,\frac{K_d}{K_{r,\text{used}}},\qquad K_i=\frac{K_p}{f\,T_{u2}}$$

with $(c_1,c_2,f)=(0.40,0.30,4)$ soft, $(0.40,0.40,3)$ normal, $(0.45,0.50,2)$ firm. The relay's learned bias (equal time on $+$ and $-$) becomes the lean offset: $RC=\text{PID}+FF_{roll}$, $PC=\text{PID}+FF_{pitch}$.

**Seesaw v2.0 (one PID, two ESCs):** $\text{ESC}_1=T+RC$ (left arm), $\text{ESC}_2=T-RC$ (right arm), the target held inside $\pm25^{\circ}$ (the posts stop the beam at $30^{\circ}$).

**Safety (v2.0 and v3.0).** The motors go off and the relay opens on any of these:

- SW1;
- an IMU error;
- $|\theta_{\text{pitch}}|$ or $|\theta_{\text{roll}}|>75^{\circ}$ ($60^{\circ}$ in v3.0);
- a STOP from the phone or the PC;
- no heartbeat `H` for $500\ \text{ms}$ from the link that armed it.

**v3.3 - v3.5 have no relay**: the same checks set every ESC to $1000\ \mu\text{s}$, and only unplugging the battery cuts motor power. **v3.6 has the relay back**: every check opens it again. The seesaw adds a $40^{\circ}$ cutoff and a stop after $3\ \text{s}$ stuck on a post.

## Safety rules for every program here

- **Props OFF** for every bench test. **SW1 = STOP** in every program.
- **Never wire J12 pins 8 and 10**: they are the PC serial link (PuTTY/tuner). **Never press SW3**: it is the same pin as the serial transmit.
- Wires are crimped / plug-in only (no cutting and soldering, the class rule).
- The ESC red 5 V wires are not connected.

## Not in this repo

The datasheets and the course material are not in this repo. Use the official copies:

- [LSM6DSO datasheet (ST)](https://www.st.com/resource/en/datasheet/lsm6dso.pdf)
- [PIC32MZ2048EFM144 (Microchip)](https://www.microchip.com/en-us/product/PIC32MZ2048EFM144)
- [PIC32MZ EF Starter Kit, DM320007 (Microchip)](https://www.microchip.com/en-us/development-tool/DM320007)
- [Adafruit Bluefruit LE SPI Friend guide](https://learn.adafruit.com/introducing-the-adafruit-bluefruit-spi-breakout)

The files these were checked against are:

- DS60001320H (PIC32MZ EF datasheet);
- DS70005230B (Starter Kit User's Guide, Table 2-3 "J12 Connections").
