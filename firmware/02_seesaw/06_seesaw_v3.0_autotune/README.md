# Seesaw.X v3.0 - the drone v3.9 code on the seesaw: AUTO-TUNE + FINE-TUNE on the beam, USB only  (CURRENT seesaw)

| | |
|---|---|
| **Version** | seesaw v3.0 |
| **Date** | 2026-12-01 |
| **Status** | CURRENT backup rig for the demo. The drone v3.9 project built with rig.h RIG_SEESAW 1: ESC 1 left = T + RC, ESC 2 right = T - RC, ESC 3 / 4 at 1000 us, one PID on the beam angle (A locked to 1), 35 deg cutoff and auto-tune / fine-tune stop (Dec 2; were 40 and 25), stuck-on-a-post stop, targets -25..25, Q sequences, and the drone's AUTO-TUNE (AT) and FINE TUNER (FT). Same wiring as v2.1. Host tests: the 12 drone suites built from this code with -DRIG_SEESAW=0 (184 / 184, same as v3.9) + the seesaw suite (38 checks: AT then FT from K = 0 on a simulated v2 print gives overshoot <= 0.9 % and error <= 0.2 %). The whole firmware links on the PC in both builds. Runs from the Seesaw Tuner 2.0. Not yet built in MPLAB. |
| **Board** | PIC32MZ2048EFM144 EF Starter Kit, MPLAB X 6.15, XC32, config.bits (120 MHz SYSCLK, 60 MHz PBCLK) |

## J12 pinout for this version

```text
IMU LSM6DSO (SPI1 mode 3, CS on pin 16)
  3V3 pin 1   GND pin 6   SCL/SCK pin 23 (RD1)   SDA/MOSI pin 37 (RD10)
  SDO/MISO pin 7 (RA14)   CS pin 16 (RK1)
IMU on the hub seat: X arrow ALONG THE AXLE, 'L' side toward ESC 1 -> beam angle = roll, + = LEFT arm up
ESC 1 LEFT arm ... signal J12 pin 11 (RD0 -> OC1)   ground pin 14
ESC 2 RIGHT arm .. signal J12 pin 12 (RF2 -> OC2)   ground pin 20
ESC 3 / 4 outputs  pins 21 / 19 held at 1000 us, nothing plugged in
ESC red 5 V wires . NOT connected
Motor power ...... NO relay, NO PDB: battery -> plug-in Y lead -> both ESCs (same as v2.1)
                   every stop = 1000 us to the ESCs; pull the battery to cut motor power
PIC32 + IMU power  the laptop's USB, which is also the only link (Seesaw Tuner 2.0; no Bluetooth: rig.h NO_BLE 1)
Free J12 pins .... 17 and 40 (old Bluefruit), 33 and 34 (old relay)
PC serial (PuTTY / PID tuner) . UART2 over the J11 USB port, 115200 baud
  pins 8 (RG6) and 10 (RB14) are the PC link: never wire them, never press SW3
Kit LEDs LED1-3 = RH0-RH2   SW1 = RB12   SW2 = RB13
```

Every `.c` and `.h` file starts with the same pinout in a comment, and every function has a title block above it.

## How to use it

1. Download the repo (Code > Download ZIP) and copy the `Seesaw.X` folder somewhere (e.g. `MPLABXProjects`).
2. In MPLAB X: **File > Open Project** and pick `Seesaw.X`. It is already set up for the PIC32MZ2048EFM144 and XC32.
3. Build and program.

**Host tests** (PC only, needs gcc): `sh host_tests/run_tests.sh` from this folder. They test the logic, not the real hardware.

## Files

| File | What it is |
|---|---|
| `HOW_TO_RUN.md` | Notes that came with this version. |
| `Seesaw.X/BLE_INTEGRATION_VERSION.txt` | One-line version note. |
| `Seesaw.X/Makefile` | MPLAB X project makefile. |
| `Seesaw.X/autotune.c` | Auto-tune (AT): two relay tests on the dowel (rate, then angle; Astrom-Hagglund) -> Ku, Tu -> Kp, Ki, Kd for 3 rules, plus the lean offset. |
| `Seesaw.X/autotune.h` | Auto-tune state, settings (d1, d2, h1, h2, rule), results, fail codes and functions, with the math in the header comment. |
| `Seesaw.X/bluefruit.c` | Bluefruit LE SPI Friend driver. With rig.h NO_BLE 1 (v3.9) it is empty functions: nothing is ever connected or sent and SPI1 only talks to the IMU. NO_BLE 0 builds the full driver (v3.2 - v3.8). |
| `Seesaw.X/bluefruit.h` | Bluetooth functions and shared link state. |
| `Seesaw.X/config.bits` | Configuration bits (120 MHz SYSCLK, 60 MHz PBCLK). `#include`d by main.c, never added as a source file. |
| `Seesaw.X/control.c` | The 4 ms control loop (Timer4 interrupt): IMU -> filter -> smoothed target -> the beam PID (+ lean offset, gravity pull KG) -> seesaw mixer ESC 1 = T + RC, ESC 2 = T - RC (ESC 3 / 4 at 1000 us), plus arming, soft start, the 35 deg cutoff, the stuck-on-a-post stop and the heartbeat. The auto-tune and the fine tuner's trials run here too. |
| `Seesaw.X/control.h` | Control-loop variables, the seesaw limits (TIP_LIMIT 35, SP_LIMIT 25, POST_ANGLE 28 for 3 s) and the stop reasons (OFF_POST = 7). |
| `Seesaw.X/delay.c` | Timer3 millisecond delays. |
| `Seesaw.X/delay.h` | Delay functions. |
| `Seesaw.X/finetune.c` | Fine tuner (FT, v3.5): step trials up / back / down / back on the real drone, scored the same way every time; one gain change per trial, kept only if two trials agree; learns the lean offset and the dowel pull; reports dowel friction. |
| `Seesaw.X/finetune.h` | How the fine tuner works (trial, score, which gain, limits, safety), its state and functions. |
| `Seesaw.X/imu.c` | LSM6DSO IMU on SPI1: settings, calibration, then every 4 ms the chip's X / Y turned into the drone's front / left (rig.h IMU_X_POINTS) and the complementary filter -> roll, pitch, yaw. |
| `Seesaw.X/imu.h` | IMU angles, rates and the sign rules in drone terms (roll + = left side up, pitch + = nose up), whichever way the board is turned, plus the IMU functions. |
| `Seesaw.X/main.c` | Program entry for the seesaw build: board, IMU and the ESCs set up, the seesaw banner and help, then every pass the PC (USB) command lines, the fine tuner's scoring and the reports; the PID, the auto-tune and the trials run in Timer4. |
| `Seesaw.X/motors.c` | ESC pulse outputs: Timer2 at 50 Hz with OC1-OC4, the motor-power relay pin, the per-motor trims and the live +/- per motor (O command). |
| `Seesaw.X/motors.h` | Pulse limits (1000/2000 us), the per-motor trim #defines, the live +/- limit (200 us) and the motor functions. |
| `Seesaw.X/noise.c` | 60 s IMU noise test (RMS noise, jitter, drift) with PASS/FAIL. |
| `Seesaw.X/noise.h` | Noise-test functions and flag. |
| `Seesaw.X/pid.c` | PID math (one step, with anti-windup). |
| `Seesaw.X/pid.h` | PID function prototype and the loop time. |
| `Seesaw.X/rig.h` | Which rig and how it is wired: RIG_SEESAW 1 (this project: the seesaw; the PC tests also build 0 = the drone), NO_RELAY 1, NO_BLE 1 (everything over USB), and IMU_X_POINTS 'F' (the X arrow along the axle). |
| `Seesaw.X/tuner.c` | Commands from the PC (Seesaw Tuner 2.0): gains, target (-25..25), step tests (R), sequences (Q), manual M,l,r, motor +/- O,l,r, AUTO-TUNE (AT, ATS, ATR) and FINE-TUNE (FT, FTX, KG, SF); records every run every 4 ms and sends it after. |
| `Seesaw.X/tuner.h` | Tuner functions, the shared run state (step test or auto-tune recording) and the auto-tune hooks for the 4 ms loop. |
| `Seesaw.X/uart.c` | UART2 link to the PC (PuTTY and the PC tuner) with an interrupt-driven receive buffer. |
| `Seesaw.X/uart.h` | UART2 functions. |
| `host_tests/at_grid.c` | Host tool: grid search of the auto-tune rule numbers (c1, c2, f) on the simulated rig. |
| `host_tests/autotune_test.c` | Host test: auto-tunes a simulated dowel rig (motor lag, 50 Hz ESC frames, gyro noise, lean, friction) and free flight with the real 4 ms loop, 17 variations, KILL, refusals; writes the real firmware output for the app / tuner tests. |
| `host_tests/fly_test.c` | Host test: flies a simulated drone (physics model in place of the IMU) with the real 4 ms loop: levels each axis, holds the demo angles, a wrong sign ends at the tip cutoff. |
| `host_tests/fw_test.c` | Host test: arming, relay, heartbeat, motor output and PC data (runs on a PC with gcc). |
| `host_tests/imu_mount_test.c` | Host test (v3.4): tilts the drone by hand through the real imu_calc() with the IMU board turned all 4 ways (built once per IMU_X_POINTS) and reproduces v3.3's pitch / roll swap. |
| `host_tests/mix_test.c` | Host test: the two PIDs, the 4-motor mixer signs, one axis at a time, every v3.x command including O (live +/- per motor), and the step-test dumps. |
| `host_tests/run_tests.sh` | Runs every host test with gcc (Linux, macOS or WSL). |
| `host_tests/seesaw_test.c` | Host test (seesaw v3.0): the SEESAW build flying a simulated v2 print with the real 4 ms loop: mixer, A lock, limits, M / O / Q / R, AUTO-TUNE then FINE-TUNE from K = 0 (overshoot <= 3 %, error <= 2 %), a heavy arm, the FT step cut, the 35 deg cutoff, stuck on a post; writes fw_out for the Seesaw Tuner test. |
| `host_tests/sim_ble.c` | Host test: the Bluetooth driver against a simulated Bluefruit module (RUN_BEGIN with dec and kind). |
| `host_tests/sim_harness.h` | Host test support (v3.5): runs the real 4 ms loop on sim_model.h and does what main() does between loops; step-test scoring written apart from finetune.c. |
| `host_tests/sim_model.h` | One physics model for the dowel, the ground, free flight and (v3.0) the seesaw: arm length and IMU sign are settable. |
| `host_tests/stubs_ble.c` | Host test: empty Bluetooth functions for the tests that do not use Bluetooth. |
| `host_tests/stubs_ble_cap.c` | Host test: Bluetooth stand-in that keeps everything sent to the phone (a phone is 'connected'). |
| `host_tests/trim_test.c` | Host test: the per-motor trims (built with test trim values). |
| `host_tests/tune_test.c` | Host test (v3.5): fine tuner on simulated dowels (roll, pitch, a top-heavy drone, a sticky dowel), repeatability, stopping it, yaw auto-tune and fine-tune on the floor, then all three PIDs in simulated free flight; writes fw_out for the app / PC tuner tests. |
| `host_tests/v12_test.c` | Host test: the 60 deg tip cutoff and the end of a recorded run. |
| `Seesaw.X/nbproject/configurations.xml` |  |
| `Seesaw.X/nbproject/project.xml` |  |
| `host_tests/stub/defs.c` | Host test support: the stand-in PIC32 registers (plain variables). |
| `host_tests/stub/p32xxxx.h` | Host test support: stand-in PIC32 register declarations. |
| `host_tests/stub/xc.h` | Host test support: stand-in for <xc.h> so the firmware compiles with gcc. |
| `host_tests/stub/sys/attribs.h` | Host test support: stand-in for <sys/attribs.h> (__ISR becomes nothing). |
