# Drone.X v3.8 - ready to fly: changing the throttle in flight keeps the integrals, a first-flight plan (tether, takeoff, nudging T, landing)

| | |
|---|---|
| **Version** | v3.8 |
| **Date** | 2026-11-30 |
| **Status** | Replaced Dec 1 by v3.9 (USB only: no relay, no Bluetooth); the flying changes are the same in v3.9. For the first flights (lift to about 2 ft and hold level). Up to v3.7 the roll / pitch / yaw integrals only ran while the soft start was done, and every new B restarted it, so each throttle nudge cleared them for a moment: 6 nudges in the simulator tilted it 3.6 deg. Now they start when the soft start first reaches T and keep running until the motors stop: 0.45 deg, the same as hovering without touching T. There is no height sensor: T sets the thrust, not the height, so the guide holds 2 ft with a tether first, then with the app's T -10 / -5 / +5 / +10 buttons (app 3.4). Simulator at 2.4 lb: hover within 0.5 deg roll / pitch, 0.35 deg heading. Host tests pass (52 in tune_test.c). Relay and wiring as v3.6 / v3.7. Not yet built in MPLAB, not yet flown. |
| **Board** | PIC32MZ2048EFM144 EF Starter Kit, MPLAB X 6.15, XC32, config.bits (120 MHz SYSCLK, 60 MHz PBCLK) |

## J12 pinout for this version

```text
IMU LSM6DSO (SPI1 mode 3, CS on pin 16)
  3V3 pin 1   GND pin 6   SCL/SCK pin 23 (RD1)   SDA/MOSI pin 37 (RD10)
  SDO/MISO pin 7 (RA14)   CS pin 16 (RK1)
IMU mount (v3.4): flat, chip side up, X arrow -> RED (right) arms, Y arrow -> front (rig.h IMU_X_POINTS 'R')
ESC 1 front-left .. signal J12 pin 11 (RD0 -> OC1)   ground pin 14
ESC 2 front-right . signal J12 pin 12 (RF2 -> OC2)   ground pin 20
ESC 3 back-left ... signal J12 pin 21 (RF4 -> OC3)   ground pin 25
ESC 4 back-right .. signal J12 pin 19 (RF5 -> OC4)   ground pin 30
ESC red 5 V wires . NOT connected (ESCs are powered by the battery/PDB)
Bluefruit SPI Friend (shares SPI1 with the IMU through splitter wires)
  VIN pin 17 (+3.3 V: pin 2 is dead on USB power, v3.3)   GND any J12 GND pin (e.g. 9)
  SCK pin 23   MOSI pin 37   MISO pin 7   CS pin 40 (RJ3)   IRQ and RST not connected
Motor-power relay . CH1 = J12 pin 33 (RK4), HIGH = motor power ON, LOW/reset = power cut (back in v3.6)
                   relay ground J12 pin 34; battery + -> relay COM -> NO -> plate + pad (ESCs); rig.h NO_RELAY 0
PIC power ........ the laptop's USB (Bluefruit VIN stays on pin 17)
PC serial (PuTTY / PID tuner) . UART2 over the J11 USB port, 115200 baud
  pins 8 (RG6) and 10 (RB14) are the PC link: never wire them, never press SW3
Kit LEDs LED1-3 = RH0-RH2   SW1 = RB12   SW2 = RB13
```

Every `.c` and `.h` file starts with the same pinout in a comment, and every function has a title block above it.

## How to use it

1. Download the repo (Code > Download ZIP) and copy the `Drone.X` folder somewhere (e.g. `MPLABXProjects`).
2. In MPLAB X: **File > Open Project** and pick `Drone.X`. It is already set up for the PIC32MZ2048EFM144 and XC32.
3. Build and program.

**Host tests** (PC only, needs gcc): `sh host_tests/run_tests.sh` from this folder. They test the logic, not the real hardware.

## Files

| File | What it is |
|---|---|
| `HOW_TO_RUN.md` | Notes that came with this version. |
| `Drone.X/BLE_INTEGRATION_VERSION.txt` | One-line version note. |
| `Drone.X/Makefile` | MPLAB X project makefile. |
| `Drone.X/autotune.c` | Auto-tune (AT): two relay tests on the dowel (rate, then angle; Astrom-Hagglund) -> Ku, Tu -> Kp, Ki, Kd for 3 rules, plus the lean offset. |
| `Drone.X/autotune.h` | Auto-tune state, settings (d1, d2, h1, h2, rule), results, fail codes and functions, with the math in the header comment. |
| `Drone.X/bluefruit.c` | Adafruit Bluefruit LE SPI Friend driver (SDEP over SPI1, shared with the IMU): the phone link. |
| `Drone.X/bluefruit.h` | Bluetooth functions and shared link state. |
| `Drone.X/config.bits` | Configuration bits (120 MHz SYSCLK, 60 MHz PBCLK). `#include`d by main.c, never added as a source file. |
| `Drone.X/control.c` | The 4 ms control loop (Timer4 interrupt): IMU -> filter -> smoothed targets -> roll, pitch and YAW PIDs (+ lean offsets, dowel pull; in Yaw only roll and pitch hold it level; the integrals keep running when the throttle changes in flight) -> 4-motor mixer (the yaw push adds no lift), plus arming, the relay, soft start, calm start and every safety check. |
| `Drone.X/control.h` | Shared flight state (axis, throttle, gains, targets, lean offsets, RC, PC, the 4 pulses; motor mode 3 = auto-tune) and the control-loop functions. |
| `Drone.X/delay.c` | Timer3 millisecond delays. |
| `Drone.X/delay.h` | Delay functions. |
| `Drone.X/finetune.c` | Fine tuner (FT, v3.5): step trials up / back / down / back on the real drone, scored the same way every time; one gain change per trial, kept only if two trials agree; learns the lean offset and the dowel pull; reports dowel friction. |
| `Drone.X/finetune.h` | How the fine tuner works (trial, score, which gain, limits, safety), its state and functions. |
| `Drone.X/imu.c` | LSM6DSO IMU on SPI1: settings, calibration, then every 4 ms the chip's X / Y turned into the drone's front / left (rig.h IMU_X_POINTS) and the complementary filter -> roll, pitch, yaw. |
| `Drone.X/imu.h` | IMU angles, rates and the sign rules in drone terms (roll + = left side up, pitch + = nose up), whichever way the board is turned, plus the IMU functions. |
| `Drone.X/main.c` | Program entry: start-up, then the main loop (PuTTY keys, tuner/phone commands, status). |
| `Drone.X/motors.c` | ESC pulse outputs: Timer2 at 50 Hz with OC1-OC4, the motor-power relay pin, the per-motor trims and the live +/- per motor (O command). |
| `Drone.X/motors.h` | Pulse limits (1000/2000 us), the per-motor trim #defines, the live +/- limit (200 us) and the motor functions. |
| `Drone.X/noise.c` | 60 s IMU noise test (RMS noise, jitter, drift) with PASS/FAIL. |
| `Drone.X/noise.h` | Noise-test functions and flag. |
| `Drone.X/pid.c` | PID math (one step, with anti-windup). |
| `Drone.X/pid.h` | PID function prototype and the loop time. |
| `Drone.X/rig.h` | Which rig this build drives (RIG_SEESAW), how motor power is wired (NO_RELAY 0 = the relay on pin 33 is back) and which way the IMU's X arrow points (IMU_X_POINTS 'R'). |
| `Drone.X/tuner.c` | PID-tuner protocol (PC or phone): axis, gains, targets, throttle, soft start, live +/- per motor, lean offsets, AUTO-TUNE (AT / ATS / ATR) and its results, recorded runs, live data. |
| `Drone.X/tuner.h` | Tuner functions, the shared run state (step test or auto-tune recording) and the auto-tune hooks for the 4 ms loop. |
| `Drone.X/uart.c` | UART2 link to the PC (PuTTY and the PC tuner) with an interrupt-driven receive buffer. |
| `Drone.X/uart.h` | UART2 functions. |
| `host_tests/at_grid.c` | Host tool: grid search of the auto-tune rule numbers (c1, c2, f) on the simulated rig. |
| `host_tests/autotune_test.c` | Host test: auto-tunes a simulated dowel rig (motor lag, 50 Hz ESC frames, gyro noise, lean, friction) and free flight with the real 4 ms loop, 17 variations, KILL, refusals; writes the real firmware output for the app / tuner tests. |
| `host_tests/fly_test.c` | Host test: flies a simulated drone (physics model in place of the IMU) with the real 4 ms loop: levels each axis, holds the demo angles, a wrong sign ends at the tip cutoff. |
| `host_tests/fw_test.c` | Host test: arming, relay, heartbeat, motor output and PC data (runs on a PC with gcc). |
| `host_tests/imu_mount_test.c` | Host test (v3.4): tilts the drone by hand through the real imu_calc() with the IMU board turned all 4 ways (built once per IMU_X_POINTS) and reproduces v3.3's pitch / roll swap. |
| `host_tests/mix_test.c` | Host test: the two PIDs, the 4-motor mixer signs, one axis at a time, every v3.x command including O (live +/- per motor), and the step-test dumps. |
| `host_tests/run_tests.sh` | Runs every host test with gcc (Linux, macOS or WSL). |
| `host_tests/sim_ble.c` | Host test: the Bluetooth driver against a simulated Bluefruit module (RUN_BEGIN with dec and kind). |
| `host_tests/sim_harness.h` | Host test support (v3.5): runs the real 4 ms loop on sim_model.h and does what main() does between loops; step-test scoring written apart from finetune.c. |
| `host_tests/sim_model.h` | Host test support (v3.5): the simulated drone: dowel (pendulum, Coulomb friction, stick-slip), floor (yaw with grip), free flight, motor lag, 50 Hz ESC frames, gyro noise, gusts. |
| `host_tests/stubs_ble.c` | Host test: empty Bluetooth functions for the tests that do not use Bluetooth. |
| `host_tests/stubs_ble_cap.c` | Host test: Bluetooth stand-in that keeps everything sent to the phone (a phone is 'connected'). |
| `host_tests/trim_test.c` | Host test: the per-motor trims (built with test trim values). |
| `host_tests/tune_test.c` | Host test (v3.5): fine tuner on simulated dowels (roll, pitch, a top-heavy drone, a sticky dowel), repeatability, stopping it, yaw auto-tune and fine-tune on the floor, then all three PIDs in simulated free flight; writes fw_out for the app / PC tuner tests. |
| `host_tests/v12_test.c` | Host test: the 60 deg tip cutoff and the end of a recorded run. |
| `Drone.X/nbproject/configurations.xml` |  |
| `Drone.X/nbproject/project.xml` |  |
| `host_tests/stub/defs.c` | Host test support: the stand-in PIC32 registers (plain variables). |
| `host_tests/stub/p32xxxx.h` | Host test support: stand-in PIC32 register declarations. |
| `host_tests/stub/xc.h` | Host test support: stand-in for <xc.h> so the firmware compiles with gcc. |
| `host_tests/stub/sys/attribs.h` | Host test support: stand-in for <sys/attribs.h> (__ISR becomes nothing). |
