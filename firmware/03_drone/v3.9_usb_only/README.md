# Drone.X v3.9 - USB only: no relay, no Bluetooth, no PDB; the PIC32 + IMU on the laptop's USB, run from PC tuner v11  (CURRENT)

| | |
|---|---|
| **Version** | v3.9 |
| **Date** | 2026-12-01 |
| **Status** | CURRENT. The drone is just the PIC32 kit + IMU (powered by the laptop's USB), the 4 ESCs and motors, and the battery through the frame's power plate. rig.h NO_RELAY 1 and the new NO_BLE 1 (bluefruit.c becomes empty functions, pin 40 is not touched): every command, the heartbeat and the data go over USB. The PIDs, tuners and safety checks are the same as v3.8. Host tests pass (12 suites; the Bluetooth driver test builds a NO_BLE 0 copy) and the whole firmware links on the PC. Not yet built in MPLAB, not yet flown. |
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
ESC red 5 V wires . NOT connected (the ESCs are powered by the battery through the frame's power plate)
Motor power ...... NO relay, NO PDB (v3.9): battery -> the frame's power plate -> the 4 ESCs
                   every stop = 1000 us to the ESCs; pull the battery to cut motor power
PIC32 + IMU power  the laptop's USB, which is also the only link (PC tuner v11; no Bluetooth: rig.h NO_BLE 1)
Free J12 pins .... 17 and 40 (old Bluefruit), 33 and 34 (old relay)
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
| `wiring_v3.9.png` |  |
| `wiring_v3.9.svg` |  |
| `Drone.X/BLE_INTEGRATION_VERSION.txt` | One-line version note. |
| `Drone.X/Makefile` | MPLAB X project makefile. |
| `Drone.X/autotune.c` | Auto-tune (AT): two relay tests on the dowel (rate, then angle; Astrom-Hagglund) -> Ku, Tu -> Kp, Ki, Kd for 3 rules, plus the lean offset. |
| `Drone.X/autotune.h` | Auto-tune state, settings (d1, d2, h1, h2, rule), results, fail codes and functions, with the math in the header comment. |
| `Drone.X/bluefruit.c` | Bluefruit LE SPI Friend driver. With rig.h NO_BLE 1 (v3.9) it is empty functions: nothing is ever connected or sent and SPI1 only talks to the IMU. NO_BLE 0 builds the full driver (v3.2 - v3.8). |
| `Drone.X/bluefruit.h` | Bluetooth functions and shared link state. |
| `Drone.X/config.bits` | Configuration bits (120 MHz SYSCLK, 60 MHz PBCLK). `#include`d by main.c, never added as a source file. |
| `Drone.X/control.c` | The 4 ms control loop (Timer4 interrupt): IMU -> filter -> roll PID + pitch PID (+ lean offsets) or the auto-tune relay -> 4-motor mixer, plus arming, soft start and every safety check (no relay: stop = 1000 us). |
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
| `Drone.X/rig.h` | Which rig and how it is wired: RIG_SEESAW 0 (drone), NO_RELAY 1 (no relay: stops = 1000 us), NO_BLE 1 (no Bluetooth: everything over USB), and IMU_X_POINTS (which way the IMU's X arrow points). |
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
