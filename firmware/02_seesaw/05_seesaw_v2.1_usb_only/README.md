# Seesaw.X v2.1 - USB only (no Bluetooth, no PDB, no relay): the seesaw v2 print run from the Seesaw Tuner

| | |
|---|---|
| **Version** | seesaw v2.1 |
| **Date** | 2026-12-01 |
| **Status** | Replaced the same day by v3.0 (the drone code on the seesaw, with auto-tune and fine-tune); same wiring. v2.0 with rig.h NO_BLE 1 (bluefruit.c becomes empty functions): the PIC32 + IMU run on the laptop's USB, the battery feeds both ESCs through a plug-in Y lead, and every command, the heartbeat and the data go over USB from the Seesaw Tuner 1.1. Host tests pass (98 checks; the Bluetooth driver test builds a NO_BLE 0 copy), the whole firmware links on the PC. setup/ has the setup sheet and the labeled pictures. Not yet built in MPLAB. |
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
Motor power ...... NO relay, NO PDB (v2.1): battery -> plug-in Y lead -> both ESCs
                   every stop = 1000 us to the ESCs; pull the battery to cut motor power
PIC32 + IMU power  the laptop's USB, which is also the only link (Seesaw Tuner 1.1; no Bluetooth: rig.h NO_BLE 1)
Free J12 pins .... 17 and 40 (old Bluefruit)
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
| `Seesaw.X/bluefruit.c` | Bluefruit LE SPI Friend driver. With rig.h NO_BLE 1 (v2.1) it is empty functions: nothing is ever connected or sent and SPI1 only talks to the IMU. NO_BLE 0 builds the full driver (v2.0). |
| `Seesaw.X/bluefruit.h` | Bluetooth functions and shared link state. |
| `Seesaw.X/config.bits` | Configuration bits (120 MHz SYSCLK, 60 MHz PBCLK). `#include`d by main.c, never added as a source file. |
| `Seesaw.X/control.c` | The seesaw's 4 ms control loop (Timer4 interrupt): IMU -> filter -> ONE PID on the beam angle -> ESC 1 = T + RC, ESC 2 = T - RC, plus arming, soft start, the 40 deg cutoff and the stuck-on-a-post stop. |
| `Seesaw.X/control.h` | Seesaw state (gains, target angle, throttle, lean offset, RC, the 2 pulses), the 40 / 25 / 28 deg limits and the control-loop functions. |
| `Seesaw.X/delay.c` | Timer3 millisecond delays. |
| `Seesaw.X/delay.h` | Delay functions. |
| `Seesaw.X/imu.c` | LSM6DSO IMU driver over SPI1 and the complementary filter (roll, pitch, yaw). |
| `Seesaw.X/imu.h` | IMU angles/rates and the IMU functions. |
| `Seesaw.X/main.c` | Program entry: start-up, then the main loop (PuTTY keys, tuner/phone commands, status). |
| `Seesaw.X/motors.c` | ESC pulse outputs: Timer2 at 50 Hz with OC1-OC4 (the seesaw uses ESC 1 = left arm, ESC 2 = right arm), the per-motor trims and the live +/- per motor. |
| `Seesaw.X/motors.h` | Pulse limits (1000/2000 us), the seesaw's two ESC pins, the per-motor trim #defines and the motor functions. |
| `Seesaw.X/noise.c` | 60 s IMU noise test (RMS noise, jitter, drift) with PASS/FAIL. |
| `Seesaw.X/noise.h` | Noise-test functions and flag. |
| `Seesaw.X/pid.c` | PID math (one step, with anti-windup). |
| `Seesaw.X/pid.h` | PID function prototype and the loop time. |
| `Seesaw.X/rig.h` | Which rig and how it is wired: RIG_SEESAW 1 (the seesaw), NO_RELAY 1, and NO_BLE 1 (no Bluetooth: everything over USB from the Seesaw Tuner). |
| `Seesaw.X/tuner.c` | Seesaw tuner protocol (PC or phone): gains, target angle, throttle, soft start, lean offset, live +/- per motor, step tests (R), SEQUENCES (Q), recorded data to the PC and (thinned out) to the phone. |
| `Seesaw.X/tuner.h` | Seesaw tuner functions and the shared run state (step test or sequence). |
| `Seesaw.X/uart.c` | UART2 link to the PC (PuTTY and the PC tuner) with an interrupt-driven receive buffer. |
| `Seesaw.X/uart.h` | UART2 functions. |
| `host_tests/run_tests.sh` | Runs every host test with gcc (Linux, macOS or WSL). |
| `host_tests/seesaw_fly_test.c` | Host test: the seesaw v2 print simulated (motor lag, 50 Hz ESC frames, friction, stop posts, gyro noise) with the real 4 ms loop: holds angles, step test, sequence, heavy side, wrong sign; writes the real firmware output for the app / tuner tests. |
| `host_tests/seesaw_test.c` | Host test: every seesaw command, the two-motor mixer, the 25 deg target limit, the 40 deg cutoff, stuck-on-a-post, step tests and sequences (the recorded staircase), the PC dumps. |
| `host_tests/sim_ble.c` | Host test: the Bluetooth driver against a simulated Bluefruit module, and seesaw step tests / sequences to the phone. |
| `host_tests/stubs_ble.c` | Host test: empty Bluetooth functions for the tests that do not use Bluetooth. |
| `host_tests/stubs_ble_cap.c` | Host test: Bluetooth stand-in that keeps everything sent to the phone (a phone is 'connected'). |
| `setup/SETUP.md` | Notes that came with this version. |
| `setup/make_diagrams.py` |  |
| `setup/render_complete_setup.py` |  |
| `Seesaw.X/nbproject/configurations.xml` |  |
| `Seesaw.X/nbproject/project.xml` |  |
| `host_tests/stub/defs.c` | Host test support: the stand-in PIC32 registers (plain variables). |
| `host_tests/stub/p32xxxx.h` | Host test support: stand-in PIC32 register declarations. |
| `host_tests/stub/xc.h` | Host test support: stand-in for <xc.h> so the firmware compiles with gcc. |
| `setup/visuals/0_complete_setup_labeled.png` |  |
| `setup/visuals/0b_base_wiring_closeup.png` |  |
| `setup/visuals/1_front_view.png` |  |
| `setup/visuals/1_front_view.svg` |  |
| `setup/visuals/2_wiring_J12.png` |  |
| `setup/visuals/2_wiring_J12.svg` |  |
| `setup/visuals/3_render_assembled.png` |  |
| `setup/visuals/4_render_exploded.png` |  |
| `setup/visuals/5_render_hub_imu_seat.png` |  |
| `setup/visuals/6_render_side_at_stop.png` |  |
| `host_tests/stub/sys/attribs.h` | Host test support: stand-in for <sys/attribs.h> (__ISR becomes nothing). |
