/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/06_seesaw_v3.0_autotune/Seesaw.X/rig.h
 *  What    : Which rig and how it is wired: RIG_SEESAW 1 (this project: the seesaw; the PC
 *            tests also build 0 = the drone), NO_RELAY 1, NO_BLE 1 (everything over USB), and
 *            IMU_X_POINTS 'F' (the X arrow along the axle).
 *  Version : seesaw v3.0   |   Date: 2026-12-01
 *  Status  : CURRENT backup rig for the demo. The drone v3.9 project built with rig.h
 *            RIG_SEESAW 1: ESC 1 left = T + RC, ESC 2 right = T - RC, ESC 3 / 4 at 1000 us, one
 *            PID on the beam angle (A locked to 1), 35 deg cutoff and auto-tune / fine-tune
 *            stop (Dec 2; were 40 and 25), stuck-on-a-post stop, targets -25..25, Q sequences,
 *            and the drone's AUTO-TUNE (AT) and FINE TUNER (FT). Same wiring as v2.1. Host
 *            tests: the 12 drone suites built from this code with -DRIG_SEESAW=0 (184 / 184,
 *            same as v3.9) + the seesaw suite (38 checks: AT then FT from K = 0 on a simulated
 *            v2 print gives overshoot <= 0.9 % and error <= 0.2 %). The whole firmware links on
 *            the PC in both builds. Runs from the Seesaw Tuner 2.0. Not yet built in MPLAB.
 *  Board   : PIC32MZ2048EFM144 EF Starter Kit, MPLAB X 6.15, XC32, config.bits (120 MHz SYSCLK,
 *            60 MHz PBCLK)
 * ---------------------------------------------------------------------------------------------
 *  J12 PINOUT FOR THIS VERSION  (PIC32MZ EF Starter Kit, J12 header)
 *    IMU LSM6DSO (SPI1 mode 3, CS on pin 16)
 *      3V3 pin 1   GND pin 6   SCL/SCK pin 23 (RD1)   SDA/MOSI pin 37 (RD10)
 *      SDO/MISO pin 7 (RA14)   CS pin 16 (RK1)
 *    IMU on the hub seat: X arrow ALONG THE AXLE, 'L' side toward ESC 1 -> beam angle = roll,
 *      + = LEFT arm up
 *    ESC 1 LEFT arm ... signal J12 pin 11 (RD0 -> OC1)   ground pin 14
 *    ESC 2 RIGHT arm .. signal J12 pin 12 (RF2 -> OC2)   ground pin 20
 *    ESC 3 / 4 outputs  pins 21 / 19 held at 1000 us, nothing plugged in
 *    ESC red 5 V wires . NOT connected
 *    Motor power ...... NO relay, NO PDB: battery -> plug-in Y lead -> both ESCs (same as
 *      v2.1)
 *                       every stop = 1000 us to the ESCs; pull the battery to cut motor power
 *    PIC32 + IMU power  the laptop's USB, which is also the only link (Seesaw Tuner 2.0; no
 *      Bluetooth: rig.h NO_BLE 1)
 *    Free J12 pins .... 17 and 40 (old Bluefruit), 33 and 34 (old relay)
 *    PC serial (PuTTY / PID tuner) . UART2 over the J11 USB port, 115200 baud
 *      pins 8 (RG6) and 10 (RB14) are the PC link: never wire them, never press SW3
 *    Kit LEDs LED1-3 = RH0-RH2   SW1 = RB12   SW2 = RB13
 * ============================================================================================ */

#ifndef RIG_H
#define RIG_H

// ELC 275 capstone - which rig this build drives, and how it is put together.
// Ethan DiMeo
//
// RIG_SEESAW 1 = the SEESAW v2 print (Seesaw.X v3.0, Dec 1): the drone v3.9 code with
//                ESC 1 = left arm (pin 11) = T + RC, ESC 2 = right arm (pin 12) = T - RC, ESC 3 / 4 at
//                1000 us, the roll PID only (the beam angle), the 35 deg cutoff, targets -25..25,
//                the stuck-on-a-post stop and sequences (Q). The AUTO-TUNE (AT) and the FINE TUNER (FT)
//                work on the beam exactly as on the drone's roll dowel.
//            0 = the drone (4 ESCs, roll + pitch + yaw PIDs).
// NO_RELAY   0 = relay on J12 pin 33 (RK4 high = motor power on), as in v3.2. v3.6 (Nov 30):
//                the relay is fixed and back. ARM closes it (the ESCs power up seeing 1000 us);
//                every stop (X, SW1, heartbeat, 60 deg, spin, IMU) opens it = motor power CUT.
//            1 = v3.3 - v3.5 wiring: the battery goes straight to the ESCs (no relay). "Motors
//                off" = 1000 us to every ESC; only unplugging the battery cuts motor power.
//                (Pin 33 is still driven the same way, so 1 is safe with or without the relay.)
//                v3.9 (Dec 1): back to 1 - no relay on the drone.
// NO_BLE     1 = v3.9 (Dec 1): no Bluetooth module. Every command, the heartbeat and all the data go
//                over the USB serial port (the PC tuner, or PuTTY for the c z n x h keys). bluefruit.c
//                becomes empty functions, so SPI1 only talks to the IMU and J12 pin 40 is not used.
//            0 = the Bluefruit SPI Friend on J12 pin 40 and the phone app (v3.2 - v3.8).

#ifndef RIG_SEESAW                  // (the PC tests also build the drone version: -DRIG_SEESAW=0)
#define RIG_SEESAW 1                // THIS PROJECT: Seesaw.X v3.0 = the drone v3.9 code on the seesaw v2 print
#endif
#ifndef NO_RELAY                    // (lets the PC tests build the relay / Bluetooth versions too)
#define NO_RELAY   1
#endif
#ifndef NO_BLE
#define NO_BLE     1
#endif

// IMU_X_POINTS (v3.4) = which way the arrow printed "X" on the IMU board points, looking
// down on the drone. FRONT = the end away from the battery, white arms = LEFT, red arms = RIGHT.
//   'F' = front    'L' = left (white arms)    'R' = right (red arms)    'B' = back (battery)
// The board must lie flat, chip side up (Z up). imu.c turns the chip's X and Y into the
// drone's front and left, so pitch is always nose up/down and roll is always left/right.
// Nov 29: the current bracket turns the X arrow to the RED (right) side -> 'R'.
// A bracket that points X to the front later -> change this one letter to 'F'.
// Seesaw: the IMU sits on the hub seat with its X arrow ALONG THE AXLE and its L side toward the left
// arm (ESC 1) = the drone's 'F' (roll + = left arm up, the beam angle).
#ifndef IMU_X_POINTS                // (lets the PC tests try the other three)
#if RIG_SEESAW
#define IMU_X_POINTS 'F'
#else
#define IMU_X_POINTS 'R'
#endif
#endif

#endif
