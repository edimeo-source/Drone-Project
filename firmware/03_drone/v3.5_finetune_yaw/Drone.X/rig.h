/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.5_finetune_yaw/Drone.X/rig.h
 *  What    : Which rig this build drives (RIG_SEESAW), how motor power is wired (NO_RELAY) and
 *            which way the IMU's X arrow points (IMU_X_POINTS 'R' = red / right side).
 *  Version : v3.5   |   Date: 2026-11-30
 *  Status  : Replaced the same day by v3.6 (the relay was fixed and put back; nothing else
 *            changed). FT runs step trials on the dowel (up, back, down, back), changes one
 *            gain at a time and keeps it only if two trials agree it is better, until overshoot
 *            <= 2 %, settled inside +/-2 % by 1.5 s and steady error <= 1 %. It also learns the
 *            lean offset and the dowel's gravity pull (KG, dowel only) and reports the dowel
 *            friction (FTWARN when it is high). Yaw PID with its own auto-tune and fine-tune on
 *            the floor; smoothed targets (SF); calm start; spin guard. Host tests pass (all
 *            earlier checks + 44 in tune_test.c on a new dowel / floor / free-flight simulator;
 *            phone app 3.3 and PC tuner v10 tested against its output). Not yet built in MPLAB.
 *  Board   : PIC32MZ2048EFM144 EF Starter Kit, MPLAB X 6.15, XC32, config.bits (120 MHz SYSCLK,
 *            60 MHz PBCLK)
 * ---------------------------------------------------------------------------------------------
 *  J12 PINOUT FOR THIS VERSION  (PIC32MZ EF Starter Kit, J12 header)
 *    IMU LSM6DSO (SPI1 mode 3, CS on pin 16)
 *      3V3 pin 1   GND pin 6   SCL/SCK pin 23 (RD1)   SDA/MOSI pin 37 (RD10)
 *      SDO/MISO pin 7 (RA14)   CS pin 16 (RK1)
 *    IMU mount (v3.4): flat, chip side up, X arrow -> RED (right) arms, Y arrow -> front
 *      (rig.h IMU_X_POINTS 'R')
 *    ESC 1 front-left .. signal J12 pin 11 (RD0 -> OC1)   ground pin 14
 *    ESC 2 front-right . signal J12 pin 12 (RF2 -> OC2)   ground pin 20
 *    ESC 3 back-left ... signal J12 pin 21 (RF4 -> OC3)   ground pin 25
 *    ESC 4 back-right .. signal J12 pin 19 (RF5 -> OC4)   ground pin 30
 *    ESC red 5 V wires . NOT connected (ESCs are powered by the battery/PDB)
 *    Bluefruit SPI Friend (shares SPI1 with the IMU through splitter wires)
 *      VIN pin 17 (+3.3 V: pin 2 is dead on USB power, v3.3)   GND any J12 GND pin (e.g. 9)
 *      SCK pin 23   MOSI pin 37   MISO pin 7   CS pin 40 (RJ3)   IRQ and RST not connected
 *    Motor power ...... NO relay (v3.3): battery -> PDB -> ESCs directly; every stop = 1000
 *      us to the ESCs
 *                       (pin 33 RK4 is still driven LOW but nothing is wired to it). Pull the
 *      battery to cut motor power.
 *    PIC power ........ the laptop's USB (the 7805 failed Nov 28; nothing on pin 2)
 *    PC serial (PuTTY / PID tuner) . UART2 over the J11 USB port, 115200 baud
 *      pins 8 (RG6) and 10 (RB14) are the PC link: never wire them, never press SW3
 *    Kit LEDs LED1-3 = RH0-RH2   SW1 = RB12   SW2 = RB13
 * ============================================================================================ */

#ifndef RIG_H
#define RIG_H

// ELC 275 capstone - which rig this build drives, and how it is put together.
// Ethan DiMeo
//
// RIG_SEESAW 0 = the drone (4 ESCs, roll PID + pitch PID). The seesaw project sets 1.
// NO_RELAY   1 = v3.3 wiring: the battery goes straight to the ESCs (the relay and the
//                7805 are out). The PIC runs on the laptop's USB. "Motors off" then means
//                1000 us to every ESC; only unplugging the battery cuts motor power.
//            0 = relay on J12 pin 33 (RK4 high = motor power on), as in v3.2.

#define RIG_SEESAW 0
#define NO_RELAY   1

// IMU_X_POINTS (v3.4) = which way the arrow printed "X" on the IMU board points, looking
// down on the drone. FRONT = the end away from the battery, white arms = LEFT, red arms = RIGHT.
//   'F' = front    'L' = left (white arms)    'R' = right (red arms)    'B' = back (battery)
// The board must lie flat, chip side up (Z up). imu.c turns the chip's X and Y into the
// drone's front and left, so pitch is always nose up/down and roll is always left/right.
// Nov 29: the current bracket turns the X arrow to the RED (right) side -> 'R'.
// A bracket that points X to the front later -> change this one letter to 'F'.
#ifndef IMU_X_POINTS                // (lets the PC tests try the other three)
#define IMU_X_POINTS 'R'
#endif

#endif
