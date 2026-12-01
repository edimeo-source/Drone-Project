/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.8_flight_ready/Drone.X/rig.h
 *  What    : Which rig this build drives (RIG_SEESAW), how motor power is wired (NO_RELAY 0 =
 *            the relay on pin 33 is back) and which way the IMU's X arrow points (IMU_X_POINTS
 *            'R').
 *  Version : v3.8   |   Date: 2026-11-30
 *  Status  : Replaced Dec 1 by v3.9 (USB only: no relay, no Bluetooth); the flying changes are
 *            the same in v3.9. For the first flights (lift to about 2 ft and hold level). Up to
 *            v3.7 the roll / pitch / yaw integrals only ran while the soft start was done, and
 *            every new B restarted it, so each throttle nudge cleared them for a moment: 6
 *            nudges in the simulator tilted it 3.6 deg. Now they start when the soft start
 *            first reaches T and keep running until the motors stop: 0.45 deg, the same as
 *            hovering without touching T. There is no height sensor: T sets the thrust, not the
 *            height, so the guide holds 2 ft with a tether first, then with the app's T -10 /
 *            -5 / +5 / +10 buttons (app 3.4). Simulator at 2.4 lb: hover within 0.5 deg roll /
 *            pitch, 0.35 deg heading. Host tests pass (52 in tune_test.c). Relay and wiring as
 *            v3.6 / v3.7. Not yet built in MPLAB, not yet flown.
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
 *    Motor-power relay . CH1 = J12 pin 33 (RK4), HIGH = motor power ON, LOW/reset = power cut
 *      (back in v3.6)
 *                       relay ground J12 pin 34; battery + -> relay COM -> NO -> plate + pad
 *      (ESCs); rig.h NO_RELAY 0
 *    PIC power ........ the laptop's USB (Bluefruit VIN stays on pin 17)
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
// NO_RELAY   0 = relay on J12 pin 33 (RK4 high = motor power on), as in v3.2. v3.6 (Nov 30):
//                the relay is fixed and back. ARM closes it (the ESCs power up seeing 1000 us);
//                every stop (X, SW1, heartbeat, 60 deg, spin, IMU) opens it = motor power CUT.
//            1 = v3.3 - v3.5 wiring: the battery goes straight to the ESCs (no relay). "Motors
//                off" = 1000 us to every ESC; only unplugging the battery cuts motor power.
//                (Pin 33 is still driven the same way, so 1 is safe with or without the relay.)

#define RIG_SEESAW 0
#define NO_RELAY   0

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
