/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.9_usb_only/Drone.X/rig.h
 *  What    : Which rig and how it is wired: RIG_SEESAW 0 (drone), NO_RELAY 1 (no relay: stops =
 *            1000 us), NO_BLE 1 (no Bluetooth: everything over USB), and IMU_X_POINTS (which
 *            way the IMU's X arrow points).
 *  Version : v3.9   |   Date: 2026-12-01
 *  Status  : CURRENT. The drone is just the PIC32 kit + IMU (powered by the laptop's USB), the
 *            4 ESCs and motors, and the battery through the frame's power plate. rig.h NO_RELAY
 *            1 and the new NO_BLE 1 (bluefruit.c becomes empty functions, pin 40 is not
 *            touched): every command, the heartbeat and the data go over USB. The PIDs, tuners
 *            and safety checks are the same as v3.8. Host tests pass (12 suites; the Bluetooth
 *            driver test builds a NO_BLE 0 copy) and the whole firmware links on the PC. Not
 *            yet built in MPLAB, not yet flown.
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
 *    ESC red 5 V wires . NOT connected (the ESCs are powered by the battery through the
 *      frame's power plate)
 *    Motor power ...... NO relay, NO PDB (v3.9): battery -> the frame's power plate -> the 4
 *      ESCs
 *                       every stop = 1000 us to the ESCs; pull the battery to cut motor power
 *    PIC32 + IMU power  the laptop's USB, which is also the only link (PC tuner v11; no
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
// RIG_SEESAW 0 = the drone (4 ESCs, roll PID + pitch PID). The seesaw project sets 1.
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

#define RIG_SEESAW 0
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
#ifndef IMU_X_POINTS                // (lets the PC tests try the other three)
#define IMU_X_POINTS 'R'
#endif

#endif
