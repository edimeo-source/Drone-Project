/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/05_seesaw_v2.1_usb_only/Seesaw.X/rig.h
 *  What    : Which rig and how it is wired: RIG_SEESAW 1 (the seesaw), NO_RELAY 1, and NO_BLE 1
 *            (no Bluetooth: everything over USB from the Seesaw Tuner).
 *  Version : seesaw v2.1   |   Date: 2026-12-01
 *  Status  : Replaced the same day by v3.0 (the drone code on the seesaw, with auto-tune and
 *            fine-tune); same wiring. v2.0 with rig.h NO_BLE 1 (bluefruit.c becomes empty
 *            functions): the PIC32 + IMU run on the laptop's USB, the battery feeds both ESCs
 *            through a plug-in Y lead, and every command, the heartbeat and the data go over
 *            USB from the Seesaw Tuner 1.1. Host tests pass (98 checks; the Bluetooth driver
 *            test builds a NO_BLE 0 copy), the whole firmware links on the PC. setup/ has the
 *            setup sheet and the labeled pictures. Not yet built in MPLAB.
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
 *    Motor power ...... NO relay, NO PDB (v2.1): battery -> plug-in Y lead -> both ESCs
 *                       every stop = 1000 us to the ESCs; pull the battery to cut motor power
 *    PIC32 + IMU power  the laptop's USB, which is also the only link (Seesaw Tuner 1.1; no
 *      Bluetooth: rig.h NO_BLE 1)
 *    Free J12 pins .... 17 and 40 (old Bluefruit)
 *    PC serial (PuTTY / PID tuner) . UART2 over the J11 USB port, 115200 baud
 *      pins 8 (RG6) and 10 (RB14) are the PC link: never wire them, never press SW3
 *    Kit LEDs LED1-3 = RH0-RH2   SW1 = RB12   SW2 = RB13
 * ============================================================================================ */

#ifndef RIG_H
#define RIG_H

// ELC 275 capstone - which rig this build drives, and how its motor power is wired.
// Ethan DiMeo
//
// RIG_SEESAW 1 = this project (Seesaw.X): the seesaw v2 print, ONE PID on two ESCs
//                (ESC 1 = left arm, pin 11; ESC 2 = right arm, pin 12). The drone project sets 0.
// NO_RELAY   1 = the battery goes straight to the ESCs (no relay, no 7805). The PIC runs on the
//                laptop's USB. "Motors off" = 1000 us to both ESCs; only unplugging the battery
//                cuts motor power.

// NO_BLE     1 = v2.1 (Dec 1): no Bluetooth module. Every command, the heartbeat and all the data go
//                over the USB serial port (the Seesaw Tuner on the PC). bluefruit.c becomes empty
//                functions, so SPI1 only talks to the IMU and J12 pin 40 is not used.
//            0 = the Bluefruit SPI Friend on pin 40 and the phone app (v2.0).

#define RIG_SEESAW 1
#define NO_RELAY   1
#ifndef NO_BLE                      // (lets the PC tests build the Bluetooth version too)
#define NO_BLE     1
#endif

#endif
