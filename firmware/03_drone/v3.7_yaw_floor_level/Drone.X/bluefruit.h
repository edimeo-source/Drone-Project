/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.7_yaw_floor_level/Drone.X/bluefruit.h
 *  What    : Bluetooth functions and shared link state.
 *  Version : v3.7   |   Date: 2026-11-30
 *  Status  : Replaced the same day by v3.8 (changing the throttle in flight no longer clears
 *            the integrals); everything below is in v3.8 too. With v3.5 / v3.6 the yaw tune on
 *            the floor tipped the drone onto its props. The simulator's floor can now tip (legs
 *            hold at most (m g - thrust) x L) and showed why: A,4 zeroed RC and PC (lean
 *            offsets too), the yaw auto-tune's stage 2 pushed +/-500 us (two motors at 2000
 *            us), and any yaw push adds lift ((x+y)^2+(x-y)^2 = 2x^2+2y^2). Now: in A,4 roll
 *            and pitch hold it level at 0 (P, D, lean offsets; integrals only while a side
 *            lifts), all four motors lose y^2/(2x) so the yaw push adds no lift, and the yaw
 *            auto-tune is limited to +/-200 us. Simulator: no tip-over in 16 floor runs (worst
 *            tilt 3.8 deg). Host tests pass (51 in tune_test.c). Relay as v3.6. Not yet built
 *            in MPLAB.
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
 * ---------------------------------------------------------------------------------------------
 *  FUNCTIONS DECLARED HERE
 *    ble_service()  -  Called from main() every pass: checks the link, reads phone text,
 *        sends queued text (retries every 1 s if the module failed).
 *    ble_get_line()  -  Copies the next complete command the phone sent into line. 1 = got
 *        one.
 *    ble_print()  -  Queues a text line to send to the phone (does nothing if no phone is
 *        connected).
 *    ble_room()  -  Returns how many characters still fit in the phone send buffer.
 * ============================================================================================ */

#ifndef BLUEFRUIT_H
#define BLUEFRUIT_H

// Adafruit Bluefruit LE SPI Friend on SPI1, shared with the IMU.
// Wiring (Nov 23): SCK -> J12 pin 23, MOSI -> pin 37, MISO -> pin 7 (each one is
// a splitter wire shared with the IMU), CS -> pin 40 (RJ3, v3.2; was pin 13), VIN -> pin 2 (+5 V),
// GND -> any kit ground. IRQ, RST and DFU are not connected.

extern volatile int ble_ok;         // 1 = the module answers AT commands
extern volatile int ble_connected;  // 1 = a phone is connected to it

void ble_service(void);             // main loop: link check, read the phone, send queued text
int ble_get_line(char *line);       // 1 = a full command from the phone was copied into line (48 chars)
int ble_print(const char *text);    // queue one line for the phone ('\n' added). 0 = no room
int ble_room(void);                 // free bytes in the send queue

#endif
