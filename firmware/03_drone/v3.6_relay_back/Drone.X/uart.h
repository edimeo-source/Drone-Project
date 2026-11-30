/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.6_relay_back/Drone.X/uart.h
 *  What    : UART2 functions.
 *  Version : v3.6   |   Date: 2026-11-30
 *  Status  : The same day the yaw tune on the floor was found to tip the drone onto its props
 *            (v3.5 and v3.6 alike); v3.7 fixes that. The relay was fixed, so rig.h NO_RELAY =
 *            0: ARM sends 1000 us, then closes the relay (RK4 high); every stop (X, SW1,
 *            heartbeat, phone disconnect, 60 deg, spin guard, IMU) opens it. Also a second yaw
 *            guard (the heading 270 deg from its target, counted without the +/-180 wrap ->
 *            off: a backwards yaw on the floor never reaches 250 deg/s) and a yaw ATFAIL 2 that
 *            says to check the props. Fine tuner, yaw PID and everything else as v3.5. Host
 *            tests pass (49 in tune_test.c, including the relay through a fine-tune and
 *            backwards props). Not yet built in MPLAB.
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
 *    initU2()  -  Sets up UART2 (RG6 = RX, RB14 = TX) at 115200 baud for PuTTY / the PC
 *        tuner.
 *    putU2()  -  Sends one character out UART2 to the PC (waits while the transmit buffer
 *        is full).
 *    putsU2()  -  Sends a text line to the PC over UART2, followed by a new line.
 *    getU2()  -  Returns the next character the PC sent (from the receive buffer), or -1 if
 *        there is none.
 *    fstr()  -  Turns a float into text with a fixed number of decimals (XC32's printf may
 *        leave out %f).
 * ============================================================================================ */

#ifndef UART_H
#define UART_H

void initU2(void);
int putU2(int c);
void putsU2(char *s);                           // sends the text, then a new line
int getU2(void);                                // next character from the PC, or -1 if none
char *fstr(char *buf, float v, int decimals);   // float -> text, like "-12.34"

#endif
