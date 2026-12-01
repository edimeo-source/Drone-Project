/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.9_usb_only/Drone.X/delay.c
 *  What    : Timer3 millisecond delays.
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
 * ---------------------------------------------------------------------------------------------
 *  FUNCTIONS IN THIS FILE (each has a title block above it): initDelay(), delay_ms()
 * ============================================================================================ */

# include <p32xxxx.h>
# include <xc.h>
# include "delay.h"

// Delays use Timer3 (same as Lab 6).
// Timer2 is saved for the ESC pulses (Step 3) and Timer4 is the 4 ms control loop.
// 60 MHz / 256 = 234,375 counts per second -> 234 counts = 1 ms

// ---------------------------------------------------------------------------------------------
// void initDelay(void)
//   Starts Timer3 (1:256 prescale) so delay_ms() can count milliseconds.
// ---------------------------------------------------------------------------------------------
void initDelay(void)
{
    T3CON=0x8070;       // Timer3 ON, 1:256
}

// ---------------------------------------------------------------------------------------------
// void delay_ms(int n)
//   Waits n milliseconds (busy loop on a timer; 234 Timer3 counts = 1 ms).
// ---------------------------------------------------------------------------------------------
void delay_ms(int n)
{
    for (int i=0;i<n;i++){
        TMR3=0;
        while(TMR3<234);
    }
}
