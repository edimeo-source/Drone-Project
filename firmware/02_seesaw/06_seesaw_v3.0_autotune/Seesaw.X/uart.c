/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/06_seesaw_v3.0_autotune/Seesaw.X/uart.c
 *  What    : UART2 link to the PC (PuTTY and the PC tuner) with an interrupt-driven receive
 *            buffer.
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
 * ---------------------------------------------------------------------------------------------
 *  FUNCTIONS IN THIS FILE (each has a title block above it): initU2(), U2RXHandler(),
 *    getU2(), putU2(), putsU2(), fstr()
 * ============================================================================================ */

// uart.c - Ethan DiMeo, ELC275 capstone (seesaw v3.0 = the drone v3.9 code with rig.h RIG_SEESAW)
# include <p32xxxx.h>
# include <xc.h>
# include <sys/attribs.h>
# include <stdio.h>
# include "uart.h"

// UART2 to the PC through the kit's USB port (J11 -> PuTTY or the PID tuner), 115200 baud.
// J12 pin 8 = RG6 = U2RX, pin 10 = RB14 = U2TX. Never wire those two pins.
//
// Sending: wait for room, then send (class code).
// Receiving: an interrupt drops every incoming character into rx_buf, so no
// tuner command is lost while main() is busy printing or calibrating.

#define RXSIZE 256

volatile char rx_buf[RXSIZE];
volatile int rx_head=0;     // where the interrupt puts the next character
volatile int rx_tail=0;     // where getU2() takes the next one out

// ---------------------------------------------------------------------------------------------
// void initU2(void)
//   Sets up UART2 (RG6 = RX, RB14 = TX) at 115200 baud for PuTTY / the PC tuner.
// ---------------------------------------------------------------------------------------------
void initU2(void)
{
    ANSELGbits.ANSG6=0;     // RG6 = U2RX: digital input
    TRISGbits.TRISG6=1;
    U2RXR=1;                // U2RX <- RG6
    TRISBbits.TRISB14=0;    // RB14 = U2TX
    RPB14R=2;               // U2TX -> RB14
    U2BRG=129;              // 60 MHz / (4 x 130) = 115,384 baud (BRGH = 1)
    U2MODE=0x8008;          // UART ON, BRGH = 1, 8 bits, no parity, 1 stop bit
    U2STA=0x1400;           // receiver + transmitter ON, interrupt on every character received

    IFS4bits.U2RXIF=0;
    IPC36bits.U2RXIP=3;     // priority 3: lower than the control loop (5)
    IEC4bits.U2RXIE=1;
}

// ---------------------------------------------------------------------------------------------
// void __ISR(_UART2_RX_VECTOR, IPL3SOFT) U2RXHandler(void)
//   UART2 receive interrupt: moves every waiting character into the receive ring buffer.
// ---------------------------------------------------------------------------------------------
void __ISR(_UART2_RX_VECTOR, IPL3SOFT) U2RXHandler(void)
{
    int c, next;

    while (U2STAbits.URXDA){                // move every waiting character into the buffer
        c=U2RXREG;
        next=(rx_head+1)%RXSIZE;
        if (next!=rx_tail){                 // buffer full: drop the new character, keep the old ones
            rx_buf[rx_head]=c;
            rx_head=next;
        }
    }
    if (U2STAbits.OERR) U2STAbits.OERR=0;   // if the hardware ever overflowed, clear it so it keeps receiving
    IFS4bits.U2RXIF=0;
}

// ---------------------------------------------------------------------------------------------
// int getU2(void)
//   Returns the next character the PC sent (from the receive buffer), or -1 if there is none.
// ---------------------------------------------------------------------------------------------
int getU2(void)
{
    int c;

    if (rx_tail==rx_head) return -1;        // nothing new
    c=rx_buf[rx_tail];
    rx_tail=(rx_tail+1)%RXSIZE;
    return c;
}

// ---------------------------------------------------------------------------------------------
// int putU2(int c)
//   Sends one character out UART2 to the PC (waits while the transmit buffer is full).
// ---------------------------------------------------------------------------------------------
int putU2(int c)
{
    while (U2STAbits.UTXBF);    // wait for room in the transmit buffer (class code)
    U2TXREG=c;
    return c;
}

// ---------------------------------------------------------------------------------------------
// void putsU2(char *s)
//   Sends a text line to the PC over UART2, followed by a new line.
// ---------------------------------------------------------------------------------------------
void putsU2(char *s)
{
    while (*s){
        putU2(*s++);
    }
    putU2('\r');
    putU2('\n');
}

// ---------------------------------------------------------------------------------------------
// char *fstr(char *buf, float v, int decimals)
//   Turns a float into text with a fixed number of decimals (XC32's printf may leave out %f).
// ---------------------------------------------------------------------------------------------
// Float to text without %f (XC32 can leave float printing out of printf).
// fstr(buf, -12.345, 2) -> "-12.35"    fstr(buf, 3.5, 1) -> "+3.5"
// buf needs room for 16 characters.
char *fstr(char *buf, float v, int decimals)
{
    long scale=1;
    long n;
    int i;
    char sign='+';

    for (i=0;i<decimals;i++) scale=scale*10;    // 2 decimals -> 100
    if (v<0){
        sign='-';
        v=-v;
    }
    n=(long)(v*scale+0.5f);                     // round to the last decimal shown
    if (n==0) sign='+';                         // never print "-0.00"
    if (decimals==0) sprintf(buf, "%c%ld", sign, n);
    else if (decimals==1) sprintf(buf, "%c%ld.%01ld", sign, n/scale, n%scale);
    else if (decimals==2) sprintf(buf, "%c%ld.%02ld", sign, n/scale, n%scale);
    else if (decimals==3) sprintf(buf, "%c%ld.%03ld", sign, n/scale, n%scale);
    else sprintf(buf, "%c%ld.%04ld", sign, n/10000, n%10000);    // 4 decimals (most we use)
    return buf;
}
