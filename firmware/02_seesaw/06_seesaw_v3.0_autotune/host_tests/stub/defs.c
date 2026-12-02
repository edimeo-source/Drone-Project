/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/06_seesaw_v3.0_autotune/host_tests/stub/defs.c
 *  What    : Host test support: the stand-in PIC32 registers (plain variables).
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
 *  Runs on : a PC (gcc), not the PIC32. Start it with host_tests/run_tests.sh
 * ============================================================================================ */

#include "p32xxxx.h"
volatile unsigned int cp0;
volatile unsigned int OC1CON;
volatile unsigned int OC1R;
volatile unsigned int OC1RS;
volatile unsigned int OC2CON;
volatile unsigned int OC2R;
volatile unsigned int OC2RS;
volatile unsigned int OC3CON;
volatile unsigned int OC3R;
volatile unsigned int OC3RS;
volatile unsigned int OC4CON;
volatile unsigned int OC4R;
volatile unsigned int OC4RS;
volatile unsigned int PR2;
volatile unsigned int PR4;
volatile unsigned int RPB14R;
volatile unsigned int RPD0R;
volatile unsigned int RPD10R;
volatile unsigned int RPF2R;
volatile unsigned int RPF4R;
volatile unsigned int RPF5R;
volatile unsigned int SDI1R;
volatile unsigned int SPI1BRG;
volatile unsigned int SPI1BUF;
volatile unsigned int SPI1CON;
volatile unsigned int T2CON;
volatile unsigned int T3CON;
volatile unsigned int T4CON;
volatile unsigned int TMR2;
volatile unsigned int TMR3;
volatile unsigned int TMR4;
volatile unsigned int U2BRG;
volatile unsigned int U2MODE;
volatile unsigned int U2RXR;
volatile unsigned int U2RXREG;
volatile unsigned int U2STA;
volatile unsigned int U2TXREG;
volatile __ANSELGbits_t ANSELGbits;
volatile __TRISGbits_t TRISGbits;
volatile __TRISBbits_t TRISBbits;
volatile __IFS4bits_t IFS4bits;
volatile __IPC36bits_t IPC36bits;
volatile __IEC4bits_t IEC4bits;
volatile __U2STAbits_t U2STAbits;
volatile __TRISDbits_t TRISDbits;
volatile __TRISFbits_t TRISFbits;
volatile __ANSELHbits_t ANSELHbits;
volatile __TRISHbits_t TRISHbits;
volatile __LATHbits_t LATHbits;
volatile __ANSELBbits_t ANSELBbits;
volatile __CNPUBbits_t CNPUBbits;
volatile __INTCONbits_t INTCONbits;
volatile __PORTBbits_t PORTBbits;
volatile __IFS0bits_t IFS0bits;
volatile __IPC4bits_t IPC4bits;
volatile __IEC0bits_t IEC0bits;
volatile __TRISKbits_t TRISKbits;
volatile __LATKbits_t LATKbits;
volatile __LATDbits_t LATDbits;
volatile __SPI1STATbits_t SPI1STATbits;

volatile unsigned int SPI1STATCLR;
volatile __LATJbits_t LATJbits; volatile __TRISJbits_t TRISJbits; volatile __TRISAbits_t TRISAbits; volatile __T4CONbits_t T4CONbits;
