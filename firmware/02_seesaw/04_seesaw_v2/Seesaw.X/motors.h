/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/04_seesaw_v2/Seesaw.X/motors.h
 *  What    : Pulse limits (1000/2000 us), the seesaw's two ESC pins, the per-motor trim
 *            #defines and the motor functions.
 *  Version : seesaw v2.0   |   Date: 2026-11-29
 *  Status  : Replaced Dec 1 by v2.1 (USB only: no Bluetooth, no PDB); the PID and commands are
 *            the same. Built from drone v3.3: same board, wiring and commands, one axis, no
 *            auto-tune. Adds sequences (Q: up to 5 angles in one recorded run), a 40 deg cutoff
 *            (the posts stop the beam at 30) and a stuck-on-a-post stop (3 s). Host tests pass
 *            (98 checks, including a simulated v2 print). Not yet built in MPLAB.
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
 * ---------------------------------------------------------------------------------------------
 *  FUNCTIONS DECLARED HERE
 *    initMotors()  -  Sets up Timer2 (50 Hz) and the output-compare pins that send the ESC
 *        pulses (all start at 1000 us = stop).
 *    set_motor()  -  Sets ESC n (1-4): forced to stop unless armed and running, then its
 *        trim and live +/- (idle floor kept), then held inside 1000-2000 us.
 *    set_motor_adj()  -  Sets the live +/- for motor n (1-4) from the O command: rounded to
 *        whole us, held inside +/-200 us.
 * ============================================================================================ */

#ifndef MOTORS_H
#define MOTORS_H

// ESC pulses on Output Compare 1-4, all on Timer2 (50 Hz, the rate your ESCs already ran at).
// SEESAW v2.0 uses two of them:
//   ESC 1 = LEFT arm  = J12 pin 11 (RD0 = OC1), signal ground pin 14
//   ESC 2 = RIGHT arm = J12 pin 12 (RF2 = OC2), signal ground pin 20
//   ESC 3 / 4 outputs (pins 21 and 19) stay at 1000 us: nothing is plugged in there.
// No relay (rig.h NO_RELAY): the battery feeds both ESCs directly; 1000 us = motors stopped.

// PER-MOTOR TRIMS from 01_bench_tests/11_motor_calibration_test (it prints these 8 lines).
// Paste its numbers here so every motor pushes the same for the same pulse:
//   pulse sent = 1000 + TRIM_GAIN x (pulse - 1000) + TRIM_OFFSET      (only above 1000 us)
// 1.0 / 0.0 = no trim (the motors are used as they are).
#ifndef TRIM_GAIN_FL                // (lets the PC tests try other trims)
#define TRIM_GAIN_FL   1.0000f
#define TRIM_OFFSET_FL 0.0f
#define TRIM_GAIN_FR   1.0000f
#define TRIM_OFFSET_FR 0.0f
#define TRIM_GAIN_RL   1.0000f
#define TRIM_OFFSET_RL 0.0f
#define TRIM_GAIN_RR   1.0000f
#define TRIM_OFFSET_RR 0.0f
#endif

#define PULSE_OFF  1000.0f  // us, motor stopped (also what an ESC needs to arm)
#define PULSE_IDLE 1100.0f  // us, slowest a motor goes while the PID runs (keeps the props turning)
#define PULSE_MAX  2000.0f  // us, full throttle

// LIVE PER-MOTOR ADJUST (v3.1): +/- us added to each running motor, set with O,fl,fr,rl,rr
// (the app's L / R +/- buttons; O,left,right also works). Starts at 0 at power-up; the app sends its saved values on connect.
// For a permanent fix, copy the numbers into TRIM_OFFSET_xx above.
#define MOTOR_ADJ_MAX 200.0f        // us, largest + or - allowed
extern volatile float motor_adj[5]; // [1] = ESC 1 (left arm), [2] = ESC 2 (right arm); [3], [4] unused here

void initMotors(void);              // all 4 outputs start at 1000 us so the ESCs arm
void set_motor(int n, float us);    // n = 1..4 (ESC number), trim + live adjust added, kept inside 1000..2000 us
void set_motor_adj(int n, float us);// n = 1..4, live +/- in us (rounded, held inside +/-MOTOR_ADJ_MAX)

#endif
