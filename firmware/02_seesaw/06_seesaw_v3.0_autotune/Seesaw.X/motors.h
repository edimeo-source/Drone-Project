/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/06_seesaw_v3.0_autotune/Seesaw.X/motors.h
 *  What    : Pulse limits (1000/2000 us), the per-motor trim #defines, the live +/- limit (200
 *            us) and the motor functions.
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
 *  FUNCTIONS DECLARED HERE
 *    initMotors()  -  Sets up Timer2 (50 Hz) and the output-compare pins that send the ESC
 *        pulses (all start at 1000 us = stop).
 *    set_motor()  -  Sets ESC n (1-4): forced to stop unless armed and running, then its
 *        trim and live +/- (idle floor kept), then held inside 1000-2000 us.
 *    set_motor_adj()  -  Sets the live +/- for motor n (1-4) from the O command: rounded to
 *        whole us, held inside +/-200 us.
 * ============================================================================================ */

// motors.h - Ethan DiMeo, ELC275 capstone (seesaw v3.0 = the drone v3.9 code with rig.h RIG_SEESAW)
#ifndef MOTORS_H
#define MOTORS_H

// ESC pulses on Output Compare 1-4, all on Timer2 (50 Hz, the rate your ESCs already ran at).
// Looking down on the drone. TRUE FRONT = the end opposite the battery, white arms = left,
// red arms = right. (The IMU's X arrow points right for now; rig.h IMU_X_POINTS takes care of it.)
//
//              FRONT
//   ESC 1 (FL, white)   ESC 2 (FR, red)     ESC 1 = J12 pin 11 (RD0 = OC1), ground pin 14
//              \         /                  ESC 2 = J12 pin 12 (RF2 = OC2), ground pin 20
//               [ PIC ]                     ESC 3 = J12 pin 21 (RF4 = OC3), ground pin 25
//              /         \                  ESC 4 = J12 pin 19 (RF5 = OC4), ground pin 30
//   ESC 3 (RL, white)   ESC 4 (RR, red)
//              BACK (battery pads)
//
// Motor-power relay: RK4 = J12 pin 33 -> relay module CH1 (VREF jumpered to DC-, so CH1 is
// active-HIGH). Same as the tested main_bluefruit_relay_test.c:
//   RK4 HIGH = relay on  = battery reaches the ESCs (only after ARM)
//   RK4 LOW  = relay off = motor power CUT (power-up, reset, every stop)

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
// (the app's +/- buttons). Starts at 0 at power-up; the app sends its saved values on connect.
// For a permanent fix, copy the numbers into TRIM_OFFSET_xx above.
#define MOTOR_ADJ_MAX 200.0f        // us, largest + or - allowed
extern volatile float motor_adj[5]; // [1]=FL [2]=FR [3]=RL [4]=RR, [0] unused

void initMotors(void);              // all 4 outputs start at 1000 us so the ESCs arm
void set_motor(int n, float us);    // n = 1..4 (ESC number), trim + live adjust added, kept inside 1000..2000 us
void set_motor_adj(int n, float us);// n = 1..4, live +/- in us (rounded, held inside +/-MOTOR_ADJ_MAX)

#endif
