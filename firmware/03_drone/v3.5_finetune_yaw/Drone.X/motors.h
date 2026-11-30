/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.5_finetune_yaw/Drone.X/motors.h
 *  What    : Pulse limits (1000/2000 us), the per-motor trim #defines, the live +/- limit (200
 *            us) and the motor functions.
 *  Version : v3.5   |   Date: 2026-11-30
 *  Status  : Replaced the same day by v3.6 (the relay was fixed and put back; nothing else
 *            changed). FT runs step trials on the dowel (up, back, down, back), changes one
 *            gain at a time and keeps it only if two trials agree it is better, until overshoot
 *            <= 2 %, settled inside +/-2 % by 1.5 s and steady error <= 1 %. It also learns the
 *            lean offset and the dowel's gravity pull (KG, dowel only) and reports the dowel
 *            friction (FTWARN when it is high). Yaw PID with its own auto-tune and fine-tune on
 *            the floor; smoothed targets (SF); calm start; spin guard. Host tests pass (all
 *            earlier checks + 44 in tune_test.c on a new dowel / floor / free-flight simulator;
 *            phone app 3.3 and PC tuner v10 tested against its output). Not yet built in MPLAB.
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
