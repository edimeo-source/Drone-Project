/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/06_seesaw_v3.0_autotune/Seesaw.X/autotune.h
 *  What    : Auto-tune state, settings (d1, d2, h1, h2, rule), results, fail codes and
 *            functions, with the math in the header comment.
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
 *    autotune_start()  -  Starts an auto-tune on axis 1 (roll), 2 (pitch) or 4 (yaw, its
 *        own relay sizes): clears the results and bias, stage 1 begins after the soft start.
 *    autotune_step()  -  Runs every 4 ms in auto-tune: spin-up, gyro-noise check, stage 1
 *        rate relay, stage 2 angle relay (rate loop closed), with per-axis limits; returns the
 *        tuned axis' correction (yaw: at most 200 us, v3.7).
 *    autotune_abort()  -  Stops an auto-tune that is running (the motors went off): reports
 *        ATFAIL 'stopped'.
 *    autotune_gains()  -  Kp, Ki, Kd from the last good auto-tune for rule 1 (soft), 2
 *        (normal) or 3 (firm): Kd = c1 Ku1, Kp = Kd c2 Ku2, Ki = Kp / (f Tu2). 1 = good.
 *    autotune_fail_text()  -  Returns the plain-words reason for an auto-tune fail code
 *        (stopped, too far off, no swings, swings too small or big, ...).
 *    autotune_rule_name()  -  Returns soft, normal or firm for rule 1, 2 or 3.
 * ============================================================================================ */

#ifndef AUTOTUNE_H
#define AUTOTUNE_H

// AUTO-TUNE (v3.3). Ethan DiMeo
// With the drone on the dowel (one axis free), the drone finds its own gains for that axis.
// Two relay tests (Astrom-Hagglund), one right after the other:
//
//   Stage 1 - RATE: bang-bang on the gyro rate. comp = bias +/- d1 us, switched every time the
//     rate crosses its target (+/- h1 deg/s hysteresis). The rate then swings at the axis'
//     critical frequency: amplitude a1 (deg/s), period Tu1 (s). Critical rate gain:
//         Ku1 = 4 d1 / (pi sqrt(a1^2 - h1^2))           us per deg/s
//     (a weak angle hold keeps the drone near the target meanwhile: rate target = 1.5 x error)
//
//   Stage 2 - ANGLE: the rate loop is closed with Kr = c1 x Ku1, and the bang-bang is on the
//     angle: rate target = +/- d2 deg/s (+/- h2 deg hysteresis). Amplitude a2 (deg), period Tu2:
//         Ku2 = 4 d2 / (pi sqrt(a2^2 - h2^2))           deg/s per deg (= 1/s)
//
//   Gains (rule 1 soft / 2 normal / 3 firm sets c1, c2, f):
//         Kd = Kr = c1 Ku1      Kp = Kr x Ka = Kr x c2 Ku2      Ki = Kp / (f Tu2)
//   The firmware's PID  u = Kp e + Ki int(e) - Kd rate  is exactly  u = Kr (Ka e - rate) + Ki int(e):
//   a fast rate loop (Kd) inside a slower angle loop (Kp / Kd), so both stages map onto it.
//
//   Both stages also learn the BIAS: the steady correction that holds the axis at the target
//   (a heavy side, a weak motor, the dowel off-center). It is adjusted after every swing until
//   the relay spends equal time on + and -. It becomes the axis' lean offset (FR / FP).
//
// Safety: the usual kills (X, SW1, heartbeat, IMU, 60 deg) plus: more than 25 deg from the
// target, a stage that never swings (timeouts), or a swing that is too small / too big.
// At the end the motors stop (1000 us, still armed), exactly like the end of a step test.
// v3.5: works on YAW too (A,4, drone on the ground, thrust just under liftoff). It has its own relay
// sizes (bigger: the props' twisting torque is weak) and limits (90 deg, 200 us bias, 45 deg swing).
// Its bias is only reported: on the floor the grip holds the drone against small twists, so it is
// not the drone's own twist (FY stays as set; in the air the yaw integral finds the real one).

extern volatile int at_state;          // 0 idle, 1 spin-up, 2 rate settle, 3 rate measure, 4 angle settle, 5 angle measure
extern volatile int at_axis;           // 1 = roll, 2 = pitch, 4 = yaw (the axis being tuned)
extern volatile int at_done;           // 1 = finished (good or failed): main() reports it
extern volatile int at_fail;           // AT_FAIL_xx (0 = good)
extern volatile float at_d1, at_d2;    // relay sizes: d1 in us (stage 1), d2 in deg/s (stage 2)
extern volatile float at_h1, at_h2;    // hysteresis: h1 in deg/s, h2 in deg
extern volatile float at_d1y, at_d2y, at_h1y, at_h2y;  // v3.5: the same four for yaw (A,4, on the ground)
extern volatile int at_rule;           // 1 soft, 2 normal, 3 firm: the gains applied at the end
extern volatile float at_cmd;          // relay command now (stage 1 us, stage 2 deg/s) - for the recording
extern volatile float at_bias;         // bias now (us)

// results of the last GOOD run (at_valid = 1)
extern float at_ku1, at_tu1, at_a1, at_ku2, at_tu2, at_a2, at_bias_result, at_kr_used;
extern float at_h1_used, at_noise;     // stage 1: hysteresis really used (h1 or 2.5 x noise), gyro noise measured (deg/s)
extern int at_valid, at_valid_axis, at_chatter;

#define AT_FAIL_NONE      0
#define AT_FAIL_STOPPED   1     // X, heartbeat, SW1, 60 deg, IMU error...
#define AT_FAIL_ANGLE     2     // more than 25 deg from the target
#define AT_FAIL_TIMEOUT1  3     // the rate never swung (is the dowel on this axis?)
#define AT_FAIL_SMALL1    4     // rate swing too small (raise d1 or lower h1)
#define AT_FAIL_BIG1      5     // rate swing too big (lower d1)
#define AT_FAIL_TIMEOUT2  6     // the angle never swung
#define AT_FAIL_SMALL2    7     // angle swing too small (raise d2)
#define AT_FAIL_BIG2      8     // angle swing too big (lower d2)
#define AT_FAIL_BIAS      9     // needed more than 150 us just to hold the target (balance it first)

void autotune_start(int axis);          // tuner.c: motors armed, axis 1 or 2
float autotune_step(float angle, float rate, float sp, int ramp_is_done);  // 4 ms ISR while motor_mode == 3
void autotune_abort(void);              // 4 ms ISR: the motors went off during a run
int autotune_gains(int rule, float *kp, float *ki, float *kd);   // gains for a rule from the last good run
const char *autotune_fail_text(int code);
const char *autotune_rule_name(int rule);

#endif
