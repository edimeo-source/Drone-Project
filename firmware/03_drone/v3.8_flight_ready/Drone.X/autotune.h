/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.8_flight_ready/Drone.X/autotune.h
 *  What    : Auto-tune state, settings (d1, d2, h1, h2, rule), results, fail codes and
 *            functions, with the math in the header comment.
 *  Version : v3.8   |   Date: 2026-11-30
 *  Status  : Replaced Dec 1 by v3.9 (USB only: no relay, no Bluetooth); the flying changes are
 *            the same in v3.9. For the first flights (lift to about 2 ft and hold level). Up to
 *            v3.7 the roll / pitch / yaw integrals only ran while the soft start was done, and
 *            every new B restarted it, so each throttle nudge cleared them for a moment: 6
 *            nudges in the simulator tilted it 3.6 deg. Now they start when the soft start
 *            first reaches T and keep running until the motors stop: 0.45 deg, the same as
 *            hovering without touching T. There is no height sensor: T sets the thrust, not the
 *            height, so the guide holds 2 ft with a tether first, then with the app's T -10 /
 *            -5 / +5 / +10 buttons (app 3.4). Simulator at 2.4 lb: hover within 0.5 deg roll /
 *            pitch, 0.35 deg heading. Host tests pass (52 in tune_test.c). Relay and wiring as
 *            v3.6 / v3.7. Not yet built in MPLAB, not yet flown.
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
