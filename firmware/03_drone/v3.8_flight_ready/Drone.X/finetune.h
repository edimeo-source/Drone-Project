/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.8_flight_ready/Drone.X/finetune.h
 *  What    : How the fine tuner works (trial, score, which gain, limits, safety), its state and
 *            functions.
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
 *    finetune_start()  -  Starts a fine-tune on axis 1, 2 or 4 with the gains on the drone
 *        (Kd and Ki filled in if 0): sets the step windows, calm limits, abort distance and the
 *        settle goal for the axis.
 *    finetune_isr()  -  Every 4 ms while fine-tuning: waits for the soft start and for the
 *        axis to be calm, then runs a trial's 4 steps (base, +A, base, -A, base) and ends it
 *        early if it swings too far.
 *    finetune_abort()  -  The motors went off during a fine-tune (X, heartbeat, SW1, tip,
 *        spin, IMU): the best gains go back, FTFAIL 1.
 *    finetune_recorded()  -  From tuner_record(): the trial's recording is full; hand it to
 *        main() for scoring.
 *    finetune_service()  -  From main() after each trial: scores it, decides (keep, try
 *        again, back to the best), learns the lean offset and dowel pull, sends the FTT line
 *        and starts the next trial.
 *    finetune_user_stop()  -  FTX: stops the fine-tune, keeps the best gains, motors off.
 *    finetune_report()  -  From main() when the fine-tune ends: FTFAIL (if stopped), FTDONE
 *        with the check trials' numbers and spread, AR / AP / AY + FF + KG, a plain-words copy
 *        and the dowel friction (FTWARN if high) to PuTTY, then the recording.
 *    finetune_fail_text()  -  Returns the plain-words reason for a fine-tune fail code.
 * ============================================================================================ */

#ifndef FINETUNE_H
#define FINETUNE_H

// FINE TUNER (v3.5). Ethan DiMeo
// The auto-tune (AT) gets the gains close from two relay tests. The fine tuner then polishes them
// on the real drone with real step tests, the way you would by hand, but every time the same way:
//
//   one TRIAL = wait until the axis is calm, then 4 steps: base -> base + A -> base -> base - A -> base,
//   2 s each (yaw 3 s). Up AND down, so a lean or a sticky spot can't make one side look better.
//   The motors keep running between trials.
//   Each step is scored (y = response scaled so the step goes 0 -> 1, smoothed over 36 ms):
//     overshoot  os = max(y) - 1                      settle ts = last time outside +/-2 %
//     steady error ess = mean(y - 1) over the last 0.6 s    hold band = max |y - 1| near the end
//     cost J = ITAE + os + 2 x wobble + 0.5 |ess|     (ITAE = sum of t |y - 1| dt: late errors cost more)
//
//   Then ONE gain is changed by s (25 % at first): which one depends on what the response did
//     overshoot / swinging around the target -> Kd up (damping), else Kp down, else Ki down
//     slow creep toward the target            -> Ki up first
//     steady error                            -> Ki up        too slow -> Kp up
//   A change is KEPT only if two trials with it average a cost at least 5 % lower than the
//   best so far (one trial can be lucky). "Kd up" and "Ki down" (safer in the air) are kept if
//   they're no worse. A kept change is tried again 1.5 x bigger; when nothing helps, s is halved
//   (down to 6 %). Every 4 trials the best gains are tested again, so a lucky score can't fool it.
//   LIMITS (the dowel's friction damps swinging that the air won't): Kp and Kd at most 2 x their
//   start, Ki 3 x, Kd / Kp never below 0.9 x the start's ratio, Kd at most 0.6 x Ku1 (auto-tune).
//   It stops when both steps of a trial pass (overshoot <= 2 %, inside +/-2 % by 1.5 s (yaw 2.5 s)
//   and staying there, steady error <= 1 %) twice in a row, or after the trial limit.
//   Then 2 CHECK trials with the final gains show how repeatable it is (the spread), the last one
//   is sent as a recording, and the motors stop.
//
//   It also learns the LEAN OFFSET (roll / pitch): after every trial most of the integral's steady push
//   moves into FR / FP (the motor command does not change), so every later run starts without a sag.
//   And the DOWEL PULL (KG): how much gravity's pull on the dowel grows with the lean, from holds that
//   were reached moving the same way (so the dowel's friction cancels); added on the dowel only.
//   Yaw learns neither: on the floor the grip holds it against small twists, so that push isn't real.
//
// DOWEL FRICTION: the same angle held after moving up vs after moving down differs by twice the
// friction. FTDONE reports it (us); above 3 us it also sends FTWARN: the dowel is hiding swinging.
//
// Safety: all the usual kills, plus: more than max(A + 12, 25) deg (yaw A + 60) from the target
// ends the trial and puts the best gains back at once; that change is never tried again, the steps
// get smaller, and the best gains are re-checked after a longer calm wait. Two in a row stop it.

extern volatile int ft_state;       // 0 idle, 1 running
extern volatile int ft_axis;        // 1 roll, 2 pitch, 4 yaw
extern volatile int ft_done;        // 1 = finished (good or failed): main() reports it
extern volatile int ft_fail;        // FT_FAIL_xx (0 = good)
extern volatile int ft_trial_ready; // ISR -> main: a trial's recording is complete
extern volatile float ft_amp;       // step size, deg (FT,amp)
extern volatile int ft_max;         // trials at most (FT,amp,trials)

#define FT_FAIL_NONE     0
#define FT_FAIL_STOPPED  1      // X, heartbeat, SW1, 60 deg, spin, IMU...
#define FT_FAIL_UNSAFE   2      // twice in a row too far from the target
#define FT_FAIL_USER     3      // FTX: stopped by you (the best gains so far are kept)

void finetune_start(int axis);  // tuner.c: armed, axis 1, 2 or 4, gains set
void finetune_isr(void);        // 4 ms ISR (before the PIDs): the trial's setpoints and the calm wait
void finetune_abort(void);      // 4 ms ISR: the motors went off during a fine-tune
void finetune_recorded(void);   // 4 ms ISR (tuner_record): the trial's recording is full
void finetune_service(void);    // main(): score a finished trial, pick the next gains, start the next trial
void finetune_user_stop(void);  // FTX: keep the best gains, motors off
void finetune_report(void);     // main(): the fine-tune finished - report it (then its recording goes out)
const char *finetune_fail_text(int code);

#endif
