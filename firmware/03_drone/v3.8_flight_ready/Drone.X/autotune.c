/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.8_flight_ready/Drone.X/autotune.c
 *  What    : Auto-tune (AT): two relay tests on the dowel (rate, then angle; Astrom-Hagglund)
 *            -> Ku, Tu -> Kp, Ki, Kd for 3 rules, plus the lean offset.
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
 *  FUNCTIONS IN THIS FILE (each has a title block above it): clampf(), new_swing(),
 *    new_stage(), finish(), autotune_start(), autotune_abort(), swing_done(), autotune_step(),
 *    autotune_gains(), autotune_rule_name(), autotune_fail_text()
 * ============================================================================================ */

# include <math.h>
# include "autotune.h"
# include "control.h"
# include "tuner.h"

// AUTO-TUNE (v3.3): two relay tests on one axis, then the gains. See autotune.h for the math.
// Ethan DiMeo
// Everything here runs inside the 4 ms interrupt (autotune_step) except autotune_gains(),
// which main() / the tuner call after the run.

#define LOOP_S          0.004f  // s per loop
#define AT_KA0          1.5f    // stage 1 angle hold: rate target = 1.5 x angle error (deg/s per deg)
#define AT_WREF_MAX     30.0f   // ... at most +/-30 deg/s
#define AT_ABORT_DEG    25.0f   // stop if the axis gets this far from the target
#define AT_ABORT_YAW    90.0f   // ... yaw (on the ground the heading swings wider)
#define AT_BIAS_MAX     150.0f  // us: the bias may not grow past this
#define AT_BIAS_MAX_YAW 200.0f  // ... yaw
#define AT_BIAS_GAIN    0.6f    // how much of the measured imbalance is corrected after each swing
#define AT_UMAX         500.0f  // us, same limit as the PID output
#define AT_SETTLE1      250     // loops (1 s) at the throttle before stage 1 measures
#define AT_NOISE_LOOPS  125     // ... the first 0.5 s of it measure the gyro noise
#define AT_NOISE_K      2.5f    // rate hysteresis used = the larger of h1 and 2.5 x the noise
#define AT_SKIP1        3       // swings thrown away at the start of each stage
#define AT_MEAS1        6       // swings measured in stage 1
#define AT_SKIP2        3
#define AT_MEAS2        5
#define AT_TIMEOUT1     2000    // loops (8 s) for stage 1 after the soft start
#define AT_TIMEOUT2     3000    // loops (12 s) for stage 2
#define AT_DWELL        2       // loops: no switch back within 8 ms of a switch (gyro noise)
#define AT_MIN_PER      10      // loops: a "swing" shorter than 40 ms is noise, not a swing

// Rules: rate gain c1 x Ku1, angle gain c2 x Ku2, integral time f x Tu2.
// Picked by a grid search in the dowel-rig simulator (host_tests/at_grid.c): 18 versions of the
// drone (motor lag 30-120 ms, inertia 0.008-0.020, dowel above/at/below the center of mass, lean
// +/-1.5 cm, sticky or no friction, gyro noise up to 4 deg/s, throttle 1480-1620), steps of
// 5, 10 and -5 deg on the dowel AND in free flight. Normal: mean overshoot 12 %, worst 25 %,
// settled (+/-0.5 deg) in 1.5 s on average. Soft: gentler, slower. Firm: faster, ~20 % over.
#ifndef AT_RULE_CONST
#define AT_RULE_CONST static const      // (the host grid search makes them settable)
#endif
AT_RULE_CONST float c1_rule[4]={0.0f, 0.40f, 0.40f, 0.45f};
AT_RULE_CONST float c2_rule[4]={0.0f, 0.30f, 0.40f, 0.50f};
AT_RULE_CONST float f_rule[4] ={0.0f, 4.0f,  3.0f,  2.0f};

volatile int at_state=0, at_axis=1, at_done=0, at_fail=0;
volatile float at_d1=40.0f, at_d2=30.0f, at_h1=5.0f, at_h2=0.3f;
volatile float at_d1y=150.0f, at_d2y=40.0f, at_h1y=4.0f, at_h2y=1.5f;  // v3.5: yaw relay sizes (A,4): the floor
                                                                        // grips, so the twist has to be big
static float d1, d2, h2, abort_deg, bias_max, a2_max;   // the set in use for this run
volatile int at_rule=2;
volatile float at_cmd=0, at_bias=0;
float at_h1_used=5.0f, at_noise=0;      // hysteresis really used in stage 1, measured gyro noise (deg/s)

float at_ku1=0, at_tu1=0, at_a1=0, at_ku2=0, at_tu2=0, at_a2=0, at_bias_result=0, at_kr_used=0;
int at_valid=0, at_valid_axis=0, at_chatter=0;

static int s=1;                 // relay: +1 or -1
static long t_stage=0;          // loops since this stage started
static long t_rise=-1;          // t_stage at the last rising switch (-1 = none yet)
static long t_switch=-100;      // t_stage at the last switch (either way)
static float emax=-1e9f, emin=1e9f;     // error extremes in this swing
static long n_pos=0, n_neg=0;   // loops at +1 / -1 in this swing
static int cycles=0;            // swings finished in this stage
static float sum_amp=0, sum_per=0;
static int n_meas=0;
static float prev_rate=0, sum_d2=0;     // gyro noise: sum of (change per sample)^2
static long n_d2=0;

// ---------------------------------------------------------------------------------------------
// static float clampf(float v, float lim)
//   Keeps v inside +/-lim.
// ---------------------------------------------------------------------------------------------
static float clampf(float v, float lim)
{
    if (v> lim) return  lim;
    if (v<-lim) return -lim;
    return v;
}

// ---------------------------------------------------------------------------------------------
// static void new_swing(void)
//   Starts measuring a new relay swing: clears the error extremes and the time spent on each
//   side.
// ---------------------------------------------------------------------------------------------
static void new_swing(void)
{
    emax=-1e9f;
    emin=1e9f;
    n_pos=0;
    n_neg=0;
}

// ---------------------------------------------------------------------------------------------
// static void new_stage(void)
//   Starts a relay stage: clears the swing counters, amplitude and period sums, and the stage
//   clock.
// ---------------------------------------------------------------------------------------------
static void new_stage(void)
{
    t_stage=0;
    t_rise=-1;
    t_switch=-100;
    cycles=0;
    sum_amp=0;
    sum_per=0;
    n_meas=0;
    new_swing();
}

// ---------------------------------------------------------------------------------------------
// static void finish(int fail)
//   Ends the auto-tune (fail code 0 = good): motors off, the recording closed, at_done set for
//   main() to report.
// ---------------------------------------------------------------------------------------------
static void finish(int fail)
{
    at_fail=fail;
    at_state=0;
    at_cmd=0;
    motor_mode=0;               // motors to 1000 us, still armed (the end of every run)
    tuner_at_end();             // the recording is complete; main() sends it after the report
    at_done=1;
}

// ---------------------------------------------------------------------------------------------
// void autotune_start(int axis)
//   Starts an auto-tune on axis 1 (roll), 2 (pitch) or 4 (yaw, its own relay sizes): clears the
//   results and bias, stage 1 begins after the soft start.
// ---------------------------------------------------------------------------------------------
void autotune_start(int axis)
{
    at_axis=axis;
    if (axis==4){               // yaw on the ground: bigger pushes (yaw torque is weak), wider swings
        d1=at_d1y; d2=at_d2y; at_h1_used=at_h1y; h2=at_h2y;
        abort_deg=AT_ABORT_YAW; bias_max=AT_BIAS_MAX_YAW; a2_max=45.0f;
    }
    else{
        d1=at_d1; d2=at_d2; at_h1_used=at_h1; h2=at_h2;
        abort_deg=AT_ABORT_DEG; bias_max=AT_BIAS_MAX; a2_max=12.0f;
    }
    at_bias=0;
    at_cmd=0;
    at_fail=AT_FAIL_NONE;
    at_done=0;
    at_chatter=0;
    at_noise=0;
    sum_d2=0;
    n_d2=0;
    s=1;
    new_stage();
    at_state=1;                 // spin-up: the stage 1 relay already holds the axis
}

// ---------------------------------------------------------------------------------------------
// void autotune_abort(void)
//   Stops an auto-tune that is running (the motors went off): reports ATFAIL 'stopped'.
// ---------------------------------------------------------------------------------------------
void autotune_abort(void)
{
    if (at_state==0) return;
    at_state=0;
    at_cmd=0;
    at_fail=AT_FAIL_STOPPED;
    at_done=1;
}

// ---------------------------------------------------------------------------------------------
// static void swing_done(void)
//   One relay swing finished: measures its amplitude and period, nudges the bias toward an even
//   duty, counts chatter.
// ---------------------------------------------------------------------------------------------
// A rising switch closes one swing (from the last rising switch to this one).
static void swing_done(void)
{
    long per;
    float amp, duty;

    if (t_rise>=0 && t_stage-t_rise<AT_MIN_PER){    // too short: gyro noise, keep the swing open
        at_chatter++;
        return;
    }
    if (t_rise>=0 && n_pos+n_neg>0){
        per=t_stage-t_rise;
        amp=(emax-emin)/2.0f;
        duty=(float)n_pos/(float)(n_pos+n_neg);
        // bias: equal time at + and - means the bias alone holds the axis
        if (at_state<=3) at_bias+=AT_BIAS_GAIN*d1*(2.0f*duty-1.0f);
        else at_bias+=AT_BIAS_GAIN*at_kr_used*d2*(2.0f*duty-1.0f);
        at_bias=clampf(at_bias, bias_max);
        cycles++;
        if (at_state==3 || at_state==5){
            sum_amp+=amp;
            sum_per+=(float)per;
            n_meas++;
        }
    }
    t_rise=t_stage;
    new_swing();
}

// ---------------------------------------------------------------------------------------------
// float autotune_step(float angle, float rate, float sp, int ramp_is_done)
//   Runs every 4 ms in auto-tune: spin-up, gyro-noise check, stage 1 rate relay, stage 2 angle
//   relay (rate loop closed), with per-axis limits; returns the tuned axis' correction (yaw: at
//   most 200 us, v3.7).
// ---------------------------------------------------------------------------------------------
float autotune_step(float angle, float rate, float sp, int ramp_is_done)
{
    float e, wref, u, a, x;
    int rising=0;

    if (at_state==0) return 0;
    t_stage++;

    // more than 25 deg from the target once at the throttle: stop. (During the soft start it may
    // still be resting on a stop far away; the relay brings it over as the thrust builds.)
    if (at_state>=2 && (angle-sp>abort_deg || sp-angle>abort_deg)){
        finish(AT_FAIL_ANGLE);
        return 0;
    }

    if (at_state<=3){                               // STAGE 1: relay on the rate
        wref=clampf(AT_KA0*(sp-angle), AT_WREF_MAX);
        e=wref-rate;
        if (t_stage-t_switch>=AT_DWELL){
            if (s>0 && e<-at_h1_used){ s=-1; t_switch=t_stage; }
            else if (s<0 && e>at_h1_used){ s=1; t_switch=t_stage; rising=1; }
        }
        if (at_state==2 && t_stage<=AT_NOISE_LOOPS){    // gyro noise: change from one sample to the next
            if (t_stage>1){ sum_d2+=(rate-prev_rate)*(rate-prev_rate); n_d2++; }
            prev_rate=rate;
        }
        at_cmd=s*d1;
        u=at_bias+at_cmd;
    }
    else{                                           // STAGE 2: rate loop closed, relay on the angle
        e=sp-angle;
        if (t_stage-t_switch>=AT_DWELL){
            if (s>0 && e<-h2){ s=-1; t_switch=t_stage; }
            else if (s<0 && e>h2){ s=1; t_switch=t_stage; rising=1; }
        }
        wref=s*d2;
        at_cmd=wref;
        u=at_bias+at_kr_used*(wref-rate);
    }

    if (e>emax) emax=e;                             // this swing's extremes and time on each side
    if (e<emin) emin=e;
    if (s>0) n_pos++;
    else n_neg++;
    if (rising) swing_done();

    switch (at_state){
    case 1:                                         // spinning up (soft start): relay holds, nothing measured
        if (ramp_is_done){
            at_state=2;
            new_stage();
            tuner_at_record_on();                   // the recording starts at the throttle
        }
        break;
    case 2:                                         // rate settle: 1 s and 3 swings
        if (t_stage==AT_NOISE_LOOPS && n_d2>0){     // noise measured: widen the hysteresis if needed
            at_noise=sqrtf(sum_d2/n_d2/2.0f);       // white noise sigma (a difference has sqrt(2) x sigma)
            if (AT_NOISE_K*at_noise>at_h1_used) at_h1_used=AT_NOISE_K*at_noise;
            if (at_h1_used>40.0f) at_h1_used=40.0f;
            cycles=0;                               // let it settle again with the new hysteresis
        }
        if (t_stage>=AT_SETTLE1 && t_stage>AT_NOISE_LOOPS && cycles>=AT_SKIP1){
            at_state=3;
            sum_amp=0; sum_per=0; n_meas=0;
        }
        else if (t_stage>AT_TIMEOUT1) finish(AT_FAIL_TIMEOUT1);
        break;
    case 3:                                         // rate measure
        if (n_meas>=AT_MEAS1){
            a=sum_amp/n_meas;
            at_a1=a;
            at_tu1=sum_per/n_meas*LOOP_S;
            if (a<1.5f*at_h1_used){ finish(AT_FAIL_SMALL1); break; }
            if (a>250.0f){ finish(AT_FAIL_BIG1); break; }
            if (at_bias>=0.98f*bias_max || at_bias<=-0.98f*bias_max){ finish(AT_FAIL_BIAS); break; }
            x=a*a-at_h1_used*at_h1_used;
            at_ku1=4.0f*d1/(3.14159265f*sqrtf(x));
            at_kr_used=c1_rule[at_rule]*at_ku1;
            at_state=4;                             // on to stage 2, relay starts on the error's side
            new_stage();
            s=(sp-angle>=0) ? 1 : -1;
        }
        else if (t_stage>AT_TIMEOUT1) finish(AT_FAIL_TIMEOUT1);
        break;
    case 4:                                         // angle settle: 3 swings
        if (cycles>=AT_SKIP2){
            at_state=5;
            sum_amp=0; sum_per=0; n_meas=0;
        }
        else if (t_stage>AT_TIMEOUT2) finish(AT_FAIL_TIMEOUT2);
        break;
    case 5:                                         // angle measure
        if (n_meas>=AT_MEAS2){
            a=sum_amp/n_meas;
            at_a2=a;
            at_tu2=sum_per/n_meas*LOOP_S;
            if (a<1.5f*h2){ finish(AT_FAIL_SMALL2); break; }
            if (a>a2_max){ finish(AT_FAIL_BIG2); break; }
            if (at_bias>=0.98f*bias_max || at_bias<=-0.98f*bias_max){ finish(AT_FAIL_BIAS); break; }
            x=a*a-h2*h2;
            at_ku2=4.0f*d2/(3.14159265f*sqrtf(x));
            at_bias_result=at_bias;
            at_valid=1;
            at_valid_axis=at_axis;
            finish(AT_FAIL_NONE);
        }
        else if (t_stage>AT_TIMEOUT2) finish(AT_FAIL_TIMEOUT2);
        break;
    }
    if (at_state==0) return 0;                      // just finished: the motors are stopping
    if (at_axis==4) return clampf(u, YAW_UMAX);    // v3.7: yaw like its PID (was 500 us: on the floor the
                                                    // rate loop's gain is big, and it slammed two motors to
                                                    // 2000 us and two to 1100 - the drone hopped and tipped)
    return clampf(u, AT_UMAX);
}

// ---------------------------------------------------------------------------------------------
// int autotune_gains(int rule, float *kp, float *ki, float *kd)
//   Kp, Ki, Kd from the last good auto-tune for rule 1 (soft), 2 (normal) or 3 (firm): Kd = c1
//   Ku1, Kp = Kd c2 Ku2, Ki = Kp / (f Tu2). 1 = good.
// ---------------------------------------------------------------------------------------------
// Gains for a rule from the last good run. If the rule's rate gain differs from the one stage 2
// ran with, the angle gain is scaled with it (the angle loop's limit grows with the rate loop's speed).
int autotune_gains(int rule, float *kp, float *ki, float *kd)
{
    float kr, ka;

    if (!at_valid || rule<1 || rule>3 || at_kr_used<=0) return 0;
    kr=c1_rule[rule]*at_ku1;
    ka=c2_rule[rule]*at_ku2*(kr/at_kr_used);
    *kd=kr;
    *kp=kr*ka;
    *ki=(*kp)/(f_rule[rule]*at_tu2);
    return 1;
}

// ---------------------------------------------------------------------------------------------
// const char *autotune_rule_name(int rule)
//   Returns soft, normal or firm for rule 1, 2 or 3.
// ---------------------------------------------------------------------------------------------
const char *autotune_rule_name(int rule)
{
    if (rule==1) return "soft";
    if (rule==3) return "firm";
    return "normal";
}

// ---------------------------------------------------------------------------------------------
// const char *autotune_fail_text(int code)
//   Returns the plain-words reason for an auto-tune fail code (stopped, too far off, no swings,
//   swings too small or big, ...).
// ---------------------------------------------------------------------------------------------
const char *autotune_fail_text(int code)
{
    switch (code){
    case AT_FAIL_NONE:     return "ok";
    case AT_FAIL_STOPPED:  return "stopped (KILL, heartbeat, SW1, 60 deg or IMU)";
    case AT_FAIL_ANGLE:    return "swung too far from the target (25 deg, yaw 90) - lower the relay sizes (ATS). Yaw: also check the props (FL, RR CCW; FR, RL CW)";
    case AT_FAIL_TIMEOUT1: return "the rate never swung - is the dowel on this axis? is the throttle high enough? (yaw: the floor grips it: 20 us more throttle, or a smoother floor)";
    case AT_FAIL_SMALL1:   return "rate swing too small - raise d1 or lower h1 (ATS)";
    case AT_FAIL_BIG1:     return "rate swing too big - lower d1 (ATS)";
    case AT_FAIL_TIMEOUT2: return "the angle never swung - raise d2 (ATS)";
    case AT_FAIL_SMALL2:   return "angle swing too small - raise d2 (ATS)";
    case AT_FAIL_BIG2:     return "angle swing too big - lower d2 (ATS)";
    case AT_FAIL_BIAS:     return "needed too much push just to hold still (150 us, yaw 200) - balance the drone first";
    }
    return "?";
}
