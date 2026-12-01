/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.8_flight_ready/Drone.X/finetune.c
 *  What    : Fine tuner (FT, v3.5): step trials up / back / down / back on the real drone,
 *            scored the same way every time; one gain change per trial, kept only if two trials
 *            agree; learns the lean offset and the dowel pull; reports dowel friction.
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
 *  FUNCTIONS IN THIS FILE (each has a title block above it): ax_angle(), ax_rate(), set_sp(),
 *    diff(), finetune_isr(), finetune_recorded(), finetune_abort(), put_gains(), move_lean(),
 *    hold_avg(), learn_pull(), score_step(), score_trial(), jb(), keep_limit(), moves_for(),
 *    within(), move_gains(), start_verify(), pick_next(), finish(), trial_line(),
 *    finetune_service(), finetune_start(), finetune_user_stop(), finetune_fail_text(),
 *    finetune_report()
 *  TYPES IN THIS FILE: enum, Metrics
 * ============================================================================================ */

# include <p32xxxx.h>
# include <xc.h>
# include <stdio.h>
# include <math.h>
# include "finetune.h"
# include "control.h"
# include "imu.h"
# include "tuner.h"
# include "uart.h"
# include "autotune.h"

// FINE TUNER (v3.5): step trials on the real drone, one gain change at a time. See finetune.h.
// Ethan DiMeo
// Split in two, like the professor's step tests:
//   finetune_isr()      4 ms interrupt: holds the base angle, waits until the axis is calm, then
//                       records one trial (0.2 s at base, step to base + A, step back) into the
//                       tuner's arrays (tuner_record() does the recording).
//   finetune_service()  main(): when a trial is complete, scores it, decides what to try next,
//                       changes the gains (bumplessly) and lets the interrupt start the next trial.
// The PID keeps flying the drone the whole time.

#define FT_PRE       50     // samples at base before the first step (0.2 s)
#define W_RP         500    // samples per step for roll / pitch: 2 s
#define W_YAW        750    // ... for yaw: 3 s
#define NSTEP        4      // a trial: base -> +A -> base -> -A -> base
#define MIN_HOLD     150    // at least 0.6 s at base before a trial
#define CALM_LOOPS   50     // calm for 0.2 s in a row
#define CALM_MAX     1000   // not calm after 4 s: start anyway (reported)
#define SMOOTH       4      // the response is averaged over +/-4 samples (36 ms) before scoring
#define BAND         0.02f  // +/-2 % of the step
#define S0           0.25f  // first change: 25 %
#define S_MIN        0.06f  // smallest change: 6 %
#define S_MAX        0.4f   // biggest change: 40 %
#define S_GROW       1.5f   // a change that was kept is tried again 1.5 x bigger
#define KEEP         0.95f  // kept if the 2-trial average cost < 95 % of the best's ...
#define KEEP_SAFE    1.02f  // ... but "Kd up" and "Ki down" are kept if they're no worse (within 2 %):
                            // the dowel's friction damps the swings a little, the air doesn't, so when the
                            // dowel can't tell the difference the extra damping / less integral is the one
                            // that also suits flight
#define CHECK_EVERY  4      // test the best gains again every 4 trials
#define N_VERIFY     2      // check trials at the end
#define LEAN_SHARE   0.8f   // share of the integral's push moved into the lean offset after each trial
#define KG_SHARE     0.6f   // dowel pull: how far each trial moves the estimate toward what it measured
#define KG_MAX       80.0f  // us: the dowel pull never goes past this
#define HOLD_AVG     150    // samples (0.6 s) at the end of each hold that are averaged
#define JIT_MAX      20.0f  // us: motor command noise above this means Kd is amplifying gyro noise
#define RATIO_FLOOR  0.9f   // Kd / Kp never below 0.9 x the start's (the auto-tune's damping): on a sticky
                            // dowel more Kp holds the angle tighter, but without its Kd it swings in the air
#define KD_CAP_KU1   0.6f   // Kd at most 0.6 x Ku1 from this axis' auto-tune (1.5 x the normal rule): keeps
                            // the rate loop's margin, which the dowel's friction makes look bigger than it is
#define FRIC_WARN    3.0f   // us: dowel friction above this hides swinging that the air won't hide
#define RECOVER_WAIT 3      // after a trial swung too far: up to 3 x 4 s to calm down before the next
#define MAXW         750    // biggest step window (yaw)

// ---------------------------------------------------------------------------------------------
// TYPE: enum
//   The six gain changes the fine tuner can try: Kp, Ki or Kd, up or down.
// ---------------------------------------------------------------------------------------------
enum { KP_UP=0, KP_DN, KI_UP, KI_DN, KD_UP, KD_DN, NMOVES };
static const char *move_text[NMOVES]={"Kp up", "Kp down", "Ki up", "Ki down", "Kd up", "Kd down"};
// (with the Kd / Kp floor, "Kp up" can lift Kd too; the FTT line shows the gains really tried)

// ---------------------------------------------------------------------------------------------
// TYPE: typedef struct Metrics
//   One step's (or a trial's) score: overshoot, settle time, steady error, hold band, wobble,
//   ITAE, rise time, motor noise, swings across the target, cost J, pass.
// ---------------------------------------------------------------------------------------------
typedef struct {
    float os, ts, ess, hold, wob, itae, tr, jit, J;
    int ring, pass;
} Metrics;

volatile int ft_state=0, ft_axis=1, ft_done=0, ft_fail=0, ft_trial_ready=0;
volatile float ft_amp=10.0f;
volatile int ft_max=16;

// ---- shared with the interrupt ----
static volatile int phase=0;        // 0 spin-up, 1 calm wait, 2 recording, 3 waiting for main()
static volatile int go=0;           // main -> interrupt: start the next trial
static volatile int ph_count=0, calm_count=0, calm_timeout=0, excursion=0;
static int W=W_RP;
static float base=0, calm_deg=1.0f, calm_rate=10.0f, abort_deg=25.0f, ts_goal=1.5f;

// ---- main() only ----
static float kp0, ki0, kd0;         // start gains: the search stays within 0.25x .. 2x of them (Ki 3x)
static float kp_b, ki_b, kd_b;      // best gains so far
static float j_b_sum;               // sum of the best's costs ...
static int j_b_n;                   // ... and how many trials that is
static Metrics m_b;                 // the best's last score (what the next change is chosen from)
static float kp_c, ki_c, kd_c;      // gains being tried
static float j_try;                 // first trial's cost of the change being tried
static Metrics m_try;
static int mode;                    // the trial running now: 'B' baseline, 'T' try, 'C' confirm, 'K' check, 'V' verify
static int move_now, last_good=-1;
static float s;                     // size of a change
static int failed;                  // one bit per move: tried at this size and not kept
static int trials, since_check, pass_run, unsafe_run, verify_n, kept;
static float fric_sum;              // dowel friction estimates (us), summed over the trials ...
static int fric_n;                  // ... and how many
static volatile int recover=0;      // 1 = the last trial swung too far: wait longer for calm
static Metrics v_m[N_VERIFY];
static float ybuf[MAXW], ysm[MAXW];

extern volatile int run_count;
extern float data_roll[], data_pitch[], data_yaw[], data_rc[], data_pc[], data_yc[];

// ---------------------------------------------------------------------------------------------
// static float ax_angle(void)
//   The fine-tuned axis' angle (roll, pitch or the heading).
// ---------------------------------------------------------------------------------------------
static float ax_angle(void)
{
    if (ft_axis==1) return ang_roll;
    if (ft_axis==4) return ang_yaw;
    return ang_pitch;
}
// ---------------------------------------------------------------------------------------------
// static float ax_rate(void)
//   The fine-tuned axis' turn rate.
// ---------------------------------------------------------------------------------------------
static float ax_rate(void)
{
    if (ft_axis==1) return roll_rate;
    if (ft_axis==4) return yaw_rate;
    return pitch_rate;
}
// ---------------------------------------------------------------------------------------------
// static void set_sp(float v)
//   Sets the fine-tuned axis' target (the heading wrapped to +/-180).
// ---------------------------------------------------------------------------------------------
static void set_sp(float v)
{
    if (ft_axis==1) sp_roll=v;
    else if (ft_axis==4) sp_yaw=wrap180(v);
    else sp_pitch=v;
}
// ---------------------------------------------------------------------------------------------
// static float diff(float a, float b)
//   a - b, the short way round for the heading.
// ---------------------------------------------------------------------------------------------
static float diff(float a, float b)     // a - b (the short way round for yaw)
{
    return (ft_axis==4) ? wrap180(a-b) : a-b;
}

// =====================================================================  4 ms interrupt

// ---------------------------------------------------------------------------------------------
// void finetune_isr(void)
//   Every 4 ms while fine-tuning: waits for the soft start and for the axis to be calm, then
//   runs a trial's 4 steps (base, +A, base, -A, base) and ends it early if it swings too far.
// ---------------------------------------------------------------------------------------------
void finetune_isr(void)
{
    float target;
    int k;

    if (ft_state==0) return;
    switch (phase){
    case 0:                             // soft start: hold the base angle
        set_sp(base);
        if (ramp_done()){
            phase=1;
            ph_count=0;
            calm_count=0;
        }
        break;
    case 1:                             // wait until the axis is calm, then record a trial
        set_sp(base);
        ph_count++;
        if (fabsf(diff(base, ax_angle()))<calm_deg && fabsf(ax_rate())<calm_rate) calm_count++;
        else calm_count=0;
        if ((ph_count>=MIN_HOLD && calm_count>=CALM_LOOPS) || ph_count>=(recover ? RECOVER_WAIT*CALM_MAX : CALM_MAX)){
            calm_timeout=(calm_count<CALM_LOOPS);
            excursion=0;
            recover=0;
            tuner_ft_record_start(FT_PRE+NSTEP*W);
            phase=2;
        }
        break;
    case 2:                             // recording: base, +A, base, -A, base
        k=run_count;                    // the sample this loop will record
        target=base;
        if (k>=FT_PRE+W*0 && k<FT_PRE+W*1) target=base+ft_amp;
        if (k>=FT_PRE+W*2 && k<FT_PRE+W*3) target=base-ft_amp;
        set_sp(target);
        if (fabsf(diff(target, ax_angle()))>abort_deg){     // too far off: end this trial now
            excursion=1;
            set_sp(base);
            tuner_ft_record_stop();
            phase=3;
            ft_trial_ready=1;
        }
        break;
    case 3:                             // main() is scoring it; keep holding the base
        set_sp(base);
        if (go){
            go=0;
            phase=1;
            ph_count=0;
            calm_count=0;
        }
        break;
    }
}

// ---------------------------------------------------------------------------------------------
// void finetune_recorded(void)
//   From tuner_record(): the trial's recording is full; hand it to main() for scoring.
// ---------------------------------------------------------------------------------------------
void finetune_recorded(void)            // tuner_record(): the trial's recording is full
{
    if (ft_state!=0 && phase==2){
        phase=3;
        ft_trial_ready=1;
    }
}

// ---------------------------------------------------------------------------------------------
// void finetune_abort(void)
//   The motors went off during a fine-tune (X, heartbeat, SW1, tip, spin, IMU): the best gains
//   go back, FTFAIL 1.
// ---------------------------------------------------------------------------------------------
void finetune_abort(void)               // the motors went off (X, heartbeat, SW1, tip, spin...)
{
    if (ft_state==0) return;
    ft_state=0;
    ft_fail=FT_FAIL_STOPPED;
    ft_done=1;
    tuner_ft_finish();
}

// =====================================================================  main(): gains

// Swinging is counted as crossings of the target (ring), not as wobble size: a slow creep in from
// one side (gravity on the dowel, friction) also wobbles, but needs MORE integral, not less.

// ---------------------------------------------------------------------------------------------
// static void put_gains(float kp, float ki, float kd)
//   Puts a set of gains on the fine-tuned axis, with the interrupt held off so the PID never
//   sees a half-changed set.
// ---------------------------------------------------------------------------------------------
// Change the tuned axis' gains while it flies. The integral is rescaled so Ki x eint (the I
// term's push) stays the same: no bump in the motors.
static void put_gains(float kp, float ki, float kd)
{
    int was=IEC0bits.T4IE;
    volatile float *eint;
    float ki_old;

    IEC0bits.T4IE=0;
    if (ft_axis==1){ eint=&eint_roll; ki_old=Ki_roll; Kp_roll=kp; Ki_roll=ki; Kd_roll=kd; }
    else if (ft_axis==4){ eint=&eint_yaw; ki_old=Ki_yaw; Kp_yaw=kp; Ki_yaw=ki; Kd_yaw=kd; }
    else { eint=&eint_pitch; ki_old=Ki_pitch; Kp_pitch=kp; Ki_pitch=ki; Kd_pitch=kd; }
    if (ki>0 && ki_old>0) *eint=*eint*ki_old/ki;
    IEC0bits.T4IE=was;
}

// ---------------------------------------------------------------------------------------------
// static void move_lean(void)
//   Moves most of the integral's steady push into the lean offset (the motor command doesn't
//   change), so the next trial starts without a sag.
// ---------------------------------------------------------------------------------------------
// The integral's steady push -> the lean offset (the motor command stays the same).
static void move_lean(void)
{
    int was=IEC0bits.T4IE;
    float push;
    volatile float *eint, *ff;
    float ki;

    IEC0bits.T4IE=0;
    if (ft_axis==1){ eint=&eint_roll; ff=&ff_roll; ki=Ki_roll; }
    else if (ft_axis==4){ eint=&eint_yaw; ff=&ff_yaw; ki=Ki_yaw; }
    else { eint=&eint_pitch; ff=&ff_pitch; ki=Ki_pitch; }
    push=LEAN_SHARE*ki*(*eint);
    if (*ff+push> 200.0f) push= 200.0f-*ff;     // the lean offset limit is +/-200 us
    if (*ff+push<-200.0f) push=-200.0f-*ff;
    *ff=*ff+push;
    if (ki>0) *eint=*eint-push/ki;
    IEC0bits.T4IE=was;
}

// ---------------------------------------------------------------------------------------------
// static float hold_avg(const float *u, int step)
//   Average motor command over the last 0.6 s of one of the trial's 4 holds.
// ---------------------------------------------------------------------------------------------
// The DOWEL PULL (roll / pitch only): how much more push the drone needs to hold +A than to hold
// base, per change in sin(angle). The holds are compared in pairs that were reached moving the SAME
// way, so the dowel's friction cancels:   +A (reached going up)  vs  the last base (going up),
//                                       middle base (going down) vs  -A (going down)
//     kg = [ (u(+A) - u(base, last)) + (u(base, middle) - u(-A)) ] / [ 2 (sin(base + A) - sin(base)) ]
// (Each hold's average includes everything: PID, lean offset, the pull feedforward so far.)
static float hold_avg(const float *u, int step)     // average of the last 0.6 s of step 1..4
{
    float sum=0;
    int k, end=FT_PRE+step*W;
    for (k=end-HOLD_AVG; k<end; k++) sum+=u[k];
    return sum/HOLD_AVG;
}

// ---------------------------------------------------------------------------------------------
// static void learn_pull(void)
//   Roll / pitch: the dowel pull from two pairs of holds reached moving the same way (the
//   friction cancels), kg = [(u1 - u4) + (u2 - u3)] / [2 (sin(b + A) - sin b)], moved 60 %
//   toward it; also adds a dowel-friction estimate (u4 - u2) / 2.
// ---------------------------------------------------------------------------------------------
static void learn_pull(void)
{
    const float *u=(ft_axis==1) ? data_rc : data_pc;
    float ds, target;
    volatile float *kg=(ft_axis==1) ? &kg_roll : &kg_pitch;

    if (ft_axis==4) return;
    fric_sum+=(hold_avg(u, 4)-hold_avg(u, 2))/2.0f;    // friction: the same angle, reached from below vs above
    fric_n++;
    ds=sinf((base+ft_amp)*0.0174533f)-sinf(base*0.0174533f);
    if (ds>-0.05f && ds<0.05f) return;  // steps too small to tell
    target=((hold_avg(u, 1)-hold_avg(u, 4))+(hold_avg(u, 2)-hold_avg(u, 3)))/(2.0f*ds);
    *kg=*kg+KG_SHARE*(target-*kg);
    if (*kg> KG_MAX) *kg= KG_MAX;
    if (*kg<-KG_MAX) *kg=-KG_MAX;
}

// =====================================================================  main(): scoring

// ---------------------------------------------------------------------------------------------
// static void score_step(const float *x, const float *u, int k0, int n, float x0, float xt,
//     Metrics *m)
//   Scores one step: response scaled 0 -> 1 and smoothed; overshoot, settle time (last time
//   outside +/-2 %), steady error, hold band, wobble, swings across the target, ITAE, motor
//   noise, cost J and pass.
// ---------------------------------------------------------------------------------------------
// Score one step: samples k0 .. k0+n-1, from x0 to xt. x = angle, u = that axis' correction.
static void score_step(const float *x, const float *u, int k0, int n, float x0, float xt, Metrics *m)
{
    float A=diff(xt, x0), v, sum, peak=-1e9f, mx;
    int k, j, cnt, last_out=-1, first=-1, side=0, ring=0, tail=n*12/25, end=n*8/25;
    const float dt=0.004f, hb=0.5f*BAND;

    if (A>-0.01f && A<0.01f) A=0.01f;
    for (k=0;k<n;k++) ybuf[k]=diff(x[k0+k], x0)/A;      // 0 -> 1
    for (k=0;k<n;k++){                                  // smoothed over +/-36 ms
        sum=0; cnt=0;
        for (j=k-SMOOTH;j<=k+SMOOTH;j++) if (j>=0 && j<n){ sum+=ybuf[j]; cnt++; }
        ysm[k]=sum/cnt;
    }
    m->itae=0;
    m->tr=n*dt;
    for (k=0;k<n;k++){
        v=ysm[k];
        if (v>peak) peak=v;
        if (first<0 && v>=0.9f){ first=k; m->tr=k*dt; }
        if (fabsf(v-1.0f)>BAND) last_out=k;
        if (first>=0){                  // swings across the target, counted with a little hysteresis
            if (v>1.0f+hb && side<=0){ if (side<0) ring++; side=1; }
            else if (v<1.0f-hb && side>=0){ if (side>0) ring++; side=-1; }
        }
        m->itae+=k*dt*fabsf(v-1.0f)*dt;
    }
    m->os=(peak>1.0f) ? peak-1.0f : 0.0f;
    m->ts=(last_out+1)*dt;
    m->ring=ring;
    sum=0;
    for (k=n-end;k<n;k++) sum+=ysm[k];
    m->ess=sum/end-1.0f;
    sum=0; mx=0;
    for (k=n-tail;k<n;k++){ sum+=ysm[k]; if (fabsf(ysm[k]-1.0f)>mx) mx=fabsf(ysm[k]-1.0f); }
    m->hold=mx;
    v=sum/tail; sum=0;
    for (k=n-tail;k<n;k++) sum+=(ysm[k]-v)*(ysm[k]-v);
    m->wob=sqrtf(sum/tail);
    sum=0;                              // motor-command noise: 2nd differences (white noise: 6 sigma^2)
    for (k=k0+n-tail;k<k0+n;k++){ v=u[k]-2.0f*u[k-1]+u[k-2]; sum+=v*v; }
    m->jit=sqrtf(sum/tail/6.0f);
    m->J=m->itae+m->os+2.0f*m->wob+0.5f*fabsf(m->ess);
    m->pass=(m->os<=BAND && m->ts<=ts_goal && fabsf(m->ess)<=0.01f);
}

// ---------------------------------------------------------------------------------------------
// static void score_trial(Metrics *m)
//   Scores a trial: the average of its 4 steps (the worst one for settle, hold and swings); a
//   trial that swung too far costs the most.
// ---------------------------------------------------------------------------------------------
// Score the trial in the arrays: the average of its four steps (worst one for settle and hold).
static void score_trial(Metrics *m)
{
    Metrics a[NSTEP];
    const float *x, *u;
    float from[NSTEP], to[NSTEP];
    int i;

    if (excursion){
        m->os=1; m->ts=9; m->ess=1; m->hold=1; m->wob=1; m->itae=9; m->tr=9; m->jit=0; m->J=99;
        m->ring=9; m->pass=0;
        return;
    }
    if (ft_axis==1){ x=data_roll; u=data_rc; }
    else if (ft_axis==4){ x=data_yaw; u=data_yc; }
    else { x=data_pitch; u=data_pc; }
    from[0]=base;        to[0]=base+ft_amp;
    from[1]=base+ft_amp; to[1]=base;
    from[2]=base;        to[2]=base-ft_amp;
    from[3]=base-ft_amp; to[3]=base;
    m->os=0; m->ts=0; m->ess=0; m->hold=0; m->wob=0; m->itae=0; m->tr=0; m->jit=0; m->ring=0; m->J=0; m->pass=1;
    for (i=0;i<NSTEP;i++){
        score_step(x, u, FT_PRE+i*W, W, from[i], to[i], &a[i]);
        m->os+=a[i].os/NSTEP;
        if (a[i].ts>m->ts) m->ts=a[i].ts;
        m->ess+=fabsf(a[i].ess)/NSTEP;
        if (a[i].hold>m->hold) m->hold=a[i].hold;
        m->wob+=a[i].wob/NSTEP;
        m->itae+=a[i].itae/NSTEP;
        m->tr+=a[i].tr/NSTEP;
        m->jit+=a[i].jit/NSTEP;
        if (a[i].ring>m->ring) m->ring=a[i].ring;
        m->J+=a[i].J/NSTEP;
        m->pass=m->pass && a[i].pass;
    }
}

// =====================================================================  main(): what to try next

// ---------------------------------------------------------------------------------------------
// static float jb(void)
//   The best gains' average cost over all their trials.
// ---------------------------------------------------------------------------------------------
static float jb(void) { return j_b_sum/j_b_n; }

// ---------------------------------------------------------------------------------------------
// static float keep_limit(int mv)
//   How much better a change must be to be kept: 5 % lower cost, or just no worse (2 %) for Kd
//   up and Ki down.
// ---------------------------------------------------------------------------------------------
static float keep_limit(int mv) { return (mv==KD_UP || mv==KI_DN) ? KEEP_SAFE : KEEP; }

// ---------------------------------------------------------------------------------------------
// static int moves_for(Metrics *m, int *order)
//   The gain changes worth trying for this response, best guess first (overshoot -> Kd up;
//   creep or steady error -> Ki up; slow -> Kp up; noisy -> Kd down ...).
// ---------------------------------------------------------------------------------------------
// The changes worth trying for this response, best guess first.
static int moves_for(Metrics *m, int *order)
{
    int n=0;
    if (m->jit>JIT_MAX){                                    // Kd is amplifying gyro noise
        order[n++]=KD_DN; order[n++]=KP_DN;
    }
    else if (m->os>0.03f || m->ring>=2){                    // overshoot / swinging across the target
        if (m->ring<=1 && m->ts>1.0f){                      // one slow overshoot, long creep back: the integral
            order[n++]=KI_DN; order[n++]=KD_UP; order[n++]=KP_DN;
        }
        else{
            order[n++]=KD_UP; order[n++]=KP_DN; order[n++]=KI_DN;
        }
    }
    else if (m->ess>0.01f || m->hold>BAND){                 // stops short, or creeps in slowly from one side
        order[n++]=KI_UP; order[n++]=KP_UP; order[n++]=KD_UP;   // (friction, or gravity on the dowel:
    }                                                           //  the integral has to supply that push)
    else if (m->ts>ts_goal){                                // clean but slow
        order[n++]=KP_UP; order[n++]=KI_UP; order[n++]=KD_UP;
    }
    else{                                                   // already good: more damping if it costs nothing,
        order[n++]=KD_UP; order[n++]=KI_DN; order[n++]=KP_UP;   // then a little tighter
    }
    return n;
}

// ---------------------------------------------------------------------------------------------
// static int within(float v, float v0, float hi)
//   1 if a gain stays between 0.25 x its start and hi x its start.
// ---------------------------------------------------------------------------------------------
static int within(float v, float v0, float hi) { return v>=0.25f*v0 && v<=hi*v0; }

// ---------------------------------------------------------------------------------------------
// static int move_gains(int mv)
//   The gains for one change from the best: x (1 + s) or / (1 + s); keeps Kd / Kp above 0.9 x
//   the start's ratio and Kd under 0.6 Ku1. 0 = the change would leave the limits.
// ---------------------------------------------------------------------------------------------
// Gains for a move from the best. 0 = the move would leave the allowed range.
// Kp up also lifts Kd if Kd / Kp would fall under the floor; Kd down stops at the floor.
static int move_gains(int mv)
{
    float up=1.0f+s, dn=1.0f/(1.0f+s), floor_kd;
    kp_c=kp_b; ki_c=ki_b; kd_c=kd_b;
    if (mv==KP_UP) kp_c*=up;
    if (mv==KP_DN) kp_c*=dn;
    if (mv==KI_UP) ki_c*=up;
    if (mv==KI_DN) ki_c*=dn;
    if (mv==KD_UP) kd_c*=up;
    if (mv==KD_DN) kd_c*=dn;
    floor_kd=RATIO_FLOOR*(kd0/kp0)*kp_c;
    if (kd_c<floor_kd){
        if (mv==KD_DN) return 0;        // already at the floor
        kd_c=floor_kd;
    }
    if (at_valid && at_valid_axis==ft_axis && kd_c>KD_CAP_KU1*at_ku1) return 0;   // rate-loop margin
    return within(kp_c, kp0, 2.0f) && within(ki_c, ki0, 3.0f) && within(kd_c, kd0, 2.0f);
}

// ---------------------------------------------------------------------------------------------
// static void start_verify(void)
//   Puts the best gains back for the 2 check trials.
// ---------------------------------------------------------------------------------------------
static void start_verify(void)
{
    put_gains(kp_b, ki_b, kd_b);
    mode='V';
    verify_n=0;
}

// ---------------------------------------------------------------------------------------------
// static void pick_next(void)
//   Chooses the next trial: the best again every 4 trials, else the next change worth trying
//   (halving the step when nothing helps), else the check trials.
// ---------------------------------------------------------------------------------------------
// Pick the next trial (sets mode and the gains).
static void pick_next(void)
{
    int order[6], n, i, mv, tries;

    if (trials>=ft_max || pass_run>=2){ start_verify(); return; }
    if (since_check>=CHECK_EVERY){                          // test the best again
        since_check=0;
        put_gains(kp_b, ki_b, kd_b);
        mode='K';
        return;
    }
    for (tries=0; tries<4; tries++){
        n=moves_for(&m_b, order);
        mv=-1;
        if (last_good>=0 && !(failed & (1<<last_good))){    // the change that worked last time, again
            for (i=0;i<n;i++) if (order[i]==last_good) mv=last_good;
            if (mv>=0 && !move_gains(mv)) mv=-1;
        }
        for (i=0;i<n && mv<0;i++)
            if (!(failed & (1<<order[i])) && move_gains(order[i])) mv=order[i];
        if (mv>=0){
            move_now=mv;
            put_gains(kp_c, ki_c, kd_c);
            mode='T';
            return;
        }
        if (s<=S_MIN*1.01f) break;                          // nothing helps even in small steps: done
        s=s*0.5f;
        if (s<S_MIN) s=S_MIN;
        failed=0;
    }
    start_verify();
}

// ---------------------------------------------------------------------------------------------
// static void finish(int fail)
//   Ends the fine-tune: the best gains on, motors to 1000 us, the fail code set, ft_done for
//   main() to report.
// ---------------------------------------------------------------------------------------------
static void finish(int fail)
{
    put_gains(kp_b, ki_b, kd_b);
    ft_fail=fail;
    ft_state=0;                 // first, so the interrupt doesn't count the stop as a kill
    motor_mode=0;               // motors to 1000 us, still armed (like the end of a step test)
    tuner_ft_finish();
    ft_done=1;
}

// ---------------------------------------------------------------------------------------------
// static void trial_line(Metrics *m, const char *what)
//   Sends one FTT line (trial, kind, gains, overshoot, settle, steady error, hold band, cost,
//   what it did) to whoever started the fine-tune.
// ---------------------------------------------------------------------------------------------
static void trial_line(Metrics *m, const char *what)
{
    char s1[200], t[8][16];
    float kp, ki, kd;

    if (ft_axis==1){ kp=Kp_roll; ki=Ki_roll; kd=Kd_roll; }
    else if (ft_axis==4){ kp=Kp_yaw; ki=Ki_yaw; kd=Kd_yaw; }
    else { kp=Kp_pitch; ki=Ki_pitch; kd=Kd_pitch; }
    // FTT,trial,kind,kp,ki,kd,overshoot %,settle s,steady error %,hold band %,cost,what
    sprintf(s1, "FTT,%d,%c,%s,%s,%s,%s,%s,%s,%s,%s,%s", trials, mode, fstr(t[0], kp, 4), fstr(t[1], ki, 4),
            fstr(t[2], kd, 4), fstr(t[3], m->os*100, 1), fstr(t[4], m->ts, 2), fstr(t[5], m->ess*100, 1),
            fstr(t[6], m->hold*100, 1), fstr(t[7], m->J, 3), what);
    tuner_set_ble_output(tuner_run_is_phone());
    tuner_reply(s1);
    tuner_set_ble_output(0);
}

// ---------------------------------------------------------------------------------------------
// void finetune_service(void)
//   From main() after each trial: scores it, decides (keep, try again, back to the best),
//   learns the lean offset and dowel pull, sends the FTT line and starts the next trial.
// ---------------------------------------------------------------------------------------------
void finetune_service(void)
{
    Metrics m;
    char what[48];
    float jb_old;

    if (ft_state==0 || !ft_trial_ready) return;
    ft_trial_ready=0;
    trials++;
    since_check++;
    score_trial(&m);
    if (!excursion && ft_axis!=4){      // (yaw on the floor: the grip holds it against any small push,
        move_lean();                    //  so a steady push measured there means nothing. In the air the
        learn_pull();                   //  yaw integral finds the real twist within a second.)
    }
    what[0]=0;

    if (excursion){                                         // swung too far: the best gains back at once
        unsafe_run++;
        sprintf(what, "too far off - best gains back%s", calm_timeout ? " (not calm)" : "");
        trial_line(&m, what);
        put_gains(kp_b, ki_b, kd_b);
        if (unsafe_run>=2 || mode=='B' || mode=='K' || mode=='V'){ finish(FT_FAIL_UNSAFE); return; }
        failed|=(1<<move_now);                              // a change did it: never that one again at this size,
        if (s>S_MIN){ s=s*0.5f; if (s<S_MIN) s=S_MIN; }     // smaller steps from here,
        mode='K';                                           // and first prove the best gains are still fine
        since_check=0;
        recover=1;                                          // (with a longer wait to calm down)
        go=1;
        return;
    }
    unsafe_run=0;

    switch (mode){
    case 'B':                                               // baseline: the start gains, twice
        j_b_sum+=m.J; j_b_n++;
        m_b=m;
        pass_run=m.pass ? pass_run+1 : 0;
        sprintf(what, "start gains%s", m.pass ? " - pass" : "");
        trial_line(&m, what);
        if (j_b_n<2) mode='B';
        else pick_next();
        break;
    case 'K':                                               // the best gains, tested again
        j_b_sum+=m.J; j_b_n++;
        m_b=m;
        pass_run=m.pass ? pass_run+1 : 0;
        sprintf(what, "best again%s", m.pass ? " - pass" : "");
        trial_line(&m, what);
        pick_next();
        break;
    case 'T':                                               // first trial of a change
        if (m.J<keep_limit(move_now)*jb() && m.J<1.5f*jb()){
            j_try=m.J;
            m_try=m;
            sprintf(what, "%s %d%% - %s, again", move_text[move_now], (int)(s*100+0.5f),
                    m.J<KEEP*jb() ? "looks better" : "no worse");
            trial_line(&m, what);
            mode='C';                                       // same gains once more
        }
        else{
            sprintf(what, "%s %d%% - worse, back", move_text[move_now], (int)(s*100+0.5f));
            trial_line(&m, what);
            failed|=(1<<move_now);
            put_gains(kp_b, ki_b, kd_b);
            pick_next();
        }
        break;
    case 'C':                                               // second trial of a change: keep it?
        if ((j_try+m.J)/2<keep_limit(move_now)*jb()){
            jb_old=jb();
            kp_b=kp_c; ki_b=ki_c; kd_b=kd_c;
            j_b_sum=j_try+m.J; j_b_n=2;
            m_b=m;
            last_good=move_now;
            failed=0;
            kept++;
            if ((j_try+m.J)/2<KEEP*jb_old){                 // a real improvement: next time a bigger step
                s=s*S_GROW;
                if (s>S_MAX) s=S_MAX;
            }
            since_check=0;
            pass_run=(m.pass && m_try.pass) ? 2 : 0;
            sprintf(what, "%s - KEPT%s%s", move_text[move_now], (j_try+m.J)/2<KEEP*jb_old ? "" : " (safer for flight)",
                    pass_run>=2 ? " - pass" : "");
            trial_line(&m, what);
        }
        else{
            sprintf(what, "%s - not better after all, back", move_text[move_now]);
            trial_line(&m, what);
            failed|=(1<<move_now);
            put_gains(kp_b, ki_b, kd_b);
        }
        pick_next();
        break;
    case 'V':                                               // check trials with the final gains
        v_m[verify_n]=m;
        verify_n++;
        sprintf(what, "check %d of %d%s", verify_n, N_VERIFY, m.pass ? " - pass" : "");
        trial_line(&m, what);
        if (verify_n>=N_VERIFY){ finish(FT_FAIL_NONE); return; }
        break;
    }
    go=1;                                                   // the interrupt starts the next trial
}

// =====================================================================  start / stop / report

// ---------------------------------------------------------------------------------------------
// void finetune_start(int axis)
//   Starts a fine-tune on axis 1, 2 or 4 with the gains on the drone (Kd and Ki filled in if
//   0): sets the step windows, calm limits, abort distance and the settle goal for the axis.
// ---------------------------------------------------------------------------------------------
void finetune_start(int axis)
{
    float kp, ki, kd;

    ft_axis=axis;
    if (axis==1){ kp=Kp_roll; ki=Ki_roll; kd=Kd_roll; base=sp_roll; }
    else if (axis==4){ kp=Kp_yaw; ki=Ki_yaw; kd=Kd_yaw; base=sp_yaw; }
    else { kp=Kp_pitch; ki=Ki_pitch; kd=Kd_pitch; base=sp_pitch; }
    if (kd<=0) kd=0.12f*kp;             // the search scales gains, so none may start at 0
    if (ki<=0) ki=0.5f*kp;
    kp0=kp; ki0=ki; kd0=kd;
    kp_b=kp; ki_b=ki; kd_b=kd;
    put_gains(kp, ki, kd);
    if (axis==4){
        W=W_YAW; calm_deg=3.0f; calm_rate=15.0f; abort_deg=ft_amp+60.0f; ts_goal=2.5f;
    }
    else{
        W=W_RP; calm_deg=1.0f; calm_rate=10.0f; abort_deg=ft_amp+12.0f; ts_goal=1.5f;
        if (abort_deg<25.0f) abort_deg=25.0f;
    }
    j_b_sum=0; j_b_n=0;
    fric_sum=0; fric_n=0; recover=0;
    s=S0; failed=0; last_good=-1;
    trials=0; since_check=0; pass_run=0; unsafe_run=0; verify_n=0; kept=0;
    mode='B';
    phase=0; go=0; excursion=0; calm_timeout=0;
    ft_trial_ready=0;
    ft_fail=FT_FAIL_NONE;
    ft_done=0;
    tuner_ft_setup(axis, base, base+ft_amp, FT_PRE);
    ft_state=1;
}

// ---------------------------------------------------------------------------------------------
// void finetune_user_stop(void)
//   FTX: stops the fine-tune, keeps the best gains, motors off.
// ---------------------------------------------------------------------------------------------
void finetune_user_stop(void)
{
    if (ft_state==0) return;
    finish(FT_FAIL_USER);
}

// ---------------------------------------------------------------------------------------------
// const char *finetune_fail_text(int code)
//   Returns the plain-words reason for a fine-tune fail code.
// ---------------------------------------------------------------------------------------------
const char *finetune_fail_text(int code)
{
    switch (code){
    case FT_FAIL_NONE:    return "ok";
    case FT_FAIL_STOPPED: return "stopped (KILL, heartbeat, SW1, 60 deg, spin or IMU)";
    case FT_FAIL_UNSAFE:  return "swung too far from the target twice - the best gains so far are kept";
    case FT_FAIL_USER:    return "stopped by FTX - the best gains so far are kept";
    }
    return "?";
}

// ---------------------------------------------------------------------------------------------
// void finetune_report(void)
//   From main() when the fine-tune ends: FTFAIL (if stopped), FTDONE with the check trials'
//   numbers and spread, AR / AP / AY + FF + KG, a plain-words copy and the dowel friction
//   (FTWARN if high) to PuTTY, then the recording.
// ---------------------------------------------------------------------------------------------
// main(): the fine-tune finished. Results to whoever started it, then the last check trial's
// recording (like a step test's).
void finetune_report(void)
{
    char s1[260], t[12][16];
    float os=0, ts=0, ess=0, hold=0, os_lo=9, os_hi=0, ts_lo=99, ts_hi=0, ff, fric;
    int i, pass=1, n=verify_n;

    ft_done=0;
    if (ft_fail==FT_FAIL_STOPPED) put_gains(kp_b, ki_b, kd_b);     // killed mid-trial: not the gains being tried
    if (n>N_VERIFY) n=N_VERIFY;
    for (i=0;i<n;i++){
        os+=v_m[i].os; ts+=v_m[i].ts; ess+=v_m[i].ess;
        if (v_m[i].hold>hold) hold=v_m[i].hold;
        if (v_m[i].os<os_lo) os_lo=v_m[i].os;
        if (v_m[i].os>os_hi) os_hi=v_m[i].os;
        if (v_m[i].ts<ts_lo) ts_lo=v_m[i].ts;
        if (v_m[i].ts>ts_hi) ts_hi=v_m[i].ts;
        pass=pass && v_m[i].pass;
    }
    if (n>0){ os/=n; ts/=n; ess/=n; }
    else { pass=0; os=m_b.os; ts=m_b.ts; ess=m_b.ess; hold=m_b.hold; os_lo=os_hi=os; ts_lo=ts_hi=ts; }
    ff=(ft_axis==1) ? ff_roll : (ft_axis==4 ? ff_yaw : ff_pitch);
    fric=(fric_n>0) ? fric_sum/fric_n : 0;

    tuner_set_ble_output(tuner_run_is_phone());
    if (ft_fail!=FT_FAIL_NONE){
        sprintf(s1, "FTFAIL,%d,%s", ft_fail, finetune_fail_text(ft_fail));
        tuner_reply(s1);
    }
    // FTDONE,axis,pass,kp,ki,kd,overshoot %,settle s,steady error %,hold band %,os spread %,ts spread s,lean us,trials,kept,friction us
    sprintf(s1, "FTDONE,%d,%d,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%d,%d,%s", ft_axis, pass && ft_fail==FT_FAIL_NONE,
            fstr(t[0], kp_b, 4), fstr(t[1], ki_b, 4), fstr(t[2], kd_b, 4), fstr(t[3], os*100, 1), fstr(t[4], ts, 2),
            fstr(t[5], ess*100, 1), fstr(t[6], hold*100, 1), fstr(t[7], (os_hi-os_lo)*100, 1), fstr(t[8], ts_hi-ts_lo, 2),
            fstr(t[9], ff, 1), trials, kept, fstr(t[10], fric, 1));
    tuner_reply(s1);
    tuner_ft_gain_replies(ft_axis);     // AR / AP / AY and FF, so the app's boxes take them
    tuner_set_ble_output(0);

    sprintf(s1, " Fine-tune %s %s: Kp %s  Ki %s  Kd %s  lean %s us  (%d trials, %d changes kept)",
            ft_axis==1 ? "ROLL" : (ft_axis==4 ? "YAW" : "PITCH"),
            ft_fail==FT_FAIL_NONE ? (pass ? "PASSED" : "done (best it found)") : "stopped",
            fstr(t[0], kp_b, 3), fstr(t[1], ki_b, 3), fstr(t[2], kd_b, 3), fstr(t[3], ff, 1), trials, kept);
    putsU2(s1);
    sprintf(s1, "   check trials: overshoot %s %% (%s..%s), inside +/-2 %% after %s s (%s..%s), steady error %s %%, hold band +/-%s %%",
            fstr(t[0], os*100, 1), fstr(t[1], os_lo*100, 1), fstr(t[2], os_hi*100, 1), fstr(t[3], ts, 2),
            fstr(t[4], ts_lo, 2), fstr(t[5], ts_hi, 2), fstr(t[6], ess*100, 1), fstr(t[7], hold*100, 1));
    putsU2(s1);
    if (ft_axis!=4){
        sprintf(s1, "   dowel friction about %s us%s", fstr(t[0], fric, 1),
                fric>FRIC_WARN ? " - HIGH: the dowel hides some swinging that the air won't. Free the dowel (smooth rod,"
                                 " looser ties) and tune again, or fly the first time tethered with gains x 0.7." : " (low: fine)");
        putsU2(s1);
        if (fric>FRIC_WARN){
            tuner_set_ble_output(tuner_run_is_phone());
            tuner_reply("FTWARN,dowel friction is high - free the dowel and tune again, or fly the first time tethered with gains x 0.7");
            tuner_set_ble_output(0);
        }
    }
    if (ft_fail==FT_FAIL_NONE) tuner_ft_send();        // the last check trial's recording goes out now
}
