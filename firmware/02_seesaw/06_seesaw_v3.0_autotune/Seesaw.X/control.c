/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/06_seesaw_v3.0_autotune/Seesaw.X/control.c
 *  What    : The 4 ms control loop (Timer4 interrupt): IMU -> filter -> smoothed target -> the
 *            beam PID (+ lean offset, gravity pull KG) -> seesaw mixer ESC 1 = T + RC, ESC 2 =
 *            T - RC (ESC 3 / 4 at 1000 us), plus arming, soft start, the 40 deg cutoff, the
 *            stuck-on-a-post stop and the heartbeat. The auto-tune and the fine tuner's trials
 *            run here too.
 *  Version : seesaw v3.0   |   Date: 2026-12-01
 *  Status  : CURRENT backup rig for the demo. The drone v3.9 project built with rig.h
 *            RIG_SEESAW 1: ESC 1 left = T + RC, ESC 2 right = T - RC, ESC 3 / 4 at 1000 us, one
 *            PID on the beam angle (A locked to 1), 40 deg cutoff, stuck-on-a-post stop,
 *            targets -25..25, Q sequences, and the drone's AUTO-TUNE (AT) and FINE TUNER (FT).
 *            Same wiring as v2.1. Host tests: the 12 drone suites built from this code with
 *            -DRIG_SEESAW=0 (184 / 184, same as v3.9) + the seesaw suite (35 checks: AT then FT
 *            from K = 0 on a simulated v2 print gives overshoot <= 0.9 % and error <= 0.2 %).
 *            The whole firmware links on the PC in both builds. Runs from the Seesaw Tuner 2.0.
 *            Not yet built in MPLAB.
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
 *  FUNCTIONS IN THIS FILE (each has a title block above it): slew(), wrap180(),
 *    graph_angle(), graph_setpoint(), graph_rate(), ramp_done(), clamp_sp(), yaw_active(),
 *    ref_step(), Controller(), initControl(), pid_reset(), control_zero_heading(),
 *    motors_off(), control_arm(), control_heartbeat(), control_can_start(), control_pause(),
 *    control_resume(), calibrate_now()
 * ============================================================================================ */

// control.c - Ethan DiMeo, ELC275 capstone (seesaw v3.0 = the drone v3.9 code with rig.h RIG_SEESAW)
# include <p32xxxx.h>
# include <xc.h>
# include <sys/attribs.h>
# include <math.h>
# include "control.h"
# include "imu.h"
# include "pid.h"
# include "motors.h"
# include "tuner.h"
# include "noise.h"
# include "uart.h"
# include "autotune.h"
# include "finetune.h"
# include "rig.h"

// The control loop. ONE timer interrupt every 4 ms does everything, in the
// order on the professor's board:
//
//   imu()  ->  calc()  ->  e = a_sp - a_m  ->  PWM = Kp*e + Ki*int(e) + Kd*de/dt  ->  data[i] = ...
//
// main() only talks to the PC and the phone, so printing can never slow this loop down.
// Timer4: 60 MHz / 64 = 937,500 counts per second
// period = (PR4+1) x 64 / 60 MHz = 3750 x 64 / 60 MHz = 4 ms (250 times a second)
//
// v3.0 - TWO PID CONTROLLERS (professor's notes, Nov 25):
//   PID 1, ROLL : e_roll  = target roll  - current roll   -> roll compensation  RC
//   PID 2, PITCH: e_pitch = target pitch - current pitch  -> pitch compensation PC
//   Each motor = desired throttle T + its pitch share + its roll share:
//
//                 FRONT
//     ESC 1 FL = T + PC + RC     ESC 2 FR = T + PC - RC
//     ESC 3 RL = T - PC + RC     ESC 4 RR = T - PC - RC
//                 BACK
//
//   Pitch (nose up/down): front pair vs back pair, + PC on the front, - PC on the back.
//   Roll (left/right):    left pair vs right pair.
//   The signs come from the IMU (imu.h): roll + = LEFT side up, pitch + = nose up, in drone terms
//   whichever way the IMU board is turned (v3.4: rig.h IMU_X_POINTS, imu.c converts).
//     left side low -> roll < 0 -> e_roll > 0 -> RC > 0 -> left motors faster -> left side comes up
//     nose low      -> pitch < 0 -> e_pitch > 0 -> PC > 0 -> front motors faster -> nose comes up
//   (The professor drew the roll signs the other way round; that only depends on which way
//    "roll +" points. With this IMU, + RC must go to the LEFT motors or the drone flips.)
//
//   ONE AXIS AT A TIME, like the seesaw:
//     axis_mode 1 = ROLL only:  PC = 0, so FL = RL = T + RC and FR = RR = T - RC
//     axis_mode 2 = PITCH only: RC = 0, so FL = FR = T + PC and RL = RR = T - PC
//     axis_mode 3 = BOTH:       both controllers added together: all 4 pulses different
//
// v3.3 (Nov 29): AUTO-TUNE (autotune.c) and a LEAN OFFSET per axis:
//   RC = roll PID + ff_roll,  PC = pitch PID + ff_pitch.  The offset is the steady push that
//   holds the axis level (heavy side, weak motor). Auto-tune measures it; FR / FP set it by hand.
//   v3.3 - v3.5 had no relay (rig.h NO_RELAY 1): "motors off" = 1000 us to every ESC.
//   v3.6: the relay is back (NO_RELAY 0): every stop also opens it = motor power cut.
//
// v3.5 (Nov 30): YAW PID, SMOOTHED TARGETS and the FINE TUNER (finetune.c):
//   PID 3, YAW: e_yaw = target heading - heading -> yaw compensation YC (us). The heading comes from
//   the gyro alone (no compass), counted from where the drone was when the motors started.
//     ESC 1 FL = T + PC + RC - YC     ESC 2 FR = T + PC - RC + YC
//     ESC 3 RL = T - PC + RC + YC     ESC 4 RR = T - PC - RC - YC
//   FR and RL spin clockwise. Speeding them up (and slowing FL / RR by the same amount) twists the
//   frame counter-clockwise = yaw +  (the same thing as v3.1's "turn CCW" button, done by the PID).
//     nose turned right of target -> e_yaw > 0 -> YC > 0 -> FR, RL faster -> nose comes back left
//   Yaw is used in axis_mode 4 (YAW only, on the ground: RC = PC = 0) and 3 (ALL: free flight).
//   On the dowel (modes 1, 2) the dowel stops yaw, so YC = 0 there (its integral would wind up).
//
//   SMOOTHED TARGET (ref_tau, SF command): a step in a setpoint no longer jumps the error. The
//   PID follows r(t), which glides to the new setpoint like a critically damped spring:
//       r'' = w^2 (sp - r) - 2 w r'       w = 1 / ref_tau
//   and its speed r' goes into the D term:  de/dt = r' - rate. So the drone is led to the new
//   angle at a speed it can follow, with no overshoot of its own, instead of being kicked there.
//   While r is still moving (|r'| > 5 deg/s) the integral holds still: a step can't wind it up.
//   (That windup is what made it swing past the target and creep back.)
//   Settling time of r alone, to within 2 %: about 5.8 x ref_tau (0.12 s -> 0.7 s).
//
//   DOWEL PULL (kg_roll, kg_pitch, KG command; the fine tuner learns it): on the dowel gravity pulls
//   the drone back toward level (center of mass below the dowel) or further over (above it), more
//   the further it leans. In the air there is no such pull. So on the dowel only (A,1 / A,2) the
//   controller adds  kg x sin(target)  to RC / PC. Then the integral doesn't have to fight the
//   dowel, and the gains the fine tuner finds on the dowel are the drone's own (they suit flight).
//   It acts on the target, not the measured angle, so it can't make the loop less stable.
//
// Motor modes (motor_mode):
//   0 = OFF     all ESCs at 1000 us. This is how it starts after power-up or reset.
//   1 = PID     tuner: "PID on" (G) or a step test (R)
//   2 = MANUAL  tuner: M,t  /  M,front,back  /  M,fl,fr,rl,rr   (PID off) - for finding liftoff
//   3 = AUTO-TUNE  tuner: AT. The relay tests replace the PID of the axis being tuned.
// Safety, checked right here every 4 ms (so it works even while main() is busy):
//   SW1 pressed, IMU stopped answering, or pitch/roll past TIP_LIMIT -> OFF.
// Soft start: the throttle T (and each manual pulse) climbs from 1000 us at ramp_rate
// (100 us per second unless changed with U,rate), so 1000 -> 1600 us takes 6 s.
// The integrals stay at 0 until the throttle has reached T.

#define EINTMAX   20.0f     // integrator clamp, degree-seconds (same as the tuner)
#define UMAX      500.0f    // biggest correction from one controller, us (same as the tuner)
#define DT_S      0.004f    // loop time, seconds
#define RELAX_RATE 5.0f     // deg/s: while the smoothed target moves faster than this, no integrating
#define SPIN_LOOPS 75       // 0.3 s spinning faster than YAW_SPIN_LIMIT -> off
#define LIFT_DEG 1.5f       // v3.7: Yaw only on the floor: a side is "lifting" past this (deg)
#define YAW_LOST 270.0f     // v3.6: the heading got 3/4 of a turn away from its target (counted
                            // without the +/-180 wrap) -> the yaw push goes the wrong way -> off

volatile float Kp_roll=1.0f, Ki_roll=0.0f, Kd_roll=0.0f;     // start with P only (professor: Kp first)
volatile float Kp_pitch=1.0f, Ki_pitch=0.0f, Kd_pitch=0.0f;
volatile float Kp_yaw=0.0f, Ki_yaw=0.0f, Kd_yaw=0.0f;  // yaw: 0 until the yaw auto-tune or KY sets them
volatile float sp_roll=0.0f, sp_pitch=0.0f, sp_yaw=0.0f;
#if RIG_SEESAW
volatile int axis_mode=1;                   // seesaw: always the roll PID (the beam angle)
#else
volatile int axis_mode=2;                   // PITCH only at power-up (what v2.0 did)
#endif
volatile int motor_mode=0;                  // OFF at power-up: nothing spins until you ask
volatile int kill_latched=1;                // 1 = disarmed. ARM is needed after power-up and after any stop
volatile int control_ready=0;
volatile int control_link_source=0;         // who armed: 0 = nobody, 1 = phone, 2 = PC

// HEARTBEAT FAILSAFE: while armed, the phone (or the PC tuner) sends "H" every 100 ms.
// If no H arrives for 500 ms, this interrupt turns the motors off and opens the relay.
// So a dead app, a dropped Bluetooth link or a crashed main() all stop the motors.
// The core timer counts 60,000 times per ms (120 MHz / 2).
static volatile unsigned int heartbeat_count=0;     // core timer at the last H
static unsigned int relay_powered_count=0;          // core timer when the relay closed
#define HEARTBEAT_COUNTS     (500u*60000u)  // 500 ms: 5 missed H in a row (one Bluetooth hiccup is fine)
#define RELAY_STARTUP_COUNTS (2000u*60000u) // 2 s at 1000 us after the relay closes: the ESCs beep and arm

volatile float throttle=1500.0f;            // desired throttle T: set it just above liftoff (B,T)
volatile float ramp_rate=100.0f;            // us per second (U,rate)
volatile float man_us[5]={PULSE_OFF, PULSE_OFF, PULSE_OFF, PULSE_OFF, PULSE_OFF};
volatile float roll_offset=0.0f, pitch_offset=0.0f, yaw_offset=0.0f;
volatile float eint_roll=0, eint_pitch=0, eint_yaw=0;  // Lynch: the integrator states live with the loop
volatile float ff_roll=0, ff_pitch=0;       // v3.3 lean offsets (us), added to RC / PC (FR, FP, auto-tune)
volatile float ff_yaw=0;                    // v3.5 yaw offset (us), added to YC (FY, yaw auto-tune)
volatile float ref_tau=0.12f;               // v3.5 target smoothing time, s (SF,tau; 0 = off)
volatile float kg_roll=0, kg_pitch=0;       // v3.5 dowel pull, us x sin(target) (KG; dowel only)

volatile float ang_roll=0, ang_pitch=0, ang_yaw=0;
volatile float ref_roll=0, ref_pitch=0, ref_yaw=0;      // smoothed targets
float refv_roll=0, refv_pitch=0, refv_yaw=0;            // their speeds, deg/s
volatile float roll_comp=0, pitch_comp=0, yaw_comp=0;
volatile float p_term=0, i_term=0, d_term=0;
volatile float thr_now=PULSE_OFF;
volatile float motor_us[5]={PULSE_OFF, PULSE_OFF, PULSE_OFF, PULSE_OFF, PULSE_OFF};
float man_now[5]={PULSE_OFF, PULSE_OFF, PULSE_OFF, PULSE_OFF, PULSE_OFF};   // manual pulses after the soft start
volatile int off_reason=0;
volatile unsigned long loop_count=0;
volatile float loop_period_us=4000.0f, loop_busy_us=0;

unsigned int last_count=0;      // core timer at the start of the last loop
int spin_loops=0;               // loops in a row spinning faster than YAW_SPIN_LIMIT
static float yaw_err_run=0;     // v3.6: the yaw error counted WITHOUT the +/-180 wrap (see below)
volatile float yaw_lift=0;      // v3.7: us taken off all 4 motors so the yaw push doesn't lift it (6.)
static float yaw_err_last=0;    // ... and last loop's wrapped yaw error

// ---------------------------------------------------------------------------------------------
// float slew(float now, float target)
//   Moves a pulse toward its target by at most ramp_rate x 4 ms per loop, up or down (the soft
//   start, also used in manual mode).
// ---------------------------------------------------------------------------------------------
// Move 'now' toward 'target' by at most ramp_rate x 4 ms (both directions).
float slew(float now, float target)
{
    float step=ramp_rate*DT_S;
    if (now<target){
        now=now+step;
        if (now>target) now=target;
    }
    else if (now>target){
        now=now-step;
        if (now<target) now=target;
    }
    return now;
}

// ---------------------------------------------------------------------------------------------
// float wrap180(float a)
//   Wraps an angle into the range -180 to +180 degrees.
// ---------------------------------------------------------------------------------------------
float wrap180(float a)
{
    while (a>180.0f) a=a-360.0f;
    while (a<-180.0f) a=a+360.0f;
    return a;
}

// ---------------------------------------------------------------------------------------------
// float graph_angle(void)
//   The angle the tuner graphs: roll in Roll only, the heading in Yaw only, pitch otherwise.
// ---------------------------------------------------------------------------------------------
float graph_angle(void)
{
    if (axis_mode==1) return ang_roll;
    if (axis_mode==4) return ang_yaw;
    return ang_pitch;
}
// ---------------------------------------------------------------------------------------------
// float graph_setpoint(void)
//   The target the tuner graphs: roll's in Roll only, the heading target in Yaw only, pitch's
//   otherwise.
// ---------------------------------------------------------------------------------------------
float graph_setpoint(void)
{
    if (axis_mode==1) return sp_roll;
    if (axis_mode==4) return sp_yaw;
    return sp_pitch;
}
// ---------------------------------------------------------------------------------------------
// float graph_rate(void)
//   The turn rate of the graphed axis: roll rate in Roll only, yaw rate in Yaw only, pitch rate
//   otherwise.
// ---------------------------------------------------------------------------------------------
float graph_rate(void)
{
    if (axis_mode==1) return roll_rate;
    if (axis_mode==4) return yaw_rate;
    return pitch_rate;
}
// ---------------------------------------------------------------------------------------------
// int ramp_done(void)
//   1 once the soft start has brought the throttle all the way up to T.
// ---------------------------------------------------------------------------------------------
int ramp_done(void)         { return thr_now==throttle; }
static int soft_started=0;  // v3.8: 1 once the soft start has reached T since the motors started
#if RIG_SEESAW
static int post_loops=0;    // seesaw: loops in a row on a stop post with the PID on
// ---------------------------------------------------------------------------------------------
// float clamp_sp(float deg)
//   Seesaw: keeps a target angle inside +/-25 deg (SP_LIMIT; 0 if it is not a number).
// ---------------------------------------------------------------------------------------------
float clamp_sp(float deg)   // seesaw: a target angle kept inside +/-SP_LIMIT (0 if not a number)
{
    if (!(deg==deg)) return 0;
    if (deg> SP_LIMIT) return  SP_LIMIT;
    if (deg<-SP_LIMIT) return -SP_LIMIT;
    return deg;
}
#endif
// ---------------------------------------------------------------------------------------------
// int yaw_active(void)
//   1 if the yaw PID may run: All 3 (A,3) or Yaw only (A,4).
// ---------------------------------------------------------------------------------------------
int yaw_active(void)        { return axis_mode==3 || axis_mode==4; }

// ---------------------------------------------------------------------------------------------
// void ref_step(float sp, volatile float *r, float *v, int wrap)
//   One 4 ms step of the target smoothing: r'' = w^2 (sp - r) - 2 w r', w = 1 / tau (critically
//   damped, no overshoot); wrap = 1 for the heading. tau = 0 passes the raw target through.
// ---------------------------------------------------------------------------------------------
// One step of the target smoothing (see the top of this file). wrap = 1 for the heading.
void ref_step(float sp, volatile float *r, float *v, int wrap)
{
    float d, w;

    if (ref_tau<=0.0f){                 // smoothing off: the PID sees the raw setpoint
        *r=sp;
        *v=0;
        return;
    }
    w=1.0f/ref_tau;
    d=sp-*r;
    if (wrap) d=wrap180(d);
    *v=*v+(w*w*d-2.0f*w*(*v))*DT_S;     // spring toward sp, damped just enough not to overshoot
    *r=*r+(*v)*DT_S;
    if (wrap) *r=wrap180(*r);
}

// ---------------------------------------------------------------------------------------------
// void __ISR(_TIMER_4_VECTOR, IPL5SOFT) Controller(void)
//   Timer4 interrupt, every 4 ms: IMU -> filter -> heading -> targets -> smoothed references ->
//   roll, pitch and yaw PIDs (+ lean offsets, the dowel pull on A,1 / A,2; in Yaw only roll and
//   pitch hold it LEVEL, their integrals only while a side lifts) -> 4-motor mixer (the
//   integrals start when the soft start first reaches T and keep running when T changes in
//   flight), all four lowered by YC^2 / (2 (T - 1000)) so a yaw push adds no lift; plus every
//   safety check (60 deg, spin guard, heading 270 deg from target, heartbeat, SW1, IMU), each
//   opening the relay.
// ---------------------------------------------------------------------------------------------
void __ISR(_TIMER_4_VECTOR, IPL5SOFT) Controller(void)
{
    unsigned int now;
    float e, edot, m[5];
    int n, flying, int_roll, int_pitch, int_yaw;

    LATHbits.LATH2=1;                   // LED3 on: scope this pin to see the loop (4 ms apart)

    // The core timer counts at 60 MHz (60 counts per microsecond), so the
    // difference between two loops is the real loop period. Proof of 4 ms.
    now=_CP0_GET_COUNT();
    loop_period_us=(now-last_count)/60.0f;
    last_count=now;

    // heartbeat check: only compares two times (no SPI, no Bluetooth in the interrupt)
    if (!kill_latched && now-heartbeat_count>HEARTBEAT_COUNTS){
        motors_off();
        off_reason=OFF_BLE;
    }
    if (kill_latched) motor_mode=0;
    if (at_state!=0 && motor_mode!=3) autotune_abort();     // the motors went off during an auto-tune
    if (ft_state!=0 && motor_mode!=1) finetune_abort();     // ... or during a fine-tune

    // 1. imu() + calc(): read the sensor, complementary filter -> roll, pitch
    imu_update();
    ang_roll=roll-roll_offset;          // Z zeroes both
    ang_pitch=pitch-pitch_offset;
    ang_yaw=wrap180(yaw-yaw_offset);    // heading from the start heading

    // 2. safety: any of these turns the motors off
    if ((motor_mode!=0 || !kill_latched) && PORTBbits.RB12==0){  // SW1 also kills armed-idle permission
        motors_off();
        off_reason=OFF_SW1;
    }
    if ((motor_mode!=0 || !kill_latched) && imu_error==1){       // IMU stopped answering
        control_ready=0;
        motors_off();
        off_reason=OFF_IMU;
    }
    if ((motor_mode!=0 || !kill_latched) && (pitch>TIP_LIMIT || pitch<-TIP_LIMIT ||
                          roll>TIP_LIMIT || roll<-TIP_LIMIT)){  // tipped over
        motors_off();
        off_reason=OFF_TIP;
    }
#if RIG_SEESAW
    // seesaw: sitting on a stop post for 3 s with the PID on (soft start done) = the PID can't lift it
    // off: a wrong IMU sign (it pushes the beam INTO the post) or far too little Kp / throttle.
    if (motor_mode==1 && soft_started && (ang_roll>POST_ANGLE || ang_roll<-POST_ANGLE)){
        post_loops++;
        if (post_loops>=POST_LOOPS){
            motors_off();
            off_reason=OFF_POST;
        }
    }
    else post_loops=0;
#endif
    // v3.5: yaw control on and spinning hard = the yaw PID is pushing the wrong way (or broken)
    if ((motor_mode==1 || motor_mode==3) && yaw_active() && (Kp_yaw>0 || motor_mode==3) &&
        (yaw_rate>YAW_SPIN_LIMIT || yaw_rate<-YAW_SPIN_LIMIT)){
        spin_loops++;
        if (spin_loops>=SPIN_LOOPS){
            motors_off();
            off_reason=OFF_SPIN;
        }
    }
    else spin_loops=0;
    // v3.6: a backwards yaw sign on the FLOOR may never reach 250 deg/s (the grip holds it near
    // 200), so also: follow the yaw error without wrapping it at +/-180 (add up each loop's
    // change, the short way). With the right sign the heading follows its (smoothed) target and
    // this stays small. With the wrong sign the drone runs away from the target and it grows past
    // 3/4 of a turn (about 1.5 s on the floor) -> off.
    e=wrap180(ref_yaw-ang_yaw);
    if (motor_mode==1 && yaw_active() && Kp_yaw>0){
        yaw_err_run=yaw_err_run+wrap180(e-yaw_err_last);
        if (yaw_err_run>YAW_LOST || yaw_err_run<-YAW_LOST){
            motors_off();
            off_reason=OFF_SPIN;
        }
    }
    else yaw_err_run=e;             // not running: start counting from the error as it is
    yaw_err_last=e;

    // 3. soft start: the throttle climbs (or falls) toward T at ramp_rate
    if (motor_mode==1 || motor_mode==3) thr_now=slew(thr_now, throttle);
    else thr_now=PULSE_OFF;
    // v3.8: the integrals start when the soft start first reaches T and then KEEP running when you
    // change B in flight (before, every throttle nudge cleared them for a moment and it tilted ~2 deg)
    if (motor_mode!=1 && motor_mode!=3) soft_started=0;
    else if (ramp_done()) soft_started=1;

    // 4. a step test or the fine tuner may change a setpoint
    tuner_setpoint_step();
    if (ft_state!=0) finetune_isr();

    // 4b. smoothed targets (v3.5). With the motors off they wait at the measured angle, so a
    //     start glides from where the drone is to the setpoint.
    if (motor_mode==1 || motor_mode==3){
        ref_step(axis_mode==4 ? 0 : sp_roll, &ref_roll, &refv_roll, 0);     // (v3.7: Yaw only = hold LEVEL,
                                                                            //  whatever SR / SP are left at)
        ref_step(axis_mode==4 ? 0 : sp_pitch, &ref_pitch, &refv_pitch, 0);
        ref_step(sp_yaw, &ref_yaw, &refv_yaw, 1);
    }
    else{
        ref_roll=ang_roll;   refv_roll=0;
        ref_pitch=ang_pitch; refv_pitch=0;
        ref_yaw=ang_yaw;     refv_yaw=0;
    }

    // 5. the three PIDs, Lynch form: e = reference - sensed.
    // The reference is the smoothed target r (4b). de/dt = r' - (rate the drone is turning).
    // Using the gyro's rate directly is cleaner than subtracting two noisy angles,
    // and a setpoint step can't cause a spike in the D term ("derivative kick").
    // Integrate only while really flying that axis (soft start done, axis switched on) and the
    // target is not still gliding; otherwise the integral holds still, or is cleared when not flying.
    flying=(motor_mode==1 && soft_started);
    int_roll=(flying && (axis_mode==1 || axis_mode==3));
    int_pitch=(flying && (axis_mode==2 || axis_mode==3));
    // v3.7: Yaw only on the floor: the roll / pitch integrals work only while that side is
    // really lifting (more than LIFT_DEG off level); sitting flat they hold still, so they can't
    // wind up against the floor. Lifting, they find the push that keeps it down within ~1 s.
    if ((motor_mode==1 || motor_mode==3) && soft_started && axis_mode==4){
        int_roll =(ang_roll -ref_roll > LIFT_DEG || ang_roll -ref_roll < -LIFT_DEG);
        int_pitch=(ang_pitch-ref_pitch> LIFT_DEG || ang_pitch-ref_pitch< -LIFT_DEG);
    }
    int_yaw=(flying && yaw_active());

    e=ref_roll-ang_roll;                            // PID 1: ROLL
    edot=refv_roll-roll_rate;
    roll_comp=pid(e, edot, Kp_roll, Ki_roll, Kd_roll, (float *)&eint_roll, EINTMAX, UMAX,
                  int_roll && refv_roll<RELAX_RATE && refv_roll>-RELAX_RATE)+ff_roll;
    if (roll_comp> UMAX) roll_comp= UMAX;           // the lean offset can't push past the limit either
    if (roll_comp<-UMAX) roll_comp=-UMAX;
    if (!int_roll && axis_mode!=4) eint_roll=0;    // (A,4: held, not cleared, while it sits flat)
    if (axis_mode==1){                              // graph the roll terms
        p_term=Kp_roll*e;
        i_term=Ki_roll*eint_roll;
        d_term=Kd_roll*edot;
    }

    e=ref_pitch-ang_pitch;                          // PID 2: PITCH
    edot=refv_pitch-pitch_rate;
    pitch_comp=pid(e, edot, Kp_pitch, Ki_pitch, Kd_pitch, (float *)&eint_pitch, EINTMAX, UMAX,
                   int_pitch && refv_pitch<RELAX_RATE && refv_pitch>-RELAX_RATE)+ff_pitch;
    if (pitch_comp> UMAX) pitch_comp= UMAX;
    if (pitch_comp<-UMAX) pitch_comp=-UMAX;
    if (!int_pitch && axis_mode!=4) eint_pitch=0;
    if (axis_mode==2 || axis_mode==3){              // graph the pitch terms
        p_term=Kp_pitch*e;
        i_term=Ki_pitch*eint_pitch;
        d_term=Kd_pitch*edot;
    }

    e=wrap180(ref_yaw-ang_yaw);                     // PID 3: YAW (v3.5), the short way round
    edot=refv_yaw-yaw_rate;
    yaw_comp=pid(e, edot, Kp_yaw, Ki_yaw, Kd_yaw, (float *)&eint_yaw, EINTMAX, YAW_UMAX,
                 int_yaw && refv_yaw<RELAX_RATE && refv_yaw>-RELAX_RATE)+ff_yaw;
    if (yaw_comp> YAW_UMAX) yaw_comp= YAW_UMAX;
    if (yaw_comp<-YAW_UMAX) yaw_comp=-YAW_UMAX;
    if (!int_yaw) eint_yaw=0;
    if (axis_mode==4){                              // graph the yaw terms
        p_term=Kp_yaw*e;
        i_term=Ki_yaw*eint_yaw;
        d_term=Kd_yaw*edot;
    }

    if (axis_mode==1) pitch_comp=0;                 // one axis at a time on the dowel: the other gets 0
    if (axis_mode==2) roll_comp=0;
    // v3.7: Yaw only (A,4, on the floor): roll and pitch HOLD IT LEVEL with their P and D and the
    // lean offsets (their integrals stay off: the floor holds the angle, they would only wind up).
    // Near liftoff the legs hardly hold it, so without this a lean or one uneven motor tipped it
    // over onto the props. RC and PC don't change the diagonal pairs' sums, so yaw doesn't feel them.
    if (!yaw_active()) yaw_comp=0;
    if (axis_mode==1) roll_comp=roll_comp+kg_roll*sinf(ref_roll*0.0174533f);      // dowel pull (dowel only)
    if (axis_mode==2) pitch_comp=pitch_comp+kg_pitch*sinf(ref_pitch*0.0174533f);

    // 5b. AUTO-TUNE: the relay tests replace the tuned axis' PID; the other axis gets 0.
    //     The graph terms become: P = relay command, I = bias, D = the axis' gyro rate.
    if (motor_mode==3){
        if (at_axis==1){
            roll_comp=autotune_step(ang_roll, roll_rate, sp_roll, ramp_done());
            pitch_comp=0;
            yaw_comp=0;
            d_term=roll_rate;
        }
        else if (at_axis==4){                       // yaw: the heading measured the short way round
            yaw_comp=autotune_step(sp_yaw+wrap180(ang_yaw-sp_yaw), yaw_rate, sp_yaw, ramp_done());
            d_term=yaw_rate;                        // v3.7: roll and pitch keep holding it level (above)
        }
        else{
            pitch_comp=autotune_step(ang_pitch, pitch_rate, sp_pitch, ramp_done());
            roll_comp=0;
            yaw_comp=0;
            d_term=pitch_rate;
        }
        p_term=at_cmd;
        i_term=at_bias;
    }

    // 6. PWM: the mixer, then 1-2 ms
    // v3.7: a yaw push must not lift the drone. Thrust grows about as (pulse - 1000)^2, so with
    // x = T - 1000 and the push y on each diagonal pair: (x+y)^2 + (x-y)^2 = 2x^2 + 2y^2, more than
    // the 2x^2 without it. Taking yaw_lift = y^2 / (2x) off all four motors puts the total back.
    yaw_lift=0;
    if (thr_now>1100.0f) yaw_lift=yaw_comp*yaw_comp/(2.0f*(thr_now-1000.0f));
#if RIG_SEESAW
    if (motor_mode==1 || motor_mode==3){            // seesaw: PID or auto-tune on the beam
        m[1]=thr_now+roll_comp;                     // ESC 1 LEFT arm  (pin 11)
        m[2]=thr_now-roll_comp;                     // ESC 2 RIGHT arm (pin 12)
        m[3]=PULSE_OFF;                             // ESC 3 / 4: nothing plugged in
        m[4]=PULSE_OFF;
        for (n=1;n<=2;n++)
            if (m[n]<PULSE_IDLE) m[n]=PULSE_IDLE;   // keep both props turning
    }
#else
    if (motor_mode==1 || motor_mode==3){            // PID or auto-tune
        m[1]=thr_now-yaw_lift+pitch_comp+roll_comp-yaw_comp; // ESC 1 front-left  (CCW prop)
        m[2]=thr_now-yaw_lift+pitch_comp-roll_comp+yaw_comp; // ESC 2 front-right (CW prop)
        m[3]=thr_now-yaw_lift-pitch_comp+roll_comp+yaw_comp; // ESC 3 rear-left   (CW prop)
        m[4]=thr_now-yaw_lift-pitch_comp-roll_comp-yaw_comp; // ESC 4 rear-right  (CCW prop)
        for (n=1;n<=4;n++)
            if (m[n]<PULSE_IDLE) m[n]=PULSE_IDLE;   // keep all props turning
    }
#endif
    else if (motor_mode==2){                        // manual: each pulse climbs at ramp_rate
        for (n=1;n<=4;n++){
            man_now[n]=slew(man_now[n], man_us[n]);
            m[n]=man_now[n];
        }
    }
    else{                                           // off
        for (n=1;n<=4;n++){
            man_now[n]=PULSE_OFF;
            m[n]=PULSE_OFF;
        }
    }
    for (n=1;n<=4;n++){
        if (m[n]>PULSE_MAX) m[n]=PULSE_MAX;         // never more than 2 ms
        motor_us[n]=m[n];
        set_motor(n, m[n]);                         // ESC 1-4 (motors.c adds the per-motor trims)
    }
    LATHbits.LATH0=(motor_mode!=0);     // LED1 = motors on

    // 7. data[i] = ...: save this sample if a step test is recording (sent after the run)
    tuner_record();
    noise_sample();

    loop_count++;
    loop_busy_us=(_CP0_GET_COUNT()-now)/60.0f;
    LATHbits.LATH2=0;                   // LED3 off
    IFS0bits.T4IF=0;                    // clear the flag last
}

// ---------------------------------------------------------------------------------------------
// void initControl(void)
//   Sets up Timer4 to interrupt every 4 ms; that interrupt runs the whole flight loop.
// ---------------------------------------------------------------------------------------------
void initControl(void)
{
    pid_reset();
    last_count=_CP0_GET_COUNT();

    T4CON=0x0000;           // Timer4 off while setting it up
    TMR4=0;
    PR4=3749;               // 3750 counts x 64 / 60 MHz = 4 ms
    IFS0bits.T4IF=0;
    IPC4bits.T4IP=5;        // priority 5 (the UART receive is 3)
    IEC0bits.T4IE=1;
    T4CON=0x8060;           // Timer4 ON, 1:64
}

// ---------------------------------------------------------------------------------------------
// void pid_reset(void)
//   Clears all three PIDs' integrals so an old error does not carry into the next run.
// ---------------------------------------------------------------------------------------------
void pid_reset(void)
{
    eint_roll=0;            // old error must not carry into the next run (no "windup")
    eint_pitch=0;
    eint_yaw=0;
}

// ---------------------------------------------------------------------------------------------
// void control_zero_heading(void)
//   Makes the present heading 0 (and its smoothed target), only with the motors off: the yaw
//   error must not jump in flight.
// ---------------------------------------------------------------------------------------------
void control_zero_heading(void)
{
    if (motor_mode!=0) return;          // not while flying: the yaw error would jump
    yaw_offset=yaw;
    ang_yaw=0;
    ref_yaw=0;
    refv_yaw=0;
}

// ---------------------------------------------------------------------------------------------
// void motors_off(void)
//   KILL: every ESC to 1000 us right away, latch the kill and open the motor-power relay (RK4
//   low = power cut; v3.6: the relay is back).
// ---------------------------------------------------------------------------------------------
void motors_off(void)
{
    int was_enabled=IEC0bits.T4IE, n;
    kill_latched=1;         // set_motor() checks this too, so nothing can turn a motor back on
    LATKbits.LATK4=0;       // RK4 (J12 pin 33) LOW = relay off = motor power CUT (v3.6: relay back).
                            // Without the relay (NO_RELAY 1) the 1000 us below is what stops them.
    control_link_source=0;
    IEC0bits.T4IE=0;
    motor_mode=0;
    thr_now=PULSE_OFF;
    for (n=1;n<=4;n++){
        man_now[n]=PULSE_OFF;
        motor_us[n]=PULSE_OFF;
        set_motor(n, PULSE_OFF);    // right now, not at the next loop
    }
    pid_reset();
    LATHbits.LATH0=0;
    if (run_state!=0){
        run_state=0;
        run_stopped=1;
    }
    IEC0bits.T4IE=was_enabled;
}

// ---------------------------------------------------------------------------------------------
// int control_arm(int source)
//   ARM: safety checks, 1000 us to every ESC, THEN close the relay (RK4 high) so the ESCs power
//   up seeing 'stop'; starts the 2 s ESC wait and the heartbeat clock.
// ---------------------------------------------------------------------------------------------
// ARM: checks, then 1000 us to all ESCs, THEN the relay closes (ESCs power up seeing "stop").
// Same relay logic as your tested main_bluefruit_relay_test.c: RK4 HIGH = motor power on.
// Without the relay (NO_RELAY 1, v3.3 - v3.5) the ESCs already have battery power and see 1000 us;
// ARM just allows a start after the same 2 s wait.
int control_arm(int source)
{
    int ok=0, was_enabled=IEC0bits.T4IE, n;
    unsigned int now;

    IEC0bits.T4IE=0;                    // the 4 ms loop can't run in the middle of this
    now=_CP0_GET_COUNT();
    if (kill_latched && control_ready && !imu_error && !noise_on && PORTBbits.RB12 && motor_mode==0 &&
        pitch<=TIP_LIMIT && pitch>=-TIP_LIMIT && roll<=TIP_LIMIT && roll>=-TIP_LIMIT){
        for (n=1;n<=4;n++){
            set_motor(n, PULSE_OFF);    // 1000 us before power reaches the ESCs
            motor_us[n]=PULSE_OFF;
            man_now[n]=PULSE_OFF;
        }
        thr_now=PULSE_OFF;
        pid_reset();
        LATKbits.LATK4=1;               // RK4 HIGH = relay on = motor power ON
        relay_powered_count=now;
        heartbeat_count=now;            // the heartbeat clock starts now
        control_link_source=source;
        kill_latched=0;                 // armed: motors may run once a start command comes
        ok=1;
    }
    IEC0bits.T4IE=was_enabled;
    return ok;
}

// ---------------------------------------------------------------------------------------------
// void control_heartbeat(int source)
//   Records a heartbeat from the link that armed the drone (a stale heartbeat stops the
//   motors).
// ---------------------------------------------------------------------------------------------
void control_heartbeat(int source)
{
    if (source==control_link_source) heartbeat_count=_CP0_GET_COUNT();  // only the link that armed counts
}

// ---------------------------------------------------------------------------------------------
// int control_can_start(void)
//   1 if a run may start now: armed, IMU OK, ESC start-up time over, heartbeat fresh, SW1 not
//   pressed.
// ---------------------------------------------------------------------------------------------
int control_can_start(void)
{
    unsigned int now=_CP0_GET_COUNT();

    if (kill_latched || !control_ready || imu_error || noise_on || !PORTBbits.RB12) return 0;
    if (now-relay_powered_count<RELAY_STARTUP_COUNTS) return 0;    // ESCs still starting up
    if (now-heartbeat_count>HEARTBEAT_COUNTS) return 0;            // heartbeat stale
    return 1;
}

// ---------------------------------------------------------------------------------------------
// void control_pause(void)
//   Motors off and the 4 ms loop stopped (used while calibrating or printing reports).
// ---------------------------------------------------------------------------------------------
void control_pause(void)
{
    motors_off();           // the loop is about to stop, so the ESCs must not keep the last pulse
    IEC0bits.T4IE=0;        // the loop stops running
}

// ---------------------------------------------------------------------------------------------
// void control_resume(void)
//   Clears the PID and restarts the 4 ms loop.
// ---------------------------------------------------------------------------------------------
void control_resume(void)
{
    pid_reset();
    last_count=_CP0_GET_COUNT();
    IFS0bits.T4IF=0;
    IEC0bits.T4IE=1;        // the loop runs again
}

// ---------------------------------------------------------------------------------------------
// void calibrate_now(void)
//   Recalibrates the IMU with the motors off (PuTTY key c or SW2), clears the roll and pitch
//   zero offsets, then resumes the loop.
// ---------------------------------------------------------------------------------------------
void calibrate_now(void)
{
    control_ready=0;
    control_pause();                    // motors off, and stop the 4 ms loop while we read the IMU here
    putsU2(" Calibrating (motors off): keep the drone still and LEVEL for 2 s...");
    if (imu_calibrate()==1 && !imu_error){
        imu_reset_angles();
        control_ready=!imu_error;
    }
    LATHbits.LATH1=control_ready;        // LED2 = calibration succeeded
    roll_offset=0;                      // calibration makes "level" 0 again
    pitch_offset=0;
    control_resume();
}
