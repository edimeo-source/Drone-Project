/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.8_flight_ready/host_tests/autotune_test.c
 *  What    : Host test: auto-tunes a simulated dowel rig (motor lag, 50 Hz ESC frames, gyro
 *            noise, lean, friction) and free flight with the real 4 ms loop, 17 variations,
 *            KILL, refusals; writes the real firmware output for the app / tuner tests.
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
 *  Runs on : a PC (gcc), not the PIC32. Start it with host_tests/run_tests.sh
 * ---------------------------------------------------------------------------------------------
 *  FUNCTIONS IN THIS FILE (each has a title block above it): putsU2(), initSPI(),
 *    imu_who_am_i(), initIMU(), imu_calibrate(), imu_reset_angles(), gauss(), strength(),
 *    thrust_cmd(), imu_update(), tick(), run_loops(), step_test(), reset_world(), run_case(),
 *    good(), main()
 *  TYPES IN THIS FILE: Rig, Step, CaseRes
 * ============================================================================================ */

/* v3.3 host test: AUTO-TUNE on a simulated drone on the dowel, with the real 4 ms loop
   (control.c, autotune.c, tuner.c, pid.c, motors.c). Ethan DiMeo

   The model is meaner than fly_test.c, because a relay test only means something if the plant has
   the things that limit a real drone:
     - each ESC only sees a new pulse every 20 ms (50 Hz frames)
     - each motor's thrust lags its command (first order, tau_m = 30-120 ms)
     - the gyro has noise and the chip's 49 Hz low-pass filter; the angle has a little noise
     - ON THE DOWEL: the pivot is above or below the center of mass (pendulum), the zip ties rub
       (Coulomb + viscous friction), and the drone is heavy on one side (lean)
     - IN FREE FLIGHT: no pendulum, no friction; the lean is the thrust acting off-center
   Thrust of one motor: T(p) = 8 N x ((p - 1000)/1000)^2 x strength  (about 290 g each at 1600 us)
   Roll torque (+ = left side up) = 0.159 m x [(T_FL + T_RL) - (T_FR + T_RR)]

   For every case: AT on the dowel -> the gains it sets -> recorded step tests (R,0,5,3000) with
   those gains, on the dowel AND in free flight -> overshoot, settling time, error, wobble. */
#include "p32xxxx.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "control.h"
#include "motors.h"
#include "imu.h"
#include "tuner.h"
#include "autotune.h"
void Controller(void);
static int verbose=0;
static char pc_cap[600000]; static int pc_cap_n=0, pc_capture=0;
// ---------------------------------------------------------------------------------------------
// void putsU2(char *s)
//   Test stand-in for the UART: optionally prints, and keeps the PC lines when capturing
//   (written to fw_out/pc_at.txt).
// ---------------------------------------------------------------------------------------------
void putsU2(char *s){
    if (verbose) printf("        | %s\n", s);
    if (pc_capture){ int n=strlen(s); if (pc_cap_n+n+2<(int)sizeof(pc_cap)){ memcpy(pc_cap+pc_cap_n,s,n); pc_cap_n+=n; pc_cap[pc_cap_n++]='\n'; pc_cap[pc_cap_n]=0; } }
}
extern char ble_cap[]; extern int ble_cap_n;
extern volatile int data_complete; extern volatile int run_total;
extern float data_roll[];

/* ---- stand-in IMU = the physics model ---- */
volatile float roll=0, pitch=0, yaw=0, roll_rate=0, pitch_rate=0, yaw_rate=0, ax=0, ay=0, az=1, temp_c=25;
volatile int imu_error=0;
// ---------------------------------------------------------------------------------------------
// void initSPI(void)
//   Simulated rig: no SPI (the physics model replaces the IMU).
// ---------------------------------------------------------------------------------------------
void initSPI(void){}
// ---------------------------------------------------------------------------------------------
// int imu_who_am_i(void)
//   Simulated rig: answers 0x6C like a real LSM6DSO.
// ---------------------------------------------------------------------------------------------
int imu_who_am_i(void){ return 0x6C; }
// ---------------------------------------------------------------------------------------------
// int initIMU(void)
//   Simulated rig: nothing to set up (0 = every setting OK).
// ---------------------------------------------------------------------------------------------
int initIMU(void){ return 0; }
// ---------------------------------------------------------------------------------------------
// int imu_calibrate(void)
//   Simulated rig: nothing to calibrate.
// ---------------------------------------------------------------------------------------------
int imu_calibrate(void){ return 1; }
// ---------------------------------------------------------------------------------------------
// void imu_reset_angles(void)
//   Starts roll and pitch from gravity, in drone axes (rig.h IMU_X_POINTS), and sets yaw to 0.
// ---------------------------------------------------------------------------------------------
void imu_reset_angles(void){}

// ---------------------------------------------------------------------------------------------
// TYPE: typedef struct Rig
//   One simulated test rig: inertia, pendulum, lean, friction, motor lag, gyro noise, a weak
//   motor (one row per variation).
// ---------------------------------------------------------------------------------------------
typedef struct {
    const char *name;
    float I_cm;        /* kg m^2 about the axis through the center of mass */
    float mass;        /* kg */
    float h;           /* m: center of mass BELOW the pivot (+ = hangs like a pendulum, - = top-heavy) */
    float lean;        /* m: center of mass sideways (+ = right side heavy -> roll +) */
    float fric;        /* N m: Coulomb friction of the zip ties */
    float visc;        /* N m s/rad */
    float tau_m;       /* s: motor thrust lag */
    float gyro_noise;  /* deg/s, each sample */
    float weak_fl;     /* strength of the front-left motor (1 = normal) */
    float throttle;    /* us */
} Rig;

static Rig R;
static int free_flight=0;                 /* 0 = on the dowel, 1 = free (no pendulum, no friction) */
static double th=0, w=0;                  /* true angle (rad) and rate (rad/s) */
static double thrust_now[5], esc_seen[5];
static double gyro_f=0;                   /* gyro after the 49 Hz filter (deg/s) */
static long loopn=0;
static unsigned int rng=12345;
// ---------------------------------------------------------------------------------------------
// static double gauss(void)
//   Simulated rig: a repeatable normal random number (Box-Muller from a small generator) for
//   the gyro noise.
// ---------------------------------------------------------------------------------------------
static double gauss(void){                /* Box-Muller from a small LCG (repeatable) */
    double u1, u2;
    rng=rng*1103515245u+12345u; u1=((rng>>8)&0xFFFFFF)/16777216.0+1e-9;
    rng=rng*1103515245u+12345u; u2=((rng>>8)&0xFFFFFF)/16777216.0;
    return sqrt(-2*log(u1))*cos(6.283185307*u2);
}
// ---------------------------------------------------------------------------------------------
// static double strength(int n)
//   Simulated rig: how strong motor n is (1 = normal; the front-left one can be made weak).
// ---------------------------------------------------------------------------------------------
static double strength(int n){ return (n==1) ? R.weak_fl : 1.0; }
// ---------------------------------------------------------------------------------------------
// static double thrust_cmd(int n)
//   Simulated rig: thrust of motor n from the pulse its ESC is acting on, strength x 8 N x ((p
//   - 1000) / 1000)^2.
// ---------------------------------------------------------------------------------------------
static double thrust_cmd(int n){ double p=esc_seen[n]; if (p<=1000) return 0; double x=(p-1000)/1000.0; return strength(n)*8.0*x*x; }

// ---------------------------------------------------------------------------------------------
// void imu_update(void)
//   Runs every 4 ms: imu_read_sample() (the professor's imu()), then imu_calc() (calc());
//   checks WHO_AM_I once a second.
// ---------------------------------------------------------------------------------------------
void imu_update(void){
    const double d=0.159, g=9.81, dt=0.001, R2D=57.29578;
    int n, k;
    if (loopn%5==0) for (n=1;n<=4;n++) esc_seen[n]=motor_us[n];    /* 50 Hz ESC frames */
    loopn++;
    for (k=0;k<4;k++){                                             /* 4 x 1 ms physics steps */
        double total=0, tq, I;
        for (n=1;n<=4;n++){
            thrust_now[n]+=(thrust_cmd(n)-thrust_now[n])*dt/R.tau_m;
            total+=thrust_now[n];
        }
        tq=d*((thrust_now[1]+thrust_now[3])-(thrust_now[2]+thrust_now[4]));
        if (free_flight){
            tq+=total*R.lean;                                      /* thrust off the center of mass */
            tq-=0.002*w;                                           /* a little air damping */
            I=R.I_cm;
        }
        else{
            tq+=R.mass*g*R.lean*cos(th);                           /* heavy side */
            tq-=R.mass*g*R.h*sin(th);                              /* pendulum (h>0 rights itself) */
            tq-=R.visc*w;
            I=R.I_cm+R.mass*R.h*R.h;
            if (fabs(w)<1e-4 && fabs(tq)<=R.fric) tq=0, w=0;        /* stuck */
            else tq-=R.fric*(w>0 ? 1 : (w<0 ? -1 : (tq>0 ? 1 : -1)));
        }
        if (free_flight && total<0.3*R.mass*g){ w=0; }             /* still sitting on the ground */
        else{
            w+=tq/I*dt;
            th+=w*dt;
        }
        if (!free_flight && fabs(th)>20/R2D){                      /* an arm rests on its stop at +/-20 deg */
            th=(th>0 ? 20 : -20)/R2D;
            if (th*w>0) w=0;
        }
        gyro_f+=(w*R2D-gyro_f)*dt/0.00325;                         /* LSM6DSO LPF1 ~49 Hz */
    }
    roll=(float)(th*R2D+0.03*gauss());
    roll_rate=(float)(gyro_f+R.gyro_noise*gauss());
    pitch=0; pitch_rate=0;
}

// ---------------------------------------------------------------------------------------------
// static void tick(void)
//   Test helper: moves the simulated clock 4 ms forward and runs the control interrupt once.
// ---------------------------------------------------------------------------------------------
static void tick(void){ cp0+=4u*60000u; Controller(); }
// ---------------------------------------------------------------------------------------------
// static void run_loops(int n)
//   Test helper: runs the 4 ms loop n times with a heartbeat every 100 ms.
// ---------------------------------------------------------------------------------------------
static void run_loops(int n){ for (int i=0;i<n;i++){ if (i%25==0) control_heartbeat(2); tick(); } }

// ---------------------------------------------------------------------------------------------
// TYPE: typedef struct Step
//   Step-test result: overshoot, settling time, final error, wobble, rise time, and whether it
//   passed.
// ---------------------------------------------------------------------------------------------
typedef struct { float overshoot, settle, err, wobble, rise; int ok; } Step;

// ---------------------------------------------------------------------------------------------
// static Step step_test(float to)
//   Test helper: runs a recorded step test with the gains found and measures overshoot,
//   settling, error, wobble and rise.
// ---------------------------------------------------------------------------------------------
/* recorded step test R,0,to,3000 with the gains now in use; metrics from the recording */
static Step step_test(float to){
    Step m={0}; char cmd[40];
    tuner_command("X"); off_reason=0; run_loops(2);
    control_heartbeat(2); control_arm(2); run_loops(520);
    sprintf(cmd, "R,0,%g,5000", to); tuner_command(cmd);
    int loops=0; while (!data_complete && loops<9000){ run_loops(1); loops++; }
    if (!data_complete){ m.ok=0; return m; }
    int N=run_total, pre=50, k;
    float peak=-1e9f, t10=-1, t90=-1, last_out=0;
    for (k=pre;k<N;k++){
        float y=data_roll[k];
        float dir=(to>=0) ? y : -y, mag=fabsf(to);
        if (dir>peak) peak=dir;
        if (t10<0 && dir>=0.1f*mag) t10=(k-pre)*0.004f;
        if (t90<0 && dir>=0.9f*mag) t90=(k-pre)*0.004f;
        if (fabsf(y-to)>0.5f) last_out=(k-pre)*0.004f;
    }
    float mn=1e9f, mx=-1e9f, sum=0; int cnt=0;
    for (k=N-250;k<N;k++){ float y=data_roll[k]; if (y<mn) mn=y; if (y>mx) mx=y; sum+=y; cnt++; }
    m.overshoot=(peak-fabsf(to))/fabsf(to)*100.0f;
    if (m.overshoot<0) m.overshoot=0;
    m.settle=last_out;
    m.err=sum/cnt-to;
    m.wobble=mx-mn;
    m.rise=(t10>=0 && t90>=0) ? t90-t10 : 9;
    m.ok=(kill_latched==0);
    while (data_complete) tuner_send_run();      /* (PC dump, keeps the state machine honest) */
    return m;
}

static int fails=0;
#define CHECK(c,msg) do{ if(c) printf("PASS  %s\n",msg); else {printf("FAIL  %s\n",msg); fails++;} }while(0)

// ---------------------------------------------------------------------------------------------
// static void reset_world(Rig r, float th0_deg)
//   Test helper: puts the simulated rig (or free-flying drone) at an angle, at rest, motors
//   stopped.
// ---------------------------------------------------------------------------------------------
static void reset_world(Rig r, float th0_deg){
    R=r; th=th0_deg/57.29578; w=0; gyro_f=0; loopn=0;
    for (int n=1;n<=4;n++){ thrust_now[n]=0; esc_seen[n]=1000; }
    tuner_command("X"); off_reason=0; data_complete=0;
    at_valid=0;
}

// ---------------------------------------------------------------------------------------------
// TYPE: typedef struct CaseRes
//   One auto-tune case: whether it tuned, the gains and lean offset found, and the step results
//   on the rig and in free flight.
// ---------------------------------------------------------------------------------------------
typedef struct { int ok; float kp, ki, kd, ff; Step rig[3], fly[3]; } CaseRes;

// ---------------------------------------------------------------------------------------------
// static CaseRes run_case(Rig r, int rule, int show)
//   Test helper: one auto-tune on a rig variation, then step tests with each rule's gains on
//   the rig and in free flight.
// ---------------------------------------------------------------------------------------------
static CaseRes run_case(Rig r, int rule, int show){
    CaseRes cr; memset(&cr,0,sizeof cr);
    char cmd[40];
    free_flight=0;
    reset_world(r, 6.0f);                         /* it starts leaning 6 deg, resting on the dowel */
    sprintf(cmd, "B,%g", r.throttle); tuner_command(cmd);
    tuner_command("A,1"); tuner_command("SR,0"); tuner_command("F,0,0"); tuner_command("KR,0,0,0");
    tuner_command("ATS,40,30,5,0.3");
    control_heartbeat(2); control_arm(2); run_loops(520);
    sprintf(cmd, "AT,%d", rule); tuner_command(cmd);
    int loops=0; while (!at_done && loops<15000){ run_loops(1); loops++; }
    if (at_done){ int v=verbose; verbose=show; tuner_at_report(); verbose=v; }
    while (data_complete) tuner_send_run();
    if (at_fail!=0 || !at_valid){
        if (show) printf("      %-28s AT FAILED: %s\n", r.name, autotune_fail_text(at_fail));
        return cr;
    }
    cr.ok=1; cr.kp=Kp_roll; cr.ki=Ki_roll; cr.kd=Kd_roll; cr.ff=ff_roll;
    float tos[3]={5, 10, -5};
    for (int i=0;i<3;i++){ free_flight=0; reset_world(r, 0); Kp_roll=cr.kp; Ki_roll=cr.ki; Kd_roll=cr.kd; ff_roll=cr.ff;
        at_valid=1; cr.rig[i]=step_test(tos[i]); }
    for (int i=0;i<3;i++){ free_flight=1; reset_world(r, 0); Kp_roll=cr.kp; Ki_roll=cr.ki; Kd_roll=cr.kd; ff_roll=cr.ff;
        at_valid=1; cr.fly[i]=step_test(tos[i]); }
    if (show){
        printf("      %-28s Ku1 %.3f Tu1 %.3f a1 %.1f | Ku2 %.2f Tu2 %.3f a2 %.2f | bias %+.1f (chatter %d)\n",
               r.name, at_ku1, at_tu1, at_a1, at_ku2, at_tu2, at_a2, at_bias_result, at_chatter);
        printf("      %-28s rule %d -> Kp %.3f Ki %.3f Kd %.3f FF %+.1f\n", "", rule, cr.kp, cr.ki, cr.kd, cr.ff);
        for (int i=0;i<3;i++) printf("      %-28s step 0->%+3.0f  dowel: over %4.1f%% settle %.2fs err %+.2f wob %.2f | free: over %4.1f%% settle %.2fs err %+.2f wob %.2f\n",
               "", tos[i], cr.rig[i].overshoot, cr.rig[i].settle, cr.rig[i].err, cr.rig[i].wobble,
               cr.fly[i].overshoot, cr.fly[i].settle, cr.fly[i].err, cr.fly[i].wobble);
    }
    return cr;
}

// ---------------------------------------------------------------------------------------------
// static int good(CaseRes c, float max_over, float max_settle, float max_err, float
//     max_wob)
//   Test helper: 1 if a case tuned, and every step stayed under the overshoot and settling
//   limits.
// ---------------------------------------------------------------------------------------------
static int good(CaseRes c, float max_over, float max_settle, float max_err, float max_wob){
    if (!c.ok) return 0;
    for (int i=0;i<3;i++){
        Step *a[2]={&c.rig[i], &c.fly[i]};
        for (int j=0;j<2;j++){
            if (!a[j]->ok || a[j]->overshoot>max_over || a[j]->settle>max_settle ||
                fabsf(a[j]->err)>max_err || a[j]->wobble>max_wob) return 0;
        }
    }
    return 1;
}

// ---------------------------------------------------------------------------------------------
// int main(int argc, char **argv)
//   Host test program: runs the firmware code on the PC with stand-in registers and prints
//   PASS/FAIL for each check.
// ---------------------------------------------------------------------------------------------
int main(int argc, char **argv){
    SPI1STATbits.SPIRBF=1; PORTBbits.RB12=1; IEC0bits.T4IE=1; control_ready=1; cp0=1000;
    if (argc>1 && strcmp(argv[1],"-v")==0) verbose=1;
    Rig base={"base (your drone, est.)", 0.013f, 1.2f, 0.010f, 0.010f, 0.010f, 0.002f, 0.060f, 1.5f, 1.0f, 1560};

    printf("  base case, all three rules:\n");
    CaseRes c1=run_case(base, 1, 1), c2=run_case(base, 2, 1), c3=run_case(base, 3, 1);
    CHECK(c2.ok, "AT on the dowel finishes and sets gains + lean offset (rule 2)");
    /* 1 cm heavy on the right pushes roll + with m g x = 0.118 N m; one us of RC = 0.159 x 4 x
       16 x 0.56 / 1000 N m at 1560 us -> about 21 us, and it must be NEGATIVE (right side faster) */
    CHECK(c2.ok && c2.ff<-12.0f && c2.ff>-30.0f, "the learned lean offset matches the heavy side (about -21 us for 1 cm right-heavy)");
    CHECK(good(c1, 30, 3.5f, 0.75f, 0.8f), "rule 1 soft: steps 5/10/-5 deg on the dowel AND in free flight, <30% over, settled < 3.5 s");
    CHECK(good(c2, 30, 3.0f, 0.35f, 0.8f), "rule 2 normal: steps on the dowel AND in free flight, <30% over, settled < 3 s, error < 0.35 deg");
    CHECK(good(c3, 40, 3.0f, 0.35f, 0.8f), "rule 3 firm: steps on the dowel AND in free flight, <40% over, settled < 3 s, no wobble");

    /* sweep: how much can the real drone differ from the guess before rule 2 goes bad? */
    Rig v[]={
        {"slow motors (tau 0.12 s)",   0.013f,1.2f,0.010f,0.010f,0.010f,0.002f,0.120f,1.5f,1.0f,1560},
        {"fast motors (tau 0.03 s)",   0.013f,1.2f,0.010f,0.010f,0.010f,0.002f,0.030f,1.5f,1.0f,1560},
        {"light (I 0.008)",            0.008f,1.2f,0.010f,0.010f,0.010f,0.002f,0.060f,1.5f,1.0f,1560},
        {"heavy (I 0.020)",            0.020f,1.2f,0.010f,0.010f,0.010f,0.002f,0.060f,1.5f,1.0f,1560},
        {"dowel at the CoM (h 0)",     0.013f,1.2f,0.000f,0.010f,0.010f,0.002f,0.060f,1.5f,1.0f,1560},
        {"top-heavy (h -0.5 cm)",      0.013f,1.2f,-0.005f,0.010f,0.010f,0.002f,0.060f,1.5f,1.0f,1560},
        {"hangs low (h 3 cm)",         0.013f,1.2f,0.030f,0.010f,0.010f,0.002f,0.060f,1.5f,1.0f,1560},
        {"big lean (1.5 cm)",          0.013f,1.2f,0.010f,0.015f,0.010f,0.002f,0.060f,1.5f,1.0f,1560},
        {"lean other way (-1 cm)",     0.013f,1.2f,0.010f,-0.010f,0.010f,0.002f,0.060f,1.5f,1.0f,1560},
        {"sticky zip ties (0.03 Nm)",  0.013f,1.2f,0.010f,0.010f,0.030f,0.004f,0.060f,1.5f,1.0f,1560},
        {"no friction",                0.013f,1.2f,0.010f,0.010f,0.000f,0.000f,0.060f,1.5f,1.0f,1560},
        {"noisy gyro (4 deg/s)",       0.013f,1.2f,0.010f,0.010f,0.010f,0.002f,0.060f,4.0f,1.0f,1560},
        {"weak FL motor (-8%)",        0.013f,1.2f,0.010f,0.000f,0.010f,0.002f,0.060f,1.5f,0.92f,1560},
        {"lower throttle (1480)",      0.013f,1.2f,0.010f,0.010f,0.010f,0.002f,0.060f,1.5f,1.0f,1480},
        {"higher throttle (1620)",     0.013f,1.2f,0.010f,0.010f,0.010f,0.002f,0.060f,1.5f,1.0f,1620},
        {"slow + heavy + noisy",       0.020f,1.2f,0.010f,0.012f,0.020f,0.003f,0.100f,3.0f,1.0f,1560},
        {"fast + light + top-heavy",   0.008f,1.2f,-0.005f,0.008f,0.005f,0.001f,0.035f,2.0f,1.0f,1560},
    };
    int nv=sizeof v/sizeof v[0], bad=0;
    printf("  sweep, rule 2:\n");
    for (int i=0;i<nv;i++){
        CaseRes c=run_case(v[i], 2, 1);
        int g=good(c, 35, 5.0f, 0.5f, 1.5f);
        if (!g) bad++;
        printf("      %-28s %s\n", "", g ? "-> good" : "-> NOT GOOD");
    }
    char msg[200]; sprintf(msg, "rule 2 is stable and settles in all %d variations (dowel and free flight: <35%% over, settled < 5 s, error < 0.5 deg)", nv);
    CHECK(bad==0, msg);

    /* safety: a KILL during the auto-tune stops it and reports it */
    free_flight=0; reset_world(base, 0); tuner_command("B,1560"); tuner_command("A,1"); tuner_command("SR,-5");
    control_heartbeat(2); control_arm(2); run_loops(520); tuner_command("AT"); run_loops(1800);
    int was=at_state; tuner_command("X"); run_loops(2);
    printf("      (kill test: state before X %d, done %d, fail %d, killed %d, m1 %.0f)\n", was, at_done, at_fail, kill_latched, motor_us[1]);
    CHECK(was!=0 && at_done && at_fail==AT_FAIL_STOPPED && kill_latched && motor_us[1]==PULSE_OFF,
          "X during the auto-tune: motors off at once, ATFAIL stopped reported");
    tuner_at_report();
    /* safety: the wrong axis (dowel on pitch, tuning roll): no swing -> it gives up */
    free_flight=0; reset_world(base, 0); R.fric=50;   /* roll can't move at all */
    tuner_command("A,1"); control_heartbeat(2); control_arm(2); run_loops(520); tuner_command("AT");
    int loops=0; while (!at_done && loops<15000){ run_loops(1); loops++; }
    CHECK(at_done && at_fail==AT_FAIL_TIMEOUT1 && motor_us[1]==PULSE_OFF, "axis that can't move: AT times out, motors stop, 'is the dowel on this axis?'");
    tuner_at_report();
    /* AT refuses BOTH */
    reset_world(base, 0); tuner_command("A,3"); control_heartbeat(2); control_arm(2); run_loops(520);
    tuner_command("AT"); run_loops(10);
    CHECK(at_state==0 && motor_mode==0, "AT refused in BOTH mode (needs one axis on the dowel)");
    tuner_command("A,1");

    /* real firmware output for the phone app and PC tuner tests ($TUNER_DUMP, set by run_tests.sh) */
    if (getenv("TUNER_DUMP")){
        char fn[400]; FILE *fo;
        /* started from the PHONE: results and the every-4th-sample recording go to Bluetooth */
        free_flight=0; reset_world(base, 6.0f); tuner_command("B,1560"); tuner_command("A,1"); tuner_command("SR,0"); tuner_command("F,0,0");
        control_heartbeat(2); control_arm(2); run_loops(520);
        ble_cap_n=0; ble_cap[0]=0;
        tuner_set_ble_output(1); tuner_command("AT,2"); tuner_set_ble_output(0);
        loops=0; while (!at_done && loops<15000){ run_loops(1); loops++; }
        tuner_at_report();
        while (data_complete) tuner_send_run_phone();
        snprintf(fn, sizeof fn, "%s/phone_at.txt", getenv("TUNER_DUMP")); fo=fopen(fn, "w"); if (fo){ fputs(ble_cap, fo); fclose(fo); }
        CHECK(strstr(ble_cap, "ATRES,1,2,") && strstr(ble_cap, "ATG,3,") && strstr(ble_cap, "\nAR,") && strstr(ble_cap, "\nFF,")
              && strstr(ble_cap, "ATRULE,2,normal") && strstr(ble_cap, ",4,1\nRD,0,") && strstr(ble_cap, "RUN_END"),
              "phone gets ATRES, 3 x ATG, AR, FF, ATRULE, then RUN_BEGIN (dec 4, kind 1) + RD + RUN_END");
        /* started from the PC: the same results, then every sample as D lines */
        free_flight=0; reset_world(base, 6.0f); tuner_command("B,1560"); tuner_command("A,1"); tuner_command("SR,0"); tuner_command("F,0,0");
        control_heartbeat(2); control_arm(2); run_loops(520);
        pc_cap_n=0; pc_cap[0]=0; pc_capture=1;
        tuner_command("AT,2");
        loops=0; while (!at_done && loops<15000){ run_loops(1); loops++; }
        tuner_at_report();
        while (data_complete) tuner_send_run();
        pc_capture=0;
        snprintf(fn, sizeof fn, "%s/pc_at.txt", getenv("TUNER_DUMP")); fo=fopen(fn, "w"); if (fo){ fputs(pc_cap, fo); fclose(fo); }
        CHECK(strstr(pc_cap, "ATRES,1,2,") && strstr(pc_cap, "RUN_BEGIN\nD,0,") && strstr(pc_cap, "RUN_END"),
              "PC gets ATRES, ATG, AR, FF, ATRULE, then RUN_BEGIN + one D line per 4 ms sample + RUN_END");
    }

    printf(fails? "\n%d FAILED\n":"\nall passed\n", fails);
    return fails;
}
