/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.8_flight_ready/host_tests/at_grid.c
 *  What    : Host tool: grid search of the auto-tune rule numbers (c1, c2, f) on the simulated
 *            rig.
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
 *    good(), step_test_len(), main()
 *  TYPES IN THIS FILE: Rig, Step, CaseRes
 * ============================================================================================ */

/* v3.3 GRID SEARCH that picked the auto-tune rules (autotune.c c1_rule / c2_rule / f_rule).
   Same dowel/free-flight model as autotune_test.c. Build and run (from host_tests):
     gcc -O2 -w -DAT_RULE_CONST= -Istub -I../Drone.X at_grid.c ../Drone.X/control.c ../Drone.X/autotune.c \
         ../Drone.X/motors.c ../Drone.X/tuner.c ../Drone.X/noise.c ../Drone.X/pid.c ../Drone.X/delay.c \
         uart_real.o stub/defs.c stubs_ble.c -lm -o at_grid        (uart_real.o: see run_tests.sh)
     ./at_grid c1 c2 f [detail]      e.g.  ./at_grid 0.40 0.40 3.0
   It runs AT (with those numbers as rule 2) on 18 versions of the drone, then steps of 5, 10 and
   -5 deg on the dowel and in free flight, and prints the averages and the worst case. */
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
// ---------------------------------------------------------------------------------------------
// void putsU2(char *s)
//   Test stand-in for the UART: prints only in verbose mode.
// ---------------------------------------------------------------------------------------------
void putsU2(char *s){ if (verbose) printf("        | %s\n", s); }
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
    sprintf(cmd, "R,0,%g,3000", to); tuner_command(cmd);
    int loops=0; while (!data_complete && loops<6000){ run_loops(1); loops++; }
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
// static int good(CaseRes c, float max_over, float max_settle)
//   Test helper: 1 if a case tuned, and every step stayed under the overshoot and settling
//   limits.
// ---------------------------------------------------------------------------------------------
static int good(CaseRes c, float max_over, float max_settle){
    if (!c.ok) return 0;
    for (int i=0;i<3;i++){
        Step *a[2]={&c.rig[i], &c.fly[i]};
        for (int j=0;j<2;j++){
            if (!a[j]->ok || a[j]->overshoot>max_over || a[j]->settle>max_settle ||
                fabsf(a[j]->err)>0.35f || a[j]->wobble>0.8f) return 0;
        }
    }
    return 1;
}


extern float c1_rule[4], c2_rule[4], f_rule[4];
// ---------------------------------------------------------------------------------------------
// static Step step_test_len(float to, int ms)
//   Test helper: a step test of a given length, measured the same way.
// ---------------------------------------------------------------------------------------------
static Step step_test_len(float to, int ms){
    Step m={0}; char cmd[40];
    tuner_command("X"); off_reason=0; run_loops(2);
    control_heartbeat(2); control_arm(2); run_loops(520);
    sprintf(cmd, "R,0,%g,%d", to, ms); tuner_command(cmd);
    int loops=0; while (!data_complete && loops<9000){ run_loops(1); loops++; }
    if (!data_complete){ m.ok=0; return m; }
    int N=run_total, pre=50, k; float peak=-1e9f, last_out=0;
    for (k=pre;k<N;k++){ float y=data_roll[k]; float dir=(to>=0)?y:-y; if (dir>peak) peak=dir; if (fabsf(y-to)>0.5f) last_out=(k-pre)*0.004f; }
    float mn=1e9f,mx=-1e9f,sum=0; int cnt=0;
    for (k=N-250;k<N;k++){ float y=data_roll[k]; if(y<mn)mn=y; if(y>mx)mx=y; sum+=y; cnt++; }
    m.overshoot=(peak-fabsf(to))/fabsf(to)*100.0f; if (m.overshoot<0) m.overshoot=0;
    m.settle=last_out; m.err=sum/cnt-to; m.wobble=mx-mn; m.ok=(kill_latched==0);
    while (data_complete) tuner_send_run();
    return m;
}
static Rig V[]={
 {"base",0.013f,1.2f,0.010f,0.010f,0.010f,0.002f,0.060f,1.5f,1.0f,1560},
 {"slow",0.013f,1.2f,0.010f,0.010f,0.010f,0.002f,0.120f,1.5f,1.0f,1560},
 {"fast",0.013f,1.2f,0.010f,0.010f,0.010f,0.002f,0.030f,1.5f,1.0f,1560},
 {"light",0.008f,1.2f,0.010f,0.010f,0.010f,0.002f,0.060f,1.5f,1.0f,1560},
 {"heavy",0.020f,1.2f,0.010f,0.010f,0.010f,0.002f,0.060f,1.5f,1.0f,1560},
 {"h0",0.013f,1.2f,0.000f,0.010f,0.010f,0.002f,0.060f,1.5f,1.0f,1560},
 {"tophvy",0.013f,1.2f,-0.005f,0.010f,0.010f,0.002f,0.060f,1.5f,1.0f,1560},
 {"low3cm",0.013f,1.2f,0.030f,0.010f,0.010f,0.002f,0.060f,1.5f,1.0f,1560},
 {"lean15",0.013f,1.2f,0.010f,0.015f,0.010f,0.002f,0.060f,1.5f,1.0f,1560},
 {"leanneg",0.013f,1.2f,0.010f,-0.010f,0.010f,0.002f,0.060f,1.5f,1.0f,1560},
 {"sticky",0.013f,1.2f,0.010f,0.010f,0.030f,0.004f,0.060f,1.5f,1.0f,1560},
 {"nofric",0.013f,1.2f,0.010f,0.010f,0.000f,0.000f,0.060f,1.5f,1.0f,1560},
 {"noisy",0.013f,1.2f,0.010f,0.010f,0.010f,0.002f,0.060f,4.0f,1.0f,1560},
 {"weakFL",0.013f,1.2f,0.010f,0.000f,0.010f,0.002f,0.060f,1.5f,0.92f,1560},
 {"thr1480",0.013f,1.2f,0.010f,0.010f,0.010f,0.002f,0.060f,1.5f,1.0f,1480},
 {"thr1620",0.013f,1.2f,0.010f,0.010f,0.010f,0.002f,0.060f,1.5f,1.0f,1620},
 {"slowhvy",0.020f,1.2f,0.010f,0.012f,0.020f,0.003f,0.100f,3.0f,1.0f,1560},
 {"fastlt",0.008f,1.2f,-0.005f,0.008f,0.005f,0.001f,0.035f,2.0f,1.0f,1560},
};
// ---------------------------------------------------------------------------------------------
// int main(int argc, char **argv)
//   Host test program: runs the firmware code on the PC with stand-in registers and prints
//   PASS/FAIL for each check.
// ---------------------------------------------------------------------------------------------
int main(int argc, char **argv){
    SPI1STATbits.SPIRBF=1; PORTBbits.RB12=1; IEC0bits.T4IE=1; control_ready=1; cp0=1000;
    float c1=atof(argv[1]), c2=atof(argv[2]), f=atof(argv[3]); int detail=argc>4;
    c1_rule[2]=c1; c2_rule[2]=c2; f_rule[2]=f;
    int nv=sizeof V/sizeof V[0]; float tot_set=0, max_over=0, max_err=0, max_wob=0, sum_over=0; int nfail=0, n=0, bad=0;
    float tos[3]={5,10,-5};
    for (int i=0;i<nv;i++){
        char cmd[40]; free_flight=0; reset_world(V[i], 6.0f);
        sprintf(cmd,"B,%g",V[i].throttle); tuner_command(cmd);
        tuner_command("A,1"); tuner_command("SR,0"); tuner_command("F,0,0"); tuner_command("ATS,40,30,5,0.3");
        control_heartbeat(2); control_arm(2); run_loops(520); tuner_command("AT,2");
        int loops=0; while (!at_done && loops<15000){ run_loops(1); loops++; }
        if (at_done) tuner_at_report();
        while (data_complete) tuner_send_run();
        if (at_fail){ nfail++; continue; }
        float kp=Kp_roll, ki=Ki_roll, kd=Kd_roll, ff=ff_roll; int cb=0;
        for (int ff_i=0; ff_i<2; ff_i++) for (int k=0;k<3;k++){
            free_flight=ff_i; reset_world(V[i],0); Kp_roll=kp; Ki_roll=ki; Kd_roll=kd; ff_roll=ff;
            Step m=step_test_len(tos[k], 5000); n++;
            tot_set+=m.settle; sum_over+=m.overshoot;
            if (m.overshoot>max_over) max_over=m.overshoot;
            if (fabsf(m.err)>max_err) max_err=fabsf(m.err);
            if (m.wobble>max_wob) max_wob=m.wobble;
            if (!m.ok || m.overshoot>30 || m.settle>3 || fabsf(m.err)>0.3f || m.wobble>0.8f) cb++;
            if (detail) printf("%-8s %s %+3.0f over %5.1f settle %.2f err %+.2f wob %.2f\n", V[i].name, ff_i?"free ":"dowel", tos[k], m.overshoot, m.settle, m.err, m.wobble);
        }
        if (cb) bad++;
    }
    printf("c1 %.2f c2 %.2f f %.1f : fail %d  bad cases %d  mean settle %.2f  mean over %.1f  max over %.1f  max err %.2f  max wob %.2f\n",
        c1,c2,f,nfail,bad,tot_set/n,sum_over/n,max_over,max_err,max_wob);
    return 0;
}
