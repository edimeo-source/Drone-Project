/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.8_flight_ready/host_tests/sim_harness.h
 *  What    : Host test support (v3.5): runs the real 4 ms loop on sim_model.h and does what
 *            main() does between loops; step-test scoring written apart from finetune.c.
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
 *  FUNCTIONS DECLARED HERE
 *    Controller()  -  Timer4 interrupt, every 4 ms: IMU -> filter -> heading -> targets ->
 *        smoothed references -> roll, pitch and yaw PIDs (+ lean offsets, the dowel pull on A,1
 *        / A,2; in Yaw only roll and pitch hold it LEVEL, their integrals only while a side
 *        lifts) -> 4-motor mixer (the integrals start when the soft start first reaches T and
 *        keep running when T changes in flight), all four lowered by YC^2 / (2 (T - 1000)) so a
 *        yaw push adds no lift; plus every safety check (60 deg, spin guard, heading 270 deg
 *        from target, heartbeat, SW1, IMU), each opening the relay.
 *  FUNCTIONS IN THIS FILE (each has a title block above it): putsU2(), service(), tick(),
 *    run_loops(), arm(), step_test(), run_at(), run_ft()
 *  TYPES IN THIS FILE: StepM
 * ============================================================================================ */

/* v3.5 host tests: runs the real 4 ms loop on sim_model.h and does what main() does between loops
   (scores fine-tune trials, reports the tuners, sends recordings). Ethan DiMeo */
#include <stdio.h>
#include <stdlib.h>
#include "control.h"
#include "motors.h"
#include "imu.h"
#include "tuner.h"
#include "autotune.h"
#include "finetune.h"
void Controller(void);
extern volatile int data_complete; extern volatile int run_total; extern volatile int run_state;
extern float data_roll[], data_pitch[], data_yaw[], data_sp_roll[], data_sp_pitch[], data_sp_yaw[];
extern char ble_cap[]; extern int ble_cap_n;

static int verbose=0, show_ft=0;
static char pc_cap[800000]; static int pc_cap_n=0, pc_capture=0;
// ---------------------------------------------------------------------------------------------
// void putsU2(char *s)
//   Sends a text line to the PC over UART2, followed by a new line.
// ---------------------------------------------------------------------------------------------
void putsU2(char *s){
    if (verbose || (show_ft && (strncmp(s,"FT",2)==0 || strncmp(s," Fine",5)==0 || strncmp(s,"   check",8)==0)))
        printf("        | %s\n", s);
    if (pc_capture){ int n=strlen(s); if (pc_cap_n+n+2<(int)sizeof(pc_cap)){ memcpy(pc_cap+pc_cap_n,s,n); pc_cap_n+=n; pc_cap[pc_cap_n++]='\n'; pc_cap[pc_cap_n]=0; } }
}

static int phone_dump=0;      /* 1 = recordings go out with tuner_send_run_phone */
extern volatile int run_stopped;
// ---------------------------------------------------------------------------------------------
// static void service(void)
//   One 4 ms step: ramps each motor toward its target (up 200 us/s, down at once) and checks
//   SW1 (stop all + relay off).
// ---------------------------------------------------------------------------------------------
static void service(void){
    if (run_stopped) run_stopped=0;           /* main() sends RUN_END for a stopped step test */
    finetune_service();
    if (ft_done) finetune_report();
    if (at_done) tuner_at_report();
    while (data_complete){ if (phone_dump) tuner_send_run_phone(); else tuner_send_run(); }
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
static void run_loops(int n){ for (int i=0;i<n;i++){ if (i%25==0) control_heartbeat(2); tick(); service(); } }
// ---------------------------------------------------------------------------------------------
// static void arm(void)
//   Test helper: KILL, then ARM like the app does, and waits out the 2 s ESC start-up.
// ---------------------------------------------------------------------------------------------
static void arm(void){ tuner_command("X"); off_reason=0; tick(); control_heartbeat(2); control_arm(2); run_loops(520); }

static int fails=0;
#define CHECK(c,msg) do{ if(c) printf("PASS  %s\n",msg); else {printf("FAIL  %s\n",msg); fails++;} }while(0)

// ---------------------------------------------------------------------------------------------
// TYPE: typedef struct StepM
//   One step test's score, worked out in the test (not finetune.c's code): overshoot, settle
//   time, steady error, hold band, not killed.
// ---------------------------------------------------------------------------------------------
/* An independent step-test score from a recording (not finetune.c's code): R,from,to,ms */
typedef struct { float os, ts, err, band, ok; } StepM;
// ---------------------------------------------------------------------------------------------
// static StepM step_test(int axis, float from, float to, int ms)
//   Test helper: runs a recorded step test with the gains found and measures overshoot,
//   settling, error, wobble and rise.
// ---------------------------------------------------------------------------------------------
static StepM step_test(int axis, float from, float to, int ms){
    StepM m={0,0,0,0,0}; char cmd[48]; int loops=0, k, j;
    float *x=(axis==1) ? data_roll : (axis==4 ? data_yaw : data_pitch);
    arm();
    sprintf(cmd, "R,%g,%g,%d", from, to, ms); tuner_command(cmd);
    while (!data_complete && loops<20000){ if (loops%25==0) control_heartbeat(2); tick(); loops++; }
    if (!data_complete) return m;
    int N=run_total, pre=50, last_out=-1; float A=to-from, peak=-1e9f, sum=0, mx=0;
    static float ys[6000];
    for (k=pre;k<N;k++){ float s=0; int c=0; for (j=k-4;j<=k+4;j++) if (j>=pre && j<N){ float d=x[j]-from; if (axis==4){ while(d>180)d-=360; while(d<-180)d+=360; } s+=d/A; c++; } ys[k]=s/c; }
    for (k=pre;k<N;k++){ if (ys[k]>peak) peak=ys[k]; if (fabsf(ys[k]-1)>0.02f) last_out=k; }
    for (k=N-200;k<N;k++) sum+=ys[k];
    for (k=N-300;k<N;k++) if (fabsf(ys[k]-1)>mx) mx=fabsf(ys[k]-1);
    m.os=(peak>1) ? (peak-1)*100 : 0; m.ts=(last_out+1-pre)*0.004f; m.err=(sum/200-1)*100; m.band=mx*100; m.ok=(kill_latched==0);
    while (data_complete) tuner_send_run();
    return m;
}

// ---------------------------------------------------------------------------------------------
// static int run_at(int rule)
//   Test helper: runs the auto-tune with this rule to the end; 1 if it set gains.
// ---------------------------------------------------------------------------------------------
/* Run the auto-tune on the selected axis; returns 1 if it set gains */
static int run_at(int rule){
    char cmd[16]; int loops=0;
    arm(); sprintf(cmd, "AT,%d", rule); tuner_command(cmd);
    while ((at_state!=0 || at_done) && loops<20000){ if (loops%25==0) control_heartbeat(2); tick(); service(); loops++; }
    return at_fail==0 && at_valid;
}

/* Run the fine tuner; returns 1 if it finished without a failure */
static int ft_seen_done=0;
// ---------------------------------------------------------------------------------------------
// static int run_ft(float amp, int trials)
//   Test helper: runs FT,amp,trials to the end; 1 if it finished without a failure.
// ---------------------------------------------------------------------------------------------
static int run_ft(float amp, int trials){
    char cmd[32]; int loops=0;
    arm(); sprintf(cmd, "FT,%g,%d", amp, trials); tuner_command(cmd);
    while ((ft_state!=0 || ft_done) && loops<200000){ if (loops%25==0) control_heartbeat(2); tick(); service(); loops++; }
    return ft_fail==0;
}
