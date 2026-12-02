/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/06_seesaw_v3.0_autotune/host_tests/seesaw_test.c
 *  What    : Host test (seesaw v3.0): the SEESAW build flying a simulated v2 print with the
 *            real 4 ms loop: mixer, A lock, limits, M / O / Q / R, AUTO-TUNE then FINE-TUNE
 *            from K = 0 (overshoot <= 3 %, error <= 2 %), a heavy arm, the FT step cut, the 35
 *            deg cutoff, stuck on a post; writes fw_out for the Seesaw Tuner test.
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
 *  Runs on : a PC (gcc), not the PIC32. Start it with host_tests/run_tests.sh
 * ---------------------------------------------------------------------------------------------
 *  FUNCTIONS IN THIS FILE (each has a title block above it): count_fields(), find_line(),
 *    count_lines(), field(), dump(), cap_on(), start(), seesaw(), steps(), tune(), main()
 * ============================================================================================ */

/* Seesaw v3.0 host test: the SEESAW build (rig.h RIG_SEESAW 1) of the drone v3.9 code, flying a
   simulated seesaw v2 print with the real 4 ms loop (control.c, pid.c, autotune.c, finetune.c,
   tuner.c, motors.c). Ethan DiMeo

   The seesaw model (sim_model.h, DOWEL_ROLL with the seesaw's numbers): motor 225 mm from the axle on
   each arm, I = 0.009 kg m^2, 0.40 kg with the center of mass 2.4 mm below the axle, bearings 0.004 N m
   Coulomb + 0.002 N m s/rad viscous, 40 ms motor lag, 50 Hz ESC frames, gyro noise 0.3 deg/s, stop
   posts at +/-30 deg, T = 1500 us. ESC 1 = left arm (roll + = left arm up), ESC 2 = right arm.

   Checked: the 2-motor mixer and ESC 3 / 4 off; roll only; target limits; M, O, Q; AUTO-TUNE; FINE
   TUNE to the user's target (overshoot <= 3 %, steady error inside +/-2 %); a heavy side; the
   35 deg cutoff, the stuck-on-a-post stop with the IMU backwards; and what goes to the PC. */
#include "p32xxxx.h"
#include "sim_harness.h"
#include "sim_model.h"

extern volatile float motor_adj[5];

// ---------------------------------------------------------------------------------------------
// static int count_fields(const char *line)
//   Test helper: how many comma fields a line has.
// ---------------------------------------------------------------------------------------------
static int count_fields(const char *line){ int c=1; for (; *line && *line!='\n'; line++) if (*line==',') c++; return c; }
// ---------------------------------------------------------------------------------------------
// static const char *find_line(const char *buf, const char *start)
//   Test helper: the first captured line that starts with this text.
// ---------------------------------------------------------------------------------------------
static const char *find_line(const char *buf, const char *start){
    const char *p=buf; int n=strlen(start);
    while (p && *p){ if (strncmp(p, start, n)==0) return p; p=strchr(p, '\n'); if (p) p++; }
    return 0;
}
// ---------------------------------------------------------------------------------------------
// static int count_lines(const char *buf, const char *start)
//   Test helper: how many captured lines start with this text.
// ---------------------------------------------------------------------------------------------
static int count_lines(const char *buf, const char *start){
    const char *p=buf; int n=strlen(start), c=0;
    while (p && *p){ if (strncmp(p, start, n)==0) c++; p=strchr(p, '\n'); if (p) p++; }
    return c;
}
// ---------------------------------------------------------------------------------------------
// static float field(const char *line, int k)
//   Test helper: the k-th comma field of a line as a number.
// ---------------------------------------------------------------------------------------------
static float field(const char *line, int k){
    for (int i=0;i<k;i++){ line=strchr(line, ','); if (!line) return -999; line++; }
    return atof(line);
}
// ---------------------------------------------------------------------------------------------
// static void dump(const char *name, const char *buf)
//   Test helper: writes captured firmware output to fw_out for the phone app and PC tuner
//   tests.
// ---------------------------------------------------------------------------------------------
static void dump(const char *name, const char *buf){      /* real firmware output for the Seesaw Tuner 2.0 test */
    char path[300]; const char *d=getenv("TUNER_DUMP"); FILE *f;
    if (!d) return;
    snprintf(path, sizeof path, "%s/%s", d, name);
    f=fopen(path, "w"); if (f){ fputs(buf, f); fclose(f); }
}
// ---------------------------------------------------------------------------------------------
// static void cap_on(void)
//   Test helper: starts a fresh capture of everything the firmware sends to the PC.
// ---------------------------------------------------------------------------------------------
static void cap_on(void){ pc_cap_n=0; pc_cap[0]=0; pc_capture=1; }
// ---------------------------------------------------------------------------------------------
// static void start(void)
//   Test helper: the stand-in registers say the IMU answers, SW1 is up and the 4 ms interrupt
//   is on.
// ---------------------------------------------------------------------------------------------
static void start(void){ SPI1STATbits.SPIRBF=1; PORTBbits.RB12=1; IEC0bits.T4IE=1; control_ready=1; cp0=1000; }

// ---------------------------------------------------------------------------------------------
// static Rig seesaw(float lean)
//   The simulated seesaw v2 print: I 0.009, 0.40 kg, center of mass 2.4 mm under the axle,
//   bearing friction, 40 ms motor lag, T 1500 (lean = a heavy arm).
// ---------------------------------------------------------------------------------------------
/* the seesaw v2 print. lean (m): the center of mass off the axle along the beam; + pushes the beam
   angle + (left arm up), so + = a heavy RIGHT arm. */
static Rig seesaw(float lean){
    Rig r={"seesaw v2 print", 0.009f, 0.40f, 0.0024f, lean, 0.004f, 0.002f, 0.040f, 0.3f, 1500,
           {0,1,1,1,1}, 0.02f, 0.015f, 0.35f, 0.045f, 0.004f};
    return r;
}

static float worst_os, worst_err;
static int any_kill;
// ---------------------------------------------------------------------------------------------
// static void steps(const char *label)
//   Test helper: step tests +5, +10, +15 and -10 deg; keeps the worst overshoot and steady
//   error (never tighter than 0.2 deg).
// ---------------------------------------------------------------------------------------------
static void steps(const char *label){                       /* 4 step tests: worst overshoot / error */
    float tos[4]={5,10,15,-10};
    worst_os=0; worst_err=0; any_kill=0;
    printf("   %-22s", label);
    for (int i=0;i<4;i++){
        StepM m=step_test(1, 0, tos[i], 3000);
        printf(" [%+.0f: os %.1f%% err %+.1f%%]", tos[i], m.os, m.err);
        /* scored in % of the step, but never tighter than 0.2 deg (the IMU noise and the bearings'
           stick-slip wobble about that much anyway): the same rule as the drone's dowel test */
        float fl=0.2f/fabsf(tos[i])*100, os=m.os, er=fabsf(m.err);
        os=(os<=fl*1.5f) ? 0 : os; er=(er<=fl) ? 0 : er;
        if (os>worst_os) worst_os=os;
        if (er>worst_err) worst_err=er;
        if (!m.ok){ any_kill=1; printf(" (stopped: off_reason %d)", off_reason); }
    }
    printf("\n");
}

/* AT then FT, from rest. Returns 1 if both finished without a failure. */
static float at_kp, at_ki, at_kd, at_ff;
// ---------------------------------------------------------------------------------------------
// static int tune(Rig r, int seed, float start_deg)
//   Test helper: from K,0,0,0, AUTO-TUNE (rule 2) then FINE-TUNE (10 deg, 16 trials) on the
//   simulated seesaw; 1 if both finish.
// ---------------------------------------------------------------------------------------------
static int tune(Rig r, int seed, float start_deg){
    rng=seed;
    sim_reset(r, DOWEL_ROLL, start_deg, 0);
    tuner_command("B,1500"); tuner_command("S,0"); tuner_command("F,0");
    tuner_command("KG,0,0"); tuner_command("K,0,0,0");
    if (!run_at(2)) return 0;
    at_kp=Kp_roll; at_ki=Ki_roll; at_kd=Kd_roll; at_ff=ff_roll;
    sim_reset(r, DOWEL_ROLL, 0, 0);
    cap_on();
    int ok=run_ft(10, 16);
    pc_capture=0;
    return ok;
}

// ---------------------------------------------------------------------------------------------
// int main(void)
//   Host test program: runs the firmware code on the PC with stand-in registers and prints
//   PASS/FAIL for each check.
// ---------------------------------------------------------------------------------------------
int main(void){
    const char *l;
    start();
    Rig ss=seesaw(0.0f);

    printf("--- seesaw build: one axis, two motors ---\n");
    CHECK(axis_mode==1, "power-up: A = 1 (ROLL = the beam angle), not the drone's PITCH");
    cap_on(); tuner_command("A,2"); pc_capture=0;
    CHECK(axis_mode==1 && find_line(pc_cap, "AXIS,1,ROLL"), "A,2 refused: the seesaw stays on the beam angle (AXIS,1,ROLL)");
    cap_on(); tuner_command("?"); pc_capture=0;
    CHECK(strstr(pc_cap, "SEESAW") && strstr(pc_cap, "AUTO-TUNE") && strstr(pc_cap, "FINE-TUNE"), "help (?) is the seesaw's: AT and FT listed");

    rng=1; sim_reset(ss, DOWEL_ROLL, 0, 0);
    tuner_command("B,1500"); tuner_command("K,0,0,0"); tuner_command("S,0"); tuner_command("F,0");
    arm(); tuner_command("G"); run_loops(2000);                    /* 8 s: soft start up to T */
    printf("   K,0,0,0 hold: ESC1 %.0f ESC2 %.0f ESC3 %.0f ESC4 %.0f us\n", motor_us[1], motor_us[2], motor_us[3], motor_us[4]);
    CHECK(fabsf(motor_us[1]-1500)<1 && fabsf(motor_us[2]-1500)<1, "mixer, no PID: ESC 1 = ESC 2 = T (1500 us)");
    CHECK(motor_us[3]==1000 && motor_us[4]==1000, "ESC 3 and ESC 4 (pins 21, 19) stay at 1000 us");
    tuner_command("X"); off_reason=0;
    rng=2; sim_reset(ss, DOWEL_ROLL, -20, 0);                      /* left arm 20 deg DOWN */
    tuner_command("K,4,0,0"); arm(); tuner_command("U,1000"); tuner_command("G"); run_loops(300);
    printf("   left arm down, K,4: RC %+.0f us, ESC1 %.0f ESC2 %.0f, beam now %+.1f deg\n", roll_comp, motor_us[1], motor_us[2], ang_roll);
    CHECK(motor_us[1]>motor_us[2]+20 && fabsf((motor_us[1]-thr_now)+(motor_us[2]-thr_now))<2,
          "left arm down: ESC 1 (left) = T + RC above ESC 2 (right) = T - RC");
    tuner_command("X"); off_reason=0; tuner_command("U,100");

    printf("--- commands: limits, manual, live +/-, sequences ---\n");
    tuner_command("S,40");  CHECK(sp_roll==25.0f, "S,40 -> target 25 deg (posts at 30)");
    tuner_command("S,-90"); CHECK(sp_roll==-25.0f, "S,-90 -> target -25 deg");
    tuner_command("S,0");
    arm(); tuner_command("U,1000"); tuner_command("M,1200,1300"); run_loops(150);
    CHECK(motor_us[1]==1200 && motor_us[2]==1300 && motor_us[3]==1000 && motor_us[4]==1000, "M,left,right: ESC 1 1200, ESC 2 1300, ESC 3 / 4 off");
    tuner_command("M,1250"); run_loops(150);
    CHECK(motor_us[1]==1250 && motor_us[2]==1250 && motor_us[3]==1000, "M,t: both arms the same, ESC 3 / 4 off");
    tuner_command("X"); off_reason=0; tuner_command("U,100");
    cap_on(); tuner_command("O,10,-10"); pc_capture=0;
    CHECK(motor_adj[1]==10 && motor_adj[2]==-10 && motor_adj[3]==0 && find_line(pc_cap, "OFFS"), "O,left,right: live +/- on ESC 1 and ESC 2");
    tuner_command("O,0,0");

    tuner_command("K,3,1.5,0.6"); tuner_command("SF,0.15");
    rng=3; sim_reset(ss, DOWEL_ROLL, 0, 0);
    arm(); cap_on(); tuner_command("Q,2000,0,15,-15,10,0");
    int loops=0; while (!data_complete && loops<20000){ if (loops%25==0) control_heartbeat(2); tick(); loops++; }
    float at_end[4]={0,0,0,0}, sp_at[4]={0,0,0,0};
    if (data_complete) for (int j=0;j<4;j++){ int k=50+(j+1)*500-1; at_end[j]=data_roll[k]; sp_at[j]=data_sp_roll[k]; }
    int nsamp=run_total;
    while (data_complete) tuner_send_run();
    pc_capture=0;
    printf("   Q,2000,0,15,-15,10,0: %d samples; end of each step: %+.1f/%+.1f %+.1f/%+.1f %+.1f/%+.1f %+.1f/%+.1f (beam/target)\n",
           nsamp, at_end[0], sp_at[0], at_end[1], sp_at[1], at_end[2], sp_at[2], at_end[3], sp_at[3]);
    CHECK(nsamp==50+4*500 && sp_at[0]==15 && sp_at[1]==-15 && sp_at[2]==10 && sp_at[3]==0, "Q: one recording, target steps 0 > 15 > -15 > 10 > 0 every 2 s");
    CHECK(fabsf(at_end[0]-15)<1.5f && fabsf(at_end[1]+15)<1.5f && fabsf(at_end[2]-10)<1.5f && fabsf(at_end[3])<1.5f, "Q: the beam follows each step (within 1.5 deg after 2 s)");
    l=find_line(pc_cap, "RUN_BEGIN");
    CHECK(l && count_lines(pc_cap, "D,")==nsamp && find_line(pc_cap, "RUN_END"), "Q: sent like a step test (RUN_BEGIN, a D line per sample, RUN_END)");
    dump("seesaw_q.txt", pc_cap);
    cap_on(); tuner_command("Q,9000,0,20,-20,20,0"); pc_capture=0;
    CHECK(run_total==50+4*1250 && find_line(pc_cap, "Sequence started: +0.0 > +20.0 > -20.0 > +20.0 > +0.0 deg, 5000 ms each"), "Q: 9 s steps cut to 5 s (20 s in all fits the recording)");
    tuner_command("X"); off_reason=0; while (data_complete) tuner_send_run(); run_loops(5);
    arm(); cap_on(); tuner_command("Q,1000,0,40"); pc_capture=0;
    CHECK(find_line(pc_cap, "Sequence started: +0.0 > +25.0 deg"), "Q: an angle past 25 deg is cut to 25");
    tuner_command("X"); off_reason=0; while (data_complete) tuner_send_run(); run_loops(5);

    rng=4; sim_reset(ss, DOWEL_ROLL, 0, 0);
    arm(); cap_on(); tuner_command("R,0,10,3000");
    loops=0; while (!data_complete && loops<20000){ if (loops%25==0) control_heartbeat(2); tick(); loops++; }
    while (data_complete) tuner_send_run();
    pc_capture=0;
    l=find_line(pc_cap, "D,");
    CHECK(l && count_fields(l)>=11 && fabsf(field(l,4)-motor_us[1])<600 && field(l,4)>1000 && field(l,8)>1000,
          "step test D lines: ESC 1 and ESC 2 pulses where the drone sends its pair averages");
    dump("seesaw_step.txt", pc_cap);
    tuner_command("X"); off_reason=0; tuner_command("SF,0.12");     /* back to the default smoothing */

    printf("--- AUTO-TUNE then FINE TUNE on the seesaw (from K,0,0,0, beam resting on a post) ---\n");
    int ok=tune(ss, 12345, -30);
    CHECK(ok, "AT then FT both finish without a failure");
    printf("   AT  Kp %.3f Ki %.3f Kd %.3f lean %+.1f us  ->  FT  Kp %.3f Ki %.3f Kd %.3f lean %+.1f us pull %.1f us\n",
           at_kp, at_ki, at_kd, at_ff, Kp_roll, Ki_roll, Kd_roll, ff_roll, kg_roll);
    CHECK(at_kp>0 && at_ki>0 && at_kd>0, "the auto-tune set all three gains on the seesaw");
    l=find_line(pc_cap, "FTDONE,");
    CHECK(l && count_fields(l)==16 && (int)field(l,1)==1 && fabsf(field(l,3)-Kp_roll)<0.001f, "FTDONE,1,...: 16 fields, the gains really left on the seesaw");
    CHECK(l && fabsf(field(l,8))<=2.0f, "FTDONE: steady error inside +/-2 %");
    CHECK(count_lines(pc_cap, "FTT,")>=6 && find_line(pc_cap, "AR,") && find_line(pc_cap, "FF,") && find_line(pc_cap, "KG,"),
          "FTT trial lines, then AR / FF / KG so the PC shows the new values");
    CHECK(find_line(pc_cap, "RUN_BEGIN") && count_lines(pc_cap, "D,")>=2000 && find_line(pc_cap, "RUN_END"), "the last check trial goes to the PC as a recording");
    CHECK(!find_line(pc_cap, "FTWARN"), "bearings measured free (no FTWARN)");
    dump("seesaw_ft.txt", pc_cap);
    rng=77; sim_reset(ss, DOWEL_ROLL, 0, 0);
    steps("after AT + FT:");
    CHECK(!any_kill && worst_os<=3.0f && worst_err<=2.0f, "step tests after FT: overshoot <= 3 %, steady error inside +/-2 %");
    float kp1=Kp_roll, ki1=Ki_roll, kd1=Kd_roll;

    printf("--- the auto-tune's output, as the PC sees it ---\n");
    rng=5; sim_reset(ss, DOWEL_ROLL, 0, 0);
    tuner_command("K,0,0,0"); tuner_command("F,0"); tuner_command("KG,0,0"); tuner_command("S,0");
    cap_on(); ok=run_at(2); pc_capture=0;
    CHECK(ok && find_line(pc_cap, "ATRES,") && count_lines(pc_cap, "ATG,")==3 && find_line(pc_cap, "AR,") && find_line(pc_cap, "FF,"),
          "AT reply lines: ATRES, ATG x 3 (soft / normal / firm), AR (gains set), FF (lean offset)");
    CHECK(find_line(pc_cap, "RUN_BEGIN") && find_line(pc_cap, "RUN_END"), "the auto-tune's swings go to the PC as a recording");
    dump("seesaw_at.txt", pc_cap);

    printf("--- a HEAVY RIGHT ARM (center of mass 8 mm toward the right) ---\n");
    Rig heavy=seesaw(0.008f);
    ok=tune(heavy, 999, 0);
    printf("   AT lean %+.1f us -> FT  Kp %.3f Ki %.3f Kd %.3f lean %+.1f us\n", at_ff, Kp_roll, Ki_roll, Kd_roll, ff_roll);
    CHECK(ok && at_ff<-3, "AT learns the heavy side as a lean offset (- = helps the right arm up)");
    rng=78; sim_reset(heavy, DOWEL_ROLL, 0, 0);
    steps("heavy right, AT + FT:");
    CHECK(!any_kill && worst_os<=3.0f && worst_err<=2.0f, "heavy right arm after FT: overshoot <= 3 %, error inside +/-2 %");
    { char c[64]; sprintf(c, "K,%g,%g,%g", kp1, ki1, kd1); tuner_command(c); tuner_command("F,0"); }

    printf("--- fine-tune limits on the seesaw ---\n");
    tuner_command("S,15"); arm(); cap_on(); tuner_command("FT,20"); pc_capture=0;
    CHECK(ft_amp==10.0f && find_line(pc_cap, "FT started on ROLL: steps of 10 deg"), "FT,20 with the target at 15: steps cut to 10 deg (15 + 10 = 25, off the posts)");
    tuner_command("FTX"); run_loops(5); while (data_complete) tuner_send_run(); tuner_command("X"); off_reason=0; tuner_command("S,0");
    tuner_command("K,0,0,0"); arm(); cap_on(); tuner_command("FT"); pc_capture=0;
    CHECK(find_line(pc_cap, "FTFAIL,13"), "FT with Kp = 0: refused (run AT first)");
    tuner_command("X"); off_reason=0;
    { char c[64]; sprintf(c, "K,%g,%g,%g", kp1, ki1, kd1); tuner_command(c); }

    printf("--- safety ---\n");
    CHECK(strstr(autotune_fail_text(AT_FAIL_ANGLE), "35 deg") && strstr(finetune_fail_text(FT_FAIL_STOPPED), "35 deg"),
          "seesaw: the auto-tune stops 35 deg from its target (was 25); messages say 35");
    rng=6; sim_reset(ss, FREE, 45, 0); tick();                      /* (the free model has no posts) */
    CHECK(control_arm(2)==0, "beam at 45 deg: ARM refused");
    sim_reset(ss, FREE, 37, 0); tick();
    CHECK(control_arm(2)==0, "beam at 37 deg (past the 35 deg cutoff): ARM refused");
    sim_reset(ss, FREE, 30, 0); imu_sign=-1; tick();
    arm(); tuner_command("U,1000"); tuner_command("G");
    loops=0; while (off_reason==0 && loops<2000){ if (loops%25==0) control_heartbeat(2); tick(); loops++; }
    printf("   IMU backwards, no posts: off after %.2f s, off_reason %d, beam %+.0f deg\n", loops*0.004, off_reason, th_r*57.29578);
    CHECK(off_reason==OFF_TIP && motor_us[1]==1000 && motor_us[2]==1000, "past 35 deg: motors off (OFF_TIP)");
    printf("   (cut off at %.1f deg)\n", fabsf(ang_roll));
    CHECK(fabsf(ang_roll)>35.0f && fabsf(ang_roll)<37.0f, "the cutoff is at 35 deg (it stopped just past 35)");
    off_reason=0; imu_sign=1; tuner_command("U,100");
    rng=7; sim_reset(ss, DOWEL_ROLL, 0, 0); imu_sign=-1;
    arm(); tuner_command("G");
    loops=0; while (off_reason==0 && loops<5000){ if (loops%25==0) control_heartbeat(2); tick(); loops++; }
    printf("   IMU backwards on the posts: off after %.1f s, off_reason %d, beam %+.0f deg, motors %.0f %.0f\n",
           loops*0.004, off_reason, th_r*57.29578, motor_us[1], motor_us[2]);
    CHECK(off_reason==OFF_POST && motor_us[1]==1000 && motor_us[2]==1000, "IMU backwards: pinned on a post 3 s -> motors off (OFF_POST)");
    off_reason=0; imu_sign=1;
    rng=8; sim_reset(ss, DOWEL_ROLL, 0, 0);
    arm(); tuner_command("G"); run_loops(3000);
    CHECK(off_reason==0 && motor_mode==1 && fabsf(ang_roll)<1.5f, "right IMU direction: holds level for 12 s, no false stop");
    tuner_command("X"); off_reason=0;

    if (fails==0) printf("all passed\n"); else printf("%d FAILED\n", fails);
    return fails!=0;
}
