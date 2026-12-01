/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.8_flight_ready/host_tests/tune_test.c
 *  What    : Host test (v3.5): fine tuner on simulated dowels (roll, pitch, a top-heavy drone,
 *            a sticky dowel), repeatability, stopping it, yaw auto-tune and fine-tune on the
 *            floor, then all three PIDs in simulated free flight; writes fw_out for the app /
 *            PC tuner tests.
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
 *  FUNCTIONS IN THIS FILE (each has a title block above it): count_fields(), find_line(),
 *    count_lines(), field(), dump(), steps(), free_steps(), start(), tune_axis(), main()
 * ============================================================================================ */

/* v3.5 host test: the FINE TUNER and the YAW tuner on simulated drones (sim_model.h), with the real
   4 ms loop, then the same gains in simulated free flight. Ethan DiMeo

   The rule the numbers are checked against: after FT the step test on the dowel stays inside the
   user's +/-2 % target (small overshoot, steady error under 2 %), the gains it leaves behind still
   fly (free flight, no dowel), the tuners stop cleanly on FTX / X / a big swing, and what goes to
   the PC and the phone has the fields the app and the tuner read. */
#include "p32xxxx.h"
#include "sim_harness.h"
#include "sim_model.h"

// ---------------------------------------------------------------------------------------------
// static int count_fields(const char *line)
//   Test helper: how many comma fields a line has.
// ---------------------------------------------------------------------------------------------
static int count_fields(const char *line){ int c=1; for (; *line && *line!='\n'; line++) if (*line==',') c++; return c; }
// ---------------------------------------------------------------------------------------------
// static const char *find_line(const char *buf, const char *start)
//   Test helper: the first captured line that starts with this text.
// ---------------------------------------------------------------------------------------------
static const char *find_line(const char *buf, const char *start){       /* first line that starts with it */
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
static float field(const char *line, int k){                            /* k-th comma field as a number */
    for (int i=0;i<k;i++){ line=strchr(line, ','); if (!line) return -999; line++; }
    return atof(line);
}
// ---------------------------------------------------------------------------------------------
// static void dump(const char *name, const char *buf)
//   Test helper: writes captured firmware output to fw_out for the phone app and PC tuner
//   tests.
// ---------------------------------------------------------------------------------------------
static void dump(const char *name, const char *buf){      /* real firmware output for the app / PC tuner tests */
    char path[300]; const char *d=getenv("TUNER_DUMP"); FILE *f;
    if (!d) return;
    snprintf(path, sizeof path, "%s/%s", d, name);
    f=fopen(path, "w"); if (f){ fputs(buf, f); fclose(f); }
}
static float worst_os, worst_err;
static int any_kill;
// ---------------------------------------------------------------------------------------------
// static void steps(int axis, const char *label)
//   Test helper: 4 step tests (5, 10, 15, -10 deg), worst overshoot and steady error (never
//   tighter than 0.2 deg).
// ---------------------------------------------------------------------------------------------
static void steps(int axis, const char *label){            /* 4 step tests, worst overshoot / error */
    float tos[4]={5,10,15,-10};
    worst_os=0; worst_err=0; any_kill=0;
    printf("   %-24s", label);
    for (int i=0;i<4;i++){
        if (rig_mode==FREE) sim_reset(R, FREE, 0, 0);     /* the hover model has no ground: start level and still */
        StepM m=step_test(axis, 0, tos[i], 3000);
        printf(" [%+.0f: os %.1f%% err %+.1f%%]", tos[i], m.os, m.err);
        /* scored in % of the step, but never tighter than 0.2 deg: 2 % of a 5 deg step is 0.1 deg,
           which is about what the IMU and the dowel's stick-slip wobble anyway */
        float fl=0.2f/fabsf(tos[i])*100, os=m.os, er=fabsf(m.err);
        os=(os<=fl*1.5f) ? 0 : os; er=(er<=fl) ? 0 : er;
        if (os>worst_os) worst_os=os;
        if (er>worst_err) worst_err=er;
        if (!m.ok){ any_kill=1; printf(" (stopped: off_reason %d, kill %d, roll %.1f pitch %.1f)", off_reason, kill_latched, ang_roll, ang_pitch); }
    }
    printf("\n");
}
// ---------------------------------------------------------------------------------------------
// static void free_steps(int axis, const char *label)
//   Test helper: the same step tests with no dowel (simulated free flight), the dowel pull off.
// ---------------------------------------------------------------------------------------------
static void free_steps(int axis, const char *label){       /* the same gains with no dowel */
    char kg[40]; float a=kg_roll, b=kg_pitch, ln=R.lean, fp=ff_pitch; int mode=rig_mode;
    tuner_command("KG,0,0"); rig_mode=FREE;
    if (axis==2){                   /* pitch alone: nothing holds roll, so no sideways weight on roll; */
        R.lean=0;                   /* and the hover model has no pitch lean, so the lean offset the    */
        ff_pitch=0;                 /* pitch dowel found (for ITS lean) would be a push that isn't needed */
    }
    steps(axis, label);
    R.lean=ln; rig_mode=mode; ff_pitch=fp; sprintf(kg, "KG,%g,%g", a, b); tuner_command(kg);
}
// ---------------------------------------------------------------------------------------------
// static void start(void)
//   Test helper: the stand-in registers the firmware needs to run (IMU ready, SW1 up, interrupt
//   on).
// ---------------------------------------------------------------------------------------------
static void start(void){ SPI1STATbits.SPIRBF=1; PORTBbits.RB12=1; IEC0bits.T4IE=1; control_ready=1; cp0=1000; }

/* AT then FT on one dowel axis. Returns 1 if both ran. */
static float at_kp, at_ki, at_kd;
// ---------------------------------------------------------------------------------------------
// static int tune_axis(Rig r, int axis, int seed)
//   Test helper: AT then FT on one dowel axis of a simulated drone, capturing the PC output.
// ---------------------------------------------------------------------------------------------
static int tune_axis(Rig r, int axis, int seed){
    int mode=(axis==1) ? DOWEL_ROLL : DOWEL_PITCH;
    rng=seed;
    sim_reset(r, mode, axis==1 ? 6 : 0, axis==2 ? 6 : 0);
    tuner_command("B,1560"); tuner_command(axis==1 ? "A,1" : "A,2"); tuner_command("S,0,0,0");
    tuner_command("F,0,0,0"); tuner_command("KG,0,0"); tuner_command(axis==1 ? "KR,0,0,0" : "KP,0,0,0");
    if (!run_at(2)) return 0;
    at_kp=(axis==1) ? Kp_roll : Kp_pitch; at_ki=(axis==1) ? Ki_roll : Ki_pitch; at_kd=(axis==1) ? Kd_roll : Kd_pitch;
    sim_reset(r, mode, 0, 0);
    pc_cap_n=0; pc_cap[0]=0; pc_capture=1;
    int ok=run_ft(10, 16);
    pc_capture=0;
    return ok;
}

// ---------------------------------------------------------------------------------------------
// int main(void)
//   Program entry: board, IMU, ESCs, the relay pin (LOW first) and Bluefruit set up, then every
//   pass: PC and phone command lines, the fine tuner's scoring and reports, status; the three
//   PIDs, the auto-tune and the fine tuner's trials run in Timer4. v3.6: the motor-power relay
//   is back (ARM closes it, every stop opens it). v3.7: yaw on the floor without tipping. v3.8:
//   changing the throttle in flight keeps the integrals.
// ---------------------------------------------------------------------------------------------
int main(void){
    start();
    Rig base=base_rig();
    const char *l;

    /* ---------- 1. ROLL on the dowel: the base drone ---------- */
    printf("--- fine-tune ROLL on the dowel (base drone), then the same gains in free flight ---\n");
    int ok=tune_axis(base, 1, 12345);
    CHECK(ok, "AT then FT on roll finish without a failure");
    printf("   AT  Kp %.3f Ki %.3f Kd %.3f  ->  FT  Kp %.3f Ki %.3f Kd %.3f   lean %.1f us  pull %.1f us\n",
           at_kp, at_ki, at_kd, Kp_roll, Ki_roll, Kd_roll, ff_roll, kg_roll);
    l=find_line(pc_cap, "FTDONE,");
    CHECK(l && count_fields(l)==16, "FTDONE line: 16 fields (axis,pass,kp,ki,kd,os,ts,ess,hold,os spread,ts spread,lean,trials,kept,friction)");
    CHECK(l && (int)field(l,1)==1 && fabsf(field(l,3)-Kp_roll)<0.001f, "FTDONE: axis 1 and the gains really left on the drone");
    CHECK(l && fabsf(field(l,8))<=2.0f, "FTDONE: check trials' steady error inside +/-2 %");
    CHECK(l && field(l,10)<=3.0f, "FTDONE: check trials repeat (overshoot spread <= 3 %)");
    CHECK(l && field(l,15)<3.0f && !find_line(pc_cap, "FTWARN"), "dowel friction measured low -> no FTWARN");
    l=find_line(pc_cap, "FTT,");
    CHECK(l && count_fields(l)==12, "FTT trial line: 12 fields (trial,kind,kp,ki,kd,os,ts,ess,hold,J,what)");
    CHECK(count_lines(pc_cap, "FTT,")>=6 && count_lines(pc_cap, "FTT,")<=16+2+8, "trial count inside the limit (+2 checks, + re-checks)");
    CHECK(find_line(pc_cap, "AR,") && find_line(pc_cap, "FF,") && find_line(pc_cap, "KG,"), "after FTDONE: AR, FF and KG replies so the apps show the new values");
    CHECK(find_line(pc_cap, "RUN_BEGIN") && find_line(pc_cap, "RUN_END") && count_lines(pc_cap, "D,")>=2000,
          "the last check trial goes to the PC as a recording (RUN_BEGIN, D lines, RUN_END)");
    CHECK(Kp_roll<=2.0f*at_kp+1e-3f && Kd_roll<=2.0f*at_kd+1e-3f && Ki_roll<=3.0f*at_ki+1e-3f
          && Kd_roll/Kp_roll>=0.9f*at_kd/at_kp-1e-3f, "gains inside the limits (Kp, Kd <= 2x, Ki <= 3x, Kd/Kp >= 0.9x start)");
    CHECK(kg_roll>0, "dowel pull learned with the right sign (center of mass below the dowel: +)");
    dump("pc_ft_roll.txt", pc_cap);
    steps(1, "after FT on the dowel:");
    CHECK(!any_kill && worst_os<=3.0f && worst_err<=2.0f, "dowel step tests after FT: overshoot <= 3 %, steady error inside +/-2 %");
    free_steps(1, "same gains, free flight:");
    CHECK(!any_kill && worst_os<=8.0f && worst_err<=2.0f, "free flight with the FT gains: no kill, overshoot <= 8 %, error inside +/-2 %");
    float kp1=Kp_roll, ki1=Ki_roll, kd1=Kd_roll, fr1=ff_roll, kgr=kg_roll;

    /* ---------- 2. repeatability: the same drone, different noise ---------- */
    printf("--- repeatability: the same AT + FT twice more, different gyro noise ---\n");
    float kps[3]={kp1,0,0}, kis[3]={ki1,0,0}, kds[3]={kd1,0,0}, oss[3]={0,0,0};
    for (int k=1;k<3;k++){
        tune_axis(base, 1, 777*k+1);
        kps[k]=Kp_roll; kis[k]=Ki_roll; kds[k]=Kd_roll;
        printf("   run %d: Kp %.3f Ki %.3f Kd %.3f\n", k+1, Kp_roll, Ki_roll, Kd_roll);
    }
    for (int k=0;k<3;k++){                      /* each set of gains on the dowel, the same test */
        char c[64]; sprintf(c, "KR,%g,%g,%g", kps[k], kis[k], kds[k]); tuner_command(c);
        sim_reset(base, DOWEL_ROLL, 0, 0); rng=4242;
        StepM m=step_test(1, 0, 10, 3000); oss[k]=m.os + fabsf(m.err);
    }
    float lo=1e9f, hi=0; for (int k=0;k<3;k++){ if (oss[k]<lo) lo=oss[k]; if (oss[k]>hi) hi=oss[k]; }
    printf("   10 deg step with each set: overshoot + |error| = %.2f / %.2f / %.2f %%\n", oss[0], oss[1], oss[2]);
    CHECK(hi<=3.0f && hi-lo<=2.0f, "three tunes behave the same (each <= 3 %, within 2 % of each other)");
    { char c[64]; sprintf(c, "KR,%g,%g,%g", kp1, ki1, kd1); tuner_command(c); sprintf(c, "F,%g,0,0", fr1); tuner_command(c);
      sprintf(c, "KG,%g,0", kgr); tuner_command(c); }

    /* ---------- 3. PITCH on the dowel ---------- */
    printf("--- fine-tune PITCH on the dowel ---\n");
    Rig rp=base; rp.I_cm=0.016f;                 /* pitch: a little more inertia (battery along the frame) */
    ok=tune_axis(rp, 2, 999);
    CHECK(ok, "AT then FT on pitch finish without a failure");
    printf("   FT  Kp %.3f Ki %.3f Kd %.3f   lean %.1f us  pull %.1f us\n", Kp_pitch, Ki_pitch, Kd_pitch, ff_pitch, kg_pitch);
    l=find_line(pc_cap, "AP,");
    CHECK(l && find_line(pc_cap, "FTDONE,2,"), "pitch: FTDONE axis 2 and an AP reply");
    steps(2, "after FT on the dowel:");
    CHECK(!any_kill && worst_os<=3.0f && worst_err<=2.0f, "pitch dowel steps after FT: overshoot <= 3 %, error inside +/-2 %");
    free_steps(2, "same gains, free flight:");
    CHECK(!any_kill && worst_os<=8.0f, "pitch free flight with the FT gains: no kill, overshoot <= 8 %");
    float kp2=Kp_pitch, ki2=Ki_pitch, kd2=Kd_pitch, fp2=ff_pitch;

    /* ---------- 4. a lighter, faster drone, top-heavy on the dowel ---------- */
    printf("--- a different drone: lighter, faster motors, center of mass above the dowel ---\n");
    Rig u=base; u.I_cm=0.007f; u.tau_m=0.04f; u.h=-0.003f;
    ok=tune_axis(u, 1, 31337);
    CHECK(ok, "AT then FT finish on the top-heavy drone");
    CHECK(kg_roll<0, "dowel pull learned negative (center of mass above the dowel pulls it over)");
    steps(1, "after FT on the dowel:");
    CHECK(!any_kill && worst_os<=3.0f && worst_err<=2.0f, "dowel steps after FT: overshoot <= 3 %, error inside +/-2 %");
    free_steps(1, "same gains, free flight:");
    CHECK(!any_kill && worst_os<=8.0f, "free flight: no kill, overshoot <= 8 %");

    /* ---------- 5. a sticky dowel: it must say so ---------- */
    printf("--- a very sticky dowel (3 x the friction) ---\n");
    Rig st=u; st.I_cm=0.004f; st.tau_m=0.08f; st.h=-0.006f; st.fric=0.030f;
    tune_axis(st, 1, 5);
    l=find_line(pc_cap, "FTDONE,");
    printf("   friction measured %.1f us\n", l ? field(l,15) : -1);
    dump("pc_ft_sticky.txt", pc_cap);
    CHECK(l && field(l,15)>3.0f && find_line(pc_cap, "FTWARN,"), "high dowel friction measured and FTWARN sent (free the dowel / fly tethered first)");
    run_loops(5);
    printf("   motor_mode %d, motors %.0f %.0f %.0f %.0f us\n", motor_mode, motor_us[1], motor_us[2], motor_us[3], motor_us[4]);
    CHECK(motor_mode==0 && motor_us[1]<=1000 && motor_us[4]<=1000, "motors off after it");

    /* ---------- 6. stopping it ---------- */
    printf("--- stopping a fine-tune ---\n");
    { char c[64]; sprintf(c, "KR,%g,%g,%g", kp1, ki1, kd1); tuner_command(c); }
    sim_reset(base, DOWEL_ROLL, 0, 0); tuner_command("A,1");
    pc_cap_n=0; pc_cap[0]=0; pc_capture=1;
    arm(); tuner_command("FT,10,16"); run_loops(4200);            /* ~17 s: a change is being tried */
    float kp_try=Kp_roll;
    CHECK(ft_state!=0 && LATKbits.LATK4==1, "v3.6 relay: closed (RK4 high) the whole time the fine-tune's trials run");
    tuner_command("FTX"); run_loops(10);
    CHECK(ft_state==0 && motor_mode==0 && motor_us[1]<=1000, "FTX: fine-tune over, motors off at once");
    CHECK(LATKbits.LATK4==1 && kill_latched==0, "v3.6 relay: FTX ends it like any run (motors 1000 us, still armed, relay closed); KILL opens it");
    CHECK(find_line(pc_cap, "FTDONE,1,0,") && fabsf(Kp_roll-kp1)<1e-4f && fabsf(Ki_roll-ki1)<1e-4f && fabsf(Kd_roll-kd1)<1e-4f,
          "FTX: FTDONE sent, the best gains (here: the start) are back, not the one being tried");
    printf("   (was trying Kp %.3f when stopped)\n", kp_try);
    pc_cap_n=0; pc_cap[0]=0;
    arm(); tuner_command("FT,10,16"); run_loops(3000);
    tuner_command("X"); run_loops(10);
    CHECK(ft_state==0 && motor_mode==0 && find_line(pc_cap, "FTFAIL,1"), "X during a fine-tune: motors off, FTFAIL 1 (stopped)");
    CHECK(LATKbits.LATK4==0, "v3.6 relay: X during a fine-tune opens it");
    CHECK(fabsf(Kp_roll-kp1)<1e-4f && fabsf(Kd_roll-kd1)<1e-4f, "X: the best gains are back");
    pc_cap_n=0; pc_cap[0]=0;
    { char c[64]; sprintf(c, "KR,%g,%g,%g", 3.2f*kp1, ki1, 0.25f*kd1); tuner_command(c); }   /* gains that swing */
    sim_reset(base, DOWEL_ROLL, 0, 0); rig_mode=FREE;                                         /* ... with no dowel to hide it */
    arm(); tuner_command("FT,10,16");
    { int n=0; while ((ft_state!=0 || ft_done) && n<100000){ if (n%25==0) control_heartbeat(2); tick(); service(); n++; } }
    CHECK(motor_mode==0 && (find_line(pc_cap, "FTFAIL,2") || find_line(pc_cap, "FTFAIL,1")),
          "gains that swing too far: the fine-tune stops itself (FTFAIL 2, or the 60 deg kill), motors off");
    CHECK(fabsf(Kp_roll-3.2f*kp1)<1e-3f, "... and leaves the start gains, never a worse set");
    rig_mode=DOWEL_ROLL;
    { char c[64]; sprintf(c, "KR,%g,%g,%g", kp1, ki1, kd1); tuner_command(c); }
    pc_cap_n=0; pc_cap[0]=0;
    tuner_command("X"); off_reason=0; tuner_command("FT,10,16");
    CHECK(ft_state==0 && motor_mode==0, "FT while disarmed: refused, motors stay off");
    arm(); tuner_command("A,3"); tuner_command("FT,10,16");
    CHECK(ft_state==0 && find_line(pc_cap, "FTFAIL,10"), "FT on A,3 (BOTH): refused with FTFAIL 10");
    tuner_command("A,1");

    /* ---------- 7. YAW on the ground ---------- */
    printf("--- YAW: auto-tune and fine-tune sitting on the floor, throttle just under liftoff ---\n");
    Rig ry=base; ry.st[1]=0.97f;                    /* one motor a little weak: a steady twist to fight */
    { char c[64]; sprintf(c, "KR,%g,%g,%g", kp1, ki1, kd1); tuner_command(c); sprintf(c, "KP,%g,%g,%g", kp2, ki2, kd2); tuner_command(c); }
    { char c[64]; sprintf(c, "F,%g,%g,0", fr1, fp2); tuner_command(c); }   /* the dowel's lean offsets stay on */
    tuner_command("KG,0,0"); tuner_command("KY,0,0,0");
    sim_reset(ry, GROUND, 0, 0); rng=2026;
    tuner_command("B,1565"); tuner_command("A,4"); tuner_command("SY,0");
    pc_cap_n=0; pc_cap[0]=0; pc_capture=1;
    {   /* v3.7: the floor model can TIP now (sim_model.h). Watch the tilt and the total thrust. */
        int loops=0; float tilt=0; double base=4*8.0*0.565*0.565, most=0;
        arm(); tuner_command("AT,2");
        while ((at_state!=0 || at_done) && loops<20000){ if (loops%25==0) control_heartbeat(2); tick(); service(); loops++;
            if (fabsf(ang_roll)>tilt) tilt=fabsf(ang_roll); if (fabsf(ang_pitch)>tilt) tilt=fabsf(ang_pitch);
            if (ramp_done()){ double tot=0; for (int k=1;k<=4;k++) tot+=thrust_cmd(k); if (tot>most) most=tot; } }
        ok=at_fail==0 && at_valid;
        printf("   yaw auto-tune on the floor: worst tilt %.1f deg, most thrust %.0f %% of the thrust at B (weight = %.0f %%)\n",
               tilt, 100*most/base, 100*R.mass*9.81/base);
        CHECK(tilt<=5.0f, "v3.7: yaw auto-tune on the floor near liftoff: roll / pitch hold it level (tilt <= 5 deg, it never tips)");
        CHECK(most<=1.03*base, "v3.7: the yaw push doesn't add lift (total thrust within 3 % of the thrust at B)");
    }
    pc_capture=0;
    CHECK(ok && Kp_yaw>0 && Kd_yaw>0, "yaw auto-tune on the floor sets gains");
    CHECK(find_line(pc_cap, "AY,"), "yaw auto-tune: AY reply");
    printf("   AT  Kp %.2f Ki %.2f Kd %.2f\n", Kp_yaw, Ki_yaw, Kd_yaw);
    float aky=Kp_yaw, akd=Kd_yaw;
    sim_reset(ry, GROUND, 0, 0);
    pc_cap_n=0; pc_cap[0]=0; pc_capture=1;
    tuner_set_ble_output(1); phone_dump=1; ble_cap_n=0; ble_cap[0]=0;
    arm(); tuner_command("FT,45,16");
    tuner_set_ble_output(0);
    { int n=0; while ((ft_state!=0 || ft_done || data_complete) && n<300000){ if (n%25==0) control_heartbeat(2); tick(); service(); n++; } }
    phone_dump=0; pc_capture=0;
    dump("phone_ft_yaw.txt", ble_cap);
    CHECK(ft_fail==0 && find_line(ble_cap, "FTDONE,4,"), "yaw fine-tune finishes, FTDONE axis 4 goes to the phone that started it");
    CHECK(find_line(ble_cap, "AY,") && Kp_yaw<=2.0f*aky+1e-3f && Kd_yaw<=2.0f*akd+1e-3f, "yaw: AY reply, gains inside the limits");
    CHECK(fabsf(ff_yaw)<1e-6f, "yaw offset FY not learned on the floor (the grip isn't the drone's own twist)");
    l=find_line(ble_cap, "RUN_BEGIN,");
    CHECK(l && (int)field(l,10)==4 && (int)field(l,14)==3 && (int)field(l,15)==2,
          "phone recording: RUN_BEGIN axis 4, every 3rd sample, kind 2 (fine-tune)");
    CHECK(l && find_line(ble_cap, "RD,") && find_line(ble_cap, "RUN_END"), "phone recording: RD lines and RUN_END");
    printf("   FT  Kp %.2f Ki %.2f Kd %.2f\n", Kp_yaw, Ki_yaw, Kd_yaw);
    {
        float tos[3]={45,-45,90}; float wo=0, we=0; int k=0;
        printf("   floor turns:");
        for (int i=0;i<3;i++){ sim_reset(ry, GROUND, 0, 0); StepM m=step_test(4, 0, tos[i], 4000);
            printf(" [%+.0f: os %.1f%% err %+.1f%%]", tos[i], m.os, m.err); if (m.os>wo) wo=m.os; if (fabsf(m.err)>we) we=fabsf(m.err); if (!m.ok) k=1; }
        printf("\n");
        CHECK(!k && wo<=8.0f && we<=2.0f, "turns on the floor after FT: overshoot <= 8 % (the 90 deg turn runs YC into its 200 us limit), error inside +/-2 %");
    }

    /* ---------- 7b. a backwards yaw (props swapped): the spin guard must stop it and open the relay ---------- */
    {
        Rig bad=ry; bad.kq=-ry.kq;                  /* the yaw push twists it the wrong way */
        sim_reset(bad, GROUND, 0, 0); tuner_command("B,1560"); tuner_command("A,4"); tuner_command("SY,0");
        tuner_command("F,0,0,0");
        arm(); tuner_command("SY,20"); tuner_command("G");
        int n=0; while (!kill_latched && n<5000){ if (n%25==0) control_heartbeat(2); tick(); service(); n++; }
        printf("   backwards yaw: stopped after %.1f s, off_reason %d, yaw rate %.0f deg/s, YC %.0f, mode %d axis %d Kp %.2f\n",
               n*0.004f, off_reason, yaw_rate, yaw_comp, motor_mode, axis_mode, Kp_yaw);
        CHECK(kill_latched && off_reason==OFF_SPIN && LATKbits.LATK4==0 && motor_us[1]<=1000,
              "backwards yaw sign: spin guard stops it (OFF_SPIN), relay open, motors 1000 us");
        tuner_command("X"); tuner_command("SY,0"); off_reason=0;
    }

    /* ---------- 8. ALL THREE in free flight ---------- */
    printf("--- hover with roll + pitch + yaw (A,3), gusts, the tuned gains ---\n");
    tuner_command("B,1578");                         /* hover: 2.4 lb */
    { char c[64]; sprintf(c, "F,%g,%g,0", fr1, fp2); tuner_command(c); }     /* the lean offsets the dowel FTs learned */
    sim_reset(ry, FREE, 0, 0); gust_level=0.004; rng=99;
    tuner_command("A,3"); tuner_command("S,0,0,0");
    arm(); tuner_command("G");
    { int n=0; while (thr_now<throttle-0.5f && n<5000){ run_loops(1); n++; } }   /* the soft start: the integrals wait for it */
    run_loops(500);
    {
        float mr=0, mp=0, my=0;
        for (int i=0;i<2500;i++){ if (i%25==0) control_heartbeat(2); tick(); service();
            if (fabsf(ang_roll)>mr) mr=fabsf(ang_roll); if (fabsf(ang_pitch)>mp) mp=fabsf(ang_pitch); if (fabsf(ang_yaw)>my) my=fabsf(ang_yaw); }
        printf("   10 s hold: worst roll %.2f deg, pitch %.2f deg, heading %.2f deg\n", mr, mp, my);
        CHECK(motor_mode==1 && mr<=1.5f && mp<=1.5f && my<=3.0f, "level hover: roll and pitch within 1.5 deg, heading within 3 deg");
        tuner_command("SY,45");
        float peak=0; for (int i=0;i<1000;i++){ if (i%25==0) control_heartbeat(2); tick(); service(); if (ang_yaw>peak) peak=ang_yaw; }
        printf("   SY,45 in the air: peak %.1f deg, after 4 s %.1f deg, roll %.2f pitch %.2f\n", peak, ang_yaw, ang_roll, ang_pitch);
        CHECK(motor_mode==1 && peak<=45*1.10f && fabsf(ang_yaw-45)<=1.5f && fabsf(ang_roll)<=1.5f && fabsf(ang_pitch)<=1.5f,
              "turn to 45 deg in the air: overshoot <= 10 %, there within 1.5 deg, still level");
        /* v3.8: holding a height = nudging B. The integrals must not be cleared by it. */
        {
            int nudge[6]={5,5,-10,10,-5,-5}; float worst=0, er0=eint_roll, ep0=eint_pitch, ejump=0;
            for (int k=0;k<6;k++){
                char c[20]; sprintf(c, "B,%d", (int)throttle+nudge[k]); tuner_command(c);
                for (int i=0;i<500;i++){ if (i%25==0) control_heartbeat(2); tick(); service();
                    if (fabsf(ang_roll)>worst) worst=fabsf(ang_roll); if (fabsf(ang_pitch)>worst) worst=fabsf(ang_pitch);
                    if (fabsf(eint_roll-er0)>ejump) ejump=fabsf(eint_roll-er0); if (fabsf(eint_pitch-ep0)>ejump) ejump=fabsf(eint_pitch-ep0); }
            }
            printf("   6 throttle nudges (+/-5, +/-10 us): worst tilt %.2f deg, integrals moved at most %.2f deg s\n", worst, ejump);
            CHECK(motor_mode==1 && worst<=1.0f && ejump<1.0f,
                  "v3.8: throttle nudges in flight keep the integrals (no reset) and it stays level within 1 deg");
        }
    }
    tuner_command("X"); gust_level=0;
    /* a BOTH run with the yaw PID on: RY lines for the phone */
    sim_reset(ry, FREE, 0, 0); tuner_command("SY,0");
    ble_cap_n=0; ble_cap[0]=0; phone_dump=1;
    tuner_set_ble_output(1); arm(); tuner_command("R,0,5,2000"); tuner_set_ble_output(0);
    { int n=0; while ((run_state!=0 || data_complete) && n<20000){ if (n%25==0) control_heartbeat(2); tick(); service(); n++; } }
    phone_dump=0;
    dump("phone_both_yaw.txt", ble_cap);
    l=find_line(ble_cap, "RUN_BEGIN,");
    CHECK(l && count_fields(l)==17 && (int)field(l,16)==1 && find_line(ble_cap, "RY,"), "BOTH run with yaw on: RUN_BEGIN ends ,1 and RY heading lines follow");
    tuner_command("X");
    /* the same from the PC: D lines with all 4 motors, RC, PC and (3.5) heading, its target, YC */
    sim_reset(ry, FREE, 0, 0);
    pc_cap_n=0; pc_cap[0]=0; pc_capture=1;
    arm(); tuner_command("SY,10"); tuner_command("R,0,5,2000");
    { int n=0; while ((run_state!=0 || data_complete) && n<20000){ if (n%25==0) control_heartbeat(2); tick(); service(); n++; } }
    pc_capture=0;
    dump("pc_both_yaw.txt", pc_cap);
    l=find_line(pc_cap, "D,");
    CHECK(l && count_fields(l)==22, "PC data, ALL 3: D lines have 22 fields (... RC, PC, heading, heading target, YC)");
    tuner_command("X"); tuner_command("SY,0");

    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
