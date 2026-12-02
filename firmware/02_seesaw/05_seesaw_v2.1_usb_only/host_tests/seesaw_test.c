/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/05_seesaw_v2.1_usb_only/host_tests/seesaw_test.c
 *  What    : Host test: every seesaw command, the two-motor mixer, the 25 deg target limit, the
 *            40 deg cutoff, stuck-on-a-post, step tests and sequences (the recorded staircase),
 *            the PC dumps.
 *  Version : seesaw v2.1   |   Date: 2026-12-01
 *  Status  : Replaced the same day by v3.0 (the drone code on the seesaw, with auto-tune and
 *            fine-tune); same wiring. v2.0 with rig.h NO_BLE 1 (bluefruit.c becomes empty
 *            functions): the PIC32 + IMU run on the laptop's USB, the battery feeds both ESCs
 *            through a plug-in Y lead, and every command, the heartbeat and the data go over
 *            USB from the Seesaw Tuner 1.1. Host tests pass (98 checks; the Bluetooth driver
 *            test builds a NO_BLE 0 copy), the whole firmware links on the PC. setup/ has the
 *            setup sheet and the labeled pictures. Not yet built in MPLAB.
 *  Runs on : a PC (gcc), not the PIC32. Start it with host_tests/run_tests.sh
 * ---------------------------------------------------------------------------------------------
 *  FUNCTIONS IN THIS FILE (each has a title block above it): putsU2(), tick(), run_for(),
 *    arm_and_wait(), stop(), near(), us_of(), fields(), main()
 * ============================================================================================ */

/* Seesaw v2.0 host test: the commands, the two-motor mixer, the limits and the recorded runs
   (step test R and sequence Q), with the real 4 ms loop (control.c, tuner.c, motors.c, pid.c, imu.c).
   The stand-in IMU reads 0, so one filter update gives 0.98 x the previous angle: the test sets
   angle / 0.98 so the loop sees exactly the angle it wants (rates are 0, so D = 0). */
#include "p32xxxx.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "control.h"
#include "motors.h"
#include "imu.h"
#include "tuner.h"
void Controller(void);
extern int check_count;
extern volatile int run_total, run_count;
extern float data_sp_roll[], data_m1[], data_m2[];
static char last[220], prev[220]; static int nl=0; static char dump[700][220];
// ---------------------------------------------------------------------------------------------
// void putsU2(char *s)
//   Test stand-in for the UART: keeps the last two lines and the first 700 (the dumps).
// ---------------------------------------------------------------------------------------------
void putsU2(char *s){ strncpy(prev,last,219); strncpy(last,s,219); if(nl<700) strncpy(dump[nl++],s,219); }
static int fails=0;
#define CHECK(c,msg) do{ if(c) printf("PASS  %s\n",msg); else {printf("FAIL  %s\n",msg); fails++;} }while(0)
static float hold_roll=0, hold_pitch=0;
// ---------------------------------------------------------------------------------------------
// static void tick(void)
//   Test helper: moves the simulated clock 4 ms forward and runs the control interrupt once
//   with the chosen angles.
// ---------------------------------------------------------------------------------------------
static void tick(void){ cp0+=4u*60000u; check_count=0; roll=hold_roll/0.98f; pitch=hold_pitch/0.98f; Controller(); }
// ---------------------------------------------------------------------------------------------
// static void run_for(int loops)
//   Test helper: runs the 4 ms control loop 'loops' times.
// ---------------------------------------------------------------------------------------------
static void run_for(int loops){ for(int i=0;i<loops;i++){ if(i%25==0) control_heartbeat(2); tick(); } }
// ---------------------------------------------------------------------------------------------
// static void arm_and_wait(void)
//   Test helper: heartbeat, ARM from the PC, then wait past the 2 s ESC start-up.
// ---------------------------------------------------------------------------------------------
static void arm_and_wait(void){ tick(); control_heartbeat(2); control_arm(2); run_for(520); }
// ---------------------------------------------------------------------------------------------
// static void stop(void)
//   Test helper: KILL, clear the stop reason, beam back to level.
// ---------------------------------------------------------------------------------------------
static void stop(void){ tuner_command("X"); off_reason=0; hold_roll=0; hold_pitch=0; run_for(1); }
// ---------------------------------------------------------------------------------------------
// static int near(float a, float b)
//   Test helper: 1 if two floats agree within 0.01.
// ---------------------------------------------------------------------------------------------
static int near(float a, float b){ return a>b-0.01f && a<b+0.01f; }
// ---------------------------------------------------------------------------------------------
// static int us_of(unsigned int t)
//   Test helper: converts OCxRS ticks back to microseconds (0.9375 ticks per us).
// ---------------------------------------------------------------------------------------------
static int us_of(unsigned int t){ return (int)(t/0.9375f+0.5f); }
// ---------------------------------------------------------------------------------------------
// static int fields(const char *s)
//   Test helper: how many comma-separated fields a line has.
// ---------------------------------------------------------------------------------------------
static int fields(const char *s){ int n=1; for(;*s;s++) if(*s==',') n++; return n; }

// ---------------------------------------------------------------------------------------------
// int main(void)
//   Host test program: runs the firmware code on the PC with stand-in registers and prints
//   PASS/FAIL for each check.
// ---------------------------------------------------------------------------------------------
int main(void){
    SPI1STATbits.SPIRBF=1; PORTBbits.RB12=1; IEC0bits.T4IE=1; control_ready=1; cp0=1000;

    /* --- commands --- */
    tuner_command("A");   CHECK(strcmp(last,"AXIS,1,ROLL")==0, "A: the seesaw has one axis (AXIS,1,ROLL)");
    tuner_command("A,2"); CHECK(strcmp(last,"AXIS,1,ROLL")==0 && strstr(prev,"one axis"), "A,2: refused politely, still AXIS,1,ROLL");
    tuner_command("K,4,1,0.5"); CHECK(Kp_roll==4 && Ki_roll==1 && Kd_roll==0.5f && strcmp(last,"A,+4.0000,+1.0000,+0.5000")==0, "K sets the gains (reply A,...)");
    tuner_command("KR,3,0,0.25"); CHECK(Kp_roll==3 && strcmp(last,"AR,+3.0000,+0.0000,+0.2500")==0, "KR sets the same gains (reply AR,...)");
    tuner_command("KP,9,9,9"); CHECK(Kp_roll==3 && strstr(last,"one PID"), "KP (pitch) is refused: gains unchanged");
    tuner_command("S,10"); CHECK(sp_roll==10 && strcmp(last,"SETPOINT,+10.0,+0.0")==0, "S,10 -> target 10 deg (reply SETPOINT,+10.0,+0.0)");
    tuner_command("S,40"); CHECK(sp_roll==25, "S,40 -> held at +25 (5 deg short of the posts)");
    tuner_command("SR,-99"); CHECK(sp_roll==-25, "SR,-99 -> held at -25");
    tuner_command("SP,5"); CHECK(sp_roll==-25, "SP (pitch) is ignored");
    tuner_command("S,0");
    tuner_command("B,1500"); CHECK(throttle==1500 && strcmp(last,"BASE,1500,1500")==0, "B,1500 -> throttle (reply BASE,1500,1500)");
    tuner_command("U,250"); CHECK(ramp_rate==250 && strcmp(last,"RAMP,250 us/s")==0, "U,250 -> soft start 250 us/s");
    tuner_command("U,100");
    tuner_command("F,15"); CHECK(ff_roll==15 && strcmp(last,"FF,+15.0,+0.0")==0, "F,15 -> lean offset 15 us (reply FF,+15.0,+0.0)");
    tuner_command("FR,-7"); CHECK(ff_roll==-7, "FR,-7 -> lean offset -7 us");
    tuner_command("FP,9"); CHECK(ff_roll==-7, "FP (pitch) is ignored");
    tuner_command("F,500"); CHECK(ff_roll==200, "lean offset held inside +/-200 us");
    tuner_command("F,0");
    tuner_command("AT"); CHECK(strncmp(last,"ATFAIL,13,",10)==0, "AT: no auto-tune on the seesaw (ATFAIL,13 - it is in the drone firmware)");
    tuner_command("ATS,50"); CHECK(strncmp(last,"ATFAIL,13,",10)==0, "ATS: same answer");
    tuner_command("O"); CHECK(strcmp(last,"OFFS,0,0,0,0")==0, "O alone reports the per-motor +/- (OFFS,0,0,0,0)");
    tuner_command("O,300,-300"); CHECK(strcmp(last,"OFFS,200,-200,0,0")==0, "O,left,right: held inside +/-200 us");
    tuner_command("O,5,-6,7,8"); CHECK(strcmp(last,"OFFS,5,-6,0,0")==0, "O,fl,fr,rl,rr (drone form): the first two are the seesaw's");
    tuner_command("O,0,0");
    tuner_command("W,1"); CHECK(strstr(last,"Unknown command"), "unknown command answered");

    /* --- nothing starts before ARM --- */
    tuner_command("R,0,10,1000"); CHECK(strstr(last,"Start blocked") && motor_mode==0, "R before ARM: start blocked");
    tuner_command("Q,1000,0,10"); CHECK(strstr(last,"Start blocked") && motor_mode==0, "Q before ARM: start blocked");
    tuner_command("G");          CHECK(strstr(last,"Start blocked") && motor_mode==0, "G before ARM: start blocked");
    tuner_command("M,1300");     CHECK(strstr(last,"Start blocked") && motor_mode==0, "M before ARM: start blocked");

    /* --- the mixer: ESC 1 = T + RC (left), ESC 2 = T - RC (right), ESC 3 / 4 always 1000 --- */
    hold_roll=30; arm_and_wait();
    CHECK(kill_latched==0, "ARM allowed with the beam resting on a post (30 deg)");
    stop();
    tuner_command("K,10,0,0"); arm_and_wait(); tuner_command("G"); run_for(250);
    CHECK(near(thr_now,1100), "soft start: 1 s after G the throttle is at 1100 us (100 us/s)");
    run_for(1100);
    hold_roll=-4; run_for(2);                                       /* LEFT arm 4 deg low */
    CHECK(near(roll_comp,40), "left arm 4 deg low: RC = Kp x 4 = +40 us");
    CHECK(us_of(OC1RS)==1540 && us_of(OC2RS)==1460, "ESC 1 (left) = 1540, ESC 2 (right) = 1460: the left motor lifts the low arm");
    CHECK(OC3RS==938 && OC4RS==938 && motor_us[3]==1000 && motor_us[4]==1000, "ESC 3 / 4 outputs stay at 1000 us (938 ticks)");
    tuner_command("F,15"); run_for(1);
    CHECK(near(roll_comp,55) && us_of(OC1RS)==1555 && us_of(OC2RS)==1445, "lean offset F,15: RC = 40 + 15, ESC 1 1555, ESC 2 1445");
    tuner_command("O,10,-10"); run_for(1);
    CHECK(us_of(OC1RS)==1565 && us_of(OC2RS)==1435, "O,10,-10 while running: +10 on the left, -10 on the right");
    tuner_command("O,0,0"); tuner_command("F,0");
    tuner_command("K,20,0,0"); hold_roll=-35; run_for(2);                 /* RC = 700 -> 500 */
    CHECK(motor_us[1]==2000 && motor_us[2]==1100, "big error (RC 700 -> 500): ESC 1 capped at 2000 us, ESC 2 held at the 1100 us idle floor");
    tuner_command("K,10,0,0");
    hold_roll=12; run_for(2);
    CHECK(us_of(OC1RS)==1380 && us_of(OC2RS)==1620, "left arm 12 deg HIGH: ESC 1 1380, ESC 2 1620 (pushes it back down)");
    tuner_command("S,5"); run_for(2);
    CHECK(sp_roll==5 && near(roll_comp,-70), "S,5 while holding: the target moves at once (e = 5 - 12, RC = -70)");
    stop();

    /* --- integral only after the soft start --- */
    tuner_command("K,10,5,0"); arm_and_wait(); tuner_command("S,0"); tuner_command("G"); hold_roll=-2;
    run_for(500);
    CHECK(eint_roll==0, "integral held at 0 during the soft start");
    run_for(1000);
    CHECK(eint_roll>0, "integral grows once the throttle is reached");
    stop(); tuner_command("K,10,0,0");

    /* --- manual: M,t and M,left,right --- */
    arm_and_wait(); tuner_command("M,1300"); run_for(800);
    CHECK(us_of(OC1RS)==1300 && us_of(OC2RS)==1300 && OC3RS==938 && OC4RS==938, "M,1300: both at 1300 us, ESC 3 / 4 at 1000");
    tuner_command("M,1200,1400"); run_for(300);
    CHECK(us_of(OC1RS)==1200 && abs(us_of(OC2RS)-1400)<=1 && strstr(last,"left (ESC 1) 1200  right (ESC 2) 1400"), "M,1200,1400: left 1200, right 1400");
    tuner_command("M,1250,1350,1600,1700"); run_for(300);
    CHECK(us_of(OC1RS)==1250 && us_of(OC2RS)==1350 && OC3RS==938 && OC4RS==938, "M with 4 numbers (drone form): the first two, ESC 3 / 4 stay off");
    hold_roll=30; run_for(1000);
    CHECK(motor_mode==2 && kill_latched==0, "manual mode on a post (30 deg) for 4 s: no stuck-on-post stop (manual is for checks)");
    stop();

    /* --- safety: past the posts (40 deg) and stuck on a post (28 deg for 3 s) --- */
    arm_and_wait(); tuner_command("G"); run_for(1300);
    hold_roll=39; run_for(100);
    CHECK(motor_mode==1 && kill_latched==0, "39 deg (on a post) for 0.4 s: still running");
    hold_roll=41; run_for(1);
    CHECK(kill_latched==1 && motor_mode==0 && off_reason==OFF_TIP && OC1RS==938, "41 deg: past the posts = bad reading -> motors off at once (OFF_TIP)");
    stop(); arm_and_wait(); tuner_command("G"); run_for(1300);
    hold_pitch=41; run_for(1);
    CHECK(kill_latched==1 && off_reason==OFF_TIP, "pitch 41 deg (rig knocked over): motors off");
    stop(); hold_roll=41; tick(); control_heartbeat(2);
    CHECK(control_arm(2)==0, "ARM refused at 41 deg");
    stop(); arm_and_wait(); tuner_command("G"); run_for(1300);
    hold_roll=29; run_for(745);
    CHECK(motor_mode==1, "PID on, beam on a post (29 deg) for 2.98 s: still running");
    run_for(10);
    CHECK(kill_latched==1 && off_reason==OFF_POST, "on a post for 3 s with the PID on: motors off (OFF_POST: wrong sign or far too weak)");
    stop(); arm_and_wait(); hold_roll=-30; tuner_command("G"); run_for(1250+700);
    CHECK(motor_mode==1, "resting on a post through the 5 s soft start + 2.8 s: not stopped (the clock starts at the throttle)");
    run_for(60);
    CHECK(off_reason==OFF_POST, "... and stopped 3 s after the soft start ended");
    stop(); arm_and_wait(); tuner_command("G"); run_for(1300); hold_roll=27; run_for(2500);
    CHECK(motor_mode==1 && kill_latched==0, "27 deg for 10 s: not 'on a post', keeps running");
    stop();

    /* --- step test: target 0 -> 10, recorded, then sent to the PC --- */
    arm_and_wait(); tuner_command("S,0");
    nl=0; tuner_command("R,0,10,100");
    CHECK(strstr(last,"Step test started: +0.0 -> +10.0 deg"), "R,0,10,100 starts (reply names the angles)");
    int loops=0; while(!data_complete && loops<4000){ run_for(1); loops++; }
    CHECK(data_complete==1 && run_total==75 && data_sp_roll[49]==0 && data_sp_roll[50]==10 && data_sp_roll[74]==10,
          "recorded: 0.2 s at 0 deg, the step at sample 50, 25 samples at 10 deg");
    CHECK(motor_mode==0 && kill_latched==0, "motors stop at the end of the run (still armed)");
    nl=0; while(data_complete) tuner_send_run();
    CHECK(strcmp(dump[0],"RUN_BEGIN")==0 && strcmp(dump[nl-1],"RUN_END")==0 && nl==run_total+2, "PC dump: RUN_BEGIN + one D line per sample + RUN_END");
    CHECK(fields(dump[60])==11 && strstr(dump[60],",+10.00,") && strncmp(dump[1],"D,-200,",7)==0 && strncmp(dump[51],"D,0,",4)==0,
          "D line: 11 fields, t from -200 ms, target 10.00 after the step");
    { char *f=dump[60]; for(int k=0;k<4;k++) f=strchr(f,',')+1;            /* D,t,angle,target,ESC1,... */
      CHECK(atoi(f)==(int)data_m1[59] && atoi(f)>=1100, "D line field 5 = ESC 1 (left) pulse"); }
    tuner_command("R,0,40,100");
    CHECK(strstr(last,"+0.0 -> +25.0"), "R,0,40,...: the step is held at +25 deg");
    loops=0; while(!data_complete && loops<4000){ run_for(1); loops++; } while(data_complete) tuner_send_run();

    /* --- sequence: Q,500,0,15,-15,10,0 --- */
    nl=0; tuner_command("Q,500,0,15,-15,10,0");
    CHECK(strstr(last,"Sequence started: +0.0 > +15.0 > -15.0 > +10.0 > +0.0 deg, 500 ms each"), "Q,500,0,15,-15,10,0 starts (reply lists the angles)");
    tuner_command("R,0,5,100"); CHECK(strstr(last,"Busy"), "a second run while one is going: Busy");
    tuner_command("S,7"); CHECK(sp_roll==0, "S during a run is ignored (the run owns the target)");
    loops=0; while(!data_complete && loops<6000){ run_for(1); loops++; }
    CHECK(run_total==550 && data_sp_roll[49]==0 && data_sp_roll[50]==15 && data_sp_roll[174]==15 && data_sp_roll[175]==-15 &&
          data_sp_roll[300]==10 && data_sp_roll[425]==0 && data_sp_roll[549]==0,
          "recorded staircase: 0 | 15 at t = 0 | -15 at 0.5 s | 10 at 1 s | 0 at 1.5 s, 2 s after the first step");
    nl=0; while(data_complete) tuner_send_run();
    CHECK(nl==552 && strstr(dump[176],",-15.00,") && strncmp(dump[551],"RUN_END",7)==0, "sequence PC dump: 550 D lines with the staircase target");
    tuner_command("Q,100,0,10"); CHECK(strstr(last,"500 ms each"), "Q: shortest step 500 ms");
    loops=0; while(!data_complete && loops<6000){ run_for(1); loops++; } while(data_complete) tuner_send_run();
    tuner_command("Q,9000,0,10,20,0"); CHECK(strstr(last,"6666 ms each"), "Q from the PC: 3 steps x at most 6666 ms (20 s recording)");
    tuner_command("X"); off_reason=0;
    CHECK(strcmp(prev,"RUN_END")==0 && strcmp(last,"KILL - motors off")==0 && run_state==0, "X during a run: RUN_END, then KILL");
    arm_and_wait();
    tuner_command("Q,3000,5"); CHECK(strstr(last,"Q,ms,a1,a2"), "Q with one angle: usage line");
    tuner_command("Q,1000,0,40,-40"); CHECK(strstr(last,"+0.0 > +25.0 > -25.0"), "Q angles held at +/-25");
    stop();
    arm_and_wait(); tuner_set_ble_output(1); tuner_command("Q,9000,0,10,20,0"); tuner_set_ble_output(0);
    CHECK(run_total==50+3*1250, "Q from the phone: 3 steps x at most 5000 ms (15 s, the slow Bluetooth link)");
    stop();

    /* --- heartbeat lost during a run --- */
    arm_and_wait(); tuner_command("R,0,10,3000"); run_for(1500);
    for(int i=0;i<200 && !kill_latched;i++) tick();                 /* no more H */
    CHECK(kill_latched==1 && off_reason==OFF_BLE && run_state==0 && run_stopped==1, "heartbeat lost during a run: motors off, run marked stopped");

    printf(fails? "\n%d FAILED\n":"\nall passed\n", fails);
    return fails;
}
