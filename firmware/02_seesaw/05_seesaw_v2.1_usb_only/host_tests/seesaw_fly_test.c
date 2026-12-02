/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/05_seesaw_v2.1_usb_only/host_tests/seesaw_fly_test.c
 *  What    : Host test: the seesaw v2 print simulated (motor lag, 50 Hz ESC frames, friction,
 *            stop posts, gyro noise) with the real 4 ms loop: holds angles, step test,
 *            sequence, heavy side, wrong sign; writes the real firmware output for the app /
 *            tuner tests.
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
 *  FUNCTIONS IN THIS FILE (each has a title block above it): putsU2(), save(), initSPI(),
 *    imu_who_am_i(), initIMU(), imu_calibrate(), imu_reset_angles(), noise(), T_of(),
 *    imu_update(), tick(), run_for(), deg(), start_at(), run_until_done(), send_pc(),
 *    send_phone(), metrics(), main()
 * ============================================================================================ */

/* Seesaw v2.0 host test: the seesaw v2 PRINT, simulated, run by the real 4 ms loop
   (control.c, pid.c, tuner.c, motors.c). This replaces imu.c with a physics model, so it checks
   that the signs, the mixer and the runs really move the beam where they should.

   Model (numbers from the v2 CAD):
     motor 225 mm from the axle on each arm, beam + 2 motors + props + ESCs: I = 0.009 kg m^2
     centre of mass 2.4 mm below the axle (m = 0.40 kg): a weak pendulum (restoring)
     thrust of one motor T(p) = 8 N x ((p - 1000) / 1000)^2, the ESC takes a new pulse every 20 ms
     (50 Hz), and the thrust follows it with a 40 ms lag
     bearings: viscous 0.002 N m s/rad + Coulomb 0.004 N m;  stop posts at +/-30 deg (they stop it dead)
     IMU: true angle + 0.05 deg noise, gyro rate + 0.3 deg/s noise
   roll + = LEFT arm up:  torque = 0.225 m x (T_left - T_right) - m g h sin(roll) + lean  */
#include "p32xxxx.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "control.h"
#include "motors.h"
#include "imu.h"
#include "tuner.h"
void Controller(void);
extern volatile int data_complete, run_total;
extern float data_roll[], data_sp_roll[];
extern char ble_cap[]; extern int ble_cap_n;

/* PC output capture (the firmware's putsU2) */
static char pc[1200000]; static int pcn=0;
// ---------------------------------------------------------------------------------------------
// void putsU2(char *s)
//   Test stand-in for the UART: keeps everything printed to the PC in pc[] (written to fw_out).
// ---------------------------------------------------------------------------------------------
void putsU2(char *s){ int n=strlen(s); if (pcn+n+2<(int)sizeof(pc)){ memcpy(pc+pcn,s,n); pcn+=n; pc[pcn++]='\n'; pc[pcn]=0; } }
// ---------------------------------------------------------------------------------------------
// static void save(const char *name, const char *text)
//   Writes a captured text to a file in TUNER_DUMP (read by the seesaw tuner and app tests).
// ---------------------------------------------------------------------------------------------
static void save(const char *name, const char *text){
    if (!getenv("TUNER_DUMP")) return;
    char fn[300]; snprintf(fn,300,"%s/%s",getenv("TUNER_DUMP"),name);
    FILE *f=fopen(fn,"w"); if (f){ fputs(text,f); fclose(f); } }

/* ---- stand-in IMU = the physics model ---- */
volatile float roll=0, pitch=0, yaw=0, roll_rate=0, pitch_rate=0, yaw_rate=0, ax=0, ay=0, az=1, temp_c=25;
volatile int imu_error=0;
int check_count=0;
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
//   Simulated rig: nothing to do (the model sets the angles).
// ---------------------------------------------------------------------------------------------
void imu_reset_angles(void){}
static double th=0, w=0;                    /* true beam angle (rad) and rate (rad/s) */
static double thrust_l=0, thrust_r=0;       /* N, after the motor lag */
static double esc_l=1000, esc_r=1000;       /* the pulse each ESC is acting on (new one every 20 ms) */
static double lean=0;                       /* N m: + = left heavy pulls the left arm DOWN (so negative torque) */
static double sign_imu=1;                   /* -1 = IMU turned around on the seat */
static int frame=0;
static unsigned int rng=12345;
// ---------------------------------------------------------------------------------------------
// static double noise(void)
//   Simulated seesaw: a repeatable normal random number (Box-Muller) for the IMU noise.
// ---------------------------------------------------------------------------------------------
static double noise(void){ rng=rng*1103515245u+12345u; double u1=((rng>>8)&0xFFFF)/65536.0+1e-6;
                           rng=rng*1103515245u+12345u; double u2=((rng>>8)&0xFFFF)/65536.0;
                           return sqrt(-2*log(u1))*cos(6.2831853*u2); }
// ---------------------------------------------------------------------------------------------
// static double T_of(double p)
//   Simulated seesaw: thrust of one motor from its pulse, 8 N x ((p - 1000) / 1000)^2.
// ---------------------------------------------------------------------------------------------
static double T_of(double p){ if (p<=1000) return 0; double x=(p-1000)/1000.0; return 8.0*x*x; }
// ---------------------------------------------------------------------------------------------
// void imu_update(void)
//   Simulated seesaw v2, every 4 ms: ESC frames at 50 Hz, 40 ms motor lag, torque 0.225 m x
//   (left - right) - pendulum - lean - friction, stop posts at 30 deg; the IMU reads the angle
//   and rate with noise.
// ---------------------------------------------------------------------------------------------
void imu_update(void){
    const double L=0.225, I=0.009, m=0.40, h=0.0024, g=9.81, dt=0.001, tau=0.040;
    const double POST=30.0/57.29578;
    if (frame%5==0){ esc_l=motor_us[1]; esc_r=motor_us[2]; }    /* ESC 1 = left, ESC 2 = right */
    frame++;
    for (int k=0;k<4;k++){                                          /* 4 x 1 ms per 4 ms loop */
        thrust_l+=(T_of(esc_l)-thrust_l)*dt/tau;
        thrust_r+=(T_of(esc_r)-thrust_r)*dt/tau;
        double torque=L*(thrust_l-thrust_r)-m*g*h*sin(th)-lean*cos(th)-0.002*w;
        if (fabs(w)>1e-4) torque-=0.004*(w>0?1:-1);
        else if (fabs(torque)<0.004) torque=0;                      /* static friction holds it */
        w+=torque/I*dt; th+=w*dt;
        if (th>POST){ th=POST; if (w>0) w=0; }                      /* stop posts */
        if (th<-POST){ th=-POST; if (w<0) w=0; }
    }
    roll=(float)(sign_imu*th*57.29578+0.05*noise());
    roll_rate=(float)(sign_imu*w*57.29578+0.3*noise());
    pitch=0; pitch_rate=0;
}

static int fails=0;
#define CHECK(c,msg) do{ if(c) printf("PASS  %s\n",msg); else {printf("FAIL  %s\n",msg); fails++;} }while(0)
// ---------------------------------------------------------------------------------------------
// static void tick(void)
//   Test helper: moves the simulated clock 4 ms forward and runs the control interrupt once.
// ---------------------------------------------------------------------------------------------
static void tick(void){ cp0+=4u*60000u; Controller(); }
// ---------------------------------------------------------------------------------------------
// static void run_for(int loops)
//   Test helper: runs the 4 ms control loop 'loops' times.
// ---------------------------------------------------------------------------------------------
static void run_for(int loops){ for(int i=0;i<loops;i++){ if(i%25==0) control_heartbeat(2); tick(); } }
// ---------------------------------------------------------------------------------------------
// static double deg(void)
//   Test helper: the true beam angle in degrees.
// ---------------------------------------------------------------------------------------------
static double deg(void){ return th*57.29578; }
// ---------------------------------------------------------------------------------------------
// static void start_at(double angle_deg)
//   Test helper: KILL, put the beam at an angle at rest, ARM, wait past the 2 s ESC start-up.
// ---------------------------------------------------------------------------------------------
static void start_at(double angle_deg){
    tuner_command("X"); off_reason=0;
    th=angle_deg/57.29578; w=0; thrust_l=thrust_r=0; run_for(5);
    control_heartbeat(2); control_arm(2); run_for(520);
}
// ---------------------------------------------------------------------------------------------
// static int run_until_done(int max_loops)
//   Test helper: runs the loop until the recording is complete (or the limit). 1 = done.
// ---------------------------------------------------------------------------------------------
static int run_until_done(int max_loops){ int n=0; while(!data_complete && n<max_loops){ run_for(1); n++; } return data_complete; }
// ---------------------------------------------------------------------------------------------
// static void send_pc(void)
//   Test helper: sends the whole recording to the PC capture.
// ---------------------------------------------------------------------------------------------
static void send_pc(void){ while (data_complete) tuner_send_run(); }
// ---------------------------------------------------------------------------------------------
// static void send_phone(void)
//   Test helper: sends the whole recording to the phone capture.
// ---------------------------------------------------------------------------------------------
static void send_phone(void){ int n=0; while (data_complete && n<100000){ tuner_send_run_phone(); n++; } }
// ---------------------------------------------------------------------------------------------
// static void metrics(float from, float to, int first, int last, double *over, double
//     *final_err, double *t_settle)
//   Test helper: overshoot, final error and settling time of a recorded step.
// ---------------------------------------------------------------------------------------------
/* step metrics on the recording, after sample 50 (t = 0) */
static void metrics(float from, float to, int first, int last, double *over, double *final_err, double *t_settle){
    double peak=0, band=0.05*fabs(to-from); int settle=first;
    for (int k=first;k<last;k++){
        double v=(data_roll[k]-from)/(to-from);
        if (v>peak) peak=v;
        if (fabs(data_roll[k]-to)>band && fabs(data_roll[k]-to)>0.5) settle=k;
    }
    *over=(peak-1)*100; if (*over<0) *over=0;
    double s=0; for (int k=last-50;k<last;k++) s+=data_roll[k]; *final_err=s/50-to;
    *t_settle=(settle-first)*0.004;
}

// ---------------------------------------------------------------------------------------------
// int main(void)
//   Host test program: runs the firmware code on the PC with stand-in registers and prints
//   PASS/FAIL for each check.
// ---------------------------------------------------------------------------------------------
int main(void){
    SPI1STATbits.SPIRBF=1; PORTBbits.RB12=1; IEC0bits.T4IE=1; control_ready=1; cp0=1000;
    tuner_command("B,1500"); tuner_command("U,100"); tuner_command("K,4,1.5,0.8");

    /* 1. from resting on the LEFT post to level */
    start_at(-30); tuner_command("S,0"); tuner_command("G");
    run_for(1250+750);                                              /* 5 s soft start + 3 s */
    printf("      left post -> level: %.2f deg 3 s after the soft start\n", deg());
    CHECK(kill_latched==0 && fabs(deg())<1.0, "from the LEFT post (-30) to level: within 1 deg, 3 s after the soft start");

    /* 2. hold angles: S while the PID holds */
    tuner_command("S,20"); run_for(750);
    double a20=deg();
    tuner_command("S,-20"); run_for(750);
    double am20=deg();
    tuner_command("S,10"); run_for(750);
    printf("      hold: S,20 -> %.2f   S,-20 -> %.2f   S,10 -> %.2f deg (3 s each; the rest is the I term's slow tail)\n", a20, am20, deg());
    CHECK(fabs(a20-20)<1.5 && fabs(am20+20)<1.5 && fabs(deg()-10)<1.5, "S,20 / S,-20 / S,10 while holding: each angle within 1.5 deg after 3 s");
    tuner_command("S,25"); run_for(750);
    CHECK(fabs(deg()-25)<1 && kill_latched==0, "S,25 (the biggest target): holds 25 deg off the post");
    tuner_command("X"); off_reason=0;

    /* 3. step test from the PC: 0 -> 10, recorded and sent */
    start_at(-30); pcn=0; pc[0]=0;
    tuner_command("R,0,10,3000");
    CHECK(run_until_done(5000), "step test R,0,10,3000 recorded");
    double over, ferr, ts; metrics(0, 10, 50, run_total, &over, &ferr, &ts);
    printf("      step 0 -> 10: overshoot %.1f %%, settled (5 %%) in %.2f s, final %+.2f deg\n", over, ts, ferr);
    CHECK(over<25 && ts<1.5 && fabs(ferr)<0.3, "step 0 -> 10 with K 4 / 1.5 / 0.8: overshoot under 25 %, settled in 1.5 s, final within 0.3 deg");
    send_pc(); save("pc_seesaw_step.txt", pc);
    CHECK(strstr(pc,"RUN_BEGIN\nD,-200,") && strstr(pc,"RUN_END"), "PC dump written (pc_seesaw_step.txt)");

    /* 4. sequence from the PC: level, +15, -15, +10, level - 2 s each */
    start_at(30); pcn=0; pc[0]=0;
    tuner_command("Q,2000,0,15,-15,10,0");
    CHECK(run_until_done(8000) && run_total==50+4*500, "sequence Q,2000,0,15,-15,10,0 recorded (8.2 s)");
    double at[4]; float want[4]={15,-15,10,0};
    for (int j=0;j<4;j++){ double s=0; for (int k=50+(j+1)*500-50;k<50+(j+1)*500;k++) s+=data_roll[k]; at[j]=s/50; }
    printf("      sequence, last 0.2 s of each step: %+.2f %+.2f %+.2f %+.2f deg\n", at[0], at[1], at[2], at[3]);
    CHECK(fabs(at[0]-15)<1 && fabs(at[1]+15)<1 && fabs(at[2]-10)<1 && fabs(at[3])<1, "sequence: every angle reached within 1 deg by the end of its 2 s");
    send_pc(); save("pc_seesaw_seq.txt", pc);

    /* 5. the same two runs started from the PHONE: what goes over Bluetooth */
    start_at(-30); ble_cap_n=0; ble_cap[0]=0;
    tuner_set_ble_output(1); tuner_command("R,0,10,3000"); tuner_set_ble_output(0);
    run_until_done(5000); send_phone(); save("phone_seesaw_step.txt", ble_cap);
    CHECK(strstr(ble_cap,"RUN_BEGIN,400,25,+0.0,+10.0,1500,1500,+4.0000,+1.5000,+0.8000,1,+4.0000,+1.5000,+0.8000,2,0\n") && strstr(ble_cap,"\nRUN_END"),
          "phone step test (800 samples): every 2nd sample, RUN_BEGIN,400,25,...,dec 2,kind 0 + RD lines (phone_seesaw_step.txt)");
    { char *q=strstr(ble_cap,"\nRD,24,"); int a=q ? atoi(strchr(q+4,',')+1) : -999;          /* point 24 = sample 48 */
      CHECK(q && a==(int)lroundf(data_roll[48]*10), "phone point j = sample 2j: point 24 is sample 48 (t = -8 ms)"); }
    start_at(30); ble_cap_n=0; ble_cap[0]=0;
    tuner_set_ble_output(1); tuner_command("Q,2000,0,15,-15,10,0"); tuner_set_ble_output(0);
    run_until_done(8000); send_phone(); save("phone_seesaw_seq.txt", ble_cap);
    CHECK(strstr(ble_cap,"RUN_BEGIN,512,12,+0.0,+15.0,") && strstr(ble_cap,",4,2,2000,5,+0.0,+15.0,-15.0,+10.0,+0.0\n") && strstr(ble_cap,"\nRUN_END"),
          "phone sequence (2050 samples): every 4th, RUN_BEGIN,512,12,... ends dec 4, kind 2, 2000 ms, 5 angles (phone_seesaw_seq.txt)");
    { char *q=strstr(ble_cap,"\nRD,8,"); int a=0, c=0; if (q){ char *f=strchr(q+4,','); for (int i=0;i<8;i++){ a=atoi(f+1); f=strchr(f+1,','); if (!f) break; f=strchr(f+1,','); if (!f) break; c++; } }
      char *r=strstr(ble_cap,"\nRD,8,"); int a12=r ? atoi(strchr(strchr(strchr(strchr(strchr(strchr(strchr(strchr(strchr(r+4,',')+1,',')+1,',')+1,',')+1,',')+1,',')+1,',')+1,',')+1,',')+1) : -999;
      (void)a; (void)c;
      CHECK(r && a12==(int)lroundf(data_roll[2+12*4]*10), "phone point j = sample 2 + 4j: point 12 is sample 50 = the first step (t = 0 exactly)"); }
    { int bytes=0; char *p=strstr(ble_cap,"RUN_BEGIN"); if (p) bytes=(int)strlen(p);
      printf("      phone sequence: %d bytes for %d samples (about %.0f s at 300 B/s)\n", bytes, run_total, bytes/300.0); }

    /* 6. heavy left side (0.05 N m = 23 g at the motor): P+D leaves a tilt, Ki removes it, F removes it at once */
    lean=0.05; tuner_command("K,4,0,0.8");
    start_at(0); tuner_command("S,0"); tuner_command("G"); run_for(1250+1000);
    double pd=deg();
    tuner_command("X"); off_reason=0; tuner_command("K,4,1.5,0.8");
    start_at(0); tuner_command("G"); run_for(1250+2500);
    double pid_=deg();
    tuner_command("X"); off_reason=0; tuner_command("K,4,0,0.8"); tuner_command("F,14");
    start_at(0); tuner_command("G"); run_for(1250+1000);
    double ff=deg();
    printf("      heavy left side: P+D %.2f deg, with Ki %.2f deg, P+D + lean offset F,14 %.2f deg\n", pd, pid_, ff);
    CHECK(pd<-2 && fabs(pid_)<0.3 && fabs(ff)<0.5, "heavy left side: P+D sags about 3 deg; Ki removes it; lean offset F,14 removes it with no I");
    tuner_command("X"); off_reason=0; tuner_command("F,0"); tuner_command("K,4,1.5,0.8"); lean=0;

    /* 7. IMU turned around on the seat: the PID pushes INTO a post -> stopped after 3 s */
    sign_imu=-1; start_at(-30); tuner_command("S,0"); tuner_command("G"); run_for(1250);
    double on_post=deg(); run_for(800);
    printf("      IMU turned around: beam at %.1f deg after the soft start; stopped: %s (%d)\n", on_post, kill_latched ? "yes" : "no", off_reason);
    CHECK(kill_latched==1 && off_reason==OFF_POST, "IMU turned around: the beam stays on a post -> motors off after 3 s (OFF_POST)");
    sign_imu=1;

    printf(fails? "\n%d FAILED\n":"\nall passed\n", fails);
    return fails;
}
