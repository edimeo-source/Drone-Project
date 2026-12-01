/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/04_seesaw_v2/Seesaw.X/tuner.c
 *  What    : Seesaw tuner protocol (PC or phone): gains, target angle, throttle, soft start,
 *            lean offset, live +/- per motor, step tests (R), SEQUENCES (Q), recorded data to
 *            the PC and (thinned out) to the phone.
 *  Version : seesaw v2.0   |   Date: 2026-11-29
 *  Status  : Replaced Dec 1 by v2.1 (USB only: no Bluetooth, no PDB); the PID and commands are
 *            the same. Built from drone v3.3: same board, wiring and commands, one axis, no
 *            auto-tune. Adds sequences (Q: up to 5 angles in one recorded run), a 40 deg cutoff
 *            (the posts stop the beam at 30) and a stuck-on-a-post stop (3 s). Host tests pass
 *            (98 checks, including a simulated v2 print). Not yet built in MPLAB.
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
 *    Bluefruit SPI Friend (shares SPI1 with the IMU through splitter wires)
 *      VIN pin 17 (+3.3 V: pin 2 is dead on USB power, v3.3)   GND any J12 GND pin (e.g. 9)
 *      SCK pin 23   MOSI pin 37   MISO pin 7   CS pin 40 (RJ3)   IRQ and RST not connected
 *    Motor power ...... NO relay (v3.3): battery -> PDB -> ESCs directly; every stop = 1000
 *      us to the ESCs
 *                       (pin 33 RK4 is still driven LOW but nothing is wired to it). Pull the
 *      battery to cut motor power.
 *    PIC power ........ the laptop's USB (the 7805 failed Nov 28; nothing on pin 2)
 *    PC serial (PuTTY / PID tuner) . UART2 over the J11 USB port, 115200 baud
 *      pins 8 (RG6) and 10 (RB14) are the PC link: never wire them, never press SW3
 *    Kit LEDs LED1-3 = RH0-RH2   SW1 = RB12   SW2 = RB13
 * ---------------------------------------------------------------------------------------------
 *  FUNCTIONS IN THIS FILE (each has a title block above it): tuner_set_ble_output(),
 *    tuner_reply(), read_numbers(), clamp_us(), tuner_help(), reply_ff(), clamp_ff(),
 *    reply_offsets(), reply_gains(), reply_setpoint(), start_run(), tuner_command(),
 *    tuner_send_live(), tuner_send_run(), round_i(), tuner_send_run_phone(),
 *    tuner_run_is_phone(), tuner_setpoint_step(), tuner_record()
 * ============================================================================================ */

# include <p32xxxx.h>
# include <xc.h>
# include <stdio.h>
# include <stdlib.h>
# include <string.h>
# include "tuner.h"
# include "control.h"
# include "motors.h"
# include "imu.h"
# include "uart.h"
# include "bluefruit.h"
# include "rig.h"

// ELC 275 capstone - SEESAW v2.0 tuner commands.
// Ethan DiMeo
//
// Commands from the PHONE APP (Bluetooth) or the PC TUNER / PuTTY (USB). Both use the same
// commands; each reply goes back to whichever one asked. Same protocol as the drone (v3.3),
// with ONE axis: the beam angle (roll, + = LEFT arm up).
//
// Tuner -> PIC (one line each):
//   K,kp,ki,kd       the PID's gains   (PIC answers A,kp,ki,kd)     KR,kp,ki,kd  same (answers AR,...)
//   S,deg  /  SR,deg target angle, -25..+25 (also while the PID holds: the beam goes there)
//   R,from,to,ms     step test: PID on, soft start, hold "from" 1 s, step to "to", record ms
//   Q,ms,a1,a2,...   SEQUENCE: up to 5 angles. Holds a1 1 s, then a2, a3 ... each for ms, recorded
//                    like a step test (e.g. Q,3000,0,15,-15,10,0 = level, +15, -15, +10, level)
//   G                PID on, hold the target angle (no recording)
//   B,T              throttle T for both motors, us
//   M,t  /  M,l,r    manual, PID off: both motors at t, or left l / right r (us) - checks the motors
//   U,rate           soft-start speed, us per second (25..1000, starts at 100)
//   O,l,r            live +/- us per motor (any time, +/-200). O,fl,fr,rl,rr (drone form) also works.
//   F,us  /  FR,us   lean offset: us added to RC (the steady push that holds a heavy side up)
//   L,1  /  L,0      live data on / off (PC, motors off only)
//   X                KILL: both motors off
//   Z                zero the angle: hold the beam level, then send Z
//   C                calibrate (motors off, beam still and LEVEL for 2 s). Also clears an IMU error.
//   A                AXIS,1,ROLL (the seesaw only has one axis)
//   ?                list the commands
//   (ARM, H, STOP, STATUS are handled in main.c. No auto-tune here: that is the drone firmware.)
// PIC -> PC tuner (USB):
//   D,t_ms,angle,target,esc1,P,I,D,esc2,roll,pitch     one sample (esc1 = left arm, esc2 = right arm)
//   RUN_BEGIN ... D lines ... RUN_END                   a recorded run (t_ms from the first step)
// PIC -> phone (Bluetooth is slow, so the phone gets short lines):
//   A,kp,ki,kd   AR,kp,ki,kd   AXIS,1,ROLL   BASE,T,T   SETPOINT,deg,0   FF,us,0   OFFS,l,r,0,0
//   RUN_BEGIN,points,pre,from,to,T,T,kp,ki,kd,1,kp,ki,kd,dec,kind[,ms,n,a1,...,an]
//       dec = samples per point (1, 2 or 4: longer runs send every 2nd / 4th sample, so the slow
//       Bluetooth link takes ~15 s, not a minute). Point "pre" is exactly t = 0 (the first step):
//       point j is at t = (j - pre) x dec x 4 ms.
//       kind 0 = step test, 2 = sequence (then: ms per step, n angles, the angles)
//   RD,j,a,u,a,u,...   8 points a line from point j: a = angle x 10 (0.1 deg), u = RC (us)
//   RUN_END
//   The phone rebuilds the two pulses: ESC 1 = T + RC, ESC 2 = T - RC (1100..2000 us).
//
// Professor's rule for recorded runs: record EVERY 4 ms sample into arrays inside the
// interrupt (data[i] = ...), send NOTHING while recording, set data_complete = 1 when
// the arrays are full, and only then does main() send everything at once.
// That way printing can never make the 4 ms loop miss a sample.


static int tuner_ble_output=0;     // 1 while a command from the phone is being handled
static int run_phone=0;           // 1 = the run was started from the phone (send the data there)
static int dump_k=-1;             // dump: -1 = not started, else the next sample to send
// ---------------------------------------------------------------------------------------------
// void tuner_set_ble_output(int enabled)
//   Chooses where tuner replies go: 1 = phone (Bluetooth), 0 = PC (USB).
// ---------------------------------------------------------------------------------------------
void tuner_set_ble_output(int enabled) { tuner_ble_output=enabled; }

// ---------------------------------------------------------------------------------------------
// void tuner_reply(const char *text)
//   Sends a reply to whichever link sent the command (phone or PC).
// ---------------------------------------------------------------------------------------------
void tuner_reply(const char *text)  // to whichever link sent the command
{
    if (tuner_ble_output) ble_print(text);
    else putsU2((char *)text);
}

#define PRE_STEP   50       // samples kept from before the first step (0.2 s)
#define RUN_MAX    5050     // longest recording: 0.2 s + 20 s = 5050 samples (8 arrays x 20 KB = 162 KB of 512 KB RAM)
#define PHONE_MAX_MS 15000  // from the phone: 15 s at most (it takes the slow Bluetooth link a while to send)
#define HOLD_LOOPS 250      // hold the start angle 1 s (after the soft start) before the first step
#define SEQ_MAX    5        // angles in one sequence
#define DEC2_FROM  500      // runs longer than this (2 s) go to the phone as every 2nd sample (8 ms)
#define DEC4_FROM  1500     // and longer than this (6 s) as every 4th sample (16 ms)

volatile int display_on=1;
volatile int live_on=0;
volatile int run_state=0;          // 0 none, 1 holding the start angle, 2 recording
volatile int data_complete=0;
volatile int run_stopped=0;
volatile int run_count=0;
volatile int run_total=0;
static int run_kind=0;            // 0 = step test, 2 = sequence
static int seq_n=2;               // angles in this run (a step test = 2: from, to)
static float seq_a[SEQ_MAX];      // the angles
static int seq_samples=0;         // samples between two steps (step test: the whole recording)
static int seq_ms=0;              // the same in ms (sent to the phone)

// the recording: one entry every 4 ms
float data_roll[RUN_MAX], data_sp_roll[RUN_MAX], data_m1[RUN_MAX], data_m2[RUN_MAX];
float data_rc[RUN_MAX], data_p[RUN_MAX], data_i[RUN_MAX], data_d[RUN_MAX];

// ---------------------------------------------------------------------------------------------
// int read_numbers(char *line, float *n)
//   Reads up to 6 numbers after the first comma ('Q,3000,0,15,-15,0' -> 5 values). Returns how
//   many.
// ---------------------------------------------------------------------------------------------
// Read up to 6 numbers after the command letters: "K,2.5,0,0.4" -> 2.5, 0, 0.4 and
// "Q,3000,0,15,-15,0" -> 3000, 0, 15, -15, 0. Returns how many it found.
int read_numbers(char *line, float *n)
{
    char *p;
    int found=0;

    p=strchr(line, ',');        // the first comma ends the command letters
    while (p!=0 && found<6){
        p++;
        n[found]=atof(p);
        found++;
        p=strchr(p, ',');       // the next comma
    }
    return found;
}

// ---------------------------------------------------------------------------------------------
// float clamp_us(float us)
//   Clamps a pulse to 1000-2000 us.
// ---------------------------------------------------------------------------------------------
float clamp_us(float us)
{
    if (us<PULSE_OFF) us=PULSE_OFF;
    if (us>PULSE_MAX) us=PULSE_MAX;
    return us;
}

// ---------------------------------------------------------------------------------------------
// void tuner_help(void)
//   Lists the seesaw commands.
// ---------------------------------------------------------------------------------------------
void tuner_help(void)
{
    tuner_reply("SEESAW (one axis, beam angle = roll, + = left arm up).  ARM  H  X=KILL  ?=help  STATUS");
    tuner_reply("K,kp,ki,kd   S,deg (-25..25, also while holding)   G = PID on, hold   R,from,to,ms = step test");
    tuner_reply("Q,ms,a1,a2,... = sequence of up to 5 angles, each held ms (e.g. Q,3000,0,15,-15,10,0)");
    tuner_reply("B,T throttle   M,t / M,left,right manual   U,us_per_s ramp   Z = zero   C = calibrate");
    tuner_reply("O,left,right = live +/- us per motor (+/-200)   F,us = lean offset (us added to RC)");
}

// ---------------------------------------------------------------------------------------------
// void reply_ff(void)
//   Replies FF,roll,0: the lean offset (us) in use.
// ---------------------------------------------------------------------------------------------
void reply_ff(void)             // FF,roll,pitch  (lean offset, us; pitch is always 0 here)
{
    char s[60], t1[16];
    sprintf(s, "FF,%s,+0.0", fstr(t1, ff_roll, 1));
    tuner_reply(s);
}

// ---------------------------------------------------------------------------------------------
// float clamp_ff(float v)
//   Keeps the lean offset inside +/-200 us (0 if it is not a number).
// ---------------------------------------------------------------------------------------------
float clamp_ff(float v)         // lean offset limit: +/-200 us
{
    if (!(v==v)) return 0;      // not a number
    if (v> 200) return  200;
    if (v<-200) return -200;
    return v;
}

// ---------------------------------------------------------------------------------------------
// void reply_offsets(void)
//   Replies OFFS,left,right,0,0: the live +/- (us) each motor is using.
// ---------------------------------------------------------------------------------------------
void reply_offsets(void)        // OFFS,left,right,0,0  (live +/- per motor, us)
{
    char s[60];
    sprintf(s, "OFFS,%d,%d,0,0", (int)motor_adj[1], (int)motor_adj[2]);
    tuner_reply(s);
}

// ---------------------------------------------------------------------------------------------
// void reply_gains(int ar)
//   Replies the gains in use: AR,... (for KR) or A,... (for K); the seesaw has one PID.
// ---------------------------------------------------------------------------------------------
void reply_gains(int ar)        // 1 = AR line, 0 = A line (same gains: there is one PID)
{
    char s[80], t1[16], t2[16], t3[16];
    sprintf(s, "%s,%s,%s,%s", ar ? "AR" : "A", fstr(t1, Kp_roll, 4), fstr(t2, Ki_roll, 4), fstr(t3, Kd_roll, 4));
    tuner_reply(s);
}

// ---------------------------------------------------------------------------------------------
// void reply_setpoint(void)
//   Replies SETPOINT,roll,0: the target angle in use.
// ---------------------------------------------------------------------------------------------
void reply_setpoint(void)       // SETPOINT,roll,pitch  (pitch is always 0 here)
{
    char s[60], t1[16];
    sprintf(s, "SETPOINT,%s,+0.0", fstr(t1, sp_roll, 1));
    tuner_reply(s);
}

// ---------------------------------------------------------------------------------------------
// void start_run(int kind, int n, float *a, float ms)
//   Starts a recorded run: angles a[0..n-1], a[0] held 1 s after the soft start, then each next
//   one for ms (a step test = 2 angles).
// ---------------------------------------------------------------------------------------------
// Start a recorded run: angles a[0..n-1], a[0] held first, then each next one for 'ms'.
// A step test is the same thing with two angles (from, to) and ms = the recording length.
void start_run(int kind, int n, float *a, float ms)
{
    int j;

    run_phone=tuner_ble_output;     // the data goes back to whoever started the run
    run_kind=kind;
    seq_n=n;
    for (j=0;j<n;j++) seq_a[j]=clamp_sp(a[j]);
    seq_ms=(int)ms;
    seq_samples=(int)(ms/4);        // one sample every 4 ms
    run_total=PRE_STEP+(n-1)*seq_samples;
    run_count=HOLD_LOOPS;
    sp_roll=seq_a[0];
    pid_reset();                    // professor: no old error carried into a new run
    run_stopped=0;
    motor_mode=1;                   // PID on (soft start if the motors were off)
    run_state=1;                    // set last: the interrupt takes it from here
}

// ---------------------------------------------------------------------------------------------
// void tuner_command(char *line)
//   Runs one seesaw command: K/KR gains, S target, R step test, Q sequence, G hold, M manual, B
//   throttle, U soft start, O motor +/-, F lean offset, Z, C, X, L, A (one axis), AT (refused:
//   drone only).
// ---------------------------------------------------------------------------------------------
void tuner_command(char *line)
{
    char s[120], t1[16], t2[16];
    float n[6]={0, 0, 0, 0, 0, 0}, a[SEQ_MAX], most;
    int found, j;

    display_on=0;                           // the tuner is talking: stop the PuTTY lines
    found=read_numbers(line, n);

    if (line[0]=='A' && line[1]=='T'){      // AT, ATS, ATR: the drone's auto-tune
        tuner_reply("ATFAIL,13,auto-tune is in the drone firmware only - tune the seesaw with step tests (R)");
        return;
    }
    if ((line[0]=='R' || line[0]=='Q' || line[0]=='G' || line[0]=='M') && !control_can_start()){
        tuner_reply("Start blocked. Send ARM and wait for ESC startup, then start again.");
        return;
    }

    if (line[0]=='F'){                      // F,us / F,r,p / FR,us: lean offset (FP is ignored)
        if (line[1]=='R' && found==1) ff_roll=clamp_ff(n[0]);
        else if (line[1]==',' && found>=1) ff_roll=clamp_ff(n[0]);
        reply_ff();
    }
    else if (line[0]=='A'){                 // A / A,n: there is one axis
        if (found==1 && n[0]!=1) tuner_reply("Seesaw: one axis only (roll = the beam angle)");
        tuner_reply("AXIS,1,ROLL");
    }
    else if (line[0]=='K'){                 // K,kp,ki,kd  /  KR,...   (KP: no pitch on the seesaw)
        if (line[1]=='P'){
            tuner_reply("Seesaw: one PID - use K or KR");
            return;
        }
        if (found==3){
            Kp_roll=n[0];
            Ki_roll=n[1];
            Kd_roll=n[2];
        }
        reply_gains(line[1]=='R');
    }
    else if (line[0]=='S' && line[1]!='T'){ // S,deg / SR,deg (not STATUS). SP is ignored.
        if (run_state==0 && found>=1 && line[1]!='P'){
            sp_roll=clamp_sp(n[0]);         // while holding (G) the beam goes there now
            pid_reset();                    // new target: start the integral fresh
        }
        reply_setpoint();
    }
    else if (line[0]=='R'){                 // R,from,to,ms: step test
        if (found!=3) tuner_reply("R,from,to,ms   e.g. R,0,10,3000");
        else if (run_state!=0 || data_complete!=0) tuner_reply("Busy: a run or its data is still going - wait for RUN_END");
        else{
            if (n[2]>20000) n[2]=20000;     // the recording holds 20 s at most
            if (tuner_ble_output && n[2]>PHONE_MAX_MS) n[2]=PHONE_MAX_MS;
            if (n[2]<100) n[2]=100;
            a[0]=n[0];
            a[1]=n[1];
            start_run(0, 2, a, n[2]);
            sprintf(s, "Step test started: %s -> %s deg (no data is sent until it is done)",
                    fstr(t1, seq_a[0], 1), fstr(t2, seq_a[1], 1));
            tuner_reply(s);
        }
    }
    else if (line[0]=='Q'){                 // Q,ms,a1,a2,...: sequence of angles
        if (found<3) tuner_reply("Q,ms,a1,a2,...  e.g. Q,3000,0,15,-15,10,0 (up to 5 angles)");
        else if (run_state!=0 || data_complete!=0) tuner_reply("Busy: a run or its data is still going - wait for RUN_END");
        else{
            for (j=0;j<found-1;j++) a[j]=n[j+1];
            most=(tuner_ble_output ? PHONE_MAX_MS : 20000)/(float)(found-2);    // all steps together
            if (n[0]>most) n[0]=most;
            if (n[0]<500) n[0]=500;
            start_run(2, found-1, a, n[0]);
            sprintf(s, "Sequence started:");
            for (j=0;j<seq_n;j++) sprintf(s+strlen(s), "%s %s", j ? " >" : "", fstr(t1, seq_a[j], 1));
            sprintf(s+strlen(s), " deg, %d ms each (no data until it is done)", seq_ms);
            tuner_reply(s);
        }
    }
    else if (line[0]=='L'){                 // L,1 or L,0: live D lines to the PC (the phone gets P lines anyway)
        if (!tuner_ble_output) live_on=(line[2]=='1');
    }
    else if (line[0]=='X'){                 // KILL
        motors_off();
        if (run_state!=0 || run_stopped==1){    // a run: close it
            run_state=0;
            tuner_reply("RUN_END");
        }
        run_state=0;
        run_stopped=0;                      // already ended here, main() must not end it again
        tuner_reply("KILL - motors off");
    }
    else if (line[0]=='G'){                 // PID on, hold the target angle
        pid_reset();
        motor_mode=1;
        sprintf(s, "PID on, holding %s deg (S,deg moves it)", fstr(t1, sp_roll, 1));
        tuner_reply(s);
    }
    else if (line[0]=='M'){                 // manual: M,t  /  M,left,right  (M,fl,fr,rl,rr: the first two)
        if (found==1 || found==2 || found==4){
            man_us[1]=clamp_us(n[0]);
            man_us[2]=clamp_us(found==1 ? n[0] : n[1]);
            man_us[3]=man_us[4]=PULSE_OFF;
            motor_mode=2;
            sprintf(s, "Manual: left (ESC 1) %d  right (ESC 2) %d us", (int)man_us[1], (int)man_us[2]);
            tuner_reply(s);
        }
    }
    else if (line[0]=='B'){                 // B,T  (B,a,b from an old app: the average)
        if (found==1) throttle=clamp_us(n[0]);
        if (found==2) throttle=clamp_us((n[0]+n[1])/2);
        sprintf(s, "BASE,%d,%d", (int)throttle, (int)throttle);
        tuner_reply(s);
    }
    else if (line[0]=='U'){                 // U,rate: soft-start speed in us per second
        if (found==1){
            if (n[0]<25) n[0]=25;
            if (n[0]>1000) n[0]=1000;
            ramp_rate=n[0];
        }
        sprintf(s, "RAMP,%d us/s", (int)ramp_rate);
        tuner_reply(s);
    }
    else if (line[0]=='O'){                 // O,left,right (or O,fl,fr,rl,rr): live +/- us, works while running
        if (found==2 || found==4){
            set_motor_adj(1, n[0]);
            set_motor_adj(2, n[1]);
        }
        reply_offsets();                    // O alone: just report
    }
    else if (line[0]=='Z'){                 // zero the angle where the beam is now
        roll_offset=roll_offset+ang_roll;
        pitch_offset=pitch_offset+ang_pitch;
        sprintf(s, "Angle zeroed (offset %s deg)", fstr(t1, roll_offset, 2));
        tuner_reply(s);
    }
    else if (line[0]=='C'){                 // calibrate (also clears an IMU error, no reflash needed)
        if (run_state!=0 || run_stopped==1){
            run_state=0;
            tuner_reply("RUN_END");
        }
        run_state=0;
        run_stopped=0;
        calibrate_now();
        tuner_reply("Calibrated");
    }
    else if (line[0]=='?'){
        tuner_help();
    }
    else{
        sprintf(s, "Unknown command: %.40s  (? = help)", line);
        tuner_reply(s);
    }
}

// ---------------------------------------------------------------------------------------------
// void tuner_send_live(void)
//   Sends one live D line: angle, target, ESC 1, P/I/D, ESC 2, roll, pitch.
// ---------------------------------------------------------------------------------------------
void tuner_send_live(void)
{
    char s[120], t1[16], t2[16], t3[16], t4[16], t5[16], t6[16], t7[16], t8[16], t9[16];

    sprintf(s, "D,%lu,%s,%s,%s,%s,%s,%s,%s,%s,%s", loop_count*4,
            fstr(t1, ang_roll, 2), fstr(t2, sp_roll, 2), fstr(t3, motor_us[1], 0),
            fstr(t4, p_term, 1), fstr(t5, i_term, 1), fstr(t6, d_term, 1),
            fstr(t7, motor_us[2], 0), fstr(t8, ang_roll, 2), fstr(t9, ang_pitch, 2));
    putsU2(s);
}

// ---------------------------------------------------------------------------------------------
// void tuner_send_run(void)
//   Sends the recording to the PC, one D line per call (t from the first step), so commands
//   still work meanwhile.
// ---------------------------------------------------------------------------------------------
void tuner_send_run(void)
{
    // ONE line per call (main calls it once per 4 ms loop while data_complete = 1).
    // main() keeps reading commands between lines: the H heartbeat and X still work
    // while a 20 s recording is being sent.
    char s[160], t[9][16];
    int k;

    if (dump_k<0){
        putsU2("RUN_BEGIN");
        dump_k=0;
        return;
    }
    if (dump_k<run_total){
        k=dump_k;
        sprintf(s, "D,%d,%s,%s,%s,%s,%s,%s,%s,%s,+0.00", (k-PRE_STEP)*4,
                fstr(t[0], data_roll[k], 2), fstr(t[1], data_sp_roll[k], 2), fstr(t[2], data_m1[k], 0),
                fstr(t[3], data_p[k], 1), fstr(t[4], data_i[k], 1), fstr(t[5], data_d[k], 1),
                fstr(t[6], data_m2[k], 0), fstr(t[7], data_roll[k], 2));
        putsU2(s);
        dump_k++;
        return;
    }
    putsU2("RUN_END");
    dump_k=-1;
    data_complete=0;                        // ready for the next run
}

// ---------------------------------------------------------------------------------------------
// int round_i(float v)
//   Rounds a float to the nearest int.
// ---------------------------------------------------------------------------------------------
int round_i(float v)                        // nearest whole number
{
    if (v<0) return (int)(v-0.5f);
    return (int)(v+0.5f);
}

// ---------------------------------------------------------------------------------------------
// void tuner_send_run_phone(void)
//   Sends the recording to the phone when the Bluetooth queue has room: every 1st / 2nd / 4th
//   sample with one point exactly at t = 0; a sequence adds its angles to RUN_BEGIN.
// ---------------------------------------------------------------------------------------------
// Recorded run to the PHONE. main() calls this every pass while data_complete = 1.
// It only adds a line when the Bluetooth send queue has room, so it never waits.
// Nothing else goes to the phone until RUN_END (except replies and DISARMED).
// Long runs are thinned out (dec = 2 or 4). The points start at sample PRE_STEP % dec, so one
// point lands exactly on the first step (t = 0).
void tuner_send_run_phone(void)
{
    char s[200], t1[16], t2[16], t3[16], t4[16], t5[16];
    int j, k, n, dec, off, points;

    if (!ble_connected){                    // phone gone: drop the data, ready for the next run
        dump_k=-1;
        data_complete=0;
        return;
    }
    if (ble_room()<190) return;             // queue busy: try again next pass
    dec=(run_total>DEC4_FROM) ? 4 : (run_total>DEC2_FROM ? 2 : 1);
    off=PRE_STEP%dec;                       // sample of point 0
    points=(run_total-off+dec-1)/dec;
    if (dump_k<0){
        sprintf(s, "RUN_BEGIN,%d,%d,%s,%s,%d,%d,%s,%s,%s,1,%s,%s,%s,%d,%d", points, PRE_STEP/dec,
                fstr(t1, seq_a[0], 1), fstr(t2, seq_a[1], 1), (int)throttle, (int)throttle,
                fstr(t3, Kp_roll, 4), fstr(t4, Ki_roll, 4), fstr(t5, Kd_roll, 4),
                t3, t4, t5, dec, run_kind);
        if (run_kind==2){                   // sequence: ms per step, how many angles, the angles
            sprintf(s+strlen(s), ",%d,%d", seq_ms, seq_n);
            for (j=0;j<seq_n;j++) sprintf(s+strlen(s), ",%s", fstr(t1, seq_a[j], 1));
        }
        ble_print(s);
        dump_k=0;
        return;
    }
    if (dump_k<points){
        sprintf(s, "RD,%d", dump_k);        // index of the first point on this line
        for (j=dump_k; j<dump_k+8 && j<points; j++){
            k=off+j*dec;
            n=strlen(s);
            sprintf(s+n, ",%d,%d", round_i(data_roll[k]*10), round_i(data_rc[k]));
        }
        ble_print(s);
        dump_k=j;
        return;
    }
    ble_print("RUN_END");
    dump_k=-1;
    data_complete=0;                        // ready for the next run
}

// ---------------------------------------------------------------------------------------------
// int tuner_run_is_phone(void)
//   1 if the step test in progress was started from the phone.
// ---------------------------------------------------------------------------------------------
int tuner_run_is_phone(void) { return run_phone; }

// ---- called from the 4 ms interrupt ----

// ---------------------------------------------------------------------------------------------
// void tuner_setpoint_step(void)
//   Runs every 4 ms in a run: waits for the soft start, holds the first angle 1 s, then steps
//   to each next angle every ms (step test or sequence).
// ---------------------------------------------------------------------------------------------
void tuner_setpoint_step(void)
{
    int j;

    if (run_state!=0 && motor_mode!=1){
        run_state=0;                        // the motors were turned off: main() ends the run
        run_stopped=1;
        return;
    }
    if (run_state==1){                      // holding the start angle for 1 s
        sp_roll=seq_a[0];
        if (!ramp_done()) return;           // wait until the soft start has reached the throttle
        run_count--;
        if (run_count<=0) run_state=2;      // run_count is 0 now: recording starts at sample 0
    }
    else if (run_state==2 && run_count>=PRE_STEP && seq_samples>0){
        if ((run_count-PRE_STEP)%seq_samples==0){   // THE STEPS: t = 0, ms, 2 ms, ...
            j=(run_count-PRE_STEP)/seq_samples+1;
            if (j<seq_n) sp_roll=seq_a[j];
        }
    }
}

// ---------------------------------------------------------------------------------------------
// void tuner_record(void)
//   Runs every 4 ms while a run records: stores the beam angle, target, both ESC pulses, RC and
//   P/I/D; at the end the motors stop and the data is ready.
// ---------------------------------------------------------------------------------------------
void tuner_record(void)
{
    if (run_state!=2) return;

    data_roll[run_count]=ang_roll;          // data[i] = ...
    data_sp_roll[run_count]=sp_roll;
    data_m1[run_count]=motor_us[1];
    data_m2[run_count]=motor_us[2];
    data_rc[run_count]=roll_comp;
    data_p[run_count]=p_term;
    data_i[run_count]=i_term;
    data_d[run_count]=d_term;
    run_count++;
    if (run_count>=run_total){
        run_state=0;
        motor_mode=0;                       // professor: motors stop at the end of every run (1000 us,
                                            // still armed), so nothing runs while the data is sent
        data_complete=1;                    // professor's flag: main() sends it all now
    }
}
