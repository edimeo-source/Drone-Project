/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/06_seesaw_v3.0_autotune/Seesaw.X/tuner.c
 *  What    : Commands from the PC (Seesaw Tuner 2.0): gains, target (-25..25), step tests (R),
 *            sequences (Q), manual M,l,r, motor +/- O,l,r, AUTO-TUNE (AT, ATS, ATR) and
 *            FINE-TUNE (FT, FTX, KG, SF); records every run every 4 ms and sends it after.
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
 *  FUNCTIONS IN THIS FILE (each has a title block above it): tuner_set_ble_output(),
 *    tuner_reply(), axis_name(), read_numbers(), clamp_us(), tuner_help(), reply_ff(),
 *    reply_at_settings(), reply_kg(), reply_setpoint(), clamp_ff(), reply_offsets(),
 *    reply_gains(), set_gains(), tuner_command(), plus_pair(), minus_pair(), tuner_send_live(),
 *    tuner_send_run(), round_i(), tuner_send_run_phone(), tuner_run_is_phone(),
 *    tuner_run_kind(), tuner_at_apply(), tuner_at_report(), tuner_at_record_on(),
 *    tuner_at_end(), step_setpoint(), step_calm(), tuner_setpoint_step(), tuner_record(),
 *    tuner_ft_setup(), tuner_ft_record_start(), tuner_ft_record_stop(), tuner_ft_finish(),
 *    tuner_ft_send(), tuner_ft_gain_replies()
 * ============================================================================================ */

// tuner.c - Ethan DiMeo, ELC275 capstone (seesaw v3.0 = the drone v3.9 code with rig.h RIG_SEESAW)
# include <p32xxxx.h>
# include <xc.h>
# include <stdio.h>
# include <stdlib.h>
# include <string.h>
# include <math.h>           // fabsf (seesaw: fine-tune steps kept off the posts)
# include "tuner.h"
# include "control.h"
# include "motors.h"
# include "imu.h"
# include "uart.h"
# include "bluefruit.h"
# include "autotune.h"
# include "finetune.h"
# include "rig.h"

// Commands from the PHONE APP (Bluetooth) or the PC TUNER (USB, pid_tuner_ble.py).
// Both use the same commands; each reply goes back to whichever one asked.
//
// v3.0: TWO PIDs (roll, pitch). Pick the axis first, tune it alone, then the other, then both.
// v3.1: O,fl,fr,rl,rr = live +/- per motor (the app's motor buttons), e.g. to stop a yaw spin.
// v3.3: AUTO-TUNE (autotune.c) and the lean offsets:
//   AT  /  AT,rule   auto-tune the selected axis (A,1 or A,2 only, armed, on the dowel).
//                    rule 1 = soft, 2 = normal (default), 3 = firm. Soft start, two relay tests,
//                    motors stop, then: ATRES / ATG lines, the gains are applied (AR or AP + FF),
//                    then the recording (RUN_BEGIN ... RUN_END, like a step test).
//   ATS,d1,d2,h1,h2  auto-tune settings (0 or missing = keep): d1 rate relay us (40),
//                    d2 angle relay deg/s (30), h1 rate hysteresis deg/s (5), h2 angle hysteresis deg (0.3)
//   ATR,rule         apply another rule's gains from the last good auto-tune (no motors needed)
//   F  /  F,r,p  /  FR,us  /  FP,us   lean offsets (us added to RC / PC). Reply FF,roll,pitch
// v3.5: YAW, SMOOTHED TARGETS and the FINE TUNER (finetune.c):
//   A,4              YAW only (on the ground, thrust just under liftoff; v3.7: RC and PC hold it level).
//                    A,3 = all three.
//   KY,kp,ki,kd      yaw gains (PIC answers AY)       SY,deg  yaw target, + = nose left, from the
//                    heading the motors started at     FY,us   yaw offset (stops a slow spin)
//   F,r,p,y          all three lean offsets.  FF replies now have 3 numbers: FF,roll,pitch,yaw
//   SF,tau           target smoothing time in s (0 = raw steps; 0.03-1). Reply SMOOTH,tau
//   KG / KG,r,p      dowel pull, us x sin(target), added on the dowel only (A,1 / A,2). The fine
//                    tuner learns it. Reply KG,roll,pitch
//   FT / FT,amp / FT,amp,trials   fine-tune the selected axis (A,1 / A,2 on the dowel, A,4 on the
//                    ground): step trials of amp deg (10, yaw 45), up to "trials" (16). Replies:
//                    FTT,trial,kind,kp,ki,kd,os%,settle_s,err%,hold%,cost,what   (one per trial)
//                    FTDONE,axis,pass,kp,ki,kd,os%,settle_s,err%,hold%,os_spread%,ts_spread_s,lean,trials,kept
//                    then AR / AP / AY + FF, then the last check trial's recording (kind 2)
//                    FTFAIL,code,text   if it was stopped
//   FTX              stop the fine-tune (keeps the best gains so far, motors off)
//   SETPOINT replies have 3 numbers: SETPOINT,roll,pitch,yaw.  AT works on A,4 too (yaw relay sizes:
//   ATS while A,4 is selected).  Step tests (R) now wait until the axis is calm before the step.
// Tuner -> PIC (one line each):
//   A,1 / A,2 / A,3  axis: 1 = ROLL only, 2 = PITCH only, 3 = BOTH (motors must be off)
//   K,kp,ki,kd       gains of the selected axis (BOTH: both axes get them)  (PIC answers A,kp,ki,kd)
//   KR,kp,ki,kd      roll gains      KP,kp,ki,kd   pitch gains           (PIC answers AR / AP)
//   S,deg            setpoint of the selected axis (BOTH: S,roll,pitch, or one number for both)
//   SR,deg  SP,deg   roll setpoint / pitch setpoint, any time
//   R,from,to,ms     step test on the selected axis (BOTH: both axes step): PID on, soft start,
//                    hold "from" 1 s, step to "to", record ms
//   G                PID on, hold the setpoints (no step test)
//   B,T              desired throttle T for all 4 motors, us   (B,f,b from an old app: T = average)
//   M,t              manual, PID off: all 4 motors at t us     - for finding liftoff (professor's step 1)
//   M,f,b            manual: front pair f, back pair b         M,fl,fr,rl,rr   each motor
//   U,rate           soft-start speed, us per second (25..1000, starts at 100)
//   L,1  /  L,0      live data on / off (PC)
//   X                KILL: all motors off
//   Z                zero the angles: hold the drone level, then send Z (roll AND pitch)
//   C                calibrate (motors off, drone still and level for 2 s). Also clears an IMU error.
//   ?                list the commands
//   (ARM, H, STOP, STATUS are handled in main.c)
// PIC -> PC tuner (USB):
//   D,t_ms,angle,setpoint,plus_us,P,I,D,minus_us,roll,pitch        one sample
//     angle/setpoint/P/I/D are the graphed axis (roll in ROLL mode, else pitch).
//     plus/minus = the pulse of the pair that gets +comp / -comp:
//     PITCH: front pair / back pair     ROLL: left pair / right pair     BOTH: front / back average
//   BOTH mode adds:  ,sp_roll,sp_pitch,esc1,esc2,esc3,esc4,RC,PC
//   RUN_BEGIN ... D lines ... RUN_END                 a recorded step test (t_ms from the step)
// PIC -> phone (Bluetooth is slow, ~1-3 kB/s at best, so the phone gets short lines):
//   A,kp,ki,kd   AR,...  AP,...                      gains now in use
//   AXIS,n,NAME                                      axis now selected
//   BASE,T,T                                         throttle now in use (two equal numbers: old apps read front,back)
//   RUN_BEGIN,samples,pre,from,to,T,T,kp,ki,kd,axis,kp_r,ki_r,kd_r
//       kp,ki,kd = graphed axis (pitch in BOTH), kp_r.. = roll gains
//   ROLL or PITCH:  RD,k,a,u,a,u,...   8 samples a line: a = angle x 10 (0.1 deg), u = RC or PC (us)
//   BOTH:           RD,k,r,p,rc,pc,...  4 samples a line: r, p = roll, pitch x 10
//   RUN_END
//   The phone rebuilds the 4 pulses with the same mixer as the 4 ms loop (1100..2000 us).
//   v3.3: RUN_BEGIN has 2 more numbers at the end: dec (samples per point: 1 for a step test,
//   4 for an auto-tune) and kind (0 = step test, 1 = auto-tune). In an auto-tune run "pre" is 0,
//   "from" = "to" = the target, and the PC D lines carry P = relay command, I = bias, D = rate.
// Auto-tune results (to whoever started it):
//   ATRES,axis,rule,Ku1,Tu1,a1,Ku2,Tu2,a2,bias,chatter   ATG,1|2|3,kp,ki,kd   ATFAIL,code,text
//
// Professor's rule for step tests: record EVERY 4 ms sample into arrays inside the
// interrupt (data[i] = ...), send NOTHING while recording, set data_complete = 1 when
// the arrays are full, and only then does main() send everything at once.
// That way printing can never make the 4 ms loop miss a sample.


static int tuner_ble_output=0;     // 1 while a command from the phone is being handled
static int run_phone=0;           // 1 = the step test was started from the phone (send the data there)
static int run_axis=2;            // axis_mode when the step test started
#if RIG_SEESAW
#define SEQ_MAX 5                 // seesaw: a sequence (Q) holds up to 5 angles
static int seq_n=2;               // angles in the run (a step test = 2: from, to)
static float seq_a[SEQ_MAX];      // the angles
static int seq_samples=0;         // samples between two steps (0 = a step test: only the one step)
#endif
static int dump_k=-1;             // step-test dump: -1 = not started, else the next sample to send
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

#define PRE_STEP   50       // samples kept from before the step (0.2 s)
#define RUN_MAX    5050     // longest recording: 0.2 s + 20 s = 5050 samples (13 arrays x 20 KB = 263 KB of 512 KB RAM)
#define PHONE_MAX_MS 15000  // from the phone: 15 s at most (it takes the slow Bluetooth link 15-60 s to send)
#define HOLD_LOOPS 250      // hold the start angle 1 s (after the soft start) before the step
#define AT_PHONE_DEC 4      // auto-tune data to the phone: every 4th sample (62.5 points per second)
#define FT_PHONE_DEC 3      // fine-tune check trial to the phone: every 3rd sample
#define CALM_LOOPS 50       // step test: calm for 0.2 s in a row before the step ...
#define CALM_MAX   750      // ... but step anyway after 3 s more

volatile int display_on=1;
volatile int live_on=0;
volatile int run_state=0;          // 0 none, 1 step: holding, 2 step: recording, 3 auto-tune: spinning up, 4 auto-tune: recording,
                                   // 5 fine-tune: recording a trial, 6 fine-tune: between trials
static int run_kind=0;            // 0 = step test, 1 = auto-tune, 2 = fine-tune check (what the last recording was)
static int run_yaw=0;             // 1 = the yaw PID was on during the run (BOTH runs then also send RY lines)
static int calm_count=0, calm_extra=0;  // step test: the calm wait before the step
static int run_pre=PRE_STEP;      // samples before t = 0 in the recording (0 for an auto-tune)
volatile int data_complete=0;
volatile int run_stopped=0;
volatile int run_count=0;
volatile int run_total=0;
volatile float run_from=0, run_to=0;

// the recording: one entry every 4 ms
float data_roll[RUN_MAX], data_pitch[RUN_MAX], data_sp_roll[RUN_MAX], data_sp_pitch[RUN_MAX];
float data_m1[RUN_MAX], data_m2[RUN_MAX], data_m3[RUN_MAX], data_m4[RUN_MAX];
float data_rc[RUN_MAX], data_pc[RUN_MAX], data_p[RUN_MAX], data_i[RUN_MAX], data_d[RUN_MAX];
float data_yaw[RUN_MAX], data_sp_yaw[RUN_MAX], data_yc[RUN_MAX];   // v3.5

// ---------------------------------------------------------------------------------------------
// const char *axis_name(int a)
//   Returns ROLL, PITCH, BOTH or YAW for axis 1, 2, 3 or 4.
// ---------------------------------------------------------------------------------------------
const char *axis_name(int a)
{
    if (a==1) return "ROLL";
    if (a==2) return "PITCH";
    if (a==4) return "YAW";
    return "BOTH";
}

// ---------------------------------------------------------------------------------------------
// int read_numbers(char *line, float *n)
//   Reads up to 4 numbers after the first comma ('M,1200,1250,1300,1350' -> 4 values). Returns
//   how many.
// ---------------------------------------------------------------------------------------------
// Read up to 6 numbers after the command letters: "K,2.5,0,0.4" -> 2.5, 0, 0.4 and
// "KR,1,0,0.2" -> 1, 0, 0.2 (6 for the seesaw's Q,ms,a1..a5). Returns how many it found.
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
//   Lists the tuner commands (v3.5 adds A,4, KY / SY / FY, SF, KG, FT / FTX).
// ---------------------------------------------------------------------------------------------
void tuner_help(void)
{
#if RIG_SEESAW
    tuner_reply("SEESAW: one PID on the beam angle (+ = LEFT arm up). ESC 1 left = T + RC, ESC 2 right = T - RC.");
    tuner_reply("K,kp,ki,kd (= KR)  S,deg (-25..25)  G = hold  R,from,to,ms = step test  Q,ms,a1,a2,.. = sequence");
    tuner_reply("B,T throttle  U,us_per_s soft start  M,left,right manual  O,left,right live +/- us  F,us lean offset");
    tuner_reply("AT / AT,rule = AUTO-TUNE the beam (1 soft 2 normal 3 firm)  ATS,d1,d2,h1,h2  ATR,rule");
    tuner_reply("FT / FT,amp / FT,amp,trials = FINE-TUNE with step trials   FTX = stop it   KG = the beam's pull");
    tuner_reply("SF,tau target smoothing s (0 = raw steps)   Z = zero  C = calibrate  STATUS  ARM  H  X = KILL");
    return;
#endif
    tuner_reply("Axis: A,1=ROLL  A,2=PITCH  A,3=BOTH (roll+pitch+yaw)  A,4=YAW (motors off).  ARM  H  X=KILL  ?=help");
    tuner_reply("K,kp,ki,kd (selected axis)  KR,..  KP,..   S,deg  SR,deg  SP,deg   R,from,to,ms   G=PID on");
    tuner_reply("B,T throttle   M,t / M,f,b / M,fl,fr,rl,rr manual   U,us_per_s ramp   Z=zero  C=calibrate  STATUS");
    tuner_reply("O,fl,fr,rl,rr = live +/- us per motor (any time, +/-200)   O = show them");
    tuner_reply("AT / AT,rule = auto-tune the selected axis (1 soft 2 normal 3 firm)  ATS,d1,d2,h1,h2  ATR,rule");
    tuner_reply("F = lean offsets  F,r,p,y  FR,us  FP,us  FY,us  (us added to RC / PC / YC; the tuners set them)");
    tuner_reply("KY,kp,ki,kd yaw gains   SY,deg yaw target   SF,tau target smoothing s (0 = raw steps)   KG,r,p dowel pull");
    tuner_reply("FT / FT,amp / FT,amp,trials = fine-tune the selected axis with step trials   FTX = stop it");
}

// ---------------------------------------------------------------------------------------------
// void reply_ff(void)
//   Replies FF,roll,pitch,yaw: the lean offsets (us) in use.
// ---------------------------------------------------------------------------------------------
void reply_ff(void)             // FF,roll,pitch,yaw  (lean offsets, us)
{
    char s[70], t1[16], t2[16], t3[16];
    sprintf(s, "FF,%s,%s,%s", fstr(t1, ff_roll, 1), fstr(t2, ff_pitch, 1), fstr(t3, ff_yaw, 1));
    tuner_reply(s);
}

// ---------------------------------------------------------------------------------------------
// void reply_at_settings(void)
//   Replies ATSET,d1,d2,h1,h2,rule: the auto-tune relay sizes, bands and rule (the yaw set
//   while A,4 is selected).
// ---------------------------------------------------------------------------------------------
void reply_at_settings(void)    // ATSET,d1,d2,h1,h2,rule  (the yaw set while A,4 is selected)
{
    char s[80], t1[16], t2[16], t3[16], t4[16];
    if (axis_mode==4)
        sprintf(s, "ATSET,%s,%s,%s,%s,%d", fstr(t1, at_d1y, 1), fstr(t2, at_d2y, 1), fstr(t3, at_h1y, 1),
                fstr(t4, at_h2y, 2), at_rule);
    else
        sprintf(s, "ATSET,%s,%s,%s,%s,%d", fstr(t1, at_d1, 1), fstr(t2, at_d2, 1), fstr(t3, at_h1, 1),
                fstr(t4, at_h2, 2), at_rule);
    tuner_reply(s);
}

// ---------------------------------------------------------------------------------------------
// void reply_kg(void)
//   Replies KG,roll,pitch: the dowel pull (us x sin(target)), used on the dowel only.
// ---------------------------------------------------------------------------------------------
void reply_kg(void)             // KG,roll,pitch  (dowel pull, us x sin(target), dowel only)
{
    char s[60], t1[16], t2[16];
    sprintf(s, "KG,%s,%s", fstr(t1, kg_roll, 1), fstr(t2, kg_pitch, 1));
    tuner_reply(s);
}

// ---------------------------------------------------------------------------------------------
// void reply_setpoint(void)
//   Replies SETPOINT,roll,0: the target angle in use.
// ---------------------------------------------------------------------------------------------
void reply_setpoint(void)       // SETPOINT,roll,pitch,yaw
{
    char s[70], t1[16], t2[16], t3[16];
    sprintf(s, "SETPOINT,%s,%s,%s", fstr(t1, sp_roll, 1), fstr(t2, sp_pitch, 1), fstr(t3, sp_yaw, 1));
    tuner_reply(s);
}

// ---------------------------------------------------------------------------------------------
// float clamp_ff(float v)
//   Keeps a lean offset inside +/-200 us (0 if it is not a number).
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
//   Replies OFFS,fl,fr,rl,rr: the live +/- (us) each motor is using.
// ---------------------------------------------------------------------------------------------
void reply_offsets(void)        // OFFS,fl,fr,rl,rr  (live +/- per motor, us)
{
    char s[60];
    sprintf(s, "OFFS,%d,%d,%d,%d", (int)motor_adj[1], (int)motor_adj[2], (int)motor_adj[3], (int)motor_adj[4]);
    tuner_reply(s);
}

// ---------------------------------------------------------------------------------------------
// void reply_gains(char which)
//   Replies with gains in use: AR = roll, AP = pitch, AY = yaw, A = the selected axis (pitch in
//   Both).
// ---------------------------------------------------------------------------------------------
void reply_gains(char which)    // 'R' = AR line, 'P' = AP line, 'Y' = AY line, 0 = A line (selected axis, BOTH -> pitch)
{
    char s[80], t1[16], t2[16], t3[16];
    if (which=='Y' || (which==0 && axis_mode==4))
        sprintf(s, "%s,%s,%s,%s", which ? "AY" : "A", fstr(t1, Kp_yaw, 4), fstr(t2, Ki_yaw, 4), fstr(t3, Kd_yaw, 4));
    else if (which=='R' || (which==0 && axis_mode==1))
        sprintf(s, "%s,%s,%s,%s", which ? "AR" : "A", fstr(t1, Kp_roll, 4), fstr(t2, Ki_roll, 4), fstr(t3, Kd_roll, 4));
    else
        sprintf(s, "%s,%s,%s,%s", which ? "AP" : "A", fstr(t1, Kp_pitch, 4), fstr(t2, Ki_pitch, 4), fstr(t3, Kd_pitch, 4));
    tuner_reply(s);
}

// ---------------------------------------------------------------------------------------------
// void set_gains(int axis, float kp, float ki, float kd)
//   Stores Kp, Ki, Kd for one axis (1 = roll, 2 = pitch).
// ---------------------------------------------------------------------------------------------
void set_gains(int axis, float kp, float ki, float kd)     // axis 1 = roll, 2 = pitch, 4 = yaw
{
    if (kp<0) kp=0;             // negative gains would push the wrong way
    if (ki<0) ki=0;
    if (kd<0) kd=0;
    if (axis==1){
        Kp_roll=kp;
        Ki_roll=ki;
        Kd_roll=kd;
    }
    else if (axis==4){
        Kp_yaw=kp;
        Ki_yaw=ki;
        Kd_yaw=kd;
    }
    else{
        Kp_pitch=kp;
        Ki_pitch=ki;
        Kd_pitch=kd;
    }
}

// ---------------------------------------------------------------------------------------------
// void tuner_command(char *line)
//   Runs one tuner command: A axis (1-4), K/KR/KP/KY gains, S/SR/SP/SY targets, R step test, G
//   hold, M manual, B throttle, U soft start, O motor +/-, F/FR/FP/FY lean offsets, SF
//   smoothing, KG dowel pull, AT / ATS / ATR auto-tune, FT / FTX fine-tune, Z, C, X, L.
// ---------------------------------------------------------------------------------------------
void tuner_command(char *line)
{
    char s[160], t1[16], t2[16];
    float n[6]={0, 0, 0, 0, 0, 0};
    int found;

    display_on=0;                           // the tuner is talking: stop the PuTTY lines
    found=read_numbers(line, n);

    if ((line[0]=='R' || line[0]=='Q' || line[0]=='G' || line[0]=='M' ||
         (line[0]=='A' && line[1]=='T' && (line[2]==0 || line[2]==',')) ||
         (line[0]=='F' && line[1]=='T' && (line[2]==0 || line[2]==','))) && !control_can_start()){
        tuner_reply("Start blocked. Send ARM and wait for ESC startup, then start again.");
        return;
    }

    if (line[0]=='F' && line[1]=='T' && line[2]=='X'){     // FTX: stop the fine-tune
        if (ft_state!=0) finetune_user_stop();
        else tuner_reply("No fine-tune running");
    }
    else if (line[0]=='F' && line[1]=='T'){                // FT / FT,amp / FT,amp,trials
        if (axis_mode!=1 && axis_mode!=2 && axis_mode!=4)
            tuner_reply("FTFAIL,10,fine-tune needs A,1 or A,2 (on the dowel) or A,4 (yaw, on the ground)");
        else if (motor_mode==2) tuner_reply("FTFAIL,11,manual mode is on - send X first");
        else if (run_state!=0 || data_complete!=0 || ft_state!=0 || at_state!=0)
            tuner_reply("FTFAIL,12,a run or its data is still busy - wait for RUN_END");
        else if ((axis_mode==1 ? Kp_roll : (axis_mode==4 ? Kp_yaw : Kp_pitch))<=0)
            tuner_reply("FTFAIL,13,this axis has no gains yet - run the auto-tune (AT) first, or set K");
        else{
            float lo=(axis_mode==4) ? 10.0f : 2.0f, hi=(axis_mode==4) ? 90.0f : 20.0f;
            ft_amp=(axis_mode==4) ? 45.0f : 10.0f;
            ft_max=16;
            if (found>=1 && n[0]!=0) ft_amp=(n[0]<0) ? -n[0] : n[0];
            if (ft_amp<lo) ft_amp=lo;
            if (ft_amp>hi) ft_amp=hi;
#if RIG_SEESAW
            if (ft_amp>SP_LIMIT-fabsf(sp_roll)) ft_amp=SP_LIMIT-fabsf(sp_roll);   // seesaw: the steps stay off the posts
            if (ft_amp<lo) ft_amp=lo;
#endif
            if (found>=2 && n[1]>0) ft_max=(n[1]<4) ? 4 : (n[1]>40 ? 40 : (int)n[1]);
            if (motor_mode==0){                     // starting from rest: integrals fresh, heading = 0
                pid_reset();
                control_zero_heading();
            }
            run_phone=tuner_ble_output;     // the trial lines and results go back to whoever started it
            finetune_start(axis_mode);
            motor_mode=1;                   // set last: the interrupt takes it from here
            sprintf(s, "FT started on %s: steps of %d deg up and back, up to %d trials. No graph until it is done.",
                    axis_name(axis_mode), (int)(ft_amp+0.5f), ft_max);
            tuner_reply(s);
        }
    }
    else if (line[0]=='S' && line[1]=='F'){                // SF,tau: target smoothing time, s
        if (found==1){
            if (n[0]<=0) ref_tau=0;
            else ref_tau=(n[0]<0.03f) ? 0.03f : (n[0]>1.0f ? 1.0f : n[0]);
        }
        sprintf(s, "SMOOTH,%s", fstr(t1, ref_tau, 2));
        tuner_reply(s);
    }
    else if (line[0]=='A' && line[1]=='T' && line[2]=='S'){     // ATS,d1,d2,h1,h2: auto-tune settings
        if (axis_mode==4){                  // the yaw relay sizes are separate (yaw needs bigger ones)
            if (found>=1 && n[0]>0) at_d1y=(n[0]<20) ? 20 : (n[0]>200 ? 200 : n[0]);
            if (found>=2 && n[1]>0) at_d2y=(n[1]<10) ? 10 : (n[1]>120 ? 120 : n[1]);
            if (found>=3 && n[2]>0) at_h1y=(n[2]<1) ? 1 : (n[2]>40 ? 40 : n[2]);
            if (found>=4 && n[3]>0) at_h2y=(n[3]<0.2f) ? 0.2f : (n[3]>10 ? 10 : n[3]);
        }
        else{
            if (found>=1 && n[0]>0) at_d1=(n[0]<10) ? 10 : (n[0]>150 ? 150 : n[0]);
            if (found>=2 && n[1]>0) at_d2=(n[1]<5) ? 5 : (n[1]>90 ? 90 : n[1]);
            if (found>=3 && n[2]>0) at_h1=(n[2]<1) ? 1 : (n[2]>40 ? 40 : n[2]);
            if (found>=4 && n[3]>0) at_h2=(n[3]<0.05f) ? 0.05f : (n[3]>3 ? 3 : n[3]);
        }
        reply_at_settings();
    }
    else if (line[0]=='A' && line[1]=='T' && line[2]=='R'){    // ATR,rule: apply another rule
        if (found==1 && n[0]>=1 && n[0]<=3 && at_valid){
            at_rule=(int)n[0];
            tuner_at_apply();
        }
        else tuner_reply(at_valid ? "ATR,rule: rule is 1, 2 or 3" : "No good auto-tune yet: run AT first");
    }
    else if (line[0]=='A' && line[1]=='T'){                 // AT / AT,rule: start the auto-tune
        if (axis_mode!=1 && axis_mode!=2 && axis_mode!=4)
            tuner_reply("ATFAIL,10,auto-tune needs A,1 or A,2 (one axis on the dowel) or A,4 (yaw, on the ground)");
        else if (motor_mode==2) tuner_reply("ATFAIL,11,manual mode is on - send X first");
        else if (run_state!=0 || data_complete!=0 || ft_state!=0) tuner_reply("ATFAIL,12,a run or its data is still busy - wait for RUN_END");
        else{
            if (found==1 && n[0]>=1 && n[0]<=3) at_rule=(int)n[0];
            if (motor_mode==0) control_zero_heading();      // yaw: the heading now is 0
            run_phone=tuner_ble_output;     // the results and data go back to whoever started it
            run_axis=axis_mode;
            run_kind=1;
            run_pre=0;
            run_count=0;
            run_total=0;
            run_from=run_to=(axis_mode==1) ? sp_roll : (axis_mode==4 ? sp_yaw : sp_pitch);
            run_yaw=0;
            run_stopped=0;
            run_state=3;                    // spinning up; autotune.c starts the recording at the throttle
            autotune_start(axis_mode);
            motor_mode=3;                   // set last: the interrupt takes it from here
            sprintf(s, "AT started on %s, rule %d (%s): d1 %d us, d2 %d deg/s. No data until it is done.",
                    axis_name(axis_mode), at_rule, autotune_rule_name(at_rule),
                    (int)(axis_mode==4 ? at_d1y : at_d1), (int)(axis_mode==4 ? at_d2y : at_d2));
            tuner_reply(s);
        }
    }
    else if (line[0]=='F'){                 // F / F,r,p / F,r,p,y / FR,us / FP,us / FY,us: lean offsets
        if (line[1]=='R' && found==1) ff_roll=clamp_ff(n[0]);
        else if (line[1]=='P' && found==1) ff_pitch=clamp_ff(n[0]);
        else if (line[1]=='Y' && found==1) ff_yaw=clamp_ff(n[0]);
        else if (line[1]==',' && found>=2){
            ff_roll=clamp_ff(n[0]);
            ff_pitch=clamp_ff(n[1]);
            if (found>=3) ff_yaw=clamp_ff(n[2]);
        }
        reply_ff();
    }
    else if (line[0]=='A'){                 // A,1 / A,2 / A,3: which axis is tuned
#if RIG_SEESAW
        if (found==1 && n[0]!=1) tuner_reply("The seesaw has one axis: the beam angle (A,1 = ROLL)");
        found=0;                            // seesaw: always A,1
#endif
        if (found==1){
            if (motor_mode!=0 || run_state!=0)
                tuner_reply("Axis not changed: stop the motors first");
            else if (n[0]>=1 && n[0]<=4){
                axis_mode=(int)n[0];
                pid_reset();
            }
        }
        sprintf(s, "AXIS,%d,%s", axis_mode, axis_name(axis_mode));
        tuner_reply(s);
    }
    else if (line[0]=='K' && line[1]=='G'){ // KG / KG,roll,pitch: dowel pull (the fine tuner learns it)
        if (found==2 && ft_state==0){
            kg_roll=(n[0]>80) ? 80 : (n[0]<-80 ? -80 : n[0]);
            kg_pitch=(n[1]>80) ? 80 : (n[1]<-80 ? -80 : n[1]);
        }
        reply_kg();
    }
    else if (line[0]=='K'){                 // K,kp,ki,kd  /  KR,...  /  KP,...  /  KY,...
        if (line[1]=='R' || line[1]=='P' || line[1]=='Y'){
            if (found==3 && ft_state==0) set_gains(line[1]=='R' ? 1 : (line[1]=='Y' ? 4 : 2), n[0], n[1], n[2]);
            reply_gains(line[1]);
        }
        else{
            if (found==3 && ft_state==0){
                if (axis_mode==4) set_gains(4, n[0], n[1], n[2]);                   // YAW
                else{
                    if (axis_mode!=2) set_gains(1, n[0], n[1], n[2]);     // ROLL or BOTH
                    if (axis_mode!=1) set_gains(2, n[0], n[1], n[2]);     // PITCH or BOTH
                }
            }
            reply_gains(0);
        }
    }
    else if (line[0]=='S' && line[1]!='T'){ // S,deg / S,roll,pitch / S,roll,pitch,yaw / SR / SP / SY  (not STATUS)
        if (run_state==0 && ft_state==0){
            if (line[1]=='R' && found==1) sp_roll=n[0];
            else if (line[1]=='P' && found==1) sp_pitch=n[0];
            else if (line[1]=='Y' && found==1) sp_yaw=wrap180(n[0]);
            else if (line[1]==','){
                if (axis_mode==3 && found>=2){
                    sp_roll=n[0];
                    sp_pitch=n[1];
                    if (found>=3) sp_yaw=wrap180(n[2]);
                }
                else if (found==1){
                    if (axis_mode==4) sp_yaw=wrap180(n[0]);
                    else{
                        if (axis_mode!=2) sp_roll=n[0];
                        if (axis_mode!=1) sp_pitch=n[0];
                    }
                }
            }
#if RIG_SEESAW
            sp_roll=clamp_sp(sp_roll);      // seesaw: -25..25 deg (the posts are at 30)
            sp_pitch=0;
            sp_yaw=0;
#endif
            // v3.5: with smoothing on, the integrals are kept: the target glides to the new setpoint and
            // the integral holds still meanwhile, so the steady push it has learned is still right.
            if (ref_tau<=0) pid_reset();    // raw steps (SF,0): start the integrals fresh, as before 3.5
        }
        reply_setpoint();
    }
    else if (line[0]=='R'){                 // R,from,to,ms
        if (found==3 && run_state==0 && data_complete==0 && ft_state==0){
            if (n[2]>20000) n[2]=20000;     // the recording holds 20 s at most
            if (tuner_ble_output && n[2]>PHONE_MAX_MS) n[2]=PHONE_MAX_MS;
            run_phone=tuner_ble_output;     // the data goes back to whoever started the test
            if (n[2]<100) n[2]=100;
#if RIG_SEESAW
            n[0]=clamp_sp(n[0]);            // seesaw: -25..25 deg
            n[1]=clamp_sp(n[1]);
            seq_n=2;                        // a step test: one step
            seq_samples=0;
#endif
            run_from=n[0];
            run_to=n[1];
            run_axis=axis_mode;
            run_kind=0;
            run_pre=PRE_STEP;
            run_total=PRE_STEP+(int)(n[2]/4);   // one sample every 4 ms
            run_count=HOLD_LOOPS;
            calm_count=0;
            calm_extra=0;
            if (motor_mode==0) control_zero_heading();     // yaw: the heading now is 0
            run_yaw=(yaw_active() && Kp_yaw>0);
            if (axis_mode==4) sp_yaw=wrap180(n[0]);
            else{
                if (axis_mode!=2) sp_roll=n[0];
                if (axis_mode!=1) sp_pitch=n[0];
            }
            pid_reset();                    // professor: no old error carried into a new run
            run_stopped=0;
            motor_mode=1;                   // PID on (soft start if the motors were off)
            run_state=1;                    // set last: the interrupt takes it from here
#if RIG_SEESAW
            sprintf(s, "Step test started: %s -> %s deg (no data is sent until it is done)",   // (the Seesaw Tuner reads
                    fstr(t1, run_from, 1), fstr(t2, run_to, 1));                             //  the angles used)
#else
            sprintf(s, "Step test started on %s (no data is sent until it is done)", axis_name(axis_mode));
#endif
            tuner_reply(s);
        }
    }
#if RIG_SEESAW
    else if (line[0]=='Q'){                 // seesaw: Q,ms,a1,a2,... = a sequence of beam angles, one recording
        if (found<3) tuner_reply("Q,ms,a1,a2,...  e.g. Q,2000,0,15,-15,10,0 (up to 5 angles)");
        else if (run_state!=0 || data_complete!=0 || ft_state!=0 || at_state!=0)
            tuner_reply("Busy: a run or its data is still going - wait for RUN_END");
        else{
            int j;
            float most=20000.0f/(float)(found-2);  // all the steps together: 20 s at most
            if (n[0]>most) n[0]=most;
            if (n[0]<500) n[0]=500;
            seq_n=found-1;
            for (j=0;j<seq_n;j++) seq_a[j]=clamp_sp(n[j+1]);
            seq_samples=(int)(n[0]/4);      // one sample every 4 ms
            run_phone=tuner_ble_output;
            run_from=seq_a[0];
            run_to=seq_a[1];
            run_axis=axis_mode;
            run_kind=0;                     // sent like a step test (the target column shows the staircase)
            run_pre=PRE_STEP;
            run_total=PRE_STEP+(seq_n-1)*seq_samples;
            run_count=HOLD_LOOPS;
            calm_count=0;
            calm_extra=0;
            run_yaw=0;
            sp_roll=run_from;
            pid_reset();                    // professor: no old error carried into a new run
            run_stopped=0;
            motor_mode=1;                   // PID on (soft start if the motors were off)
            run_state=1;                    // set last: the interrupt takes it from here
            sprintf(s, "Sequence started:");
            for (j=0;j<seq_n;j++) sprintf(s+strlen(s), "%s %s", j ? " >" : "", fstr(t1, seq_a[j], 1));
            sprintf(s+strlen(s), " deg, %d ms each (no data until it is done)", seq_samples*4);
            tuner_reply(s);
        }
    }
#endif
    else if (line[0]=='L'){                 // L,1 or L,0: live D lines to the PC (the phone gets P lines anyway)
        if (!tuner_ble_output) live_on=(line[2]=='1');
    }
    else if (line[0]=='X'){                 // KILL
        motors_off();
        if (ft_state!=0) finetune_abort();  // (the interrupt would notice too)
        if ((run_state!=0 || run_stopped==1) && run_kind==0){   // a step test: close it (an auto-tune
            run_state=0;                                        // sent no RUN_BEGIN yet: ATFAIL ends it)
            tuner_reply("RUN_END");
        }
        run_state=0;
        run_stopped=0;                      // already ended here, main() must not end it again
        tuner_reply("KILL - motors off");
    }
    else if (line[0]=='G'){                 // PID on, hold the setpoints
        if (ft_state!=0 || at_state!=0){ tuner_reply("Busy: a tuner is running (FTX / X stops it)"); return; }
        if (motor_mode==0) control_zero_heading();
        pid_reset();
        motor_mode=1;
        sprintf(s, "PID on (%s)", axis_name(axis_mode));
        tuner_reply(s);
    }
    else if (line[0]=='M'){                 // manual: M,t  /  M,f,b  /  M,fl,fr,rl,rr
        if ((found==1 || found==2 || found==4) && ft_state==0 && at_state==0){
            if (found==1){
                man_us[1]=man_us[2]=man_us[3]=man_us[4]=clamp_us(n[0]);
            }
            else if (found==2){
#if RIG_SEESAW
                man_us[1]=clamp_us(n[0]);               // seesaw: M,left,right
                man_us[2]=clamp_us(n[1]);
                man_us[3]=man_us[4]=PULSE_OFF;
#else
                man_us[1]=man_us[2]=clamp_us(n[0]);     // front pair
                man_us[3]=man_us[4]=clamp_us(n[1]);     // back pair
#endif
            }
            else{
                man_us[1]=clamp_us(n[0]);
                man_us[2]=clamp_us(n[1]);
                man_us[3]=clamp_us(n[2]);
                man_us[4]=clamp_us(n[3]);
            }
#if RIG_SEESAW
            man_us[3]=man_us[4]=PULSE_OFF;              // seesaw: ESC 3 / 4 have nothing plugged in
            if (found==1) man_us[1]=man_us[2]=clamp_us(n[0]);
            motor_mode=2;
            sprintf(s, "Manual: ESC 1 left %d  ESC 2 right %d us", (int)man_us[1], (int)man_us[2]);
#else
            motor_mode=2;
            sprintf(s, "Manual: FL %d  FR %d  RL %d  RR %d us", (int)man_us[1], (int)man_us[2],
                    (int)man_us[3], (int)man_us[4]);
#endif
            tuner_reply(s);
        }
    }
    else if (line[0]=='B'){                 // B,T  (B,f,b from an old app: the average)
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
    else if (line[0]=='O'){                 // O,fl,fr,rl,rr: live +/- us per motor (app buttons), works while flying
#if RIG_SEESAW
        if (found==2){                      // seesaw: O,left,right
            set_motor_adj(1, n[0]);
            set_motor_adj(2, n[1]);
        }
#endif
        if (found==4){
            set_motor_adj(1, n[0]);
            set_motor_adj(2, n[1]);
            set_motor_adj(3, n[2]);
            set_motor_adj(4, n[3]);
        }
        reply_offsets();                    // O alone: just report
    }
    else if (line[0]=='Z'){                 // zero both angles where the drone is now (and the heading, motors off)
        roll_offset=roll_offset+ang_roll;
        pitch_offset=pitch_offset+ang_pitch;
        control_zero_heading();
        sprintf(s, "Angles zeroed (offsets roll %s, pitch %s deg)", fstr(t1, roll_offset, 2), fstr(t2, pitch_offset, 2));
        tuner_reply(s);
    }
    else if (line[0]=='C'){                 // calibrate (also clears an IMU error, no reflash needed)
        if ((run_state!=0 || run_stopped==1) && run_kind==0){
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
// float plus_pair(int axis, float m1, float m2, float m3)
//   The '+' side for the D line: left pair in Roll only, CW pair (FR + RL) in Yaw only, front
//   pair otherwise.
// ---------------------------------------------------------------------------------------------
// The pair pulses for the D lines: the pair that gets +comp and the pair that gets -comp.
// ROLL: left (ESC 1, 3) / right (2, 4).  YAW: clockwise props (ESC 2, 3) / counter-clockwise (1, 4).
// Otherwise: front (1, 2) / back (3, 4).
float plus_pair(int axis, float m1, float m2, float m3)
{
#if RIG_SEESAW
    return m1;                  // seesaw: ESC 1 (left arm)
#endif
    if (axis==1) return (m1+m3)/2;
    if (axis==4) return (m2+m3)/2;
    return (m1+m2)/2;
}

// ---------------------------------------------------------------------------------------------
// float minus_pair(int axis, float m1, float m2, float m3, float m4)
//   The '-' side for the D line: right pair in Roll only, CCW pair (FL + RR) in Yaw only, back
//   pair otherwise.
// ---------------------------------------------------------------------------------------------
float minus_pair(int axis, float m1, float m2, float m3, float m4)
{
#if RIG_SEESAW
    return m2;                  // seesaw: ESC 2 (right arm)
#endif
    if (axis==1) return (m2+m4)/2;
    if (axis==4) return (m1+m4)/2;
    return (m3+m4)/2;
}

// ---------------------------------------------------------------------------------------------
// void tuner_send_live(void)
//   Sends one live D line: graphed angle and target, + side, P/I/D, - side, then roll and
//   pitch.
// ---------------------------------------------------------------------------------------------
void tuner_send_live(void)
{
    char s[120], t1[16], t2[16], t3[16], t4[16], t5[16], t6[16], t7[16], t8[16], t9[16];

    sprintf(s, "D,%lu,%s,%s,%s,%s,%s,%s,%s,%s,%s", loop_count*4,
            fstr(t1, graph_angle(), 2), fstr(t2, graph_setpoint(), 2),
            fstr(t3, plus_pair(axis_mode, motor_us[1], motor_us[2], motor_us[3]), 0),
            fstr(t4, p_term, 1), fstr(t5, i_term, 1), fstr(t6, d_term, 1),
            fstr(t7, minus_pair(axis_mode, motor_us[1], motor_us[2], motor_us[3], motor_us[4]), 0),
            fstr(t8, ang_roll, 2), fstr(t9, ang_pitch, 2));
    putsU2(s);
}

// ---------------------------------------------------------------------------------------------
// void tuner_send_run(void)
//   Sends the recording to the PC, one D line per call (t from the step); BOTH lines also carry
//   the heading, its target and YC.
// ---------------------------------------------------------------------------------------------
void tuner_send_run(void)
{
    // ONE line per call (main calls it once per 4 ms loop while data_complete = 1).
    // main() keeps reading commands between lines: the H heartbeat and X still work
    // while a 20 s recording is being sent.
    char s[240], t[21][16];
    int k;
    float a, sp;

    if (dump_k<0){
        putsU2("RUN_BEGIN");
        dump_k=0;
        return;
    }
    if (dump_k<run_total){
        k=dump_k;                   // the pairs and the graphed axis of the RECORDED run (run_axis)
        if (run_axis==1){ a=data_roll[k]; sp=data_sp_roll[k]; }
        else if (run_axis==4){ a=data_yaw[k]; sp=data_sp_yaw[k]; }
        else { a=data_pitch[k]; sp=data_sp_pitch[k]; }
        sprintf(s, "D,%d,%s,%s,%s,%s,%s,%s,%s,%s,%s", (k-run_pre)*4,
                fstr(t[0], a, 2), fstr(t[1], sp, 2),
                fstr(t[2], plus_pair(run_axis, data_m1[k], data_m2[k], data_m3[k]), 0),
                fstr(t[3], data_p[k], 1), fstr(t[4], data_i[k], 1), fstr(t[5], data_d[k], 1),
                fstr(t[6], minus_pair(run_axis, data_m1[k], data_m2[k], data_m3[k], data_m4[k]), 0),
                fstr(t[7], data_roll[k], 2), fstr(t[8], data_pitch[k], 2));
        if (run_axis==3){           // BOTH: every motor and both controllers
            sprintf(s+strlen(s), ",%s,%s,%s,%s,%s,%s,%s,%s",
                    fstr(t[9], data_sp_roll[k], 1), fstr(t[10], data_sp_pitch[k], 1),
                    fstr(t[11], data_m1[k], 0), fstr(t[12], data_m2[k], 0),
                    fstr(t[13], data_m3[k], 0), fstr(t[14], data_m4[k], 0),
                    fstr(t[15], data_rc[k], 1), fstr(t[16], data_pc[k], 1));
            sprintf(s+strlen(s), ",%s,%s,%s",          // v3.5: heading, its target, YC
                    fstr(t[17], data_yaw[k], 1), fstr(t[18], data_sp_yaw[k], 1), fstr(t[19], data_yc[k], 1));
        }
        putsU2(s);
        dump_k++;
        return;
    }
    putsU2("RUN_END");
    dump_k=-1;
    data_complete=0;                        // ready for the next step test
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

// Step-test data to the PHONE. main() calls this every pass while data_complete = 1.
// It only adds a line when the Bluetooth send queue has room, so it never waits.
// Nothing else goes to the phone until RUN_END (except replies and DISARMED).
// v3.3: an auto-tune recording is sent as every 4th sample (dec = 4) to keep it short.
// v3.5: a fine-tune check trial as every 3rd sample (dec = 3). YAW runs send the heading and YC
// like any one-axis run. A BOTH run with the yaw PID on adds RY lines (heading x 10, YC) after the
// RD lines; RUN_BEGIN then ends with ",1" (older apps ignore both).
static int dump_ry=-1;      // RY lines: -1 = not started / not needed, else the next point
// ---------------------------------------------------------------------------------------------
// void tuner_send_run_phone(void)
//   Sends the recording to the phone when the Bluetooth queue has room; RUN_BEGIN carries dec
//   and kind (auto-tune every 4th sample, fine-tune check every 3rd); a BOTH run with yaw on
//   adds RY heading lines.
// ---------------------------------------------------------------------------------------------
void tuner_send_run_phone(void)
{
    char s[160], t1[16], t2[16], t3[16], t4[16], t5[16], t6[16], t7[16], t8[16];
    int j, k, n, dec, points;
    float kp, ki, kd;

    if (!ble_connected){                    // phone gone: drop the data, ready for the next test
        dump_k=-1;
        dump_ry=-1;
        data_complete=0;
        return;
    }
    if (ble_room()<180) return;             // queue busy: try again next pass
    dec=(run_kind==1) ? AT_PHONE_DEC : (run_kind==2 ? FT_PHONE_DEC : 1);
    points=(run_total+dec-1)/dec;           // points that go to the phone
    if (dump_k<0){
        if (run_axis==1){ kp=Kp_roll; ki=Ki_roll; kd=Kd_roll; }
        else if (run_axis==4){ kp=Kp_yaw; ki=Ki_yaw; kd=Kd_yaw; }
        else { kp=Kp_pitch; ki=Ki_pitch; kd=Kd_pitch; }
        sprintf(s, "RUN_BEGIN,%d,%d,%s,%s,%d,%d,%s,%s,%s,%d,%s,%s,%s,%d,%d", points, run_pre/dec,
                fstr(t1, run_from, 1), fstr(t2, run_to, 1), (int)throttle, (int)throttle,
                fstr(t3, kp, 4), fstr(t4, ki, 4), fstr(t5, kd, 4), run_axis,
                fstr(t6, Kp_roll, 4), fstr(t7, Ki_roll, 4), fstr(t8, Kd_roll, 4), dec, run_kind);
        if (run_axis==3 && run_yaw) strcat(s, ",1");
        ble_print(s);
        dump_k=0;
        dump_ry=-1;
        return;
    }
    if (dump_k<points){
        sprintf(s, "RD,%d", dump_k);        // index of the first point on this line
        if (run_axis==3){                   // BOTH: roll, pitch, RC, PC - 4 points a line
            for (j=dump_k; j<dump_k+4 && j<points; j++){
                k=j*dec;
                n=strlen(s);
                sprintf(s+n, ",%d,%d,%d,%d", round_i(data_roll[k]*10), round_i(data_pitch[k]*10),
                        round_i(data_rc[k]), round_i(data_pc[k]));
            }
        }
        else{                               // one axis: angle and its compensation - 8 points a line
            for (j=dump_k; j<dump_k+8 && j<points; j++){
                k=j*dec;
                n=strlen(s);
                if (run_axis==1) sprintf(s+n, ",%d,%d", round_i(data_roll[k]*10), round_i(data_rc[k]));
                else if (run_axis==4) sprintf(s+n, ",%d,%d", round_i(data_yaw[k]*10), round_i(data_yc[k]));
                else sprintf(s+n, ",%d,%d", round_i(data_pitch[k]*10), round_i(data_pc[k]));
            }
        }
        ble_print(s);
        dump_k=j;
        return;
    }
    if (run_axis==3 && run_yaw){            // BOTH with yaw: the heading lines
        if (dump_ry<0) dump_ry=0;
        if (dump_ry<points){
            sprintf(s, "RY,%d", dump_ry);
            for (j=dump_ry; j<dump_ry+8 && j<points; j++){
                k=j*dec;
                n=strlen(s);
                sprintf(s+n, ",%d,%d", round_i(data_yaw[k]*10), round_i(data_yc[k]));
            }
            ble_print(s);
            dump_ry=j;
            return;
        }
    }
    ble_print("RUN_END");
    dump_k=-1;
    dump_ry=-1;
    data_complete=0;                        // ready for the next step test
}

// ---------------------------------------------------------------------------------------------
// int tuner_run_is_phone(void)
//   1 if the step test in progress was started from the phone.
// ---------------------------------------------------------------------------------------------
int tuner_run_is_phone(void) { return run_phone; }
// ---------------------------------------------------------------------------------------------
// int tuner_run_kind(void)
//   0 if the last recording was a step test, 1 an auto-tune, 2 a fine-tune check trial.
// ---------------------------------------------------------------------------------------------
int tuner_run_kind(void) { return run_kind; }

// ---- auto-tune (v3.3) ----

// ---------------------------------------------------------------------------------------------
// void tuner_at_apply(void)
//   Sends the gains of all 3 rules (ATG), applies the chosen rule's gains (and, for roll /
//   pitch, the lean offset) to the tuned axis, then replies AR / AP / AY, FF, ATRULE.
// ---------------------------------------------------------------------------------------------
// Apply rule at_rule from the last good auto-tune to its axis: gains + lean offset, with replies.
void tuner_at_apply(void)
{
    float kp, ki, kd;
    char s[80], t1[16], t2[16], t3[16];
    int r;

    for (r=1; r<=3; r++){                   // all three rules, so the app can show them
        if (autotune_gains(r, &kp, &ki, &kd)){
            sprintf(s, "ATG,%d,%s,%s,%s", r, fstr(t1, kp, 4), fstr(t2, ki, 4), fstr(t3, kd, 4));
            tuner_reply(s);
        }
    }
    if (!autotune_gains(at_rule, &kp, &ki, &kd)) return;
    set_gains(at_valid_axis, kp, ki, kd);
    if (at_valid_axis==1) ff_roll=clamp_ff(at_bias_result);
    else if (at_valid_axis==2) ff_pitch=clamp_ff(at_bias_result);
    // yaw: the bias is reported (ATRES) but not used as FY - on the floor the grip holds the drone
    // against small twists, so it isn't the drone's own; in the air the yaw integral finds that.
    reply_gains(at_valid_axis==1 ? 'R' : (at_valid_axis==4 ? 'Y' : 'P'));
    reply_ff();
    sprintf(s, "ATRULE,%d,%s", at_rule, autotune_rule_name(at_rule));
    tuner_reply(s);
}

// ---------------------------------------------------------------------------------------------
// void tuner_at_report(void)
//   From main() when an auto-tune ends: ATRES (or ATFAIL) to whoever started it, a plain-words
//   copy to PuTTY, then the recording goes out.
// ---------------------------------------------------------------------------------------------
// main(): the auto-tune finished (good or not). Report to whoever started it, then let the
// recording go out (data_complete = 1), just like after a step test.
void tuner_at_report(void)
{
    char s[220], t[10][16];
    float kp, ki, kd;
    int phone=run_phone;

    at_done=0;
    tuner_set_ble_output(phone);
    if (at_fail==AT_FAIL_NONE){
        sprintf(s, "ATRES,%d,%d,%s,%s,%s,%s,%s,%s,%s,%d", at_valid_axis, at_rule,
                fstr(t[0], at_ku1, 4), fstr(t[1], at_tu1, 3), fstr(t[2], at_a1, 1),
                fstr(t[3], at_ku2, 3), fstr(t[4], at_tu2, 3), fstr(t[5], at_a2, 2),
                fstr(t[6], at_bias_result, 1), at_chatter);
        tuner_reply(s);
        tuner_at_apply();
    }
    else{
        sprintf(s, "ATFAIL,%d,%s", at_fail, autotune_fail_text(at_fail));
        tuner_reply(s);
    }
    tuner_set_ble_output(0);

    // a plain-words copy for PuTTY (also when the phone started it)
    if (at_fail==AT_FAIL_NONE && autotune_gains(at_rule, &kp, &ki, &kd)){
        sprintf(s, " Auto-tune %s done (rule %d %s): Kp %s  Ki %s  Kd %s  lean offset %s us.",
                axis_name(at_valid_axis), at_rule, autotune_rule_name(at_rule),
                fstr(t[0], kp, 3), fstr(t[1], ki, 3), fstr(t[2], kd, 3), fstr(t[3], at_bias_result, 1));
        putsU2(s);
        sprintf(s, "   rate: Ku1 %s us per deg/s, Tu1 %s s, swing %s deg/s (gyro noise %s, h1 %s)   angle: Ku2 %s 1/s, Tu2 %s s, swing %s deg",
                fstr(t[0], at_ku1, 3), fstr(t[1], at_tu1, 3), fstr(t[2], at_a1, 1), fstr(t[6], at_noise, 1),
                fstr(t[7], at_h1_used, 1), fstr(t[3], at_ku2, 2), fstr(t[4], at_tu2, 3), fstr(t[5], at_a2, 2));
        putsU2(s);
        putsU2(at_valid_axis==4 ? "   Next: fine-tune it with FT (45 deg turns), or check it with R,0,45,4000."
                                : "   Next: fine-tune it with FT, or check it with R,0,5,3000. Other rules: ATR,1 / ATR,3.");
    }
    else if (at_fail!=AT_FAIL_NONE){
        sprintf(s, " Auto-tune stopped: %s", autotune_fail_text(at_fail));
        putsU2(s);
    }
    if (run_total>0 && at_fail!=AT_FAIL_STOPPED) data_complete=1;  // the recording goes out now
}

// ---- called from the 4 ms interrupt ----

// ---------------------------------------------------------------------------------------------
// void tuner_at_record_on(void)
//   From the 4 ms loop: the auto-tune reached the throttle, start recording.
// ---------------------------------------------------------------------------------------------
void tuner_at_record_on(void)       // auto-tune reached the throttle: record from here
{
    if (run_state==3){
        run_count=0;
        run_state=4;
    }
}

// ---------------------------------------------------------------------------------------------
// void tuner_at_end(void)
//   From the 4 ms loop: the auto-tune finished, close the recording.
// ---------------------------------------------------------------------------------------------
void tuner_at_end(void)             // auto-tune finished: the recording is complete
{
    if (run_state==3 || run_state==4){
        run_total=run_count;
        run_state=0;
    }
}

// ---------------------------------------------------------------------------------------------
// static void step_setpoint(float v)
//   Sets the step test's target on its axis (BOTH: roll and pitch; yaw wrapped to +/-180).
// ---------------------------------------------------------------------------------------------
static void step_setpoint(float v)  // the step test's axis (BOTH: roll and pitch)
{
    if (run_axis==4) sp_yaw=wrap180(v);
    else{
        if (run_axis!=2) sp_roll=v;
        if (run_axis!=1) sp_pitch=v;
    }
}

// ---------------------------------------------------------------------------------------------
// static int step_calm(void)
//   1 if the axis is calm enough to step: within 1 deg (yaw 3) of the start angle and turning
//   slower than 10 deg/s (yaw 15).
// ---------------------------------------------------------------------------------------------
// v3.5: before the step the axis must be calm (close to the start angle and hardly turning)
// for 0.2 s, so every step test starts the same way. After 3 s more it steps anyway.
static int step_calm(void)
{
    float e, w, lim_e=1.0f, lim_w=10.0f;
    if (run_axis==1){ e=run_from-ang_roll; w=roll_rate; }
    else if (run_axis==4){ e=wrap180(run_from-ang_yaw); w=yaw_rate; lim_e=3.0f; lim_w=15.0f; }
    else { e=run_from-ang_pitch; w=pitch_rate; }
    if (run_axis==3 && (run_from-ang_roll>lim_e || run_from-ang_roll<-lim_e)) return 0;
    return e<lim_e && e>-lim_e && w<lim_w && w>-lim_w;
}

// ---------------------------------------------------------------------------------------------
// void tuner_setpoint_step(void)
//   Runs every 4 ms in a step test: waits for the soft start, holds the start angle 1 s and
//   until it is calm (at most 3 s more), then steps the selected axis.
// ---------------------------------------------------------------------------------------------
void tuner_setpoint_step(void)
{
    if ((run_state==1 || run_state==2) && motor_mode!=1){
        run_state=0;                        // the motors were turned off: main() ends the test
        run_stopped=1;
        return;
    }
    if (run_state==1){                      // holding the start angle (1 s, then until calm)
        step_setpoint(run_from);
        if (!ramp_done()) return;           // wait until the soft start has reached the throttle
        if (step_calm()) calm_count++;
        else calm_count=0;
        if (run_count>0) run_count--;
        else calm_extra++;
        if (run_count<=0 && (calm_count>=CALM_LOOPS || calm_extra>=CALM_MAX)){
            run_count=0;
            run_state=2;                    // run_count is 0 now: recording starts at sample 0
        }
    }
    else if (run_state==2){
        if (run_count==PRE_STEP) step_setpoint(run_to);     // THE STEP (t = 0)
#if RIG_SEESAW
        else if (seq_samples>0 && run_count>PRE_STEP && (run_count-PRE_STEP)%seq_samples==0){
            int j=(run_count-PRE_STEP)/seq_samples+1;       // a sequence (Q): the next angle every ms
            if (j<seq_n) step_setpoint(seq_a[j]);
        }
#endif
    }
}

// ---------------------------------------------------------------------------------------------
// void tuner_record(void)
//   Runs every 4 ms while a step test, an auto-tune or a fine-tune trial records: roll, pitch,
//   heading, all targets, the 4 ESC pulses, RC, PC, YC and the graphed P/I/D.
// ---------------------------------------------------------------------------------------------
void tuner_record(void)
{
    if (run_state!=2 && run_state!=4 && run_state!=5) return;
    if (run_count>=RUN_MAX){                // (only an auto-tune can get here: stop recording, keep tuning)
        run_state=3;
        return;
    }

    data_roll[run_count]=ang_roll;          // data[i] = ...
    data_pitch[run_count]=ang_pitch;
    data_sp_roll[run_count]=sp_roll;
    data_sp_pitch[run_count]=sp_pitch;
    data_m1[run_count]=motor_us[1];
    data_m2[run_count]=motor_us[2];
    data_m3[run_count]=motor_us[3];
    data_m4[run_count]=motor_us[4];
    data_rc[run_count]=roll_comp;
    data_pc[run_count]=pitch_comp;
    data_p[run_count]=p_term;
    data_i[run_count]=i_term;
    data_d[run_count]=d_term;
    data_yaw[run_count]=ang_yaw;            // v3.5
    data_sp_yaw[run_count]=sp_yaw;
    data_yc[run_count]=yaw_comp;
    run_count++;
    if (run_state==5 && run_count>=run_total){
        run_state=6;                        // fine-tune: trial recorded, the motors keep running
        finetune_recorded();
        return;
    }
    if (run_state==2 && run_count>=run_total){
        run_state=0;
        motor_mode=0;                       // professor: motors stop at the end of every run (1000 us,
                                            // still armed), so nothing is being
                                            // tuned while the data is sent and the next run starts fresh
        data_complete=1;                    // professor's flag: main() sends it all now
    }
}

// ---- fine-tune (v3.5): the recording of one trial at a time ----

// ---------------------------------------------------------------------------------------------
// void tuner_ft_setup(int axis, float from, float to, int pre)
//   Fine-tune started: the recordings that follow are its trials (kind 2) on this axis, from
//   'from' to 'to'.
// ---------------------------------------------------------------------------------------------
void tuner_ft_setup(int axis, float from, float to, int pre)   // main: FT started
{
    run_axis=axis;
    run_kind=2;
    run_pre=pre;
    run_from=from;
    run_to=to;
    run_count=0;
    run_total=0;
    run_yaw=(axis==4);
    run_stopped=0;
    data_complete=0;
    run_state=6;                            // between trials (nothing recorded yet)
}

// ---------------------------------------------------------------------------------------------
// void tuner_ft_record_start(int total)
//   From the 4 ms loop: the axis is calm, record one trial of 'total' samples.
// ---------------------------------------------------------------------------------------------
void tuner_ft_record_start(int total)       // 4 ms ISR: the axis is calm, record a trial
{
    run_count=0;
    run_total=total;
    run_state=5;
}

// ---------------------------------------------------------------------------------------------
// void tuner_ft_record_stop(void)
//   From the 4 ms loop: the trial swung too far, end its recording early.
// ---------------------------------------------------------------------------------------------
void tuner_ft_record_stop(void)             // 4 ms ISR: trial ended early (too far off)
{
    run_total=run_count;
    run_state=6;
}

// ---------------------------------------------------------------------------------------------
// void tuner_ft_finish(void)
//   The fine-tune is over (good, stopped or killed): nothing is recording any more.
// ---------------------------------------------------------------------------------------------
void tuner_ft_finish(void)                  // the fine-tune is over (good, stopped or killed)
{
    run_state=0;
    run_stopped=0;
}

// ---------------------------------------------------------------------------------------------
// void tuner_ft_send(void)
//   From main(): send the last check trial's recording like a step test's.
// ---------------------------------------------------------------------------------------------
void tuner_ft_send(void)                    // main: send the last check trial like a step test
{
    if (run_total>0) data_complete=1;
}

// ---------------------------------------------------------------------------------------------
// void tuner_ft_gain_replies(int axis)
//   After FTDONE: AR / AP / AY, then FF (and KG for roll / pitch), so the app's boxes take the
//   new values.
// ---------------------------------------------------------------------------------------------
void tuner_ft_gain_replies(int axis)        // AR / AP / AY, then FF (and KG for roll / pitch)
{
    reply_gains(axis==1 ? 'R' : (axis==4 ? 'Y' : 'P'));
    reply_ff();
    if (axis!=4) reply_kg();
}
