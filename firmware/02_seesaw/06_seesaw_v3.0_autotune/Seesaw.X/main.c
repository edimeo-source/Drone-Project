/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/06_seesaw_v3.0_autotune/Seesaw.X/main.c
 *  What    : Program entry for the seesaw build: board, IMU and the ESCs set up, the seesaw
 *            banner and help, then every pass the PC (USB) command lines, the fine tuner's
 *            scoring and the reports; the PID, the auto-tune and the trials run in Timer4.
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
 *  FUNCTIONS IN THIS FILE (each has a title block above it): init_buttons_leds(), deadband(),
 *    print_help(), report(), off_text(), print_header(), print_line(), handle_key(),
 *    handle_line(), main()
 * ============================================================================================ */

# include <p32xxxx.h>
# include <xc.h>
# include <sys/attribs.h>
# include <stdio.h>
# include <string.h>
# include "config.bits"     // SYSCLK 120 MHz, PBCLK 60 MHz, watchdogs off (same file as Lab 6)
# include "delay.h"
# include "uart.h"
# include "imu.h"
# include "motors.h"
# include "control.h"
# include "tuner.h"
# include "noise.h"
# include "bluefruit.h"
# include "autotune.h"
# include "finetune.h"
# include "rig.h"

// ELC 275 capstone - SEESAW v3.0 (Dec 1): the drone v3.9 code built for the SEESAW v2 print
// (rig.h RIG_SEESAW 1), so the seesaw gets the drone's AUTO-TUNE (AT) and FINE TUNER (FT):
//   - one PID on the beam angle (the drone's roll PID): ESC 1 LEFT arm (pin 11) = T + RC,
//     ESC 2 RIGHT arm (pin 12) = T - RC. ESC 3 / 4 (pins 21, 19) stay at 1000 us: leave them empty.
//   - the IMU on the hub seat, X arrow ALONG THE AXLE, roll + = LEFT arm up (rig.h IMU_X_POINTS 'F').
//   - motors off past 35 deg (Dec 2: was 40; the posts are at 30), and after 3 s sitting on a post with the PID on.
//   - targets -25..25 deg; R,from,to,ms step tests; Q,ms,a1,a2,.. sequences (up to 5 angles).
//   - USB only (NO_RELAY 1, NO_BLE 1): the PC (Seesaw Tuner 2.0) sends the commands and the heartbeat.
//   The drone's pitch and yaw code is still here but never runs (A is always 1 = ROLL).
// Below: the drone's history, which this code carries.
// DRONE v3.9: roll, pitch and YAW PIDs on 4 ESCs, run from the PC over USB,
// AUTO-TUNE and FINE TUNER
// v3.1 (Nov 25): live +/- per motor (O,fl,fr,rl,rr; the app's motor buttons), e.g. to stop a yaw spin.
// v3.2 (Nov 26): Bluefruit CS moved from J12 pin 13 (RJ13) to pin 40 (RJ3). Nothing else changed.
// v3.3 (Nov 29): AUTO-TUNE (AT, autotune.c): on the dowel the drone finds its own roll or pitch
//   gains with two relay tests, plus a lean offset per axis (F, FR, FP) that holds it level.
//   No relay (rig.h NO_RELAY): the 7805 died, the battery feeds the ESCs directly and the PIC runs
//   on the laptop's USB. "Motors off" = 1000 us; pull the battery to cut motor power.
//   The Bluefruit needs power from J12 pin 17 (+3.3 V) now: pin 2 is dead on USB power.
// v3.4 (Nov 29): the IMU bracket turns the board 90 deg (X arrow to the RED / right side), so 3.3
//   read the nose going up/down as "roll" and the sides as "pitch": each PID drove the wrong pair
//   of motors. rig.h IMU_X_POINTS = 'R' now, and imu.c turns the chip's X and Y into the drone's
//   front and left first: pitch = nose up/down, roll = white/red side up/down again. Nothing else changed.
// v3.5 (Nov 30): FINE TUNER (FT, finetune.c): step trials on the real drone, one gain change at a
//   time, kept only if two trials prove it better, until the steps land inside +/-2 % with no
//   overshoot (or it can't do better). YAW PID (KY, SY, FY; A,4 = yaw only on the ground, A,3 = all
//   three) with its own auto-tune (AT on A,4) and fine-tune. SMOOTHED TARGETS (SF): the PIDs follow a
//   target that glides to the new setpoint, and the integral holds still while it glides. Step
//   tests wait until the axis is calm before stepping, so they repeat.
// v3.6 (Nov 30): the MOTOR-POWER RELAY IS BACK (rig.h NO_RELAY 0): relay CH1 on J12 pin 33 (RK4),
//   HIGH = battery reaches the ESCs. ARM closes it, every stop opens it. Nothing else changed.
// v3.7 (Nov 30): YAW ON THE FLOOR NO LONGER TIPS IT OVER. (1) In Yaw only (A,4) roll and pitch hold it
//   level (P, D, the lean offsets; their integrals only while a side lifts). (2) The yaw push takes
//   y^2 / (2 (T - 1000)) off all four motors, so it doesn't add lift. (3) The yaw auto-tune is
//   limited to +/-200 us like the yaw PID (it was 500: two motors at 2000 us made it hop and tip).
// v3.8 (Nov 30): FLYING. Changing B in flight (to hold a height) no longer clears the integrals for a
//   moment: they start when the soft start first reaches T and keep running until the motors stop.
//   (Before, every throttle nudge wobbled it ~2 deg.) There is no height sensor: T sets the thrust.
// v3.9 (Dec 1): SIMPLE WIRING - no relay (rig.h NO_RELAY 1) and no Bluetooth (NO_BLE 1). The drone is
//   the PIC32 kit + IMU (both powered by the laptop's USB), 4 ESCs + motors, and the battery straight
//   to the ESCs. Everything (commands, the heartbeat, the data, tuning) goes over the USB serial port
//   from the PC tuner. KILL = 1000 us to every ESC; unplugging the battery cuts motor power.
// Ethan DiMeo
//
// Every 4 ms the Timer4 interrupt (control.c) reads the IMU, runs the complementary
// filter and THREE PIDs (professor's notes + yaw), and sends a different pulse to each ESC:
//   PID 1: roll  error -> roll compensation  RC      PID 2: pitch error -> pitch compensation PC
//   PID 3: yaw (heading) error -> yaw compensation YC
//   ESC 1 FL (pin 11) = T + PC + RC - YC   ESC 2 FR (pin 12) = T + PC - RC + YC
//   ESC 3 RL (pin 21) = T - PC + RC + YC   ESC 4 RR (pin 19) = T - PC - RC - YC
// T = desired throttle (just above liftoff). Tune one axis at a time (A,1 roll / A,2 pitch:
// the other compensation is 0, like the seesaw), then both together (A,3).
//
// main() does everything that is NOT time-critical:
//   - commands from the PC over USB (the PC tuner, or PuTTY); v3.9 has no Bluetooth (rig.h NO_BLE)
//   - status lines, and the step-test data after each run
//
// Hardware (J12): IMU and Bluefruit share SCK 23, MOSI 37, MISO 7 (splitter wires).
//   IMU CS 16, 3.3 V from pin 1.  Bluefruit CS 40 (RJ3, v3.2), VIN from pin 17 (+3.3 V) on USB power
//   (pin 2 only had 5 V from the 7805).  Relay CH1 pin 33 (RK4), relay ground pin 34 (v3.6).
//   IMU in the middle of the bottom plate, flat, chip side up. Its X arrow points to the RED (right)
//   side for now (rig.h IMU_X_POINTS 'R'). Front = the end away from the battery.
//
// PuTTY (115200 baud) keys: c = recalibrate, z = zero yaw, n = 60 s noise test, x = KILL, h = help
// Kit buttons: SW1 = KILL, SW2 = recalibrate. Never press SW3 (it is the serial transmit pin).

#define RATE_DEADBAND 0.3f      // deg/s: ON SCREEN ONLY, smaller rates show as 0.0.
                                // The PID always uses the real numbers.

int noise_waiting=0;            // 1 = a noise test is running, print the report when it ends
int lines=0;                    // data lines printed since the last header

// ---------------------------------------------------------------------------------------------
// void init_buttons_leds(void)
//   Sets LED1-LED3 (RH0-RH2) as outputs and SW1/SW2 (RB12/RB13) as inputs with pull-ups.
// ---------------------------------------------------------------------------------------------
void init_buttons_leds(void)
{
    ANSELHbits.ANSH0=0;         // LED1 (RH0) = motors on
    ANSELHbits.ANSH1=0;         // LED2 (RH1) = IMU OK and calibrated
    TRISHbits.TRISH0=0;         // LED3 (RH2) = high during each 4 ms loop (scope it)
    TRISHbits.TRISH1=0;
    TRISHbits.TRISH2=0;
    LATHbits.LATH0=0;
    LATHbits.LATH1=0;
    LATHbits.LATH2=0;

    ANSELBbits.ANSB12=0;        // SW1 (RB12) and SW2 (RB13): digital inputs,
    ANSELBbits.ANSB13=0;        // pressed = 0, so they need the pull-ups
    TRISBbits.TRISB12=1;
    TRISBbits.TRISB13=1;
    CNPUBbits.CNPUB12=1;
    CNPUBbits.CNPUB13=1;
}

// ---------------------------------------------------------------------------------------------
// float deadband(float v, float band)
//   Returns 0 if v is inside +/-band, otherwise v (stops tiny noise from moving the motors).
// ---------------------------------------------------------------------------------------------
float deadband(float v, float band)
{
    if (v<band && v>-band) return 0;
    return v;
}

// ---------------------------------------------------------------------------------------------
// void print_help(void)
//   Prints the keys, kit buttons and sign conventions.
// ---------------------------------------------------------------------------------------------
void print_help(void)
{
    putsU2("");
#if RIG_SEESAW
    putsU2(" Keys : c = recalibrate (beam LEVEL and still)   z = zero yaw (not used)   n = 60 s noise test   x = KILL   h = help");
    putsU2(" Kit  : SW1 = KILL   SW2 = recalibrate   (never press SW3: it is the serial transmit pin)");
    putsU2(" Sign : beam angle + = LEFT arm (ESC 1, pin 11) up. ESC 1 = T + RC, ESC 2 (pin 12) = T - RC.");
    putsU2(" Power: USB first (PIC32 + IMU), then the battery to the ESCs. Unplugging the battery cuts the motors.");
    putsU2(" ARM, wait 2 s. The Seesaw Tuner sends H every 100 ms; no H for 500 ms = motors off, ARM again.");
    putsU2(" AUTO-TUNE: B,T (about 1500), ARM, AT. ~15-25 s: the beam rocks around level, then the motors");
    putsU2(" stop and the new Kp, Ki, Kd + lean offset are set. Check with R,0,10,3000.");
    putsU2(" FINE TUNE after it: FT (10 deg steps) or FT,15. Step trials, one gain change at a time, ~1-2 min,");
    putsU2(" then the best gains are set. FTX stops it.  Sequence: Q,2000,0,15,-15,10,0.");
    putsU2(" Motors off past 35 deg, or after 3 s on a stop post with the PID on.");
    tuner_help();
    putsU2("");
    return;
#endif
    putsU2(" Keys : c = recalibrate (still + level)   z = zero yaw   n = 60 s noise test   x = KILL   h = help");
    putsU2(" Kit  : SW1 = KILL   SW2 = recalibrate   (never press SW3: it is the serial transmit pin)");
    putsU2(" Signs: pitch + = nose (end away from the battery) up, roll + = left (white) side up, yaw + = nose turns left");
    putsU2(" Three PIDs: FL = T+PC+RC-YC  FR = T+PC-RC+YC  RL = T-PC+RC+YC  RR = T-PC-RC-YC  (RC roll, PC pitch, YC yaw)");
    putsU2(" One axis at a time: A,1 = ROLL, A,2 = PITCH (dowel), A,4 = YAW (ground), then A,3 = all three. T = B,T.");
    putsU2(" Per-motor +/- any time: O,fl,fr,rl,rr in us (e.g. O,10,-10,-10,10 turns it clockwise). O = show.");
#if NO_RELAY
    putsU2(" NO RELAY: the battery powers the ESCs directly. Motors start OFF (1000 us). Unplugging the");
    putsU2(" battery is the only way to cut motor power - keep it in reach. Order: USB first, then battery.");
    putsU2(" ARM allows a start; the PC tuner then sends H every 100 ms. No H for 500 ms = motors off, ARM again.");
#else
    putsU2(" Motors start OFF and the relay open (RK4 low = motor power cut). ARM closes the relay;");
    putsU2(" the app then sends H every 100 ms. No H for 500 ms = motors off, relay open, ARM again.");
#endif
    putsU2(" Wait 2 s after ARM (ESCs start up), then start: step test, PID on, manual, or auto-tune.");
    putsU2(" AUTO-TUNE (on the dowel): A,1 (or A,2), B,T just under liftoff, ARM, AT. About 15 s after the");
    putsU2(" soft start the motors stop and the new gains + lean offset are set. Check: R,0,5,3000.");
    putsU2(" FINE TUNE after the auto-tune: FT (or FT,15 for 15 deg steps). Step trials, one gain change at a");
    putsU2(" time, ~1-2 min; then the best gains are set. FTX stops it. YAW: A,4 on the ground, thrust just");
    putsU2(" under liftoff: AT, then FT (45 deg turns). SY,deg turns to a heading. SF,tau = target smoothing.");
#if NO_BLE
    putsU2(" PC tuner (USB): Connect -> ARM -> start. KILL / Esc works any time. PuTTY can send every");
    putsU2(" command and the keys above, but it can't send the heartbeat, so motors need the PC tuner.");
#else
    putsU2(" Phone app: Connect -> ARM -> step test. KILL works any time. A plain Bluetooth");
    putsU2(" terminal can send STOP / STATUS, but it can't send the heartbeat, so it can't ARM.");
#endif
}

// ---------------------------------------------------------------------------------------------
// void report(char *s)
//   Sends a status line to the PC and, if a phone is connected, to the phone too.
// ---------------------------------------------------------------------------------------------
// Status lines the tuner app reads (it stops its heartbeat on DISARMED).
// They go to USB and, if a Bluetooth central is connected, to Bluetooth too.
void report(char *s)
{
    putsU2(s);
    ble_print(s);       // does nothing if no phone is connected
}

// ---------------------------------------------------------------------------------------------
// const char *off_text(int why)
//   Returns why the motors were turned off, as text (SW1, IMU, beam past 35 deg, stuck on a
//   post, KILL, heartbeat lost).
// ---------------------------------------------------------------------------------------------
const char *off_text(int why)
{
    if (why==OFF_SW1) return "SW1 pressed";
    if (why==OFF_IMU) return "IMU stopped answering";
#if RIG_SEESAW
    if (why==OFF_TIP) return "beam past 35 deg";
    if (why==OFF_POST) return "stuck on a stop post for 3 s";
#endif
    if (why==OFF_TIP) return "pitch or roll past 60 deg";
    if (why==OFF_REMOTE) return "remote STOP";
    if (why==OFF_BLE) return "heartbeat or link lost";
    if (why==OFF_SPIN) return "spinning faster than 250 deg/s with yaw control on";
    return "stopped by command (X, calibrate or noise test)";
}

// ---------------------------------------------------------------------------------------------
// void print_header(void)
//   Prints the column names for the live PuTTY lines.
// ---------------------------------------------------------------------------------------------
void print_header(void)
{
    char s[220], t[16], k1[16], k2[16], k3[16], k4[16], k5[16], k6[16], k7[16], k8[16], k9[16];

    sprintf(s, "%s | %s C | roll Kp %s Ki %s Kd %s | pitch Kp %s Ki %s Kd %s | yaw Kp %s Ki %s Kd %s | keys: c z n x h",
            axis_name(axis_mode), fstr(t, temp_c, 1), fstr(k1, Kp_roll, 3), fstr(k2, Ki_roll, 3),
            fstr(k3, Kd_roll, 3), fstr(k4, Kp_pitch, 3), fstr(k5, Ki_pitch, 3), fstr(k6, Kd_pitch, 3),
            fstr(k7, Kp_yaw, 3), fstr(k8, Ki_yaw, 3), fstr(k9, Kd_yaw, 3));
    putsU2(s);
    putsU2(" time(s)|  PITCH   ROLL    YAW deg|PITCH/s ROLL/s  YAW/s deg/s|     RC     PC   FL   FR   RL   RR us");
}

// ---------------------------------------------------------------------------------------------
// void print_line(void)
//   Prints one line of live readings (angles, rates, RC, PC and the 4 ESC pulses) to PuTTY.
// ---------------------------------------------------------------------------------------------
void print_line(void)
{
    char s[140], t[16], r[16], p[16], y[16], rr[16], pr[16], yr[16], rc[16], pc[16];

    if (lines%30==0) print_header();    // the column names again every 30 lines
    lines++;

    sprintf(s, "%7s |%7s%7s%7s    |%7s%7s%7s      |%7s%7s%5d%5d%5d%5d",
            fstr(t, loop_count*0.004f, 2),
            fstr(p, ang_pitch, 1), fstr(r, ang_roll, 1), fstr(y, yaw, 1),
            fstr(pr, deadband(pitch_rate, RATE_DEADBAND), 1),
            fstr(rr, deadband(roll_rate, RATE_DEADBAND), 1),
            fstr(yr, deadband(yaw_rate, RATE_DEADBAND), 1),
            fstr(rc, roll_comp, 1), fstr(pc, pitch_comp, 1),
            (int)motor_us[1], (int)motor_us[2], (int)motor_us[3], (int)motor_us[4]);
    putsU2(s);
}

// ---------------------------------------------------------------------------------------------
// void handle_key(int c)
//   Runs one PuTTY key: c = calibrate, z = zero the heading (motors off), n = noise test, x =
//   KILL, h = help.
// ---------------------------------------------------------------------------------------------
void handle_key(int c)
{
    live_on=0;                          // someone is typing in PuTTY: back to the PuTTY lines
    display_on=1;

    if (c=='c') calibrate_now();
    else if (c=='z'){
        if (motor_mode!=0) putsU2(" Not while the motors run (the yaw target would jump).");
        else{
            yaw=0;
            yaw_offset=0;
            control_zero_heading();
            putsU2(" Yaw zeroed.");
        }
    }
    else if (c=='n'){
        motors_off();                   // motors shake the table
        putsU2(" Noise test (motors off): keep the drone completely STILL for 60 s (don't touch the table)...");
        display_on=0;
        noise_start();
        noise_waiting=1;
    }
    else if (c=='x'){
        motors_off();
        putsU2(" KILL - motors off.");
    }
    else if (c=='h') print_help();
    lines=0;                            // print the column names next
}

// ---------------------------------------------------------------------------------------------
// void handle_line(char *line, int phone)
//   Runs one command line from the phone (phone = 1) or the PC (phone = 0); the reply goes back
//   the same way.
// ---------------------------------------------------------------------------------------------
// One command line from the phone (phone = 1) or the PC (phone = 0).
// The reply goes back to the same place.
void handle_line(char *line, int phone)
{
    char s[100], t1[16], t2[16];
    int source=phone ? 1 : 2;           // 1 = phone, 2 = PC (control.c's numbering)

    tuner_set_ble_output(phone);
    if (strcmp(line, "H")==0) control_heartbeat(source);   // heartbeat: no reply
    else if (strcmp(line, "ARM")==0){
#if NO_RELAY
        if (control_arm(source)) tuner_reply("ARMED: ESCs at 1000 us (no relay: battery is live) - wait 2 s, then start");
#else
        if (control_arm(source)) tuner_reply("ARMED: relay on, ESCs at 1000 us - wait 2 s, then start");
#endif
#if RIG_SEESAW
        else tuner_reply("DISARMED,ARM refused - needs calibration, SW1 up, beam within 35 deg, motors off");
#else
        else tuner_reply("DISARMED,ARM refused - needs calibration, SW1 up, within 60 deg, motors off");
#endif
    }
    else if (strcmp(line, "STOP")==0 || strcmp(line, "KILL")==0) tuner_command("X");
    else if (strcmp(line, "STATUS")==0){
        sprintf(s, "STATUS,%s,pitch %s,roll %s,%s", kill_latched ? "disarmed" : "armed",
                fstr(t1, ang_pitch, 1), fstr(t2, ang_roll, 1), axis_name(axis_mode));
        tuner_reply(s);
    }
    else tuner_command(line);           // A, K, S, R, G, M, B, U, O, Z, C, X, L, ? (tuner.c)
    tuner_set_ble_output(0);
}

// ---------------------------------------------------------------------------------------------
// int main(void)
//   Program entry for the seesaw build (RIG_SEESAW 1): board, IMU and the ESCs set up, the
//   seesaw banner, then every pass the PC (USB) command lines, the fine tuner's scoring and the
//   reports; the beam PID, the auto-tune and the fine tuner's trials run in Timer4.
// ---------------------------------------------------------------------------------------------
int main(void)
{
    char s[160];
    char line[48];          // a PC command being received, like "K,2.5,0,0.4"
#if !NO_BLE
    char pline[48];         // a phone command
#endif
    int len=0;
    int c, id, bad;
    int err_shown=0;
    int was_armed=0;        // 1 = main has seen the drone armed (so it reports DISARMED once)
    int live_paused=0;      // 1 = the "live data paused" note was already printed
    unsigned long last=0;

    initDelay();            // Timer3 first, everything else uses delays
    initMotors();           // relay pin LOW first (power cut), then 1000 us pulses so the ESCs stay off
    initU2();
#if !NO_BLE
    TRISJbits.TRISJ3=0;     // Bluefruit CS on RJ3 = J12 pin 40 (v3.2; was pin 13): output, HIGH = not selected,
    LATJbits.LATJ3=1;       // before any SPI traffic. RJ3 has no analog function, so no ANSEL line
#endif
    initSPI();              // SPI1 + IMU CS (both CS lines high)
    init_buttons_leds();
    INTCONbits.MVEC=1;              // multi-vector interrupts
    __builtin_enable_interrupts();  // interrupts on (UART receive now, the 4 ms loop later)

    putsU2("");
    putsU2("=====================================================================");
#if RIG_SEESAW
    putsU2(" ELC275 SEESAW v3.0 - beam PID, AUTO-TUNE + FINE TUNE, ESC 1 left (pin 11) + ESC 2 right (pin 12), USB ONLY");
#elif NO_RELAY
    putsU2(" ELC275 drone v3.9 - roll/pitch/yaw PID, AUTO-TUNE + FINE TUNE, 4 ESCs (11, 12, 21, 19), NO RELAY, USB ONLY");
#else
    putsU2(" ELC275 drone v3.9 - roll/pitch/yaw PID, AUTO-TUNE + FINE TUNE, 4 ESCs (11, 12, 21, 19), relay pin 33");
#endif
    putsU2("=====================================================================");

    // 1. name first: WHO_AM_I must read 0x6C
    id=imu_who_am_i();
    while (id!=0x6C){
        sprintf(s, " WHO_AM_I = 0x%02X, want 0x6C. If 0x7F: the IMU's SDO / MISO wire (pin 7) isn't connected.", id);
        putsU2(s);
        delay_ms(1000);
        id=imu_who_am_i();
    }
    putsU2(" IMU  : LSM6DSO (WHO_AM_I = 0x6C) - 3-axis gyroscope + 3-axis accelerometer");
    putsU2(" Range: gyro +/-500 deg/s, accel +/-4 g, both 833 Hz with the chip's low-pass filters on");
    sprintf(s, " Mount: %s  (rig.h IMU_X_POINTS)", imu_mount_text());
    putsU2(s);
#if RIG_SEESAW
    putsU2(" Check: LEFT arm (ESC 1) up = roll + = beam angle +. Pitch and yaw are not used.");
#else
    putsU2(" Check: nose (away from the battery) up = pitch +, white side up = roll +");
#endif

    // 2. settings, each read back
    putsU2(" Settings:");
    bad=initIMU();
    while (bad>0){
        motors_off();
        putsU2(" IMU settings failed - motors locked off. Check SDO pin 7. Retrying.");
        delay_ms(1000);
        bad=initIMU();
    }

    // 3. calibrate, then start the 4 ms loop. The Bluefruit starts in the main loop
    //    (it has had the 2+ s of IMU start-up to boot; it needs about 1 s).
    calibrate_now();
    initControl();
    print_help();
    lines=0;

    while (1){
#if !NO_BLE
        // 1. Bluetooth: link check, read the phone, send queued text (waits for the module)
        ble_service();
        while (ble_get_line(pline)) handle_line(pline, 1);
#endif

        // 2. PC: PuTTY keys and tuner commands
        c=getU2();
        while (c!=-1){
            if (len==0 && c>='a' && c<='z'){
                handle_key(c);              // PuTTY: one lowercase key, no Enter needed
            }
            else if (c=='\n' || c=='\r'){   // end of a tuner line
                if (len>0){
                    line[len]=0;
                    handle_line(line, 0);
                    len=0;
                    lines=0;
                }
            }
            else if (len<47){               // tuner commands start with a capital letter
                line[len]=c;
                len++;
            }
            c=getU2();
        }

        // 3. kit buttons
        if (PORTBbits.RB12==0){             // SW1 = KILL (the 4 ms interrupt also checks it)
            motors_off();
            off_reason=OFF_SW1;             // printed (and reported) once, below
            while (PORTBbits.RB12==0);
            delay_ms(20);
        }
        if (PORTBbits.RB13==0){             // SW2 = recalibrate
            motors_off();
            while (PORTBbits.RB13==0);
            delay_ms(20);
            calibrate_now();
            lines=0;
        }

        // 3b. auto-tune finished: results first, then its recording goes out like a step test's
        if (at_done) tuner_at_report();

        // 3c. fine-tune: score a finished trial and start the next; at the end, the report
        finetune_service();
        if (ft_done) finetune_report();

        // 4. step-test data for the phone: added whenever the send queue has room
        if (data_complete==1 && tuner_run_is_phone()) tuner_send_run_phone();

        // 5. once per new 4 ms loop
        if (loop_count!=last){
            last=loop_count;

            // Armed -> disarmed, for ANY reason: tell the phone and the PC, so the app
            // stops its heartbeat and shows why.
            if (!kill_latched) was_armed=1;
            else if (was_armed){
                sprintf(s, "DISARMED,%s", off_text(off_reason));
                report(s);
                was_armed=0;
            }

            if (off_reason!=0){                                     // the interrupt turned the motors off
#if NO_RELAY
                if (off_reason==OFF_SW1) putsU2(" SW1: KILL - motors off (1000 us).");
#else
                if (off_reason==OFF_SW1) putsU2(" SW1: KILL - motors off, relay open.");
#endif
                if (off_reason==OFF_IMU) putsU2(" IMU stopped answering - motors off. Press Calibrate (C) or c.");
#if RIG_SEESAW
                if (off_reason==OFF_TIP) putsU2(" Beam past 35 deg - motors off (1000 us). IMU loose, or the beam fell off?");
                if (off_reason==OFF_POST) putsU2(" Stuck on a stop post for 3 s with the PID on - motors off. Wrong IMU direction (left arm up must read +), or Kp / T far too low.");
#elif NO_RELAY
                if (off_reason==OFF_TIP) putsU2(" Pitch or roll past 60 deg - motors off (1000 us).");
#else
                if (off_reason==OFF_TIP) putsU2(" Pitch or roll past 60 deg - motors off, relay open.");
#endif
                if (off_reason==OFF_REMOTE) putsU2(" Remote STOP - motors off; ARM required.");
                if (off_reason==OFF_BLE) putsU2(" Heartbeat or link lost - motors off; ARM required.");
                if (off_reason==OFF_SPIN) putsU2(" Yaw going the wrong way (spinning past 250 deg/s, or 3/4 turn away from its target) - motors off. Check the props: FL, RR CCW; FR, RL CW.");
                off_reason=0;
            }
            if (run_stopped==1){                                    // step test stopped early
                if (tuner_run_kind()==0){                           // (an auto-tune reports ATFAIL instead)
                    tuner_set_ble_output(tuner_run_is_phone());
                    tuner_reply("RUN_END");
                    tuner_set_ble_output(0);
                    putsU2(" Step test stopped: the motors were turned off.");
                }
                run_stopped=0;
            }

            // Professor's rule: record every 4 ms sample into arrays, send nothing while
            // recording or while the motors run, and send the arrays after the run.
            if (data_complete==1 && !tuner_run_is_phone()) tuner_send_run();   // to the PC, one line per loop
            else if (data_complete==1 || run_state!=0) ;                       // recording / sending to the phone
            else if (motor_mode!=0){                                           // motors running: quiet
                if (live_on==1 && live_paused==0)
                    putsU2(" Live data paused while the motors run - step tests send all their data when they finish.");
                live_paused=1;
            }
            else{
                live_paused=0;
                // phone: pitch and roll 4 times a second while the motors are off (~16 bytes x 4 = 64 B/s)
                if (ble_connected && last%62==0 && ble_room()>200){
                    sprintf(s, "P,%d,%d,%d,%d", round_i(ang_pitch*10), round_i(ang_roll*10), !kill_latched,
                            round_i(ang_yaw*10));      // v3.5: + heading (older apps ignore it)
                    ble_print(s);
                }
                if (live_on==1 && last%2==0) tuner_send_live();         // PC tuner: every 8 ms (125/s)
                else if (display_on==1 && last%10==0) print_line();     // PuTTY: every 40 ms
            }

            if (noise_waiting==1){
                if (noise_on==0){                                   // the 60 s are up
                    noise_report();
                    noise_waiting=0;
                    display_on=1;
                    lines=0;
                }
                else if (noise_n>0 && noise_n%1250==0){             // every 5 s
                    sprintf(s, " ...noise test: %ld s left, keep still", (15000-noise_n)/250);
                    putsU2(s);
                }
            }

            if (imu_error==1 && err_shown==0){
                putsU2(" IMU stopped answering - motors off. Check the SDO/MISO wire (pin 7), then press c (or Calibrate).");
                LATHbits.LATH1=0;
                err_shown=1;
            }
            if (imu_error==0) err_shown=0;
        }
    }
}
