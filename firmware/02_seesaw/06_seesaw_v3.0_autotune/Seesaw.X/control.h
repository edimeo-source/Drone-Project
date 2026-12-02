/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/06_seesaw_v3.0_autotune/Seesaw.X/control.h
 *  What    : Control-loop variables, the seesaw limits (TIP_LIMIT 35, SP_LIMIT 25, POST_ANGLE
 *            28 for 3 s) and the stop reasons (OFF_POST = 7).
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
 *  FUNCTIONS DECLARED HERE
 *    initControl()  -  Sets up Timer4 to interrupt every 4 ms; that interrupt runs the
 *        whole flight loop.
 *    pid_reset()  -  Clears all three PIDs' integrals so an old error does not carry into
 *        the next run.
 *    motors_off()  -  KILL: every ESC to 1000 us right away, latch the kill and open the
 *        motor-power relay (RK4 low = power cut; v3.6: the relay is back).
 *    control_arm()  -  ARM: safety checks (calibrated, SW1 up, beam within 35 deg, motors
 *        off), 1000 us to the ESCs (no relay: NO_RELAY 1), then the 2 s ESC wait and the
 *        heartbeat clock.
 *    control_can_start()  -  1 if a run may start now: armed, IMU OK, ESC start-up time
 *        over, heartbeat fresh, SW1 not pressed.
 *    control_heartbeat()  -  Records a heartbeat from the link that armed the drone (a
 *        stale heartbeat stops the motors).
 *    control_pause()  -  Motors off and the 4 ms loop stopped (used while calibrating or
 *        printing reports).
 *    control_resume()  -  Clears the PID and restarts the 4 ms loop.
 *    calibrate_now()  -  Recalibrates the IMU with the motors off (PuTTY key c or SW2),
 *        clears the roll and pitch zero offsets, then resumes the loop.
 *    control_zero_heading()  -  Makes the present heading 0 (and its smoothed target), only
 *        with the motors off: the yaw error must not jump in flight.
 *    wrap180()  -  Wraps an angle into the range -180 to +180 degrees.
 *    graph_angle()  -  The angle the tuner graphs: roll in Roll only, the heading in Yaw
 *        only, pitch otherwise.
 *    graph_setpoint()  -  The target the tuner graphs: roll's in Roll only, the heading
 *        target in Yaw only, pitch's otherwise.
 *    graph_rate()  -  The turn rate of the graphed axis: roll rate in Roll only, yaw rate
 *        in Yaw only, pitch rate otherwise.
 *    ramp_done()  -  1 once the soft start has brought the throttle all the way up to T.
 *    yaw_active()  -  1 if the yaw PID may run: All 3 (A,3) or Yaw only (A,4).
 *    clamp_sp()  -  Seesaw: keeps a target angle inside +/-25 deg (SP_LIMIT; 0 if it is not
 *        a number).
 * ============================================================================================ */

// control.h - Ethan DiMeo, ELC275 capstone (seesaw v3.0 = the drone v3.9 code with rig.h RIG_SEESAW)
#ifndef CONTROL_H
#define CONTROL_H
# include "rig.h"          // RIG_SEESAW (the seesaw build) decides some limits below

// Three PID controllers:
//   PID 1 = ROLL  -> roll compensation  RC (us)
//   PID 2 = PITCH -> pitch compensation PC (us)
//   PID 3 = YAW   -> yaw compensation   YC (us)   (v3.5)
// Every motor gets the desired throttle T plus its share of RC, PC and YC:
//   ESC 1 front-left  = T + PC + RC - YC        ESC 2 front-right = T + PC - RC + YC
//   ESC 3 rear-left   = T - PC + RC + YC        ESC 4 rear-right  = T - PC - RC - YC
// YC goes to the two clockwise props (FR, RL) and comes off the two counter-clockwise ones
// (FL, RR): the total thrust, roll and pitch stay the same, only the turning torque changes.
// Tune ONE axis at a time (axis_mode 1, 2 on the dowel; 4 = yaw on the ground), then run all
// three together (axis_mode 3).

// set by main() and the tuner, used by the 4 ms interrupt
extern volatile float Kp_roll, Ki_roll, Kd_roll;        // PID 1: roll gains
extern volatile float Kp_pitch, Ki_pitch, Kd_pitch;     // PID 2: pitch gains
extern volatile float Kp_yaw, Ki_yaw, Kd_yaw;           // PID 3: yaw gains (0 = no yaw control yet)
extern volatile float sp_roll, sp_pitch;    // target angles, degrees (0 = level)
extern volatile float sp_yaw;               // target heading, degrees from the start heading (+ = nose left)
extern volatile int axis_mode;              // 1 = ROLL only, 2 = PITCH only, 3 = ALL (roll+pitch+yaw), 4 = YAW only
extern volatile int motor_mode;             // 0 = OFF (1000 us), 1 = PID, 2 = manual, 3 = auto-tune. Starts at 0.
extern volatile int kill_latched;           // 1 = disarmed: no motor may run until ARM (relay open, if fitted)
extern volatile int control_ready;
extern volatile int control_link_source;    // who armed: 0 = nobody, 1 = phone (Bluetooth), 2 = PC (USB)
extern volatile float throttle;             // desired throttle T, us (same for all 4 motors)
extern volatile float ramp_rate;            // soft start: how fast the throttle may change, us per second
extern volatile float man_us[5];            // manual mode pulse for ESC 1-4 (index 1..4), us
extern volatile float roll_offset, pitch_offset;    // Z (zero angle) moves these
extern volatile float yaw_offset;           // the heading counted as 0 (set when the motors start, z / Z)
extern volatile float eint_roll, eint_pitch, eint_yaw;  // the PIDs' running integrals
extern volatile float ff_roll, ff_pitch;    // v3.3 lean offsets, us: RC = PID + ff_roll, PC = PID + ff_pitch
extern volatile float ff_yaw;               // v3.5 yaw offset, us: YC = PID + ff_yaw (stops a slow spin)
extern volatile float ref_tau;              // v3.5 target smoothing time, s (0 = raw steps, as before 3.5)
extern volatile float kg_roll, kg_pitch;    // v3.5 dowel pull, us x sin(target): ON THE DOWEL ONLY (A,1 / A,2)

// made by the interrupt every 4 ms
extern volatile float ang_roll, ang_pitch;  // roll - roll_offset, pitch - pitch_offset, degrees
extern volatile float ang_yaw;              // heading from the start heading, -180..180 degrees
extern volatile float ref_roll, ref_pitch, ref_yaw;     // the smoothed targets the PIDs really follow
extern volatile float roll_comp, pitch_comp, yaw_comp;  // RC, PC, YC: the PID outputs, us
extern volatile float p_term, i_term, d_term;       // P, I, D of the graphed axis
extern volatile float thr_now;              // the throttle after the soft start (climbs to T at ramp_rate)
extern volatile float motor_us[5];          // pulses really going to ESC 1-4 (index 1..4), us
extern volatile int off_reason;             // why the interrupt turned the motors off (main prints it)
extern volatile unsigned long loop_count;   // +1 every 4 ms
extern volatile float loop_period_us;       // time between the last two loops (should be 4000)
extern volatile float loop_busy_us;         // how long one loop takes

#if RIG_SEESAW
#define TIP_LIMIT 35.0f     // seesaw (Dec 2: was 40): the posts stop the beam at 30, so past 35 the IMU is loose or it fell over
#define SP_LIMIT  25.0f     // seesaw: the biggest target angle, + or - (5 deg short of the posts)
#define POST_ANGLE 28.0f    // seesaw: past this the beam is sitting on a stop post
#define POST_LOOPS 750      // seesaw: 3 s on a post with the PID on -> motors off (OFF_POST)
#else
#define TIP_LIMIT 60.0f     // degrees, + and -: past this the motors go off (ARM also needs to be inside it)
#endif
#define YAW_UMAX 200.0f     // biggest yaw correction YC, us (v3.7: also the yaw auto-tune's limit)
extern volatile float yaw_lift;     // v3.7: us taken off all 4 motors so a yaw push doesn't lift it
#define YAW_SPIN_LIMIT 250.0f   // deg/s: yaw control on and spinning faster than this for 0.3 s -> off

// off_reason values
#define OFF_SW1    1
#define OFF_IMU    2
#define OFF_TIP    3
#define OFF_REMOTE 4
#define OFF_BLE    5    // heartbeat lost, phone disconnected, or the Bluefruit stopped answering
#define OFF_SPIN   6    // v3.5: yaw control on, but spinning faster than YAW_SPIN_LIMIT, or (v3.6) the
                        // heading ran 3/4 of a turn away from its target (wrong yaw sign?)
#define OFF_POST   7    // seesaw: stuck on a stop post for 3 s with the PID on (wrong IMU sign, or far too weak)

void initControl(void);     // starts the 4 ms loop
void pid_reset(void);       // all integrals back to 0 (no windup carried into the next run)
void motors_off(void);
int control_arm(int source);         // ARM from the phone (1) or the PC (2). 1 = armed, 0 = refused
int control_can_start(void);        // 1 = armed, ESCs started, heartbeat fresh: motors may run
void control_heartbeat(int source); // an "H" arrived from the phone (1) or the PC (2)
void control_pause(void);   // motors off, then stop the loop (calibration reads the IMU itself)
void control_resume(void);
void calibrate_now(void);   // motors off, 2 s calibration (drone still and level), loop back on
void control_zero_heading(void);    // the heading now becomes 0 (only with the motors off)
float wrap180(float a);     // an angle moved into -180..180
float graph_angle(void);    // angle of the graphed axis (roll in ROLL, yaw in YAW, else pitch)
float graph_setpoint(void); // its setpoint
float graph_rate(void);     // its gyro rate, deg/s
int ramp_done(void);        // 1 = the soft start has reached the throttle T
int yaw_active(void);       // 1 = the yaw PID is in the mixer (ALL or YAW mode)

#if RIG_SEESAW
float clamp_sp(float deg);  // seesaw: a target angle kept inside +/-SP_LIMIT
#endif
#endif
