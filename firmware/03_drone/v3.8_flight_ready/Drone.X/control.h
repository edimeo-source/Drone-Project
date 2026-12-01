/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.8_flight_ready/Drone.X/control.h
 *  What    : Shared flight state (axis, throttle, gains, targets, lean offsets, RC, PC, the 4
 *            pulses; motor mode 3 = auto-tune) and the control-loop functions.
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
 *  Board   : PIC32MZ2048EFM144 EF Starter Kit, MPLAB X 6.15, XC32, config.bits (120 MHz SYSCLK,
 *            60 MHz PBCLK)
 * ---------------------------------------------------------------------------------------------
 *  J12 PINOUT FOR THIS VERSION  (PIC32MZ EF Starter Kit, J12 header)
 *    IMU LSM6DSO (SPI1 mode 3, CS on pin 16)
 *      3V3 pin 1   GND pin 6   SCL/SCK pin 23 (RD1)   SDA/MOSI pin 37 (RD10)
 *      SDO/MISO pin 7 (RA14)   CS pin 16 (RK1)
 *    IMU mount (v3.4): flat, chip side up, X arrow -> RED (right) arms, Y arrow -> front
 *      (rig.h IMU_X_POINTS 'R')
 *    ESC 1 front-left .. signal J12 pin 11 (RD0 -> OC1)   ground pin 14
 *    ESC 2 front-right . signal J12 pin 12 (RF2 -> OC2)   ground pin 20
 *    ESC 3 back-left ... signal J12 pin 21 (RF4 -> OC3)   ground pin 25
 *    ESC 4 back-right .. signal J12 pin 19 (RF5 -> OC4)   ground pin 30
 *    ESC red 5 V wires . NOT connected (ESCs are powered by the battery/PDB)
 *    Bluefruit SPI Friend (shares SPI1 with the IMU through splitter wires)
 *      VIN pin 17 (+3.3 V: pin 2 is dead on USB power, v3.3)   GND any J12 GND pin (e.g. 9)
 *      SCK pin 23   MOSI pin 37   MISO pin 7   CS pin 40 (RJ3)   IRQ and RST not connected
 *    Motor-power relay . CH1 = J12 pin 33 (RK4), HIGH = motor power ON, LOW/reset = power cut
 *      (back in v3.6)
 *                       relay ground J12 pin 34; battery + -> relay COM -> NO -> plate + pad
 *      (ESCs); rig.h NO_RELAY 0
 *    PIC power ........ the laptop's USB (Bluefruit VIN stays on pin 17)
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
 *    control_arm()  -  ARM: safety checks, 1000 us to every ESC, THEN close the relay (RK4
 *        high) so the ESCs power up seeing 'stop'; starts the 2 s ESC wait and the heartbeat
 *        clock.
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
 * ============================================================================================ */

#ifndef CONTROL_H
#define CONTROL_H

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

#define TIP_LIMIT 60.0f     // degrees, + and -: past this the motors go off (ARM also needs to be inside it)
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

#endif
