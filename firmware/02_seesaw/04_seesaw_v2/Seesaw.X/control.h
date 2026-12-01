/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/04_seesaw_v2/Seesaw.X/control.h
 *  What    : Seesaw state (gains, target angle, throttle, lean offset, RC, the 2 pulses), the
 *            40 / 25 / 28 deg limits and the control-loop functions.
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
 *  FUNCTIONS DECLARED HERE
 *    initControl()  -  Sets up Timer4 to interrupt every 4 ms; that interrupt runs the
 *        whole flight loop.
 *    pid_reset()  -  Clears the PID's integral so an old error does not carry into the next
 *        run.
 *    motors_off()  -  KILL: both ESCs to 1000 us right away and latch the kill (no relay:
 *        the 1000 us is what stops the motors).
 *    control_arm()  -  ARM: safety checks (calibrated, SW1 up, within 40 deg, motors off),
 *        1000 us to the ESCs, start the 2 s wait and the heartbeat clock.
 *    control_can_start()  -  1 if a run may start now: armed, IMU OK, ESC start-up time
 *        over, heartbeat fresh, SW1 not pressed.
 *    control_heartbeat()  -  Records a heartbeat from the link that armed the drone (a
 *        stale heartbeat stops the motors).
 *    control_pause()  -  Motors off and the 4 ms loop stopped (used while calibrating or
 *        printing reports).
 *    control_resume()  -  Clears the PID and restarts the 4 ms loop.
 *    calibrate_now()  -  Recalibrates the IMU with the motors off (beam held level and
 *        still), clears the zero offsets, then resumes the loop.
 *    clamp_sp()  -  Keeps a target angle inside +/-25 deg (0 if it is not a number).
 *    ramp_done()  -  1 once the soft start has brought the throttle all the way up to T.
 * ============================================================================================ */

#ifndef CONTROL_H
#define CONTROL_H

// ELC 275 capstone - SEESAW v2.0: ONE PID (the beam angle = IMU roll) on TWO ESCs.
// Ethan DiMeo
//
//   ESC 1 = LEFT arm  (J12 pin 11) = T + RC        ESC 2 = RIGHT arm (J12 pin 12) = T - RC
//   RC = roll PID + lean offset (ff_roll)          T  = throttle (B,T), the same for both motors
//   Beam angle = IMU roll, + = LEFT arm up. ESC 3 / 4 (pins 21, 19) always get 1000 us.

// set by main() and the tuner, used by the 4 ms interrupt
extern volatile float Kp_roll, Ki_roll, Kd_roll;    // the PID's gains
extern volatile float sp_roll;              // target beam angle, degrees (0 = level), inside +/-SP_LIMIT
extern volatile int motor_mode;             // 0 = OFF (1000 us), 1 = PID, 2 = manual. Starts at 0.
extern volatile int kill_latched;           // 1 = disarmed: no motor may run until ARM
extern volatile int control_ready;
extern volatile int control_link_source;    // who armed: 0 = nobody, 1 = phone (Bluetooth), 2 = PC (USB)
extern volatile float throttle;             // throttle T, us (both motors)
extern volatile float ramp_rate;            // soft start: how fast the throttle may change, us per second
extern volatile float man_us[5];            // manual mode pulse for ESC 1 and 2 (index 1, 2), us
extern volatile float roll_offset, pitch_offset;    // Z (zero angle) moves these
extern volatile float eint_roll;            // the PID's running integral
extern volatile float ff_roll;              // lean offset, us: RC = PID + ff_roll (FR / F)

// made by the interrupt every 4 ms
extern volatile float ang_roll, ang_pitch;  // beam angle = roll - roll_offset; pitch only for the display
extern volatile float roll_comp;            // RC: PID output + lean offset, us
extern volatile float p_term, i_term, d_term;       // the three parts of the PID (for the graphs)
extern volatile float thr_now;              // the throttle after the soft start (climbs to T at ramp_rate)
extern volatile float motor_us[5];          // pulses really going to ESC 1-4 (index 1..4); 3 and 4 stay 1000
extern volatile int off_reason;             // why the interrupt turned the motors off (main prints it)
extern volatile unsigned long loop_count;   // +1 every 4 ms
extern volatile float loop_period_us;       // time between the last two loops (should be 4000)
extern volatile float loop_busy_us;         // how long one loop takes

#define TIP_LIMIT 40.0f     // degrees: the stop posts hold the beam at 30, so a reading past 40 means
                            // the IMU came loose or the rig fell over: motors off. ARM needs to be inside it.
#define SP_LIMIT  25.0f     // degrees: the biggest target angle, + or - (5 degrees short of the posts)
#define POST_ANGLE 28.0f    // degrees: past this the beam is sitting on a stop post (they stop it at 30)
#define POST_LOOPS 750      // 3 s on a post with the PID on (soft start done) -> motors off (OFF_POST)

// off_reason values
#define OFF_SW1    1
#define OFF_IMU    2
#define OFF_TIP    3
#define OFF_REMOTE 4
#define OFF_BLE    5    // heartbeat lost, phone disconnected, or the Bluefruit stopped answering
#define OFF_POST   6    // stuck on a stop post for 3 s with the PID on: wrong IMU sign, or far too weak

void initControl(void);     // starts the 4 ms loop
void pid_reset(void);       // the integral back to 0 (no windup carried into the next run)
void motors_off(void);
int control_arm(int source);         // ARM from the phone (1) or the PC (2). 1 = armed, 0 = refused
int control_can_start(void);        // 1 = armed, ESCs started, heartbeat fresh: motors may run
void control_heartbeat(int source); // an "H" arrived from the phone (1) or the PC (2)
void control_pause(void);   // motors off, then stop the loop (calibration reads the IMU itself)
void control_resume(void);
void calibrate_now(void);   // motors off, 2 s calibration (beam held still and LEVEL), loop back on
float clamp_sp(float deg);  // a target angle kept inside +/-SP_LIMIT
int ramp_done(void);        // 1 = the soft start has reached the throttle T

#endif
