/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/04_seesaw_v2/Seesaw.X/control.c
 *  What    : The seesaw's 4 ms control loop (Timer4 interrupt): IMU -> filter -> ONE PID on the
 *            beam angle -> ESC 1 = T + RC, ESC 2 = T - RC, plus arming, soft start, the 40 deg
 *            cutoff and the stuck-on-a-post stop.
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
 *  FUNCTIONS IN THIS FILE (each has a title block above it): slew(), clamp_sp(), ramp_done(),
 *    Controller(), initControl(), pid_reset(), motors_off(), control_arm(),
 *    control_heartbeat(), control_can_start(), control_pause(), control_resume(),
 *    calibrate_now()
 * ============================================================================================ */

# include <p32xxxx.h>
# include <xc.h>
# include <sys/attribs.h>
# include "control.h"
# include "imu.h"
# include "pid.h"
# include "motors.h"
# include "tuner.h"
# include "noise.h"
# include "uart.h"
# include "rig.h"

// ELC 275 capstone - SEESAW v2.0 control loop.
// Ethan DiMeo
//
// ONE timer interrupt every 4 ms does everything, in the order on the professor's board:
//
//   imu()  ->  calc()  ->  e = a_sp - a_m  ->  PWM = Kp*e + Ki*int(e) + Kd*de/dt  ->  data[i] = ...
//
// main() only talks to the PC and the phone, so printing can never slow this loop down.
// Timer4: 60 MHz / 64 = 937,500 counts per second
// period = (PR4+1) x 64 / 60 MHz = 3750 x 64 / 60 MHz = 4 ms (250 times a second)
//
// THE SEESAW (seesaw v2 print): one beam on an axle, a motor at each end.
//
//        ESC 1 (LEFT arm, J12 pin 11)          ESC 2 (RIGHT arm, J12 pin 12)
//           (M)==========[ hub + IMU ]==========(M)
//                            axle
//
//   Beam angle = IMU roll (IMU on the hub seat: X arrow along the axle, "L" side toward ESC 1).
//   roll + = LEFT arm up. One PID:
//     e  = target angle - beam angle
//     RC = Kp*e + Ki*int(e) + Kd*de/dt  +  lean offset ff_roll
//     ESC 1 (left)  = T + RC          ESC 2 (right) = T - RC
//   Check of the sign: left arm low -> roll < 0 -> e > 0 -> RC > 0 -> left motor faster -> left arm up.
//   ESC 3 / 4 (pins 21, 19) are not used: they always get 1000 us.
//   No relay (rig.h NO_RELAY): the battery feeds the ESCs directly, so "motors off" = 1000 us.
//   Unplugging the battery is the only way to cut motor power.
//
// Motor modes (motor_mode):
//   0 = OFF     both ESCs at 1000 us. This is how it starts after power-up or reset.
//   1 = PID     tuner: "PID on" (G), a step test (R) or a sequence (Q)
//   2 = MANUAL  tuner: M,t / M,left,right   (PID off) - for checking the motors
// Safety, checked right here every 4 ms (so it works even while main() is busy):
//   SW1 pressed, IMU stopped answering, or the beam past TIP_LIMIT (40 deg) -> OFF.
//   PID on and the beam stuck on a stop post (past 28 deg) for 3 s -> OFF (wrong sign or far too weak).
// Soft start: the throttle T (and each manual pulse) climbs from 1000 us at ramp_rate
// (100 us per second unless changed with U,rate), so 1000 -> 1500 us takes 5 s.
// The integral stays at 0 until the throttle has reached T.

#define EINTMAX   20.0f     // integrator clamp, degree-seconds (same as the tuner)
#define UMAX      500.0f    // biggest correction, us (same as the tuner)
#define DT_S      0.004f    // loop time, seconds

volatile float Kp_roll=1.0f, Ki_roll=0.0f, Kd_roll=0.0f;     // start with P only (professor: Kp first)
volatile float sp_roll=0.0f;
volatile int motor_mode=0;                  // OFF at power-up: nothing spins until you ask
volatile int kill_latched=1;                // 1 = disarmed. ARM is needed after power-up and after any stop
volatile int control_ready=0;
volatile int control_link_source=0;         // who armed: 0 = nobody, 1 = phone, 2 = PC

// HEARTBEAT FAILSAFE: while armed, the phone (or the PC tuner) sends "H" every 100 ms.
// If no H arrives for 500 ms, this interrupt turns the motors off.
// So a dead app, a dropped Bluetooth link or a crashed main() all stop the motors.
// The core timer counts 60,000 times per ms (120 MHz / 2).
static volatile unsigned int heartbeat_count=0;     // core timer at the last H
static unsigned int armed_count=0;                  // core timer at ARM
#define HEARTBEAT_COUNTS     (500u*60000u)  // 500 ms: 5 missed H in a row (one Bluetooth hiccup is fine)
#define ESC_STARTUP_COUNTS   (2000u*60000u) // 2 s at 1000 us after ARM before a start is allowed

volatile float throttle=1500.0f;            // throttle T (B,T)
volatile float ramp_rate=100.0f;            // us per second (U,rate)
volatile float man_us[5]={PULSE_OFF, PULSE_OFF, PULSE_OFF, PULSE_OFF, PULSE_OFF};
volatile float roll_offset=0.0f, pitch_offset=0.0f;
volatile float eint_roll=0;                 // Lynch: the integrator state lives with the loop
volatile float ff_roll=0;                   // lean offset (us), added to RC (FR, F)

volatile float ang_roll=0, ang_pitch=0;
volatile float roll_comp=0;
volatile float p_term=0, i_term=0, d_term=0;
volatile float thr_now=PULSE_OFF;
volatile float motor_us[5]={PULSE_OFF, PULSE_OFF, PULSE_OFF, PULSE_OFF, PULSE_OFF};
float man_now[5]={PULSE_OFF, PULSE_OFF, PULSE_OFF, PULSE_OFF, PULSE_OFF};   // manual pulses after the soft start
volatile int off_reason=0;
volatile unsigned long loop_count=0;
volatile float loop_period_us=4000.0f, loop_busy_us=0;

unsigned int last_count=0;      // core timer at the start of the last loop
static int post_loops=0;        // loops in a row with the beam on a stop post (PID on, soft start done)

// ---------------------------------------------------------------------------------------------
// float slew(float now, float target)
//   Moves a pulse toward its target by at most ramp_rate x 4 ms per loop, up or down (the soft
//   start, also used in manual mode).
// ---------------------------------------------------------------------------------------------
// Move 'now' toward 'target' by at most ramp_rate x 4 ms (both directions).
float slew(float now, float target)
{
    float step=ramp_rate*DT_S;
    if (now<target){
        now=now+step;
        if (now>target) now=target;
    }
    else if (now>target){
        now=now-step;
        if (now<target) now=target;
    }
    return now;
}

// ---------------------------------------------------------------------------------------------
// float clamp_sp(float deg)
//   Keeps a target angle inside +/-25 deg (0 if it is not a number).
// ---------------------------------------------------------------------------------------------
float clamp_sp(float deg)
{
    if (!(deg==deg)) return 0;      // not a number
    if (deg> SP_LIMIT) return  SP_LIMIT;
    if (deg<-SP_LIMIT) return -SP_LIMIT;
    return deg;
}

// ---------------------------------------------------------------------------------------------
// int ramp_done(void)
//   1 once the soft start has brought the throttle all the way up to T.
// ---------------------------------------------------------------------------------------------
int ramp_done(void)         { return thr_now==throttle; }

// ---------------------------------------------------------------------------------------------
// void __ISR(_TIMER_4_VECTOR, IPL5SOFT) Controller(void)
//   Timer4 interrupt, every 4 ms: IMU -> filter -> ONE PID on the beam angle (+ lean offset) ->
//   ESC 1 = T + RC, ESC 2 = T - RC, plus every safety check (40 deg, stuck on a post).
// ---------------------------------------------------------------------------------------------
void __ISR(_TIMER_4_VECTOR, IPL5SOFT) Controller(void)
{
    unsigned int now;
    float e, edot, m[5];
    int n, flying;

    LATHbits.LATH2=1;                   // LED3 on: scope this pin to see the loop (4 ms apart)

    // The core timer counts at 60 MHz (60 counts per microsecond), so the
    // difference between two loops is the real loop period. Proof of 4 ms.
    now=_CP0_GET_COUNT();
    loop_period_us=(now-last_count)/60.0f;
    last_count=now;

    // heartbeat check: only compares two times (no SPI, no Bluetooth in the interrupt)
    if (!kill_latched && now-heartbeat_count>HEARTBEAT_COUNTS){
        motors_off();
        off_reason=OFF_BLE;
    }
    if (kill_latched) motor_mode=0;

    // 1. imu() + calc(): read the sensor, complementary filter -> roll (= the beam angle)
    imu_update();
    ang_roll=roll-roll_offset;          // Z zeroes it
    ang_pitch=pitch-pitch_offset;       // (the axle holds pitch near 0: display only)

    // 2. safety: any of these turns the motors off
    if ((motor_mode!=0 || !kill_latched) && PORTBbits.RB12==0){  // SW1 also kills armed-idle permission
        motors_off();
        off_reason=OFF_SW1;
    }
    if ((motor_mode!=0 || !kill_latched) && imu_error==1){       // IMU stopped answering
        control_ready=0;
        motors_off();
        off_reason=OFF_IMU;
    }
    if ((motor_mode!=0 || !kill_latched) && (roll>TIP_LIMIT || roll<-TIP_LIMIT ||
                          pitch>TIP_LIMIT || pitch<-TIP_LIMIT)){    // past the posts: the reading is wrong
        motors_off();
        off_reason=OFF_TIP;
    }
    // Stuck on a stop post: with the right sign the PID lifts the beam off a post at once. Staying
    // there 3 s means the correction pushes INTO the post (IMU turned around), or the throttle or
    // Kp is far too low. (The posts stop the beam at 30 deg, so the tip limit can't catch this.)
    if (motor_mode==1 && ramp_done() && (roll>POST_ANGLE || roll<-POST_ANGLE)){
        post_loops++;
        if (post_loops>=POST_LOOPS){
            motors_off();
            off_reason=OFF_POST;
        }
    }
    else post_loops=0;

    // 3. soft start: the throttle climbs (or falls) toward T at ramp_rate
    if (motor_mode==1) thr_now=slew(thr_now, throttle);
    else thr_now=PULSE_OFF;

    // 4. a step test or a sequence from the tuner may change the target angle
    tuner_setpoint_step();

    // 5. the PID, Lynch form: e = reference - sensed.
    // de/dt: the target holds still, so de/dt = -(rate the beam is turning).
    // Using the gyro's rate directly is cleaner than subtracting two noisy angles,
    // and a target step can't cause a spike in the D term ("derivative kick").
    // Integrate only while really running (soft start done): otherwise the I gain is 0
    // for this loop and the integral is cleared.
    flying=(motor_mode==1 && ramp_done());
    e=sp_roll-ang_roll;
    edot=0-roll_rate;
    roll_comp=pid(e, edot, Kp_roll, flying ? Ki_roll : 0, Kd_roll, (float *)&eint_roll, EINTMAX, UMAX)+ff_roll;
    if (roll_comp> UMAX) roll_comp= UMAX;           // the lean offset can't push past the limit either
    if (roll_comp<-UMAX) roll_comp=-UMAX;
    if (!flying) eint_roll=0;
    p_term=Kp_roll*e;                               // the three parts, for the graphs
    i_term=Ki_roll*eint_roll;
    d_term=Kd_roll*edot;

    // 6. PWM: the two-motor mixer, then 1-2 ms
    if (motor_mode==1){                             // PID
        m[1]=thr_now+roll_comp;                     // ESC 1 LEFT arm
        m[2]=thr_now-roll_comp;                     // ESC 2 RIGHT arm
        for (n=1;n<=2;n++)
            if (m[n]<PULSE_IDLE) m[n]=PULSE_IDLE;   // keep both props turning
    }
    else if (motor_mode==2){                        // manual: each pulse climbs at ramp_rate
        for (n=1;n<=2;n++){
            man_now[n]=slew(man_now[n], man_us[n]);
            m[n]=man_now[n];
        }
    }
    else{                                           // off
        for (n=1;n<=2;n++){
            man_now[n]=PULSE_OFF;
            m[n]=PULSE_OFF;
        }
    }
    m[3]=PULSE_OFF;                                 // ESC 3 / 4: not on the seesaw
    m[4]=PULSE_OFF;
    for (n=1;n<=4;n++){
        if (m[n]>PULSE_MAX) m[n]=PULSE_MAX;         // never more than 2 ms
        motor_us[n]=m[n];
        set_motor(n, m[n]);                         // motors.c adds the per-motor trims and +/- adjust
    }
    LATHbits.LATH0=(motor_mode!=0);     // LED1 = motors on

    // 7. data[i] = ...: save this sample if a step test or sequence is recording (sent after the run)
    tuner_record();
    noise_sample();

    loop_count++;
    loop_busy_us=(_CP0_GET_COUNT()-now)/60.0f;
    LATHbits.LATH2=0;                   // LED3 off
    IFS0bits.T4IF=0;                    // clear the flag last
}

// ---------------------------------------------------------------------------------------------
// void initControl(void)
//   Sets up Timer4 to interrupt every 4 ms; that interrupt runs the whole flight loop.
// ---------------------------------------------------------------------------------------------
void initControl(void)
{
    pid_reset();
    last_count=_CP0_GET_COUNT();

    T4CON=0x0000;           // Timer4 off while setting it up
    TMR4=0;
    PR4=3749;               // 3750 counts x 64 / 60 MHz = 4 ms
    IFS0bits.T4IF=0;
    IPC4bits.T4IP=5;        // priority 5 (the UART receive is 3)
    IEC0bits.T4IE=1;
    T4CON=0x8060;           // Timer4 ON, 1:64
}

// ---------------------------------------------------------------------------------------------
// void pid_reset(void)
//   Clears the PID's integral so an old error does not carry into the next run.
// ---------------------------------------------------------------------------------------------
void pid_reset(void)
{
    eint_roll=0;            // old error must not carry into the next run (no "windup")
}

// ---------------------------------------------------------------------------------------------
// void motors_off(void)
//   KILL: both ESCs to 1000 us right away and latch the kill (no relay: the 1000 us is what
//   stops the motors).
// ---------------------------------------------------------------------------------------------
void motors_off(void)
{
    int was_enabled=IEC0bits.T4IE, n;
    kill_latched=1;         // set_motor() checks this too, so nothing can turn a motor back on
    LATKbits.LATK4=0;       // RK4 (J12 pin 33): the old relay pin. With NO_RELAY it drives nothing:
                            // the 1000 us below is what stops the motors.
    control_link_source=0;
    IEC0bits.T4IE=0;
    motor_mode=0;
    thr_now=PULSE_OFF;
    for (n=1;n<=4;n++){
        man_now[n]=PULSE_OFF;
        motor_us[n]=PULSE_OFF;
        set_motor(n, PULSE_OFF);    // right now, not at the next loop
    }
    pid_reset();
    LATHbits.LATH0=0;
    if (run_state!=0){
        run_state=0;
        run_stopped=1;
    }
    IEC0bits.T4IE=was_enabled;
}

// ---------------------------------------------------------------------------------------------
// int control_arm(int source)
//   ARM: safety checks (calibrated, SW1 up, within 40 deg, motors off), 1000 us to the ESCs,
//   start the 2 s wait and the heartbeat clock.
// ---------------------------------------------------------------------------------------------
// ARM: checks, then 1000 us to both ESCs. With NO_RELAY the ESCs already have battery power;
// ARM allows a start after a 2 s wait (gives ESCs that were only just plugged in time to finish beeping).
int control_arm(int source)
{
    int ok=0, was_enabled=IEC0bits.T4IE, n;
    unsigned int now;

    IEC0bits.T4IE=0;                    // the 4 ms loop can't run in the middle of this
    now=_CP0_GET_COUNT();
    if (kill_latched && control_ready && !imu_error && !noise_on && PORTBbits.RB12 && motor_mode==0 &&
        roll<=TIP_LIMIT && roll>=-TIP_LIMIT && pitch<=TIP_LIMIT && pitch>=-TIP_LIMIT){
        for (n=1;n<=4;n++){
            set_motor(n, PULSE_OFF);
            motor_us[n]=PULSE_OFF;
            man_now[n]=PULSE_OFF;
        }
        thr_now=PULSE_OFF;
        pid_reset();
        LATKbits.LATK4=1;               // (old relay pin: harmless with NO_RELAY)
        armed_count=now;
        heartbeat_count=now;            // the heartbeat clock starts now
        control_link_source=source;
        kill_latched=0;                 // armed: motors may run once a start command comes
        ok=1;
    }
    IEC0bits.T4IE=was_enabled;
    return ok;
}

// ---------------------------------------------------------------------------------------------
// void control_heartbeat(int source)
//   Records a heartbeat from the link that armed the drone (a stale heartbeat stops the
//   motors).
// ---------------------------------------------------------------------------------------------
void control_heartbeat(int source)
{
    if (source==control_link_source) heartbeat_count=_CP0_GET_COUNT();  // only the link that armed counts
}

// ---------------------------------------------------------------------------------------------
// int control_can_start(void)
//   1 if a run may start now: armed, IMU OK, ESC start-up time over, heartbeat fresh, SW1 not
//   pressed.
// ---------------------------------------------------------------------------------------------
int control_can_start(void)
{
    unsigned int now=_CP0_GET_COUNT();

    if (kill_latched || !control_ready || imu_error || noise_on || !PORTBbits.RB12) return 0;
    if (now-armed_count<ESC_STARTUP_COUNTS) return 0;              // ESCs still starting up
    if (now-heartbeat_count>HEARTBEAT_COUNTS) return 0;            // heartbeat stale
    return 1;
}

// ---------------------------------------------------------------------------------------------
// void control_pause(void)
//   Motors off and the 4 ms loop stopped (used while calibrating or printing reports).
// ---------------------------------------------------------------------------------------------
void control_pause(void)
{
    motors_off();           // the loop is about to stop, so the ESCs must not keep the last pulse
    IEC0bits.T4IE=0;        // the loop stops running
}

// ---------------------------------------------------------------------------------------------
// void control_resume(void)
//   Clears the PID and restarts the 4 ms loop.
// ---------------------------------------------------------------------------------------------
void control_resume(void)
{
    pid_reset();
    last_count=_CP0_GET_COUNT();
    IFS0bits.T4IF=0;
    IEC0bits.T4IE=1;        // the loop runs again
}

// ---------------------------------------------------------------------------------------------
// void calibrate_now(void)
//   Recalibrates the IMU with the motors off (beam held level and still), clears the zero
//   offsets, then resumes the loop.
// ---------------------------------------------------------------------------------------------
void calibrate_now(void)
{
    control_ready=0;
    control_pause();                    // motors off, and stop the 4 ms loop while we read the IMU here
    putsU2(" Calibrating (motors off): hold the beam still and LEVEL for 2 s...");
    if (imu_calibrate()==1 && !imu_error){
        imu_reset_angles();
        control_ready=!imu_error;
    }
    LATHbits.LATH1=control_ready;        // LED2 = calibration succeeded
    roll_offset=0;                      // calibration makes "level" 0 again
    pitch_offset=0;
    control_resume();
}
