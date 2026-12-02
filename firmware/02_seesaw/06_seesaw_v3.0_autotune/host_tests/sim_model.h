/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/06_seesaw_v3.0_autotune/host_tests/sim_model.h
 *  What    : One physics model for the dowel, the ground, free flight and (v3.0) the seesaw:
 *            arm length and IMU sign are settable.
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
 *  Runs on : a PC (gcc), not the PIC32. Start it with host_tests/run_tests.sh
 * ---------------------------------------------------------------------------------------------
 *  FUNCTIONS IN THIS FILE (each has a title block above it): gauss(), initSPI(),
 *    imu_who_am_i(), initIMU(), imu_calibrate(), imu_reset_angles(), thrust_cmd(),
 *    ground_axis(), coulomb(), imu_update(), sim_reset(), base_rig()
 *  TYPES IN THIS FILE: enum, Rig
 * ============================================================================================ */

/* v3.5 host tests: ONE physics model of the drone for the dowel, the ground and free flight.
   Ethan DiMeo
   It stands in for imu.c, so the real 4 ms loop (control.c, pid.c, autotune.c, finetune.c,
   tuner.c, motors.c) flies it. Built on the v3.3 dowel model (autotune_test.c), plus yaw:

   Motors: each ESC sees a new pulse every 20 ms (50 Hz), thrust lags its command (tau_m),
     T(p) = 8 N x ((p - 1000)/1000)^2 x strength.
   Torques (d = 0.159 m arm to each axis, kq = prop torque / thrust):
     roll  (+ = left side up) = d [(T_FL + T_RL) - (T_FR + T_RR)]
     pitch (+ = nose up)      = d [(T_FL + T_FR) - (T_RL + T_RR)]
     yaw   (+ = nose left)    = kq [(T_FR + T_RL) - (T_FL + T_RR)]     FR, RL spin clockwise: their
                                drag twists the frame counter-clockwise
   Rigs:
     DOWEL_ROLL / DOWEL_PITCH  one axis free: pendulum (pivot h above the center of mass), heavy
                               side, zip-tie friction, stops at +/-30 deg
     GROUND                    yaw free, sitting flat: floor friction mu x (m g - total thrust) x r
                               (static 25 % higher), so it gets easier as the thrust nears liftoff.
                               v3.7: it can also TIP: the legs can only hold a roll / pitch torque up
                               to (m g - total thrust) x L_LEG; more than that lifts one side and it
                               rotates about the other legs (the weight's push shrinks to nothing at
                               liftoff, so near liftoff any lean or uneven motor tips it)
     FREE                      hovering: roll, pitch, yaw all free, no friction, a little air damping
   IMU: angles with 0.03 deg noise, rates through the chip's 49 Hz filter plus gyro noise. */
#include <math.h>
#include <string.h>

// ---------------------------------------------------------------------------------------------
// TYPE: enum
//   Where the simulated drone is: on the roll dowel, the pitch dowel, the floor (yaw free) or
//   flying.
// ---------------------------------------------------------------------------------------------
enum { DOWEL_ROLL=1, DOWEL_PITCH=2, GROUND=3, FREE=4 };

// ---------------------------------------------------------------------------------------------
// TYPE: typedef struct Rig
//   One simulated test rig: inertia, pendulum, lean, friction, motor lag, gyro noise, a weak
//   motor (one row per variation).
// ---------------------------------------------------------------------------------------------
typedef struct {
    const char *name;
    float I_cm;        /* kg m^2, roll and pitch, about the center of mass */
    float mass;        /* kg */
    float h;           /* m: center of mass below the dowel (+ rights itself, - top-heavy) */
    float lean;        /* m: center of mass sideways along the free axis (+ pushes the angle +) */
    float fric;        /* N m: dowel Coulomb friction */
    float visc;        /* N m s/rad: dowel viscous friction */
    float tau_m;       /* s: motor thrust lag */
    float gyro_noise;  /* deg/s per sample */
    float throttle;    /* us, T */
    float st[5];       /* motor strengths, index 1..4 (1 = normal) */
    float Izz;         /* kg m^2, yaw */
    float kq;          /* m: prop torque / thrust */
    float mu;          /* floor friction coefficient */
    float r_c;         /* m: effective radius of the floor contact */
    float yaw_air;     /* N m s/rad: air damping in yaw */
} Rig;

static Rig R;
static int rig_mode=DOWEL_ROLL;
static double arm_d=0.159;      /* m: motor to the free axis. Seesaw v3.0: 0.225 (the seesaw v2 print's arms) */
static int imu_sign=1;          /* seesaw v3.0 test: -1 = the IMU mounted backwards (roll reads the wrong way) */
static double th_r=0, w_r=0, th_p=0, w_p=0, psi=0, w_y=0;  /* rad, rad/s */
static double thrust_now[5], esc_seen[5];
static double gf_r=0, gf_p=0, gf_y=0;                       /* gyro after the 49 Hz filter, deg/s */
static long simloop=0;
static unsigned int rng=12345;
// ---------------------------------------------------------------------------------------------
// static double gauss(void)
//   Simulated rig: a repeatable normal random number (Box-Muller from a small generator) for
//   the gyro noise.
// ---------------------------------------------------------------------------------------------
static double gauss(void){
    double u1, u2;
    rng=rng*1103515245u+12345u; u1=((rng>>8)&0xFFFFFF)/16777216.0+1e-9;
    rng=rng*1103515245u+12345u; u2=((rng>>8)&0xFFFFFF)/16777216.0;
    return sqrt(-2*log(u1))*cos(6.283185307*u2);
}
static double gust_r=0, gust_p=0, gust_y=0;  /* slow random torque (prop wash, air): N m */
static double gust_level=0.0;                /* N m, rms of the slow disturbance */

/* ---- the IMU's variables (imu.h) ---- */
volatile float roll=0, pitch=0, yaw=0, roll_rate=0, pitch_rate=0, yaw_rate=0, ax=0, ay=0, az=1, temp_c=25;
volatile int imu_error=0;
// ---------------------------------------------------------------------------------------------
// void initSPI(void)
//   Sets up SPI1 (pin remaps, mode, clock speed) and the chip-select pin for this version's
//   wiring.
// ---------------------------------------------------------------------------------------------
void initSPI(void){}
// ---------------------------------------------------------------------------------------------
// int imu_who_am_i(void)
//   Reads the WHO_AM_I register (an LSM6DSO always answers 0x6C).
// ---------------------------------------------------------------------------------------------
int imu_who_am_i(void){ return 0x6C; }
// ---------------------------------------------------------------------------------------------
// int initIMU(void)
//   Resets the LSM6DSO and writes every setting, reading each one back. Returns how many did
//   not stick (0 = all good).
// ---------------------------------------------------------------------------------------------
int initIMU(void){ return 0; }
// ---------------------------------------------------------------------------------------------
// int imu_calibrate(void)
//   Averages the IMU while the drone sits still and level to find the gyro and accel offsets
//   (retries if it moved).
// ---------------------------------------------------------------------------------------------
int imu_calibrate(void){ return 1; }
// ---------------------------------------------------------------------------------------------
// void imu_reset_angles(void)
//   Starts roll and pitch from gravity, in drone axes (rig.h IMU_X_POINTS), and sets yaw to 0.
// ---------------------------------------------------------------------------------------------
void imu_reset_angles(void){}

// ---------------------------------------------------------------------------------------------
// static double thrust_cmd(int n)
//   Simulated rig: thrust of motor n from the pulse its ESC is acting on, strength x 8 N x ((p
//   - 1000) / 1000)^2.
// ---------------------------------------------------------------------------------------------
static double thrust_cmd(int n){
    double p=esc_seen[n], x;
    if (p<=1000) return 0;
    x=(p-1000)/1000.0;
    return R.st[n]*8.0*x*x;
}

#define L_LEG 0.11     /* m: center to the line through two legs (landing-leg footprint) */
// ---------------------------------------------------------------------------------------------
// static void ground_axis(double *th, double *w, double tq, double N, double dt)
//   Simulated floor contact for one tilt axis (v3.7 tests): the legs hold the drone up to (mg -
//   total thrust) x L_LEG; past that it tips onto one side.
// ---------------------------------------------------------------------------------------------
/* v3.7: one ground axis (roll or pitch). Flat until the torque beats what the legs can hold,
   then it rotates about the other pair of legs; back on all four when it comes down to 0. */
static void ground_axis(double *th, double *w, double tq, double N, double dt){
    double hold=N*L_LEG, I=R.I_cm+R.mass*L_LEG*L_LEG;     /* turning about a leg line */
    if (*th==0 && *w==0 && fabs(tq)<=hold) return;      /* sitting flat */
    tq+=(*th>0 || (*th==0 && tq>0)) ? -hold : hold;      /* the legs still down push it back */
    *w+=(tq-0.002*(*w))/I*dt;
    if ((*th>0 && *th+(*w)*dt<=0) || (*th<0 && *th+(*w)*dt>=0)){ *th=0; *w=0; return; }   /* lands flat */
    *th+=(*w)*dt;
    if (fabs(*th)>60/57.29578){ *th=(*th>0 ? 60 : -60)/57.29578; *w=0; }                 /* on its arm */
}

// ---------------------------------------------------------------------------------------------
// static double coulomb(double tq, double w, double F, double Fs, int *stuck)
//   Dowel / floor friction: sticks while the push is under the static limit, else slides with
//   the kinetic friction against the motion.
// ---------------------------------------------------------------------------------------------
static double coulomb(double tq, double w, double F, double Fs, int *stuck){
    if (fabs(w)<1e-4 && fabs(tq)<=Fs){ *stuck=1; return 0; }
    *stuck=0;
    return tq-F*(w>0 ? 1 : (w<0 ? -1 : (tq>0 ? 1 : -1)));
}

// ---------------------------------------------------------------------------------------------
// void imu_update(void)
//   Runs every 4 ms: imu_read_sample() (the professor's imu()), then imu_calc() (calc());
//   checks WHO_AM_I once a second.
// ---------------------------------------------------------------------------------------------
void imu_update(void){
    const double d=arm_d, g=9.81, dt=0.001, R2D=57.29578;
    int n, k, stuck;
    if (simloop%5==0) for (n=1;n<=4;n++) esc_seen[n]=motor_us[n];       /* 50 Hz ESC frames */
    simloop++;
    if (gust_level>0){                                                  /* slow disturbance (~1.5 Hz band) */
        double a=exp(-0.004/0.10);
        gust_r=a*gust_r+sqrt(1-a*a)*gust_level*gauss();
        gust_p=a*gust_p+sqrt(1-a*a)*gust_level*gauss();
        gust_y=a*gust_y+sqrt(1-a*a)*0.3*gust_level*gauss();
    }
    for (k=0;k<4;k++){
        double total=0, tr, tp, ty, I;
        for (n=1;n<=4;n++){
            thrust_now[n]+=(thrust_cmd(n)-thrust_now[n])*dt/R.tau_m;
            total+=thrust_now[n];
        }
        tr=d*((thrust_now[1]+thrust_now[3])-(thrust_now[2]+thrust_now[4]))+gust_r;
        tp=d*((thrust_now[1]+thrust_now[2])-(thrust_now[3]+thrust_now[4]))+gust_p;
        ty=R.kq*((thrust_now[2]+thrust_now[3])-(thrust_now[1]+thrust_now[4]))+gust_y;
        if (rig_mode==DOWEL_ROLL || rig_mode==DOWEL_PITCH){
            double *th=(rig_mode==DOWEL_ROLL) ? &th_r : &th_p, *w=(rig_mode==DOWEL_ROLL) ? &w_r : &w_p;
            double tq=(rig_mode==DOWEL_ROLL) ? tr : tp;
            tq+=R.mass*g*R.lean*cos(*th);
            tq-=R.mass*g*R.h*sin(*th);
            tq-=R.visc*(*w);
            I=R.I_cm+R.mass*R.h*R.h;
            tq=coulomb(tq, *w, R.fric, R.fric, &stuck);
            if (stuck) *w=0;
            else { *w+=tq/I*dt; *th+=(*w)*dt; }
            if (fabs(*th)>30/R2D){ *th=(*th>0 ? 30 : -30)/R2D; if ((*th)*(*w)>0) *w=0; }
        }
        else if (rig_mode==GROUND){                                     /* on the floor, yaw free; can tip (v3.7) */
            double N=R.mass*g-total, F, tq;
            if (N<0) N=0;
            ground_axis(&th_r, &w_r, tr+total*R.lean, N, dt);
            ground_axis(&th_p, &w_p, tp, N, dt);
            F=R.mu*N*R.r_c;
            tq=ty-R.yaw_air*w_y;
            tq=coulomb(tq, w_y, F, 1.25*F, &stuck);
            if (stuck) w_y=0;
            else { w_y+=tq/R.Izz*dt; psi+=w_y*dt; }
        }
        else{                                                           /* FREE: hovering */
            tr+=total*R.lean;                                           /* thrust off the center of mass */
            tr-=0.002*w_r; tp-=0.002*w_p;
            ty-=R.yaw_air*w_y;
            w_r+=tr/R.I_cm*dt; th_r+=w_r*dt;
            w_p+=tp/R.I_cm*dt; th_p+=w_p*dt;
            w_y+=ty/R.Izz*dt;  psi+=w_y*dt;
        }
        gf_r+=(w_r*R2D-gf_r)*dt/0.00325;
        gf_p+=(w_p*R2D-gf_p)*dt/0.00325;
        gf_y+=(w_y*R2D-gf_y)*dt/0.00325;
    }
    roll=(float)(imu_sign*th_r*R2D+0.03*gauss());
    pitch=(float)(th_p*R2D+0.03*gauss());
    {   double yd=psi*R2D;                                              /* the firmware's yaw is -180..180 */
        while (yd>180) yd-=360;
        while (yd<-180) yd+=360;
        yaw=(float)yd; }
    roll_rate=(float)(imu_sign*gf_r+R.gyro_noise*gauss());
    pitch_rate=(float)(gf_p+R.gyro_noise*gauss());
    yaw_rate=(float)(gf_y+R.gyro_noise*gauss());
}

// ---------------------------------------------------------------------------------------------
// static void sim_reset(Rig r, int mode, float r0_deg, float p0_deg)
//   Puts the simulated drone at rest at these angles on this rig.
// ---------------------------------------------------------------------------------------------
static void sim_reset(Rig r, int mode, float r0_deg, float p0_deg){
    R=r; rig_mode=mode;
    th_r=r0_deg/57.29578; th_p=p0_deg/57.29578; w_r=w_p=0; psi=0; w_y=0;
    gf_r=gf_p=gf_y=0; simloop=0; gust_r=gust_p=gust_y=0;
    for (int n=1;n<=4;n++){ thrust_now[n]=0; esc_seen[n]=1000; }
}

// ---------------------------------------------------------------------------------------------
// static Rig base_rig(void)
//   The base simulated drone: the v3.3 dowel estimate plus a yaw estimate for the F450.
// ---------------------------------------------------------------------------------------------
/* the base drone: the v3.3 estimate on the dowel, plus a yaw estimate for the F450.
   v3.7: the real weight, 2.4 lb = 1.089 kg with the battery (it was a 1.2 kg guess). With this thrust
   estimate (8 N per motor at 2000 us) that puts liftoff near 1578 us. */
static Rig base_rig(void){
    Rig r={"base (estimate, 2.4 lb with the battery)", 0.013f, 1.089f, 0.010f, 0.010f, 0.010f, 0.002f, 0.060f, 1.5f, 1560,
           {0,1,1,1,1}, 0.022f, 0.015f, 0.35f, 0.045f, 0.004f};
    return r;
}
