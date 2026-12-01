/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.8_flight_ready/host_tests/imu_mount_test.c
 *  What    : Host test (v3.4): tilts the drone by hand through the real imu_calc() with the IMU
 *            board turned all 4 ways (built once per IMU_X_POINTS) and reproduces v3.3's pitch
 *            / roll swap.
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
 *  Runs on : a PC (gcc), not the PIC32. Start it with host_tests/run_tests.sh
 * ---------------------------------------------------------------------------------------------
 *  FUNCTIONS IN THIS FILE (each has a title block above it): putsU2(), to_chip(),
 *    hold_tilt(), turn(), main()
 * ============================================================================================ */

/* v3.4 host test: the IMU board can sit turned on its bracket (rig.h IMU_X_POINTS).
   Ethan DiMeo
   Feeds the REAL imu_calc() (imu.c) the readings the chip gives when the drone is tilted by
   hand, and checks that pitch and roll come out in DRONE terms:
     pitch + = nose up (front = the end away from the battery), roll + = left (white) side up.
   run_tests.sh builds this 4 times: -DIMU_X_POINTS='R' (the drone on Nov 29), 'F', 'L', 'B'. */
#include "p32xxxx.h"
#include <stdio.h>
#include <math.h>
#include "imu.h"
#include "rig.h"

extern float gx, gy, gz;        /* imu.c: this sample's gyro, deg/s, in the chip's own axes */
// ---------------------------------------------------------------------------------------------
// void putsU2(char *s)
//   Test stand-in for the UART: prints nothing (imu.c only prints at start-up and calibration).
// ---------------------------------------------------------------------------------------------
void putsU2(char *s){ (void)s; }   /* imu.c only prints during start-up / calibration, not tested here */
static int fails=0;
#define CHECK(c,msg) do{ if(c) printf("PASS  [%c] %s\n",IMU_X_POINTS,msg); \
                         else {printf("FAIL  [%c] %s\n",IMU_X_POINTS,msg); fails++;} }while(0)
#define D2R 0.017453293f
#define NEAR(a,b,tol) (fabsf((a)-(b))<=(tol))

// ---------------------------------------------------------------------------------------------
// static void to_chip(char board, float front, float left, float *x, float *y)
//   Test helper, written separately from imu.c: what the chip's X and Y arrows read for a
//   drone-axis reading, for each way the board can sit.
// ---------------------------------------------------------------------------------------------
/* The other way round, written out here on its own (not taken from imu.c): what the chip's X and
   Y arrows measure for a reading that points 'front' and 'left' on the drone. Seen from above,
   chip side up, the Y arrow is always 90 deg counter-clockwise from the X arrow. */
static void to_chip(char board, float front, float left, float *x, float *y)
{
    if (board=='F'){ *x=front;  *y=left;   }   /* X front, Y left  */
    if (board=='R'){ *x=-left;  *y=front;  }   /* X right, Y front */
    if (board=='L'){ *x=left;   *y=-front; }   /* X left,  Y back  */
    if (board=='B'){ *x=-front; *y=-left;  }   /* X back,  Y right */
}

// ---------------------------------------------------------------------------------------------
// static void hold_tilt(char board, float th, float ph)
//   Test helper: holds the drone still for 8 s at a hand tilt (nose up or a side up), feeding
//   the real imu_calc() the gravity the chip would see.
// ---------------------------------------------------------------------------------------------
/* Hold the drone still for 8 s, tilted by hand. The accelerometer reads +1 g along whatever
   points UP: nose up by th -> the front axis points up by sin(th); left side up by ph -> the
   left axis points up by sin(ph). (One axis at a time, so these are exact.)
   'board' = how the IMU REALLY sits; the firmware was built believing IMU_X_POINTS. */
static void hold_tilt(char board, float th, float ph)
{
    float x, y, front=0, left=0, up=1;
    if (th!=0){ front=sinf(th*D2R); up=cosf(th*D2R); }
    if (ph!=0){ left=sinf(ph*D2R);  up=cosf(ph*D2R); }
    to_chip(board, front, left, &x, &y);
    ax=x; ay=y; az=up;
    gx=0; gy=0; gz=0;
    roll=0; pitch=0; yaw=0;
    for (int i=0;i<2000;i++) imu_calc();        /* 2000 x 4 ms = 8 s: the filter has settled */
}

// ---------------------------------------------------------------------------------------------
// static void turn(char board, float w_front, float w_left, float w_up)
//   Test helper: one sample while the drone turns about its front, left or up axis, so the rate
//   signs can be checked.
// ---------------------------------------------------------------------------------------------
/* One sample while turning: w_front = deg/s about the front axis (lifts the left side),
   w_left = deg/s about the left axis (dips the nose). */
static void turn(char board, float w_front, float w_left, float w_up)
{
    float x, y;
    to_chip(board, w_front, w_left, &x, &y);
    ax=0; ay=0; az=1;
    gx=x; gy=y; gz=w_up;
    imu_calc();
}

// ---------------------------------------------------------------------------------------------
// int main(void)
//   Host test program: runs the firmware code on the PC with stand-in registers and prints
//   PASS/FAIL for each check.
// ---------------------------------------------------------------------------------------------
int main(void)
{
    char b=IMU_X_POINTS;        /* the board really sits the way the firmware was told */
    char msg[120];

    hold_tilt(b, 0, 0);
    CHECK(NEAR(pitch,0,0.01f) && NEAR(roll,0,0.01f), "level: pitch 0, roll 0");

    hold_tilt(b, 20, 0);
    sprintf(msg, "nose (end away from the battery) UP 20 deg: pitch %+.2f, roll %+.2f (want +20, 0)", pitch, roll);
    CHECK(NEAR(pitch,20,0.05f) && NEAR(roll,0,0.05f), msg);

    hold_tilt(b, -10, 0);
    sprintf(msg, "nose DOWN 10 deg: pitch %+.2f (want -10)", pitch);
    CHECK(NEAR(pitch,-10,0.05f) && NEAR(roll,0,0.05f), msg);

    hold_tilt(b, 0, 15);
    sprintf(msg, "WHITE (left) side UP 15 deg: roll %+.2f, pitch %+.2f (want +15, 0)", roll, pitch);
    CHECK(NEAR(roll,15,0.05f) && NEAR(pitch,0,0.05f), msg);

    hold_tilt(b, 0, -15);
    sprintf(msg, "RED (right) side UP 15 deg: roll %+.2f (want -15)", roll);
    CHECK(NEAR(roll,-15,0.05f) && NEAR(pitch,0,0.05f), msg);

    turn(b, 0, -30, 0);         /* turning about the RIGHT axis = minus the left axis: nose rises */
    sprintf(msg, "nose rising at 30 deg/s: pitch_rate %+.1f, roll_rate %+.1f (want +30, 0)", pitch_rate, roll_rate);
    CHECK(NEAR(pitch_rate,30,0.01f) && NEAR(roll_rate,0,0.01f), msg);

    turn(b, 30, 0, 0);          /* turning about the FRONT axis: the left side rises */
    sprintf(msg, "white side rising at 30 deg/s: roll_rate %+.1f, pitch_rate %+.1f (want +30, 0)", roll_rate, pitch_rate);
    CHECK(NEAR(roll_rate,30,0.01f) && NEAR(pitch_rate,0,0.01f), msg);

    turn(b, 0, 0, 10);          /* Z still points up, so yaw does not care how the board is turned */
    CHECK(NEAR(yaw_rate,10,0.01f), "nose turning left at 10 deg/s: yaw_rate +10");

    if (b=='F'){
        /* What v3.3 did on Nov 29: code built for X = front, board really turned to the red side. */
        hold_tilt('R', 20, 0);
        sprintf(msg, "v3.3's mistake reproduced: board X -> red side, code thinks X -> front: nose up 20 reads roll %+.1f, pitch %+.1f", roll, pitch);
        CHECK(NEAR(roll,20,0.05f) && NEAR(pitch,0,0.05f), msg);
        hold_tilt('R', 0, 15);
        sprintf(msg, "  ... and white side up 15 reads pitch %+.1f (the swap, plus a sign flip)", pitch);
        CHECK(NEAR(pitch,-15,0.05f), msg);
    }

    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails;
}
