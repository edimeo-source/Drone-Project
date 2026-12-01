/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.8_flight_ready/host_tests/trim_test.c
 *  What    : Host test: the per-motor trims (built with test trim values).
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
 *  FUNCTIONS IN THIS FILE (each has a title block above it): putsU2(), main()
 * ============================================================================================ */

/* v3.0 host test: per-motor trims (compiled with test trim values) */
#include "p32xxxx.h"
#include <stdio.h>
#include "control.h"
#include "motors.h"
float trim(int n, float us);
// ---------------------------------------------------------------------------------------------
// void putsU2(char *s)
//   Test stand-in for the UART: throws the text away.
// ---------------------------------------------------------------------------------------------
void putsU2(char *s){ (void)s; }
static int fails=0;
#define CHECK(c,msg) do{ if(c) printf("PASS  %s\n",msg); else {printf("FAIL  %s\n",msg); fails++;} }while(0)
// ---------------------------------------------------------------------------------------------
// int main(void)
//   Host test program: runs the firmware code on the PC with stand-in registers and prints
//   PASS/FAIL for each check.
// ---------------------------------------------------------------------------------------------
int main(void){
    CHECK(trim(1,1500)>1521.99f && trim(1,1500)<1522.01f, "FL gain 1.05, offset -3: 1500 us -> 1522 us = 1000 + 1.05 x 500 - 3");
    CHECK(trim(1,1000)==1000, "a stop stays exactly 1000 us");
    CHECK(trim(4,1200)>1193.99f && trim(4,1200)<1194.01f, "RR gain 0.97, offset 0: 1200 us -> 1194 us");
    motor_mode=1; kill_latched=0; control_ready=1;
    set_motor(1, 1500);
    CHECK(OC1RS==1427, "set_motor applies the trim: 1522 us = 1427 ticks on OC1");
    set_motor(1, 1990);
    CHECK(OC1RS==1875, "a trimmed pulse is still capped at 2000 us (1875 ticks)");
    printf(fails? "\n%d FAILED\n":"\nall passed\n", fails);
    return fails;
}
