/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.8_flight_ready/host_tests/stubs_ble_cap.c
 *  What    : Host test: Bluetooth stand-in that keeps everything sent to the phone (a phone is
 *            'connected').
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
 *  FUNCTIONS IN THIS FILE (each has a title block above it): ble_service(), ble_get_line(),
 *    ble_print(), ble_room()
 * ============================================================================================ */

// Like stubs_ble.c, but keeps everything the firmware sends to the phone (v3.3: the auto-tune test
// writes it to fw_out/phone_at.txt for the phone app and PC tuner tests). A phone is "connected".
#include <string.h>
volatile int ble_ok=1, ble_connected=1;
char ble_cap[300000];
int ble_cap_n=0;
// ---------------------------------------------------------------------------------------------
// void ble_service(void)
//   Test stand-in: nothing to service.
// ---------------------------------------------------------------------------------------------
void ble_service(void) {}
// ---------------------------------------------------------------------------------------------
// int ble_get_line(char *line)
//   Test stand-in: the phone never sends anything (0).
// ---------------------------------------------------------------------------------------------
int ble_get_line(char *line) { (void)line; return 0; }
// ---------------------------------------------------------------------------------------------
// int ble_print(const char *text)
//   Test stand-in: keeps every line sent to the phone in ble_cap[] (written to fw_out for the
//   app / tuner tests).
// ---------------------------------------------------------------------------------------------
int ble_print(const char *text)
{
    int n=(int)strlen(text);
    if (ble_cap_n+n+2<(int)sizeof(ble_cap)){
        memcpy(ble_cap+ble_cap_n, text, n);
        ble_cap_n+=n;
        ble_cap[ble_cap_n++]='\n';
        ble_cap[ble_cap_n]=0;
    }
    return 0;
}
// ---------------------------------------------------------------------------------------------
// int ble_room(void)
//   Test stand-in: the send queue always has room.
// ---------------------------------------------------------------------------------------------
int ble_room(void) { return 1024; }
