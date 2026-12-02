/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/06_seesaw_v3.0_autotune/host_tests/stubs_ble_cap.c
 *  What    : Host test: Bluetooth stand-in that keeps everything sent to the phone (a phone is
 *            'connected').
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
 *  FUNCTIONS IN THIS FILE (each has a title block above it): ble_service(), ble_get_line(),
 *    ble_print(), ble_room()
 * ============================================================================================ */

// stubs_ble_cap.c - Ethan DiMeo, ELC275 capstone (seesaw v3.0 = the drone v3.9 code with rig.h RIG_SEESAW)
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
