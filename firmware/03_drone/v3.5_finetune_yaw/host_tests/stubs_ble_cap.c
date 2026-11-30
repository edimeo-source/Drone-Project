/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.5_finetune_yaw/host_tests/stubs_ble_cap.c
 *  What    : Host test: Bluetooth stand-in that keeps everything sent to the phone (a phone is
 *            'connected').
 *  Version : v3.5   |   Date: 2026-11-30
 *  Status  : Replaced the same day by v3.6 (the relay was fixed and put back; nothing else
 *            changed). FT runs step trials on the dowel (up, back, down, back), changes one
 *            gain at a time and keeps it only if two trials agree it is better, until overshoot
 *            <= 2 %, settled inside +/-2 % by 1.5 s and steady error <= 1 %. It also learns the
 *            lean offset and the dowel's gravity pull (KG, dowel only) and reports the dowel
 *            friction (FTWARN when it is high). Yaw PID with its own auto-tune and fine-tune on
 *            the floor; smoothed targets (SF); calm start; spin guard. Host tests pass (all
 *            earlier checks + 44 in tune_test.c on a new dowel / floor / free-flight simulator;
 *            phone app 3.3 and PC tuner v10 tested against its output). Not yet built in MPLAB.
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
