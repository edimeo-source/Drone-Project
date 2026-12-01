/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/04_seesaw_v2/host_tests/stubs_ble_cap.c
 *  What    : Host test: Bluetooth stand-in that keeps everything sent to the phone (a phone is
 *            'connected').
 *  Version : seesaw v2.0   |   Date: 2026-11-29
 *  Status  : Replaced Dec 1 by v2.1 (USB only: no Bluetooth, no PDB); the PID and commands are
 *            the same. Built from drone v3.3: same board, wiring and commands, one axis, no
 *            auto-tune. Adds sequences (Q: up to 5 angles in one recorded run), a 40 deg cutoff
 *            (the posts stop the beam at 30) and a stuck-on-a-post stop (3 s). Host tests pass
 *            (98 checks, including a simulated v2 print). Not yet built in MPLAB.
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
