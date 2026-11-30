/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.4_imu_x_right/host_tests/stubs_ble_cap.c
 *  What    : Host test: Bluetooth stand-in that keeps everything sent to the phone (a phone is
 *            'connected').
 *  Version : v3.4   |   Date: 2026-11-29
 *  Status  : The bracket holds the IMU with its X arrow to the red (right) side; v3.3 assumed X
 *            = front, so it read the nose going up/down as roll and the sides as pitch, and
 *            each PID drove the wrong pair of motors. rig.h IMU_X_POINTS 'R' + imu.c turn the
 *            chip's X and Y into the drone's front and left first. Nothing else changed (same
 *            commands, phone app 3.2, PC tuner v9). Host tests pass (132 checks, including a
 *            hand-tilted drone with the IMU turned all 4 ways). Built and run on the dowel Nov
 *            29-30: pitch and roll right, the auto-tune gains held level, but at a 15 deg
 *            target it bounced around the target. Replaced by v3.5 (fine tuner, yaw).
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
