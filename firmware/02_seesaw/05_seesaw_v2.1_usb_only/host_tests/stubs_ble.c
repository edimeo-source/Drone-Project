/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/05_seesaw_v2.1_usb_only/host_tests/stubs_ble.c
 *  What    : Host test: empty Bluetooth functions for the tests that do not use Bluetooth.
 *  Version : seesaw v2.1   |   Date: 2026-12-01
 *  Status  : Replaced the same day by v3.0 (the drone code on the seesaw, with auto-tune and
 *            fine-tune); same wiring. v2.0 with rig.h NO_BLE 1 (bluefruit.c becomes empty
 *            functions): the PIC32 + IMU run on the laptop's USB, the battery feeds both ESCs
 *            through a plug-in Y lead, and every command, the heartbeat and the data go over
 *            USB from the Seesaw Tuner 1.1. Host tests pass (98 checks; the Bluetooth driver
 *            test builds a NO_BLE 0 copy), the whole firmware links on the PC. setup/ has the
 *            setup sheet and the labeled pictures. Not yet built in MPLAB.
 *  Runs on : a PC (gcc), not the PIC32. Start it with host_tests/run_tests.sh
 * ---------------------------------------------------------------------------------------------
 *  FUNCTIONS IN THIS FILE (each has a title block above it): ble_service(), ble_get_line(),
 *    ble_print(), ble_room()
 * ============================================================================================ */

// The firmware tests that don't need Bluetooth link this instead of bluefruit.c
volatile int ble_ok=0, ble_connected=0;
// ---------------------------------------------------------------------------------------------
// void ble_service(void)
//   Called from main() every pass: checks the link, reads phone text, sends queued text
//   (retries every 1 s if the module failed).
// ---------------------------------------------------------------------------------------------
void ble_service(void) {}
// ---------------------------------------------------------------------------------------------
// int ble_get_line(char *line)
//   Copies the next complete command the phone sent into line. 1 = got one.
// ---------------------------------------------------------------------------------------------
int ble_get_line(char *line) { (void)line; return 0; }
// ---------------------------------------------------------------------------------------------
// int ble_print(const char *text)
//   Queues a text line to send to the phone (does nothing if no phone is connected).
// ---------------------------------------------------------------------------------------------
int ble_print(const char *text) { (void)text; return 0; }
// ---------------------------------------------------------------------------------------------
// int ble_room(void)
//   Returns how many characters still fit in the phone send buffer.
// ---------------------------------------------------------------------------------------------
int ble_room(void) { return 1024; }
