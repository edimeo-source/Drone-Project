/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.3_autotune_no_relay/host_tests/stubs_ble.c
 *  What    : Host test: empty Bluetooth functions for the tests that do not use Bluetooth.
 *  Version : v3.3   |   Date: 2026-11-29
 *  Status  : On the dowel the drone finds its own roll or pitch gains (AT: a rate relay test,
 *            then an angle relay test, Astrom-Hagglund) and the lean offset that holds it
 *            level. No relay: the 7805 failed, the battery feeds the ESCs directly and the PIC
 *            runs on USB. Host tests pass (98 checks, including the auto-tune on a simulated
 *            dowel rig over 17 variations). Built and flashed on the laptop Nov 29: the phone
 *            link works (after a USB power cycle), but pitch and roll came out swapped because
 *            the IMU bracket turns the board 90 deg. Replaced by v3.4.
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
