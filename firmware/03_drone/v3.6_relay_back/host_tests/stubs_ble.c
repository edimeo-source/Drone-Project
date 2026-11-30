/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.6_relay_back/host_tests/stubs_ble.c
 *  What    : Host test: empty Bluetooth functions for the tests that do not use Bluetooth.
 *  Version : v3.6   |   Date: 2026-11-30
 *  Status  : The same day the yaw tune on the floor was found to tip the drone onto its props
 *            (v3.5 and v3.6 alike); v3.7 fixes that. The relay was fixed, so rig.h NO_RELAY =
 *            0: ARM sends 1000 us, then closes the relay (RK4 high); every stop (X, SW1,
 *            heartbeat, phone disconnect, 60 deg, spin guard, IMU) opens it. Also a second yaw
 *            guard (the heading 270 deg from its target, counted without the +/-180 wrap ->
 *            off: a backwards yaw on the floor never reaches 250 deg/s) and a yaw ATFAIL 2 that
 *            says to check the props. Fine tuner, yaw PID and everything else as v3.5. Host
 *            tests pass (49 in tune_test.c, including the relay through a fine-tune and
 *            backwards props). Not yet built in MPLAB.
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
