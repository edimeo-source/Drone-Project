/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.9_usb_only/host_tests/stub/xc.h
 *  What    : Host test support: stand-in for <xc.h> so the firmware compiles with gcc.
 *  Version : v3.9   |   Date: 2026-12-01
 *  Status  : CURRENT. The drone is just the PIC32 kit + IMU (powered by the laptop's USB), the
 *            4 ESCs and motors, and the battery through the frame's power plate. rig.h NO_RELAY
 *            1 and the new NO_BLE 1 (bluefruit.c becomes empty functions, pin 40 is not
 *            touched): every command, the heartbeat and the data go over USB. The PIDs, tuners
 *            and safety checks are the same as v3.8. Host tests pass (12 suites; the Bluetooth
 *            driver test builds a NO_BLE 0 copy) and the whole firmware links on the PC. Not
 *            yet built in MPLAB, not yet flown.
 *  Runs on : a PC (gcc), not the PIC32. Start it with host_tests/run_tests.sh
 * ============================================================================================ */

#include "p32xxxx.h"
