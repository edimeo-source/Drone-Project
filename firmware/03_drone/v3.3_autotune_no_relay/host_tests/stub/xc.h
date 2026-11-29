/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.3_autotune_no_relay/host_tests/stub/xc.h
 *  What    : Host test support: stand-in for <xc.h> so the firmware compiles with gcc.
 *  Version : v3.3   |   Date: 2026-11-29
 *  Status  : CURRENT. On the dowel the drone finds its own roll or pitch gains (AT: a rate
 *            relay test, then an angle relay test, Astrom-Hagglund) and the lean offset that
 *            holds it level. No relay: the 7805 failed, the battery feeds the ESCs directly and
 *            the PIC runs on USB. Host tests pass (98 checks, including the auto-tune on a
 *            simulated dowel rig over 17 variations). Not yet built in MPLAB.
 *  Runs on : a PC (gcc), not the PIC32. Start it with host_tests/run_tests.sh
 * ============================================================================================ */

#include "p32xxxx.h"
