/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.5_finetune_yaw/host_tests/stub/xc.h
 *  What    : Host test support: stand-in for <xc.h> so the firmware compiles with gcc.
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
 * ============================================================================================ */

#include "p32xxxx.h"
