#!/bin/sh
# Host (PC) tests of the SEESAW v2.1 firmware with stand-in PIC32 registers and a simulated
# Bluefruit. Needs gcc (Linux / macOS / WSL). Not a substitute for the XC32 build or the bench test.
cd "$(dirname "$0")"
S=../Seesaw.X; ST=stub
set -e
export TUNER_DUMP="${TUNER_DUMP:-$PWD/fw_out}"; mkdir -p "$TUNER_DUMP"   # real firmware output, read by the seesaw app and PC tuner tests
gcc -w -I$ST -I$S -c $S/uart.c -DputsU2=real_putsU2 -o uart_real.o
gcc -w -Dstatic= -I$ST -I$S -c $S/tuner.c -o tuner_open.o
FW="$S/control.c $S/motors.c $S/tuner.c $S/noise.c $S/pid.c $S/delay.c uart_real.o $ST/defs.c"
gcc -w -I$ST -I$S seesaw_test.c $FW $S/imu.c stubs_ble.c -lm -o seesaw_test
gcc -O2 -w -I$ST -I$S seesaw_fly_test.c $FW stubs_ble_cap.c -lm -o seesaw_fly_test   # its own IMU: a physics model of the v2 print
gcc -w -DNO_BLE=0 -I$ST -I$S sim_ble.c $S/control.c $S/motors.c tuner_open.o $S/imu.c $S/noise.c $S/pid.c $S/delay.c uart_real.o $ST/defs.c -lm -o sim_ble
echo "--- commands, two-motor mixer, limits (40 deg, stuck on a post), step test and sequence ---"; ./seesaw_test
echo "--- the seesaw v2 print, simulated: holds angles, step test, sequence, lean, wrong sign ---"; ./seesaw_fly_test
echo "--- Bluetooth driver vs a simulated Bluefruit (a NO_BLE 0 build; v2.1 itself has no Bluetooth) ---"; ./sim_ble
rm -f *.o seesaw_test seesaw_fly_test sim_ble
echo "(firmware output for the app / tuner tests: $TUNER_DUMP)"
