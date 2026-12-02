#!/bin/sh
# Ethan DiMeo, ELC275 capstone
# Seesaw v3.0: the DRONE build of this code (RIG_SEESAW 0) runs the drone suites first, then the
# SEESAW build (seesaw_test.c). Host (PC) tests of the drone firmware with stand-in PIC32 registers and a simulated
# Bluefruit. Needs gcc (Linux / macOS / WSL). Not a substitute for the XC32 build or the bench test.
cd "$(dirname "$0")"
S=../Seesaw.X; ST=stub
D0="-DRIG_SEESAW=0"     # the DRONE build of the same code: shows the seesaw changes left the drone path alone
set -e
export TUNER_DUMP="${TUNER_DUMP:-$PWD/fw_out}"; mkdir -p "$TUNER_DUMP"   # real firmware output, read by the PC tuner v7 and phone app 3.0 tests
gcc -w $D0 -I$ST -I$S -c $S/uart.c -DputsU2=real_putsU2 -o uart_real.o
gcc -w $D0 -Dstatic= -I$ST -I$S -c $S/tuner.c -o tuner_open.o
FW="$S/control.c $S/autotune.c $S/finetune.c $S/motors.c $S/tuner.c $S/noise.c $S/pid.c $S/delay.c uart_real.o $ST/defs.c"
gcc -w $D0 -DNO_BLE=0 -I$ST -I$S sim_ble.c $S/control.c $S/autotune.c $S/finetune.c $S/motors.c tuner_open.o $S/imu.c $S/noise.c $S/pid.c $S/delay.c uart_real.o $ST/defs.c -lm -o sim_ble
for t in fw_test v12_test mix_test; do
  gcc -w $D0 -I$ST -I$S $t.c $FW $S/imu.c stubs_ble.c -lm -o $t
done
gcc -w $D0 -I$ST -I$S fly_test.c $FW stubs_ble.c -lm -o fly_test          # fly_test has its own IMU (a physics model)
gcc -O2 -w $D0 -I$ST -I$S autotune_test.c $FW stubs_ble_cap.c -lm -o autotune_test   # v3.3: dowel rig + free flight model
gcc -O2 -w $D0 -I$ST -I$S -I. tune_test.c $FW stubs_ble_cap.c -lm -o tune_test        # v3.5: fine tuner + yaw (sim_model.h)
TRIMS="-DTRIM_GAIN_FL=1.05f -DTRIM_OFFSET_FL=-3.0f -DTRIM_GAIN_FR=1.0f -DTRIM_OFFSET_FR=0.0f -DTRIM_GAIN_RL=1.0f -DTRIM_OFFSET_RL=0.0f -DTRIM_GAIN_RR=0.97f -DTRIM_OFFSET_RR=0.0f"
for m in R F L B; do      # v3.4: the IMU board turned on its bracket (rig.h IMU_X_POINTS), all 4 ways
  gcc -w $D0 -I$ST -I$S "-DIMU_X_POINTS='$m'" imu_mount_test.c $S/imu.c uart_real.o $S/delay.c $ST/defs.c -lm -o imu_mount_$m
done
gcc -O2 -w -I$ST -I$S -c $S/uart.c -DputsU2=real_putsU2 -o uart_seesaw.o          # seesaw v3.0: the SEESAW build (RIG_SEESAW 1)
gcc -O2 -w -I$ST -I$S -I. seesaw_test.c $S/control.c $S/autotune.c $S/finetune.c $S/motors.c $S/tuner.c $S/noise.c $S/pid.c $S/delay.c uart_seesaw.o $ST/defs.c stubs_ble_cap.c -lm -o seesaw_test
gcc -w $D0 -I$ST -I$S $TRIMS trim_test.c $S/control.c $S/autotune.c $S/finetune.c $S/motors.c $S/tuner.c $S/imu.c $S/noise.c $S/pid.c $S/delay.c uart_real.o $ST/defs.c stubs_ble.c -lm -o trim_test
echo "--- Bluetooth driver vs a simulated Bluefruit (a NO_BLE 0 build; v3.9 itself has no Bluetooth) ---"; ./sim_ble
echo "--- v3.4: IMU turned on its bracket - drone tilted by hand, real imu_calc() (R = the drone now) ---"
for m in R F L B; do ./imu_mount_$m; done
echo "--- arming, relay, heartbeat, motor output, PC data ---"; ./fw_test
echo "--- 60 deg cutoff, end of a recorded run ---"; ./v12_test
echo "--- two PIDs, 4-motor mixer, one axis at a time, commands ---"; ./mix_test
echo "--- per-motor trims ---"; ./trim_test
echo "--- FLYING a simulated drone with the real 4 ms loop ---"; ./fly_test
echo "--- AUTO-TUNE on a simulated dowel rig (motor lag, 50 Hz ESCs, gyro noise, lean, friction) ---"; ./autotune_test
echo "--- v3.5: FINE TUNER on the dowel, YAW on the floor, then ALL the gains in simulated free flight ---"; ./tune_test
echo "=== SEESAW v3.0 (the seesaw build): 2 motors, AUTO-TUNE + FINE TUNE on the beam, sequences, safety ==="; ./seesaw_test
rm -f *.o seesaw_test sim_ble fw_test v12_test mix_test trim_test fly_test autotune_test tune_test at_grid at_noise imu_mount_R imu_mount_F imu_mount_L imu_mount_B
echo "(firmware output for the tuner / app tests: $TUNER_DUMP)"
