# Seesaw rig (2 motors, one axis)

The PID was tuned first on a seesaw: one arm with a motor at each end, pivoting in the middle.

| Folder | What |
|---|---|
| [`01_seesaw_pid_single_file`](01_seesaw_pid_single_file) | Everything in one file, IMU on I2C (Nov 12). |
| [`02_SewSaw_step0-1`](02_SewSaw_step0-1) | `SewSaw.X`: the multi-file project. IMU on SPI1 with CS on pin 16, complementary filter, PuTTY display, PC tuner link (Nov 16, worked on the board). |
| [`03_SewSaw_step2-3`](03_SewSaw_step2-3) | Adds `motors.c`: the PID drives both seesaw motors (Nov 16). |
| [`04_seesaw_v2`](04_seesaw_v2) | `Seesaw.X` v2.0 for the seesaw v2 print, built from drone v3.3: one PID on 2 ESCs, any angle -25..25, step tests and sequences, phone app + PC tuner (Nov 29). Guide: [`HOW_TO_RUN.md`](04_seesaw_v2/HOW_TO_RUN.md). |
| [`05_seesaw_v2.1_usb_only`](05_seesaw_v2.1_usb_only) | `Seesaw.X` v2.1: v2.0 run only from the PC over USB (no Bluetooth, no PDB: a plug-in Y lead feeds both ESCs). Guide: [`HOW_TO_RUN.md`](05_seesaw_v2.1_usb_only/HOW_TO_RUN.md); setup sheet and labeled pictures: [`setup/`](05_seesaw_v2.1_usb_only/setup) (Dec 1). |
| [`06_seesaw_v3.0_autotune`](06_seesaw_v3.0_autotune) | **Current (backup rig for the demo).** `Seesaw.X` v3.0: the drone v3.9 code built for the seesaw (`rig.h` `RIG_SEESAW 1`), so the seesaw has the drone's **auto-tune** (`AT`) and **fine tuner** (`FT`); same wiring and commands as v2.1. Guide: [`HOW_TO_RUN.md`](06_seesaw_v3.0_autotune/HOW_TO_RUN.md) (Dec 1). |
