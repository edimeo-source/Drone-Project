# Drone Tuner - Android app, every version

Phone app for the drone: connects to the Bluefruit over Bluetooth LE (Nordic UART service), ARMs / KILLs the drone,
sends the heartbeat every 100 ms, changes PID gains and runs step tests (the drone records the run, then sends the
arrays to the phone).

| Folder | Date | Pairs with firmware |
|---|---|---|
| [`v2.0_2026-11-23`](v2.0_2026-11-23) | 2026-11-23 | Drone.X v2.0 (pitch PID only) |
| [`v3.0_two_axis_2026-11-25`](v3.0_two_axis_2026-11-25) | 2026-11-25 | Drone.X v3.0 (roll + pitch PIDs) |
| [`v3.1_motor_adjust_2026-11-25`](v3.1_motor_adjust_2026-11-25) | 2026-11-25 | Drone.X v3.1 / v3.2 (adds + / - per motor, turn CW / CCW) |
| [`v3.2_autotune_2026-11-29`](v3.2_autotune_2026-11-29) | 2026-11-29 | Drone.X v3.3 / v3.4 (auto-tune card, lean offsets, no relay) |
| [`v3.3_finetune_yaw_2026-11-30`](v3.3_finetune_yaw_2026-11-30) | 2026-11-30 | Drone.X v3.5 - v3.7 (fine-tune card, yaw axis and gains; 3.3.1 / 3.3.2 = wording) |
| [`v3.4_flight_2026-11-30`](v3.4_flight_2026-11-30) | 2026-11-30 | Drone.X v3.8 (throttle nudge buttons T −10 / −5 / +5 / +10 for flying) - the last app: **v3.9 has no Bluetooth**, use the PC tuner v11 |
| [`build_scripts`](build_scripts) | | How the APKs were built without Android Studio (javac + dx + aapt2 + a v1/v2/v3 signer). The signing key is **not** in the repo. |

The seesaw has its own app: [`../android_seesaw_tuner`](../android_seesaw_tuner).

Install: copy `DroneTuner.apk` to the phone and open it (allow "install unknown apps" once).
To build it yourself, open `android_app/` in Android Studio (minSdk 24, targetSdk 33) and press Run.
