# Drone Tuner app v3.2  (2026-11-29)

Replaced by [v3.3](../v3.3_finetune_yaw_2026-11-30_CURRENT) for firmware 3.5 (fine tuner, yaw). 3.2 still works with 3.5 for roll and pitch.

For **Drone.X v3.3 and v3.4** (auto-tune, lean offsets, no relay; v3.4 only fixes the IMU's turned axes inside the firmware,
so the app needs no change). Everything in [3.1](../v3.1_motor_adjust_2026-11-25), plus:

- **Auto-tune** card: pick Soft / Normal / Firm, the relay sizes d1 / d2, then **Run auto-tune (AT)** with Roll or Pitch selected,
  ARMed, on the dowel. While it runs the card shows a timer and the stage it should be in (the drone sends nothing while the
  motors run). Then: Ku, Tu, the lean offset and the gains of all three rules; the new gains and offset go straight into the
  boxes and are saved. **Use soft / normal / firm** switches rules (`ATR`). The recording shows on the graph (every 4th sample).
- **Lean offsets** (`F,roll,pitch`): the steady push in us that holds a heavy side up.
- **On connect** the phone asks first: it only sends its saved gains, offsets and throttle if the drone still has its power-up
  values (Kp 1, Ki 0, Kd 0, offsets 0, T 1500), so a fresh auto-tune is never overwritten.
- No-relay note under ARM / KILL: KILL stops the motors, only unplugging the battery cuts their power.

| File | What it is |
|---|---|
| `DroneTuner.apk` | Ready to install (Android 7.0+). Same signing key as before, so it installs over 3.1. |
| `android_app/` | Source: `MainActivity.java` (the whole app), `AndroidManifest.xml`, icons, Gradle files. |
| `test/` | PC test (JVM): run parser, 4-motor mixer, motor adjust and the auto-tune replies, against REAL firmware 3.3 output. |

Status: built and signature-checked, tested on the PC against the firmware's own output (15 checks). Runs on the phone
with v3.3 (Nov 29: connects and shows live data).
Guide: [`HOW_TO_RUN.md`](../../../firmware/03_drone/v3.4_imu_x_right/HOW_TO_RUN.md).

Test: run `sh host_tests/run_tests.sh` in [`firmware/03_drone/v3.3_autotune_no_relay`](../../../firmware/03_drone/v3.3_autotune_no_relay) first, then
`ANDROID_JAR=<SDK>/platforms/android-33/android.jar sh test/run_test.sh` here.
