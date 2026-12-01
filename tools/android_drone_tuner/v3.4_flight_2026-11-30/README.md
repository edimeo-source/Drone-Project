# Drone Tuner app v3.4  (2026-11-30)  - the last phone app

**Not used from firmware 3.9 on:** v3.9 has no Bluetooth, so the drone runs from the PC tuner v11 over USB
([`tools/pc_pid_tuner/v11_usb_2026-12-01_CURRENT`](../../pc_pid_tuner/v11_usb_2026-12-01_CURRENT), which has the same Nudge T buttons).

For **Drone.X v3.8** (ready to fly). Works with v3.5 - v3.7 too. Everything in [3.3.2](../v3.3_finetune_yaw_2026-11-30), plus:

- **T −10 / T −5 / T +5 / T +10** buttons right under KILL. Each one changes the throttle box by that many µs and sends
  `B` at once, so you can hold a height in flight with one thumb. Below them: the throttle T the drone has now.
- Why: there is no height sensor, so T sets the thrust, not the height. Above hover it climbs, below it sinks.
  Firmware 3.8 keeps the integrals when T changes, so a nudge doesn't make it wobble.

| File | What it is |
|---|---|
| `DroneTuner.apk` | Ready to install (Android 7.0+). Same signing key as before, so it installs over 3.3.2. |
| `android_app/` | Source: `MainActivity.java` (the whole app), `AndroidManifest.xml`, icons, Gradle files. |
| `test/` | PC test (JVM): the same checks as 3.3.2, on REAL firmware 3.8 output. |

Status: built and signature-checked, tested on the PC against the firmware's own output. Not yet run on a phone.
Guide: [`HOW_TO_RUN.md`](../../../firmware/03_drone/v3.8_flight_ready/HOW_TO_RUN.md) (first flight at the top).

Test: run `sh host_tests/run_tests.sh` in [`firmware/03_drone/v3.8_flight_ready`](../../../firmware/03_drone/v3.8_flight_ready) first, then
`ANDROID_JAR=<SDK>/platforms/android-33/android.jar sh test/run_test.sh` here.
