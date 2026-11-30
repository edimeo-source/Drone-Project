# Drone Tuner app v3.3.1  (2026-11-30)  - CURRENT

For **Drone.X v3.5 and v3.6** (fine tuner, yaw PID; v3.6 = the relay back). Everything in [3.2](../v3.2_autotune_2026-11-29), plus:

- **Yaw** axis button (`A,4`: yaw only, on the floor, throttle just under liftoff), next to Roll, Pitch and All 3.
  Yaw gains (`KY`), yaw target in the Hold card (`SY`, + = nose left), yaw lean offset (`F,r,p,y`). The live line shows the heading.
  The auto-tune works on Yaw too (it uses the drone's own, bigger relay sizes).
- **Fine-tune** card (`FT`): step size and trials, Fine-tune and Stop (`FTX`). Every trial's line appears in the card while it
  runs; at the end the result (gains, overshoot, settling, steady error, the check trials' spread, the dowel friction), FTWARN
  in orange if the dowel is too sticky. The new gains go into the boxes, and the last check trial is drawn with its real target
  (up, back, down, back).
- Target smoothing (`SF`), the dowel pull (`KG`, shown, cleared with one button, given back after a power cycle).
- An All-3 run with yaw on draws the heading too, and the four motors include YC.
- 3.3.1 (same day): the safety line under KILL fits firmware 3.6 (the relay opens on every stop) as well as 3.3 - 3.5 (no relay).

| File | What it is |
|---|---|
| `DroneTuner.apk` | Ready to install (Android 7.0+). Same signing key as before, so it installs over 3.2. |
| `android_app/` | Source: `MainActivity.java` (the whole app), `AndroidManifest.xml`, icons, Gradle files. |
| `test/` | PC test (JVM): everything 3.2 tested, plus a yaw fine-tune from the phone, the 4-part target, RY lines and the yaw mixer, on REAL firmware 3.5 output (25 checks). |

Status: built and signature-checked, tested on the PC against the firmware's own output. Not yet run on a phone with v3.5 / v3.6.
Guide: [`HOW_TO_RUN.md`](../../../firmware/03_drone/v3.6_relay_back/HOW_TO_RUN.md).

Test: run `sh host_tests/run_tests.sh` in [`firmware/03_drone/v3.6_relay_back`](../../../firmware/03_drone/v3.6_relay_back) first, then
`ANDROID_JAR=<SDK>/platforms/android-33/android.jar sh test/run_test.sh` here.
