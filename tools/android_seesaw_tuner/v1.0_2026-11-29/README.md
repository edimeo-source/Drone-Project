# Seesaw Tuner app v1.0  (2026-11-29)

**Not used with seesaw 2.1 or 3.0:** they have no Bluetooth, so the seesaw runs from the Seesaw Tuner on the PC over USB
([`tools/pc_seesaw_tuner/v2.0_autotune_finetune_2026-12-01_CURRENT`](../../pc_seesaw_tuner/v2.0_autotune_finetune_2026-12-01_CURRENT)).

For **Seesaw.X v2.0** (the seesaw v2 print, one PID on two ESCs). Built from the Drone Tuner 3.2 (same Bluetooth code and look),
with its own package (`edu.dtcc.elc275.seesaw`), so it installs **next to** the Drone Tuner.

- **ARM / KILL** with the 100 ms heartbeat; no-relay note.
- **Target angle** -25..+25 deg with quick buttons (-20 / -10 / 0 / +10 / +20) and **Hold (G)**: tap another angle while it holds
  and the beam goes there.
- **Sequence** card: up to 5 angles, each for the same time, one recording (`Q`), with presets (Demo 0 15 -15 10 0, Small, Big, Stairs).
- **Step test** (`R`), graph of the beam vs the target (the staircase for a sequence) and ESC 1 / ESC 2, rise / overshoot / settling
  (a sequence: its first step), CSV.
- Gains (`K`), lean offset (`F`), throttle + soft start (`B`, `U`), manual left / right (`M`), zero / calibrate, motor adjust left / right (`O`).
- Long runs come as every 2nd / 4th sample (8 / 16 ms per point, exact times), so the slow link takes ~15 s instead of a minute.

| File | What it is |
|---|---|
| `SeesawTuner.apk` | Ready to install (Android 7.0+). |
| `android_app/` | Source: `MainActivity.java` (the whole app), `AndroidManifest.xml`, icons, Gradle files. |
| `test/` | PC test (JVM): run parser, time axis, the staircase target, the two-motor mixer, the commands, against REAL seesaw firmware output (21 checks). |

Status: built and signature-checked, tested on the PC against the firmware's own output. Not yet run on a phone.
Guide: [`HOW_TO_RUN.md`](../../../firmware/02_seesaw/04_seesaw_v2/HOW_TO_RUN.md) section 8.

Test: run `sh host_tests/run_tests.sh` in [`firmware/02_seesaw/04_seesaw_v2`](../../../firmware/02_seesaw/04_seesaw_v2) first, then
`ANDROID_JAR=<SDK>/platforms/android-33/android.jar sh test/run_test.sh` here.
