# Seesaw Tuner v2.0 (PC, USB) with AUTO-TUNE and FINE-TUNE  (2026-12-01)  - CURRENT

Pairs with: **Seesaw.X v3.0** ([`firmware/02_seesaw/06_seesaw_v3.0_autotune`](../../../firmware/02_seesaw/06_seesaw_v3.0_autotune), guide: [`HOW_TO_RUN.md`](../../../firmware/02_seesaw/06_seesaw_v3.0_autotune/HOW_TO_RUN.md) sections 5-7).
`tests/fw_out/` is a copy of that firmware's `host_tests/fw_out/` (its real output on the simulated seesaw), so the test runs on its own.

Ethan DiMeo. Pairs with **Seesaw.X v3.0** (the drone v3.9 code built for the seesaw: `rig.h` `RIG_SEESAW 1`). The step-by-step guide is `HOW_TO_RUN.md`, next to the firmware.

**New in v2.0** (v1.1 had neither tuner):
- **Auto-tune box:** rule (soft / normal / firm), relay sizes d1 / d2, **▶ Run auto-tune (AT)**. The tuner shows Ku / Tu, the lean offset and all three rules' gains, and puts the new gains on the sliders. **Use soft / normal / firm** sends `ATR`. If the target isn't 0, it is set to 0 first.
- **Fine-tune box:** step (2–20°) and trial count, **▶ Fine-tune (FT)** and **Stop (FTX)**. Each trial's line appears as it runs. Then the result (PASSED / done), the bearing friction, and the gravity pull (`KG`) are shown, and the gains go on the sliders. The step is cut so that target ± step stays inside ±25°.
- **Target smoothing** (`SF`, 0.12 s) and **Clear KG**.
- The auto-tune's swings and the fine-tune's last check trial appear in the Runs tab, next to your step tests and sequences.
- Built on the drone tuner **v11** (`pid_tuner_ble.py`, unchanged): same graphs, same protocol, one axis (the beam angle = roll, + = **left** arm up). The pitch and yaw controls are hidden, and `A,2/3/4`, `SP`, `SY` are never sent.

Everything from v1.1 stays:
- PID sliders;
- target −25..25° with **Hold (G)**;
- step tests and **sequences** (`Q`, up to 5 angles, with presets);
- lean offset, throttle, soft start, manual left / right, motor ±;
- the run table (rise, overshoot, settling, offset);
- CSV export;
- the console with the PuTTY keys **c z n x h**;
- demo mode, a simulated seesaw. The demo has no AT or FT; those need the real seesaw.

![Seesaw Tuner 2.0 after an auto-tune and a fine-tune](screenshots/seesaw_tuner_v2_autotune_finetune.png)

| File | What it is |
|---|---|
| `seesaw_tuner.py` | The seesaw tuner (Python 3, PySide6 + pyqtgraph). Keep it in the same folder as `pid_tuner_ble.py`. |
| `pid_tuner_ble.py` | The drone's PC tuner v11 (the graphs, the USB link, run handling, the AT / FT parsers) that the seesaw tuner builds on. |
| `run_seesaw_tuner.bat` | Windows launcher: double-click it. The first time, it installs PySide6, pyqtgraph, numpy and pyserial. |
| `tests/test_seesaw_tuner.py` | Offscreen test (50 checks): the window, connect, the AT / FT buttons, sequences, and the REAL seesaw v3.0 firmware output (auto-tune, fine-tune, sequence, step test). |
| `screenshots/` | The window after the simulated seesaw's auto-tune and fine-tune. |

Run it with the kit's USB cable plugged in. Close PuTTY first, because only one program can hold the COM port. Run the motors from the tuner: it sends the heartbeat, and PuTTY can't.

Test: `python tests/test_seesaw_tuner.py` (it finds `../host_tests/fw_out` in the project zip, or pass the folder).
