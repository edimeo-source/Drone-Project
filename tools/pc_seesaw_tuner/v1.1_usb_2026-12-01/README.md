# Seesaw Tuner v1.1 (PC, USB only, replaces PuTTY for the seesaw)  (2026-12-01)

Pairs with: **Seesaw.X v2.1 (current; v2.0 over USB too)** ([`firmware/02_seesaw/05_seesaw_v2.1_usb_only`](../../../firmware/02_seesaw/05_seesaw_v2.1_usb_only), guide: [`HOW_TO_RUN.md`](../../../firmware/02_seesaw/05_seesaw_v2.1_usb_only/HOW_TO_RUN.md) section 7).

**v1.1 (Dec 1): USB only.** The Mode list is just **USB serial → PIC32** (the default) and the demo: seesaw 2.1 has no Bluetooth. The launcher no longer installs `bleak`. Everything else is v1.

Replaced the same day by [v2.0](../v2.0_autotune_finetune_2026-12-01_CURRENT) (auto-tune + fine-tune) for seesaw 3.0.


The PuTTY replacement for the seesaw. One window with the PID gains (sliders + exact numbers, sent as you change them),
any target angle from -25 to +25 deg (Hold = `G`, the beam follows the target live = `S`), step tests (`R`) and
**sequences** (`Q`: up to 5 angles in one recorded run, presets included), the lean offset (`F`), per-motor + / - (`O`),
manual left / right (`M`), throttle and soft start, every recorded run overlaid with rise time / overshoot / settling /
offset (a sequence is measured on its first step, its staircase target is drawn in), CSV export, and a console where you
type any command - with the PuTTY keys **c z n x h** as buttons. Demo mode: a simulated seesaw, no hardware needed.

![Seesaw Tuner: a sequence run](screenshots/seesaw_tuner_sequence.png)

| File | What it is |
|---|---|
| `seesaw_tuner.py` | The seesaw tuner (Python 3, PySide6 + pyqtgraph). It builds on `pid_tuner_ble.py`: keep both in this folder. |
| `pid_tuner_ble.py` | The drone's PC tuner v9 (with sequence-run support): the graphs, links and run handling the seesaw tuner reuses. |
| `run_seesaw_tuner.bat` | Windows launcher: double-click it (installs PySide6, pyqtgraph, numpy, pyserial, bleak the first time). |
| `tests/test_seesaw_tuner.py` | Offscreen test: helpers, the window, connect, sequences, PuTTY keys, REAL seesaw firmware output (USB and Bluetooth), demo. |
| `screenshots/` | What it looks like (a demo-mode sequence run). |

Run it on the PC with the kit's USB cable. Close PuTTY first: only one program can hold the COM port.
Test: run `sh host_tests/run_tests.sh` in the seesaw firmware folder first, then `python tests/test_seesaw_tuner.py`.
