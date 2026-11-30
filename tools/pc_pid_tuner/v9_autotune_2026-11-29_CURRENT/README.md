# PC PID tuner v9 (USB or Bluetooth, v3.3: auto-tune box, lean offsets, no relay)  (2026-11-29)

Pairs with: **Drone.X v3.3 and v3.4 (current)**

| File | What it is |
|---|---|
| `pid_tuner_ble.py` | The tuner program (Python 3, PySide6 + pyqtgraph GUI). |
| `run_tuner_ble.bat` | Windows launcher: double-click it (installs what it needs the first time). |
| `tests/test_v9.py` | Offscreen test of this tuner: the v3.3 protocol, the auto-tune box, lean offsets, connect-time checks, and REAL firmware output, including an auto-tune over USB and Bluetooth (run the v3.3 `host_tests/run_tests.sh` first). |

**v9 for firmware 3.3 and 3.4:** everything in v8, plus an **Auto-tune** box (rule soft / normal / firm, relay sizes, a timer while it runs, then Ku / Tu, the gains of all three rules and the lean offset; the new gains go onto the sliders), **lean offsets** (`F`), and a connect that never overwrites a fresh auto-tune. No-relay wording. Guide: [`HOW_TO_RUN.md`](../../../firmware/03_drone/v3.4_imu_x_right/HOW_TO_RUN.md).

Run it on the PC that is connected to the board (USB serial, or Bluetooth for the BLE versions).
Close PuTTY first: only one program can hold the COM port.
