# PC PID tuner v10 (USB or Bluetooth, v3.5: fine-tune box, yaw axis and gains)  (2026-11-30)

Pairs with: **Drone.X v3.5 - v3.7 (current)**

| File | What it is |
|---|---|
| `pid_tuner_ble.py` | The tuner program (Python 3, PySide6 + pyqtgraph GUI). |
| `run_tuner_ble.bat` | Windows launcher: double-click it (installs what it needs the first time). |

**v10 for firmware 3.5:** everything in v9, plus a **Fine-tune** box (`FT` step and trials, Stop = `FTX`, every trial's line while it runs, then the result with the check trials' spread and the dowel friction; the new gains go onto the sliders; the last check trial is a run in Step runs, measured on its first step), **Yaw only (A,4)** in the axis list, yaw gains (`KY`), yaw target (`SY`), 3 lean offsets (`F,r,p,y`), target smoothing (`SF`) and the dowel pull (`KG`). Same day: the ARM / DISARMED wording fits firmware 3.6 too (the relay is back there). Guide: [`HOW_TO_RUN.md`](../../../firmware/03_drone/v3.7_yaw_floor_level/HOW_TO_RUN.md).

Run it on the PC that is connected to the board (USB serial, or Bluetooth for the BLE versions).
Close PuTTY first: only one program can hold the COM port.
