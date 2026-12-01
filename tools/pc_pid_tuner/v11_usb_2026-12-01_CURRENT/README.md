# PC PID tuner v11 (USB only, v3.9: no Bluetooth; Nudge T buttons for flying)  (2026-12-01)

Pairs with: **Drone.X v3.9 (current; v3.5 - v3.8 over USB too)**

| File | What it is |
|---|---|
| `pid_tuner_ble.py` | The tuner program (Python 3, PySide6 + pyqtgraph GUI). |
| `run_tuner_ble.bat` | Windows launcher: double-click it (installs what it needs the first time). |
| `tests/test_v10.py` / `tests/test_v11.py` | Offscreen tests: everything v10 tested, on REAL firmware 3.9 output; v11: USB-only mode list, opens on USB, the Nudge T buttons. |

**v11 for firmware 3.9 (USB only):** the Mode list is just **USB serial → PIC32** (the default) and the demo - no Bluetooth. New **Nudge T −10 / −5 / +5 / +10** buttons in the motor box (each one sends `B` at once) to hold a height in flight. The tuner sends the heartbeat over USB while armed, so it is the way to run the motors (PuTTY can't). The launcher no longer installs `bleak`. Guide: [`HOW_TO_RUN.md`](../../../firmware/03_drone/v3.9_usb_only/HOW_TO_RUN.md).

Run it on the PC that is connected to the board (USB serial, or Bluetooth for the BLE versions).
Close PuTTY first: only one program can hold the COM port.
