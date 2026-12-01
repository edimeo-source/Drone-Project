# ==============================================================================================
#  ELC275 DRONE PROJECT  -  Ethan DiMeo
#  File    : tools/pc_pid_tuner/v11_usb_2026-12-01_CURRENT/tests/test_v11.py
#  What    : PC-side test for PC PID tuner v11 (USB only, v3.9: no Bluetooth; Nudge T buttons for flying) (no board needed)
#  Date    : 2026-12-01
#  FUNCTIONS: check()
# ==============================================================================================

"""PID Tuner v11 checks (Dec 1): USB only, opens on USB, throttle nudge buttons.
Ethan DiMeo.  Run:  python test_v11.py   (offscreen, no board needed)
"""
import os, sys, importlib.util
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6 import QtWidgets

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("tuner", os.path.join(HERE, "..", "pid_tuner_ble.py"))
T = importlib.util.module_from_spec(spec)
spec.loader.exec_module(T)

fails = 0


def check(ok, msg):
    global fails
    print(("PASS  " if ok else "FAIL  ") + msg)
    if not ok:
        fails += 1


app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
w = T.MainWindow()
modes = [w.mode_combo.itemText(i) for i in range(w.mode_combo.count())]
check(len(modes) == 2 and "USB" in modes[1] and not any("Bluetooth" in m for m in modes),
      "Mode list is just the demo and USB serial (no Bluetooth)")
check(w.mode_combo.currentIndex() == 1, "opens on USB serial, not the demo")

sent = []
w.send_cmd = lambda t: sent.append(t)
w.base_a.setValue(1580)
w.nudge_throttle(5)
w.nudge_throttle(-10)
w.base_a.setValue(1995)
w.nudge_throttle(10)
w.base_a.setValue(1003)
w.nudge_throttle(-10)
check(sent == ["B,1585", "B,1575", "B,2000", "B,1000"], f"nudges send B at once and stay in 1000..2000: {sent}")
check(w.base_a.value() == 1000, "the Throttle T box follows the nudges")

print("\nall passed" if fails == 0 else f"\n{fails} FAILED")
sys.exit(1 if fails else 0)
