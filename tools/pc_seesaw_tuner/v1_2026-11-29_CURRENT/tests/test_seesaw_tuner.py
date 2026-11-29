# ==============================================================================================
#  ELC275 DRONE PROJECT  -  Ethan DiMeo
#  File    : tools/pc_seesaw_tuner/v1_2026-11-29_CURRENT/tests/test_seesaw_tuner.py
#  What    : PC-side test for Seesaw Tuner v1 (PC, replaces PuTTY for the seesaw) (no board needed)
#  Date    : 2026-11-29
#  FUNCTIONS: check(), fake_init()
# ==============================================================================================

"""Offscreen test of the Seesaw Tuner v1 against the seesaw firmware v2.0 (no board, no Bluetooth).

python test_seesaw_tuner.py [fw_out folder]
fw_out = real firmware output written by Seesaw v2.0's host_tests/run_tests.sh (run that first).
Needs: PySide6, pyqtgraph, numpy (the tuner's own packages)."""
import os, sys, queue, time
os.environ["QT_QPA_PLATFORM"] = "offscreen"
here_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, here_dir)
import seesaw_tuner as S
T = S.T
from PySide6 import QtWidgets, QtCore
fails = 0
def check(c, msg):
    global fails
    print(("PASS  " if c else "FAIL  ") + msg)
    fails += 0 if c else 1

# ---- 1. helpers
check(S.parse_angles("0, 15, -15, 10, 0") == [0, 15, -15, 10, 0] and S.parse_angles("0 12.5;-20") == [0, 12.5, -20],
      "angle list: commas, spaces or ; between angles")
for bad, why in (("5", "at least 2"), ("0,1,2,3,4,5", "At most 5"), ("0,30", "past"), ("0,x", "not a number")):
    try:
        S.parse_angles(bad); ok = False
    except ValueError as ex:
        ok = why in str(ex)
    check(ok, f"angle list '{bad}' refused ({why})")
check(S.seq_command(2000, [0, 15, -15, 10, 0]) == "Q,2000,0,15,-15,10,0" and len(S.seq_command(5000, [-25.5] * 5)) <= 47,
      "Q command: short numbers, fits the PIC's 47-character line")
check(T.parse_seq_started("Sequence started: +0.0 > +15.0 > -15.0 > +10.0 > +0.0 deg, 2000 ms each (no data until it is done)")
      == (2000, [0.0, 15.0, -15.0, 10.0, 0.0]), "'Sequence started' line -> (2000 ms, angles)")
seq = (2000, [0, 15, -15, 10, 0])
check([T.seq_target(seq, k) for k in (-1, 0, 499, 500, 1000, 1500, 9999)] == [0, 15, 15, -15, 10, 0, 0],
      "staircase target: 0 before the step, 15 at t = 0, -15 at 2 s (sample 500), 10 at 4 s, 0 at 6 s and after")

# ---- 2. the window
app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
QtCore.QSettings("ELC275", "SeesawTuner").clear()
sent = []
def fake_init(self, port, baud):
    self.events, self.lines, self.in_run, self.armed, self.last_heartbeat, self.motor_b = [], queue.Queue(), False, False, 0, None
    self.port_name = port
T.SerialBackend.__init__ = fake_init
T.SerialBackend.send = lambda self, text: sent.append(text)
T.SerialBackend.close = lambda self: None
T.SerialBackend.describe = lambda self: "fake serial"
w = S.SeesawWindow()
check("Seesaw Tuner" in w.windowTitle() and w.mode_combo.currentIndex() == 1, "opens as the Seesaw Tuner on USB (not the demo)")
check(not w.axis_combo.isVisible() and not w.at_btn.isVisible() and not w.hold_pitch.isVisible() and w.gains_axis == 1,
      "no axis selector, no auto-tune, no pitch: one PID (roll = the beam)")
check(w.read_names["angle"].text() == "Beam angle" and w.ls.angle.getAxis("left").labelText.startswith("Beam angle"),
      "readouts and graphs say Beam angle")
check(w.sp_spin.maximum() == 25 and w.sp_spin.minimum() == -25, "target angle limited to +/-25 deg (the posts stop the beam at 30)")
w.port_combo.setEditText("COM9")
w.g_kp.set_value(4.0); w.g_ki.set_value(1.5); w.g_kd.set_value(0.8)
w.adj[1], w.adj[2] = 10, -10
sent.clear()
w.connect_backend()
check("A,1" in sent and "KR" in sent and "F" in sent and not any(x.startswith(("KP", "ATS", "SP")) for x in sent),
      "connect: asks KR and F, never KP / ATS (the seesaw has no pitch, no auto-tune)")
check("O,10,-10" in sent and any(x.startswith("B,") for x in sent) and any(x.startswith("U,") for x in sent),
      "connect: throttle B,T, soft start U, motor adjust O,left,right")
check(w.restore_left == 2, "connect: waits for 2 replies (AR, FF)")
sent.clear()
w.on_ack((1.0, 0.0, 0.0, 1))
check(sent == ["KR,4.0000,1.5000,0.8000"], "seesaw just powered up (AR 1,0,0): this PC's gains are sent back")
w.on_at_event("ff", (0.0, 0.0))
check(w.restore_left == 0 and "On the seesaw: +0.0" in w.ff_now.text(), "FF reply shown; connect check done")
sent.clear(); w.ff_roll.setValue(12); w.send_ff()
check(sent == ["F,12.0,0.0"], "Send lean offset -> F,12.0,0.0")
sent.clear(); w.adjust_motor(1, +1)
check(sent == ["O,20,-10"] and "left" in w.adj_labels[1].text(), "motor +/-: O,left,right")
w.on_offsets((15, -5, 0, 0))
check("left +15  right -5" in w.adj_now.text(), "OFFS reply: left / right shown")
sent.clear(); w.sp_spin.setValue(10)
check(sent == ["S,10.00"], "target 10 -> S,10.00 (moves the beam while it holds)")
sent.clear(); w.seq_edit.setText("0, 15, -15, 10, 0"); w.seq_step.setValue(2.0); w.start_sequence()
check(sent[-1] == "Q,2000,0,15,-15,10,0" and "KR,4.0000,1.5000,0.8000" in sent, "Run sequence: gains first, then Q,2000,0,15,-15,10,0")
check("4 steps, 8.0 s recorded" in w.seq_info.text(), "sequence box: 4 steps, 8 s recorded")
sent.clear(); w.seq_step.setValue(8.0); w.start_sequence()
check(sent[-1] == "Q,5000,0,15,-15,10,0" and "held to 5.0 s" in w.seq_info.text(), "4 steps x 8 s is too long: held to 5 s each (20 s recording)")
sent.clear(); w.seq_edit.setText("0, 40"); w.seq_step.setValue(2.0)
QtCore.QTimer.singleShot(200, lambda: [m.close() for m in app.topLevelWidgets() if isinstance(m, QtWidgets.QMessageBox)])
w.start_sequence()
check(not any(x.startswith("Q,") for x in sent), "angle past 25: no Q sent")
w.seq_preset.setCurrentIndex(1)
check(w.seq_edit.text() == "0, 15, -15, 10, 0" and w.seq_preset.currentIndex() == 0, "preset fills the angles")
sent.clear(); w.send_key("c")
check(sent == ["c"], "PuTTY key button c -> 'c' (recalibrate)")
w.disconnect_backend()

# ---- 3. REAL firmware output (written by ../../../firmware/02_seesaw/.../host_tests/run_tests.sh into fw_out/)
_t = os.path.dirname(os.path.abspath(__file__))
here = next((c for c in [sys.argv[1] if len(sys.argv) > 1 else "", os.environ.get("FW_OUT", ""),
             os.path.join(_t, "../../../../firmware/02_seesaw/04_seesaw_v2/host_tests/fw_out"),    # in the repo
             "/home/claude/seesaw_fw/host_tests/fw_out"]                                            # working copy
             if c and os.path.exists(os.path.join(c, "pc_seesaw_seq.txt"))), "")
if here:
    def serial_feed(path):
        b = T.SerialBackend.__new__(T.SerialBackend)
        b.events, b.lines, b.in_run, b.armed, b.last_heartbeat, b.motor_b = [], queue.Queue(), False, False, 0, None
        for ln in open(path).read().splitlines():
            b.lines.put(ln)
        return b, b.poll()
    b, ev = serial_feed(os.path.join(here, "pc_seesaw_seq.txt"))
    rb = [d for k, d in ev if k == "run_begin"]
    rs = [d for k, d in ev if k == "run_sample"]
    check([(d["kind"], d["seq"]) for d in rb] == [(2, (2000, [0.0, 15.0, -15.0, 10.0, 0.0]))] and len(rs) == 2050,
          f"USB sequence: 'Sequence started' + RUN_BEGIN -> a sequence run of {len(rs)} samples")
    check(rs[49][2] == 0 and rs[50][2] == 15 and rs[550][2] == -15 and rs[1050][2] == 10 and rs[1550][2] == 0 and abs(rs[50][0]) < 1e-9,
          "USB sequence: the target column is the staircase, t = 0 at the first step")
    # through the window: the run is labelled and measured on its first step
    w.connect_backend(); w.restore_left = 0
    for ln in open(os.path.join(here, "pc_seesaw_seq.txt")).read().splitlines():
        w.backend.lines.put(ln)
    w.tick()
    r = w.runs[-1] if w.runs else None
    check(r is not None and r.kind == 2 and "sequence 0 / 15 / -15 / 10 / 0" in r.label() and r.metrics["rise"] not in ("—", "never"),
          f"window: '{r.label() if r else ''}', first step rise {r.metrics['rise'] if r else ''}, overshoot {r.metrics['overshoot'] if r else ''}")
    check(abs(w.sp_spin.value()) < 1e-9, "after a sequence the target box shows its last angle (0)")
    for ln in open(os.path.join(here, "pc_seesaw_step.txt")).read().splitlines():
        w.backend.lines.put(ln)
    w.tick()
    r = w.runs[-1]
    check(r.kind == 0 and r.r_from == 0 and r.r_to == 10 and r.metrics["rise"] not in ("—", "never") and len(r.array()) == 800,
          f"USB step test 0 -> 10: rise {r.metrics['rise']}, overshoot {r.metrics['overshoot']}, settles {r.metrics['settle']}")
    w.disconnect_backend()
    # Bluetooth: the phone-format recordings
    bb = T.BleBackend.__new__(T.BleBackend)
    bb.in_run, bb.armed, bb.motor_b, bb.t0 = False, False, None, time.monotonic()
    out = []
    for ln in open(os.path.join(here, "phone_seesaw_seq.txt")).read().splitlines():
        bb._parse_line(ln, out)
    rb = [d for k, d in out if k == "run_begin"]
    rs = [d for k, d in out if k == "run_sample"]
    check(rb and rb[0]["kind"] == 2 and rb[0]["seq"] == (2000, [0.0, 15.0, -15.0, 10.0, 0.0]) and len(rs) == 512,
          "Bluetooth sequence: kind 2, 2000 ms, 5 angles, 512 points (every 4th sample)")
    check(abs(rs[12][0]) < 1e-9 and abs(rs[13][0] - 0.016) < 1e-9 and rs[11][2] == 0 and rs[12][2] == 15 and rs[12 + 125][2] == -15,
          "Bluetooth sequence: point 12 is t = 0 exactly, 16 ms apart, staircase target (-15 from 2 s)")
    out = []
    bb.in_run = False
    for ln in open(os.path.join(here, "phone_seesaw_step.txt")).read().splitlines():
        bb._parse_line(ln, out)
    rs = [d for k, d in out if k == "run_sample"]
    check(len(rs) == 400 and abs(rs[25][0]) < 1e-9 and rs[24][2] == 0 and rs[25][2] == 10, "Bluetooth step test: 400 points 8 ms apart, step at point 25")
else:
    print("(skip) no seesaw firmware output found - run Seesaw v2.0 host_tests/run_tests.sh first, or pass its fw_out folder")

# ---- 4. demo mode: a simulated sequence
w.mode_combo.setCurrentIndex(0)
check(isinstance(w.backend, T.DemoBackend), "Demo mode: the simulated seesaw")
w.seq_edit.setText("0, 10, -10, 0"); w.seq_step.setValue(2.0)
w.start_sequence()
for _ in range(40):
    w.backend.clock -= 1.0            # pretend a second went by
    w.tick()
r = w.runs[-1] if w.runs else None
check(r is not None and r.kind == 2 and r.data is not None and abs(len(r.data) - (50 + 3 * 500)) <= 1,
      f"demo sequence 0 / 10 / -10 / 0 recorded ({len(r.data) if r is not None and r.data is not None else 0} samples)")
print(f"\n{fails} failure(s)" if fails else "\nall passed")
sys.exit(1 if fails else 0)
