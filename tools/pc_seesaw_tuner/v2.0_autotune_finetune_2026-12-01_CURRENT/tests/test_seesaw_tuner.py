# ==============================================================================================
#  ELC275 DRONE PROJECT  -  Ethan DiMeo
#  File    : tools/pc_seesaw_tuner/v2.0_autotune_finetune_2026-12-01_CURRENT/tests/test_seesaw_tuner.py
#  What    : PC-side test for Seesaw Tuner v2.0 (PC, USB) with AUTO-TUNE and FINE-TUNE (no board needed; reads tests/fw_out)
#  Date    : 2026-12-01
#  FUNCTIONS: check(), fake_init()
# ==============================================================================================

"""Offscreen test of the Seesaw Tuner v2.0 against the seesaw firmware v3.0 (no board needed).
Ethan DiMeo

python test_seesaw_tuner.py [fw_out folder]
fw_out = real firmware output written by Seesaw v3.0's host_tests/run_tests.sh (the auto-tune, a fine-tune,
a sequence and a step test on the simulated seesaw). The zip and the repo already include it.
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
vis = lambda wdg: wdg.isVisibleTo(w)
check(not vis(w.axis_combo) and not vis(w.hold_pitch) and not vis(w.ff_pitch) and not vis(w.ky[0]) and not vis(w.sy_spin)
      and w.gains_axis == 1 and w.axis_combo.currentIndex() == 0,
      "one PID (roll = the beam): no axis selector, no pitch or yaw controls")
check(vis(w.at_btn) and vis(w.at_rule) and all(vis(b) for b in w.at_use.values()) and vis(w.ff_roll),
      "v2.0: the Auto-tune box is shown (Run, rule, d1 / d2, Use soft / normal / firm, lean offset)")
check(vis(w.ft_btn) and vis(w.ft_amp) and vis(w.ft_trials) and vis(w.ft_table) and vis(w.sf_spin) and vis(w.kg_now)
      and w.ft_amp.maximum() == 20, "v2.0: the Fine-tune box is shown (step 2-20 deg, trials, Stop, trial table, SF, KG)")
check(w.read_names["angle"].text() == "Beam angle" and w.ls.angle.getAxis("left").labelText.startswith("Beam angle"),
      "readouts and graphs say Beam angle")
check(w.sp_spin.maximum() == 25 and w.sp_spin.minimum() == -25, "target angle limited to +/-25 deg (the posts stop the beam at 30)")
w.port_combo.setEditText("COM9")
w.g_kp.set_value(4.0); w.g_ki.set_value(1.5); w.g_kd.set_value(0.8)
w.adj[1], w.adj[2] = 10, -10
sent.clear()
w.connect_backend()
check("A,1" in sent and sent.index("A,1") < sent.index("KR") and all(x in sent for x in ("KR", "F", "KG", "SF", "ATS")) and not any(x in sent for x in ("A,2", "A,3", "A,4")),
      "connect: A,1 (the beam), then asks KR, F, KG (gravity pull), SF, ATS (auto-tune sizes)")
check("O,10,-10" in sent and any(x.startswith("B,") for x in sent) and any(x.startswith("U,") for x in sent),
      "connect: throttle B,T, soft start U, motor adjust O,left,right")
check(w.restore_left == 4, "connect: waits for the 4 replies firmware 3.0 sends (AR, AP, AY, FF)")
sent.clear()
w.on_ack((1.0, 0.0, 0.0, 1))
check(sent == ["KR,4.0000,1.5000,0.8000"], "seesaw just powered up (AR 1,0,0): this PC's gains are sent back")
w.on_ack((1.0, 0.0, 0.0, 2)); w.on_ack((0.0, 0.0, 0.0, 4))
w.on_at_event("ff", (0.0, 0.0, 0.0))
check(w.restore_left == 0 and "On the seesaw: +0.0" in w.ff_now.text(), "FF reply shown; connect check done")
check(w.g_kp.value() == 4.0 and w.g_kd.value() == 0.8, "the drone-side pitch / yaw replies never touch the beam's sliders")
sent.clear(); w.ff_roll.setValue(12); w.send_ff()
check(sent == ["F,12.0,0.0,0.0"], "Send lean offset -> F,12.0,0.0,0.0 (pitch, yaw 0)")
# ---- v2.0: auto-tune and fine-tune buttons
sent.clear(); w.at_rule.setCurrentIndex(1); w.start_autotune()
check(sent == ["ATS,40,30", "AT,2"] and not w.at_btn.isEnabled(), "Run auto-tune: ATS,40,30 then AT,2 (normal); button off while it runs")
w.on_at_event("at_fail", (5, "motors were turned off"))
w.sp_spin.setValue(12); sent.clear(); w.start_autotune()
check(sent == ["S,0.00", "ATS,40,30", "AT,2"], "auto-tune with the target at 12: target back to level first (S,0.00), then ATS, AT")
w.on_at_event("at_fail", (5, "motors were turned off"))
check(w.at_btn.isEnabled() and "Auto-tune stopped" in w.at_result.text(), "ATFAIL: shown, the button is back")
sent.clear(); w.on_at_event("at_gains", (3, 9.0, 12.0, 1.5)); w.at_use_rule(3)
check(sent == ["ATR,3"], "Use firm -> ATR,3")
w.sp_spin.setValue(0); sent.clear(); w.ft_amp.setValue(10); w.ft_trials.setValue(16); w.start_finetune()
check(sent == ["FT,10,16"] and not w.ft_btn.isEnabled(), "Fine-tune: FT,10,16; button off while it runs")
w.on_ft_event("ft_fail", (1, "stopped"))
w.sp_spin.setValue(15); sent.clear(); w.ft_amp.setValue(20); w.start_finetune()
check(sent[-1] == "FT,10,16", "target 15 deg, step 20: cut to 10 (15 + 10 = 25, off the posts)")
w.on_ft_event("ft_fail", (1, "stopped")); w.sp_spin.setValue(0)
sent.clear(); w.send_cmd("A,2"); w.send_cmd("SP,5"); w.send_cmd("SY,10")
check(sent == [], "never sends A,2 / SP / SY (one axis)")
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

# ---- 3. REAL firmware output (written by the seesaw v3.0 host_tests/run_tests.sh into fw_out/)
_t = os.path.dirname(os.path.abspath(__file__))
here = next((c for c in [sys.argv[1] if len(sys.argv) > 1 else "", os.environ.get("FW_OUT", ""),
             os.path.join(_t, "fw_out"),                                                                   # the repo (a copy)
             os.path.join(_t, "../../host_tests/fw_out"),                                                  # the zip
             os.path.join(_t, "../../../../firmware/02_seesaw/06_seesaw_v3.0_autotune/host_tests/fw_out"),  # the repo
             "/home/claude/seesaw_v30/host_tests/fw_out"]                                                  # working copy
             if c and os.path.exists(os.path.join(c, "seesaw_ft.txt"))), "")
if here:
    def feed(name):
        for ln in open(os.path.join(here, name)).read().splitlines():
            w.backend.lines.put(ln)
        w.tick()
    w.connect_backend(); w.restore_left = 0
    w.g_kp.set_value(1.0); w.g_ki.set_value(0.0); w.g_kd.set_value(0.0)
    n0 = len(w.runs)
    w.at_running = True
    feed("seesaw_at.txt")
    ar = [ln for ln in open(os.path.join(here, "seesaw_at.txt")).read().splitlines() if ln.startswith("AR,")][-1].split(",")
    ff = [ln for ln in open(os.path.join(here, "seesaw_at.txt")).read().splitlines() if ln.startswith("FF,")][-1].split(",")
    check(abs(w.g_kp.value() - float(ar[1])) < 1e-3 and abs(w.g_ki.value() - float(ar[2])) < 1e-3 and abs(w.g_kd.value() - float(ar[3])) < 1e-3,
          f"real AT output: the new gains go onto the sliders (Kp {w.g_kp.value():g} Ki {w.g_ki.value():g} Kd {w.g_kd.value():g})")
    check(abs(w.ff_roll.value() - float(ff[1])) < 0.05 and "BEAM: rate Ku1" in w.at_result.text() and "normal" in w.at_result.text(),
          f"real AT output: lean offset {w.ff_roll.value():+.1f} us, Ku / Tu and the 3 rules shown")
    check(not w.at_running and w.at_btn.isEnabled() and "on the seesaw" in w.at_status.text(), "real AT output: done, button back")
    check(len(w.runs) == n0 + 1 and w.runs[-1].kind == 1, "real AT output: its recording is an auto-tune run in Runs")
    w.ft_running = True; w.ft_rows = []; w.ft_result.setText("")      # (what Fine-tune's button does)
    feed("seesaw_ft.txt")
    ft = [ln for ln in open(os.path.join(here, "seesaw_ft.txt")).read().splitlines() if ln.startswith("FTDONE,")][-1].split(",")
    ntt = sum(1 for ln in open(os.path.join(here, "seesaw_ft.txt")).read().splitlines() if ln.startswith("FTT,"))
    check(len(w.ft_rows) == ntt and ntt >= 6, f"real FT output: {ntt} trial lines in the table")
    check(abs(w.g_kp.value() - float(ft[3])) < 1e-3 and abs(w.g_ki.value() - float(ft[4])) < 1e-3 and abs(w.g_kd.value() - float(ft[5])) < 1e-3,
          f"real FT output: the fine-tuned gains go onto the sliders (Kp {w.g_kp.value():g} Ki {w.g_ki.value():g} Kd {w.g_kd.value():g})")
    check(w.ft_result.text().startswith("BEAM ") and "bearing friction" in w.ft_result.text() and "Gravity pull (KG): +" in w.kg_now.text(),
          "real FT output: result as BEAM, bearing friction, gravity pull shown")
    check(w.runs[-1].kind == 3 and not w.ft_running and w.ft_btn.isEnabled(), "real FT output: the check trial is a fine-tune run; button back")
    feed("seesaw_q.txt")
    r = w.runs[-1]
    check(r.kind == 2 and "sequence 0 / 15 / -15 / 10 / 0" in r.label() and len(r.array()) == 2050 and r.metrics["rise"] not in ("—", "never"),
          f"real sequence: '{r.label()}', 2050 samples, first step rise {r.metrics['rise']}")
    feed("seesaw_step.txt")
    r = w.runs[-1]
    check(r.kind == 0 and len(r.array()) == 800 and r.metrics["rise"] not in ("—", "never"),
          f"real step test 0 -> 10: rise {r.metrics['rise']}, overshoot {r.metrics['overshoot']}, settles {r.metrics['settle']}")
    a = r.array()
    check(abs(a[-1, 2] - 10) < 1e-6 and a[-1, 3] > 1000, "step test D lines: target 10, ESC 1 pulse read")
    w.disconnect_backend()
else:
    print("(skip) no seesaw v3.0 firmware output found - run host_tests/run_tests.sh first, or pass its fw_out folder")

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
