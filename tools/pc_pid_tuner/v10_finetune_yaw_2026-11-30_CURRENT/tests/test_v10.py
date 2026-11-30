# ==============================================================================================
#  ELC275 DRONE PROJECT  -  Ethan DiMeo
#  File    : tools/pc_pid_tuner/v10_finetune_yaw_2026-11-30_CURRENT/tests/test_v10.py
#  What    : PC-side test for PC PID tuner v10 (USB or Bluetooth, v3.5: fine-tune box, yaw axis and gains) (no board needed)
#  Date    : 2026-11-30
#  FUNCTIONS: check(), fake_init(), serial_feed()
# ==============================================================================================

"""Offscreen test of PC tuner v10 against the firmware v3.5 protocol (no board, no Bluetooth).
Everything test_v9 checked, plus (v10) yaw, the fine-tune box and fine-tune recordings.

python test_v10.py [fw_out folder]
fw_out = real firmware output written by Drone v3.5's host_tests/run_tests.sh (run that first).
Needs: PySide6, pyqtgraph, numpy (the tuner's own packages)."""
import os, sys, queue, time
os.environ["QT_QPA_PLATFORM"] = "offscreen"
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import pid_tuner_ble as T
from PySide6 import QtWidgets
fails = 0
def check(c, msg):
    global fails
    print(("PASS  " if c else "FAIL  ") + msg)
    fails += 0 if c else 1

# ---- 1. serial parser
sb = T.SerialBackend.__new__(T.SerialBackend)
sb.events, sb.lines, sb.in_run, sb.armed, sb.last_heartbeat, sb.motor_b = [], queue.Queue(), False, False, 0, None
for ln in ["AR,+2.0000,+0.1000,+0.3000", "AP,+1.5000,+0.0000,+0.2000", "A,+1.0000,+0.0000,+0.0000",
           "AXIS,1,ROLL", "D,1000,+2.50,+0.00,1540,+25.0,+0.0,-3.0,1460,+2.50,-1.00",
           "D,1004,-1.00,+0.00,1530,+10.0,+0.0,-1.0,1470,+2.00,-1.00,+0.0,+0.0,1570,1490,1510,1430,+40.0,+30.0"]:
    sb.lines.put(ln)
ev = sb.poll()
kinds = [k for k, _ in ev]
check(("ack", (2.0, 0.1, 0.3, 1)) in ev and ("ack", (1.5, 0.0, 0.2, 2)) in ev and ("ack", (1.0, 0.0, 0.0, 0)) in ev,
      "AR / AP / A acks carry their axis")
check(("axis", 1) in ev, "AXIS line -> axis event")
check(kinds.count("sample") == 2 and sb.motor_b == 1470 and sb.roll_now == 2.0 and sb.pitch_now == -1.0,
      "D lines (11 and 19 fields) parse; roll / pitch kept")
check(sb.esc == [1570, 1490, 1510, 1430], "BOTH D line: all 4 ESC pulses kept")

# ---- 2. Bluetooth parser: BOTH-mode run (quads) and ROLL run (pairs)
bb = T.BleBackend.__new__(T.BleBackend)
bb.in_run, bb.armed, bb.motor_b, bb.t0 = False, False, None, time.monotonic()
out = []
bb._parse_line("RUN_BEGIN,6,2,+0.0,+4.0,1600,1600,+1.0000,+0.0000,+0.2500,3,+1.2000,+0.0000,+0.3000", out)
bb._parse_line("RD,0,10,-20,5,30,11,-21,6,31,12,-22,7,32,13,-23,8,33", out)
rs = [d for k, d in out if k == "run_sample"]
check(len(rs) == 4 and abs(rs[0][1] - (-2.0)) < 1e-6 and abs(rs[0][3] - 1630) < 1e-6 and abs(bb.motor_b - (1600 - 33)) < 1e-6,
      "BOTH run over Bluetooth: 4 samples per line, graph = pitch, front = T + PC, back = T - PC")
out = []
bb._parse_line("RUN_BEGIN,4,2,+0.0,+5.0,1600,1600,+1.0000,+0.0000,+0.2500,1,+1.0000,+0.0000,+0.2500", out)
bb._parse_line("RD,0,10,40,20,35,30,30,40,25", out)
rs = [d for k, d in out if k == "run_sample"]
check(len(rs) == 4 and abs(rs[1][1] - 2.0) < 1e-6 and abs(rs[1][3] - 1635) < 1e-6,
      "ROLL run over Bluetooth: pairs, graph = roll, + side = T + RC")
out = []
bb._parse_line("RUN_BEGIN,4,2,+0.0,+5.0,1500,1500,+1.0000,+0.0000,+0.2500", out)     # v2.0 firmware
bb._parse_line("RD,0,10,40,20,35", out)
check(len([1 for k, _ in out if k == "run_sample"]) == 2, "old v2.0 RUN_BEGIN (no axis) still parses as pitch")

# ---- 3. the window: axis selector, per-axis gains, commands sent on connect
app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
sent = []
def fake_init(self, port, baud):
    self.events, self.lines, self.in_run, self.armed, self.last_heartbeat, self.motor_b = [], queue.Queue(), False, False, 0, None
    self.port_name = port
T.SerialBackend.__init__ = fake_init
T.SerialBackend.send = lambda self, text: sent.append(text)
T.SerialBackend.close = lambda self: None
T.SerialBackend.describe = lambda self: "fake serial"
w = T.MainWindow()
w.mode_combo.setCurrentIndex(1)
w.port_combo.setEditText("COM9")
# roll gains 2/0.5/0.3, pitch gains 1.5/0/0.2 typed before connecting
w.gax_roll.setChecked(True)
w.g_kp.set_value(2.0); w.g_ki.set_value(0.5); w.g_kd.set_value(0.3)
w.gax_pitch.setChecked(True)
check(abs(w.g_kp.value() - 1.0) < 1e-9, "switching the shown gains to Pitch loads the pitch gains (still 1.0)")
w.g_kp.set_value(1.5); w.g_ki.set_value(0.0); w.g_kd.set_value(0.2)
w.gax_roll.setChecked(True)
check(abs(w.g_kp.value() - 2.0) < 1e-9 and abs(w.g_ki.value() - 0.5) < 1e-9, "back to Roll: the roll gains come back (2.0, 0.5)")
w.axis_combo.setCurrentIndex(0)
sent.clear()
w.connect_backend()
ia = sent.index("A,1") if "A,1" in sent else 99
check(ia < min(i for i, x in enumerate(sent) if x.startswith(("KR", "KP", "B,", "U,"))), "connect: axis (A,1 = roll only) sent before gains / throttle")
check("KR" in sent and "KP" in sent and "F" in sent and not any(x.startswith(("KR,", "KP,", "K,")) for x in sent),
      "v9 connect: asks the drone (KR, KP, F) instead of pushing this PC's gains over it")
check("KY" in sent and "KG" in sent and "SF" in sent and not any(x.startswith("KY,") for x in sent),
      "v10 connect: also asks for the yaw gains (KY), dowel pull (KG) and smoothing (SF)")
connect_sent = list(sent)
sent.clear()
w.on_ack((1.0, 0.0, 0.0, 1))            # roll at power-up values -> this PC's roll gains go back
check(sent == ["KR,2.0000,0.5000,0.3000"], "drone at power-up roll gains (1, 0, 0): this PC's saved roll gains are sent back")
sent.clear()
w.on_ack((4.05, 3.79, 0.84, 2))         # pitch already tuned (an auto-tune from PuTTY) -> the sliders take it
check(sent == [] and w.axis_gains[2] == [4.05, 3.79, 0.84], "drone has its own pitch gains: nothing sent, the sliders take them")
w.on_ack((0.0, 0.0, 0.0, 4))            # yaw at power-up (off) and this PC's yaw gains are 0 too
check(sent == [], "drone yaw off at power-up and this PC's yaw gains 0: nothing sent")
w.on_at_event("ff", (0.0, 0.0, 0.0))
check(w.restore_left == 0 and sent == [], "FF 0,0,0 with this PC's offsets 0: nothing sent; connect check finished")
check(any(x.startswith("B,") and x.count(",") == 1 for x in connect_sent) and any(x.startswith("U,") for x in connect_sent), "connect: B,T (one throttle) and U,rate")
sent.clear()
w.g_kp.set_value(2.5); w.apply_gains()
check(sent and sent[-1].startswith("KR,2.5000"), "Apply sends the shown axis's gains (KR)")
w.on_ack((2.5, 0.5, 0.3, 1))
check(w.g_kp._applied_value == 2.5, "AR ack shown on the roll sliders")
w.on_ack((9.0, 0.0, 0.0, 2))
check(w.g_kp._applied_value == 2.5 and w.axis_applied[2] == (9.0, 0.0, 0.0), "AP ack stored for pitch, roll sliders untouched")
sent.clear(); w.axis_combo.setCurrentIndex(2)
check(sent == ["A,3"], "axis All 3 -> A,3")
sent.clear(); w.axis_combo.setCurrentIndex(3)
check(sent == ["A,4"] and w.ls.angle.getAxis("left").labelText.startswith("Heading") and w.read_names["motor"].text() == "CW pair FR+RL",
      "v10: axis Yaw only -> A,4; graphs say Heading / CW pair")
sent.clear(); w.axis_combo.setCurrentIndex(2)
w.hold_roll.setValue(5); w.hold_pitch.setValue(10)
sent.clear()
for b in w.findChildren(QtWidgets.QPushButton):
    if b.text() == "Hold":
        b.click()
check(sent == ["SR,5.0", "SP,10.0"], "Hold sends SR,5.0 and SP,10.0 (professor's demo)")
w.axis_combo.setCurrentIndex(0)
check(w.ls.angle.getAxis("left").labelText.startswith("Roll") and w.read_names["motor"].text() == "Left pair",
      "Roll mode: graphs and readouts say Roll / Left pair")
w.axis_combo.setCurrentIndex(1)
check(w.ls.angle.getAxis("left").labelText.startswith("Pitch") and w.read_names["motor"].text() == "Front pair",
      "Pitch mode: graphs and readouts say Pitch / Front pair")
sent.clear(); w.send_base()
check(sent == [f"B,{w.base_a.value():.0f}"], "Send T -> B,<T>")
# ---- v8: motor adjust buttons
sent.clear()
w.adj_step.setCurrentText("10")
w.adjust_yaw(+1)
check(sent == ["O,10,-10,-10,10"], "turn CW (step 10) sends O,10,-10,-10,10 (the command the firmware test flies with)")
w.adj_step.setCurrentText("25"); sent.clear()
w.adjust_motor(3, -1)
check(sent == ["O,10,-10,-35,10"], "RL - (step 25) sends the whole set: O,10,-10,-35,10")
for _ in range(20):
    w.adjust_motor(1, +1)
check(w.adj[1] == 200 and sent[-1] == "O,200,-10,-35,10", "FL + stops at the firmware's 200 us")
sb.lines.put("OFFS,15,-5,0,7")
for k, d in sb.poll():
    if k == "offs":
        w.on_offsets(d)
check(w.adj == [0, 15, -5, 0, 7] and "FL +15" in w.adj_now.text() and "+15" in w.adj_labels[1].text(),
      "OFFS reply from the PIC: the box shows what the drone uses")
w.zero_adjust()
check(sent[-1] == "O,0,0,0,0", "Zero all sends O,0,0,0,0")
w.adjust_yaw(-1); sent.clear()
w.disconnect_backend(); w.connect_backend()
check("O,-25,25,25,-25" in sent, "connect sends the saved motor adjust (the drone starts at 0)")
w.disconnect_backend()

# ---- v9: auto-tune box
w.connect_backend()
w.restore_left = 0
w.axis_combo.setCurrentIndex(0)          # Roll only
w.at_rule.setCurrentIndex(1)
sent.clear()
w.start_autotune()
check(sent[-2:] == ["ATS,40,30", "AT,2"] and w.at_running and not w.at_btn.isEnabled(),
      "Run auto-tune (Roll, rule normal): sends ATS,40,30 then AT,2; the timer starts")
w.tick()
check("Auto-tune running" in w.at_status.text() and "soft start" in w.at_status.text(), "while it runs: elapsed time + what it is doing")
w.at_running = False; w.at_btn.setEnabled(True)
w.axis_combo.setCurrentIndex(2); sent.clear()
w.start_autotune()
check(not any(x.startswith("AT,") for x in sent) and "Roll only or Pitch only" in w.at_status.text(), "Both selected: AT is not sent")
w.axis_combo.setCurrentIndex(0)
w.gax_roll.setChecked(True)
for ln in ["ATRES,1,2,+2.0990,+0.219,+24.8,+12.050,+0.356,+3.18,-19.1,0", "ATG,1,+3.0690,+2.1600,+0.8810",
           "ATG,2,+4.0480,+3.7900,+0.8400", "ATG,3,+5.4580,+8.0260,+0.9090", "AR,+4.0480,+3.7900,+0.8400",
           "FF,-19.1,+0.0", "ATRULE,2,normal"]:
    sb.lines.put(ln)
for k, d in sb.poll():
    if k == "ack": w.on_ack(d)
    else: w.on_at_event(k, d)
check(abs(w.g_kp.value() - 4.048) < 1e-6 and abs(w.g_ki.value() - 3.79) < 1e-6 and abs(w.g_kd.value() - 0.84) < 1e-6,
      "after the auto-tune the roll sliders show the new gains (so Apply / step tests can't overwrite them)")
check(abs(w.ff_roll.value() + 19.1) < 1e-6 and "← in use" in w.at_result.text() and "Ku1 2.099" in w.at_result.text(),
      "lean offset box = -19.1 us; result shows Ku / Tu and marks rule 2 in use")
sent.clear(); w.at_use_rule(3)
check(sent == ["ATR,3"] and w.adopt_gains, "Use firm sends ATR,3 (the next AR goes onto the sliders)")
sent.clear(); w.ff_pitch.setValue(7.5); w.send_ff()
check(sent == ["F,-19.1,7.5,0.0"], "Send lean offsets -> F,-19.1,7.5,0.0 (v10: roll, pitch, yaw)")
w.on_at_event("at_fail", (2, "swung more than 25 deg from the target"))
check("Auto-tune stopped" in w.at_result.text(), "ATFAIL is shown in the box")
w.at_running = False; w.at_btn.setEnabled(True)
w.axis_combo.setCurrentIndex(3); sent.clear()
w.start_autotune()
check(sent == ["AT,2"], "v10: auto-tune on Yaw sends AT,2 only (the drone keeps its own yaw relay sizes)")
w.at_running = False; w.at_btn.setEnabled(True)

# ---- v10: fine-tune box and yaw
check(abs(w.ft_amp.value() - 45) < 1e-9, "switching to Yaw sets the fine-tune step to 45 deg (roll / pitch use 10)")
sent.clear(); w.start_finetune()
check(sent == ["FT,45,16"] and w.ft_running, "Fine-tune on Yaw sends FT,45,16 and the timer starts")
w.tick()
check("Fine-tune running" in w.ft_status.text(), "while it runs: elapsed time and trials done")
w.ft_running = False; w.ft_btn.setEnabled(True)
w.axis_combo.setCurrentIndex(0); sent.clear(); w.ft_trials.setValue(20); w.start_finetune()
check(sent == ["FT,10,20"], "back to Roll: the step goes back to 10 deg (FT,10,20)")
w.ft_running = False; w.ft_btn.setEnabled(True)
w.axis_combo.setCurrentIndex(2); sent.clear(); w.start_finetune()
check(sent == [] and "Roll only or Pitch only" in w.ft_status.text(), "All 3 selected: FT is not sent")
w.axis_combo.setCurrentIndex(0)
sent.clear(); w.ky[0].setValue(30.7); w.ky[1].setValue(16.4); w.ky[2].setValue(11.6); w.send_yaw_gains()
check(sent == ["KY,30.7000,16.4000,11.6000"], "Send yaw gains -> KY,30.7000,16.4000,11.6000")
w.restore_left = 1; sent.clear()
w.on_ack((0.0, 0.0, 0.0, 4))
check(sent == ["KY,30.7000,16.4000,11.6000"] and w.restore_left == 0, "connect: drone yaw at power-up (off) -> this PC's yaw gains go back")
w.on_ack((25.0, 12.0, 9.0, 4))
check(abs(w.ky[0].value() - 30.7) < 1e-9 and "Kp 25" in w.yaw_now.text(), "an AY after a KY: shown, the boxes keep what you typed")
for line, want in (("FTFAIL,3,stopped by FTX - the best gains so far are kept", "ft_fail"), ("FTWARN,dowel friction is high", "ft_warn"),
                   ("KG,+17.3,-4.0", "kg"), ("SMOOTH,+0.12", "smooth"), ("FT started on ROLL: steps of 10 deg", "ft_started")):
    ev = T.parse_at(line)
    check(ev is not None and ev[0] == want, f"parse_at: {line.split(',')[0]} -> {want}")
check(T.parse_at("RY,0,12,30,13,31") == ("ignore", None), "RY heading lines (Bluetooth, ALL 3 with yaw) don't flood the console")
w.disconnect_backend()

# ---- 4. REAL firmware output (written by ../host_tests/run_tests.sh into fw_out/)
import math
_t = os.path.dirname(os.path.abspath(__file__))
here = next((c for c in [sys.argv[1] if len(sys.argv) > 1 else "", os.environ.get("FW_OUT", ""),
             os.path.join(_t, "../../../../firmware/03_drone/v3.5_finetune_yaw/host_tests/fw_out"),       # in the repo
             os.path.join(_t, "../host_tests/fw_out")]                                                       # working copy
             if c and os.path.exists(os.path.join(c, "pc_roll.txt"))), "")
def serial_feed(path):
    b = T.SerialBackend.__new__(T.SerialBackend)
    b.events, b.lines, b.in_run, b.armed, b.last_heartbeat, b.motor_b = [], queue.Queue(), False, False, 0, None
    for ln in open(path).read().splitlines():
        b.lines.put(ln)
    return b, b.poll()
if here:
    b, ev = serial_feed(os.path.join(here, "pc_roll.txt"))
    rs = [d for k, d in ev if k == "run_sample"]
    nlines = len(open(os.path.join(here, "pc_roll.txt")).read().splitlines())
    check(len(rs) == nlines - 2 and not [1 for k, _ in ev if k == "log"] and rs[60][2] == 5.0 and rs[10][2] == 0.0,
          f"firmware ROLL step dump ({len(rs)} samples) parses cleanly; setpoint 0 -> 5")
    b, ev = serial_feed(os.path.join(here, "pc_both.txt"))
    rs = [d for k, d in ev if k == "run_sample"]
    check(rs and not [1 for k, _ in ev if k == "log"] and len(b.esc) == 4 and rs[60][2] == 4.0,
          f"firmware BOTH step dump ({len(rs)} samples) parses cleanly; 4 ESC pulses read")
    bb = T.BleBackend.__new__(T.BleBackend)
    bb.in_run, bb.armed, bb.motor_b, bb.t0 = False, False, None, time.monotonic()
    out = []
    for ln in open(os.path.join(here, "phone_both.txt")).read().splitlines():
        bb._parse_line(ln, out)
    rs = [d for k, d in out if k == "run_sample"]
    ok = len(rs) == 58 and all(abs(rs[k][1] - round(-21.0 * math.cos(0.2 * k)) / 10.0) < 1e-6 for k in range(58))
    check(ok, "firmware BOTH Bluetooth run (58 samples, quads) -> tuner: every pitch sample exact")
    # v9: a real auto-tune, over USB and over Bluetooth
    b, ev = serial_feed(os.path.join(here, "pc_at.txt"))
    kinds = [k for k, _ in ev]
    rb = [d for k, d in ev if k == "run_begin"]
    rs = [d for k, d in ev if k == "run_sample"]
    nD = sum(1 for ln in open(os.path.join(here, "pc_at.txt")).read().splitlines() if ln.startswith("D,"))
    check("at_started" in kinds and "at_res" in kinds and kinds.count("at_gains") == 3 and "ff" in kinds and "at_rule" in kinds
          and [d["kind"] for d in rb] == [1] and len(rs) == nD and abs(rs[1][0] - 0.004) < 1e-9,
          f"USB auto-tune: ATRES, 3 x ATG, AR, FF, ATRULE, then an auto-tune run of {len(rs)} samples (4 ms apart)")
    bb = T.BleBackend.__new__(T.BleBackend)
    bb.in_run, bb.armed, bb.motor_b, bb.t0 = False, False, None, time.monotonic()
    out = []
    for ln in open(os.path.join(here, "phone_at.txt")).read().splitlines():
        bb._parse_line(ln, out)
    rb = [d for k, d in out if k == "run_begin"]
    rs = [d for k, d in out if k == "run_sample"]
    hdr = [ln for ln in open(os.path.join(here, "phone_at.txt")).read().splitlines() if ln.startswith("RUN_BEGIN")][0].split(",")
    check([d["kind"] for d in rb] == [1] and len(rs) == int(hdr[1]) and abs(rs[1][0] - 0.016) < 1e-9 and "at_res" in [k for k, _ in out],
          f"Bluetooth auto-tune: run marked auto-tune, {len(rs)} points 16 ms apart (every 4th sample)")
    # ---- v10: a REAL fine-tune over USB, through the window (what the user sees)
    w.connect_backend(); w.restore_left = 0
    w.axis_combo.setCurrentIndex(0); w.gax_roll.setChecked(True)
    lines = open(os.path.join(here, "pc_ft_roll.txt")).read().splitlines()
    for ln in lines:
        w.backend.lines.put(ln)
    nruns = len(w.runs)
    w.tick()
    nftt = sum(1 for ln in lines if ln.startswith("FTT,"))
    done = [ln for ln in lines if ln.startswith("FTDONE,")][0].split(",")
    check(len(w.ft_rows) == nftt and nftt >= 6 and w.ft_table.toPlainText().count("\n") == nftt - 1,
          f"USB fine-tune: all {nftt} trial lines in the box's table")
    check(w.ft_done and w.ft_done["axis"] == 1 and "ROLL" in w.ft_result.text() and "dowel friction" in w.ft_result.text(),
          "FTDONE shown: ROLL, the check trials' numbers and the dowel friction")
    check(abs(w.g_kp.value() - float(done[3])) < 6e-4 and abs(w.g_ki.value() - float(done[4])) < 6e-4 and abs(w.g_kd.value() - float(done[5])) < 6e-4,
          "the roll sliders take the fine-tuned gains (AR after FTDONE; the boxes show 3 decimals)")
    check(abs(w.ff_roll.value() - float(done[12])) < 0.051 and "roll" in w.kg_now.text() and not w.adopt_gains,
          "lean offset box = FTDONE's lean; dowel pull shown; adopting stops after KG")
    run = w.runs[-1] if len(w.runs) > nruns else None
    nD = sum(1 for ln in lines if ln.startswith("D,"))
    check(run is not None and run.kind == 3 and len(run.data) == nD and run.seq and run.seq[0] == 2000
          and run.seq[1][1] - run.seq[1][0] == 10.0 and run.seq[1][3] == 2 * run.seq[1][0] - run.seq[1][1],
          f"its last check trial is a 'fine-tune check' run ({nD} samples): +10 deg, back, -10 deg, back, 2 s each (from the D lines' targets)")
    check(run is not None and run.metrics and run.metrics["overshoot"] != "—" and "fine-tune check" in run.label(),
          f"measured on its first step: overshoot {run.metrics['overshoot'] if run else '?'}, settles {run.metrics['settle'] if run else '?'}")
    w.disconnect_backend()
    b, ev = serial_feed(os.path.join(here, "pc_ft_sticky.txt"))
    check("ft_warn" in [k for k, _ in ev], "sticky dowel: FTWARN reaches the fine-tune box")
    # ---- v10: a REAL yaw fine-tune over Bluetooth
    bb = T.BleBackend.__new__(T.BleBackend)
    bb.in_run, bb.armed, bb.motor_b, bb.t0 = False, False, None, time.monotonic()
    out = []
    for ln in open(os.path.join(here, "phone_ft_yaw.txt")).read().splitlines():
        bb._parse_line(ln, out)
    rb = [d for k, d in out if k == "run_begin"]
    rs = [d for k, d in out if k == "run_sample"]
    hdr = [ln for ln in open(os.path.join(here, "phone_ft_yaw.txt")).read().splitlines() if ln.startswith("RUN_BEGIN")][0].split(",")
    total, pre, dec = int(hdr[1]), int(hdr[2]), int(hdr[14])
    part = (total - pre) // 4
    check(len(rb) == 1 and rb[0]["kind"] == 3 and rb[0]["seq"][0] == part * dec * 4 and rb[0]["axis"] == 4 and len(rs) == total,
          f"Bluetooth yaw fine-tune: a 'fine-tune check' run on axis 4, {total} points, {part * dec * 4} ms per part")
    ok = all(abs(rs[pre + i * part + part - 3][1] - rs[pre + i * part + part - 3][2]) < 2.0 for i in range(4))
    check(ok and rs[pre + 2 * part + 5][2] == -45.0, "the rebuilt target (+45, 0, -45, 0) matches where the real heading sits at the end of each part")
    check(("ack", (float(hdr[7]), float(hdr[8]), float(hdr[9]), 4)) in out, "AY after FTDONE: an ack for axis 4 with the run's gains")
    bb = T.BleBackend.__new__(T.BleBackend)
    bb.in_run, bb.armed, bb.motor_b, bb.t0 = False, False, None, time.monotonic()
    out = []
    for ln in open(os.path.join(here, "phone_both_yaw.txt")).read().splitlines():
        bb._parse_line(ln, out)
    rs = [d for k, d in out if k == "run_sample"]
    check(rs and not [d for k, d in out if k == "log" and d.startswith("RY")], "ALL 3 Bluetooth run with yaw: RD lines graphed, RY lines skipped quietly")
else:
    print("(skip) no firmware output found - run Drone v3.1 host_tests/run_tests.sh first, or pass its fw_out folder")
print(f"\n{fails} failure(s)" if fails else "\nall passed")
sys.exit(1 if fails else 0)
