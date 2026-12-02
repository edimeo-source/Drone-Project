#!/usr/bin/env python3
# ==============================================================================================
#  ELC275 DRONE PROJECT  -  Ethan DiMeo
#  File    : tools/pc_seesaw_tuner/v2.0_autotune_finetune_2026-12-01_CURRENT/seesaw_tuner.py
#  What    : Seesaw Tuner 2.0: the seesaw's PC app (gains, targets, step tests, sequences, AUTO-TUNE and FINE-TUNE boxes, console)
#  Date    : 2026-12-01
#  Pairs with firmware: Seesaw.X v3.0
#  Run     : double-click run_seesaw_tuner.bat (Windows), or  python seesaw_tuner.py
#  CLASSES: SeesawWindow
#  FUNCTIONS: parse_angles(), seq_command(), main()
#  Every class and function below has a '# ---- name(...)' title line with what it does.
# ==============================================================================================

# =============================================================================
#  ELC275 Capstone - SEESAW TUNER v2.0  (seesaw firmware v3.0)
#  Ethan DiMeo
#  v2.0 (Dec 1): for Seesaw.X v3.0 (the drone v3.9 code built for the seesaw), so the seesaw has the
#    drone's AUTO-TUNE and FINE TUNER, and this window has both boxes:
#      - Auto-tune (AT): the beam rocks around level in two relay tests (~15-25 s), then the motors stop
#        and Kp, Ki, Kd + the lean offset are set and shown on the sliders. "Use soft / normal / firm" (ATR).
#      - Fine-tune (FT): step trials (target +step, back, -step, back), one gain change per trial, kept
#        only when two trials agree, until the steps land inside +/-2 % (or it can't do better). Every
#        trial's line shows up while it runs; the result and the new gains go onto the sliders.
#      - the beam's gravity pull (KG, learned by FT) and the target smoothing (SF).
#    Built on the drone's PC tuner v11 (pid_tuner_ble.py in this folder: keep both together).
#  v1.1 (Dec 1): USB only, like the drone tuner v11.
#
#  The PuTTY replacement for the seesaw: one window with
#    - the PID gains (sliders + exact numbers), sent as you change them
#    - any target angle from -25 to +25 deg: hold it (G), move it live (S)
#    - step tests (R) and SEQUENCES (Q: up to 5 angles in one recorded run), graphed and compared
#      with rise time, overshoot, settling time and the offset at the end
#    - the lean offset (F), per-motor +/- (O), manual motor checks (M,left,right), throttle, soft start
#    - a console: type any command, plus the PuTTY keys c / z / n / x / h as buttons
#  Built on the drone's PC tuner v11 (pid_tuner_ble.py - keep it in this same folder): same graphs,
#  same protocol, one axis (the beam angle = roll, + = LEFT arm up). USB only (the PIC32 kit's cable).
#  Demo mode = a simulated seesaw, no hardware needed (it has no auto-tune or fine-tune: those need
#  the real seesaw).
#
#  Run it: double-click run_seesaw_tuner.bat (Windows), or  python seesaw_tuner.py
# =============================================================================
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pid_tuner_ble as T                                     # noqa: E402
from pid_tuner_ble import QtCore, QtGui, QtWidgets            # noqa: E402

SP_LIMIT = 25.0             # deg, the firmware's biggest target (the posts stop the beam at 30)
SEQ_MAX = 5                 # angles in one sequence (firmware)
SEQ_PRESETS = [("Demo: 0 → 15 → −15 → 10 → 0, 2 s each", "0, 15, -15, 10, 0", 2.0),
               ("Small steps: 0 → 5 → −5 → 0, 2 s each", "0, 5, -5, 0", 2.0),
               ("Big: 0 → 25 → −25 → 0, 3 s each", "0, 25, -25, 0", 3.0),
               ("Staircase: 0 → 10 → 20 → 10 → 0, 2 s each", "0, 10, 20, 10, 0", 2.0)]


# ---- parse_angles(text) ----------------------------------------------------------------------
#      Reads '0, 15, -15' into angles: 2 to 5 numbers inside +/-25 deg, else a plain-words
#      error.
def parse_angles(text):
    """'0, 15, -15' -> [0.0, 15.0, -15.0]. Raises ValueError with a plain message."""
    parts = [p for p in text.replace(";", ",").replace(" ", ",").split(",") if p.strip()]
    if len(parts) < 2:
        raise ValueError("Give at least 2 angles, like 0, 15, -15, 0")
    if len(parts) > SEQ_MAX:
        raise ValueError(f"At most {SEQ_MAX} angles in one sequence")
    angles = []
    for p in parts:
        try:
            a = float(p)
        except ValueError:
            raise ValueError(f"'{p}' is not a number")
        if abs(a) > SP_LIMIT:
            raise ValueError(f"{a:g}° is past ±{SP_LIMIT:g}° (the posts stop the beam at 30°)")
        angles.append(a)
    return angles


# ---- seq_command(ms, angles) -----------------------------------------------------------------
#      Builds Q,ms,a1,a2,... with short numbers (the PIC reads lines up to 47 characters).
def seq_command(ms, angles):
    """Q,ms,a1,a2,... with short numbers (the PIC reads lines up to 47 characters)."""
    return "Q," + str(int(round(ms))) + "," + ",".join(f"{a:g}" for a in angles)


# ---- class SeesawWindow ----------------------------------------------------------------------
#      The Seesaw Tuner 2.0 window: the drone tuner v11's window with one axis (the beam),
#      seesaw boxes, sequences, PuTTY key buttons, and the AUTO-TUNE and FINE-TUNE boxes.
class SeesawWindow(T.MainWindow):
    ADJ_NAMES = ("", "ESC 1  left", "ESC 2  right", "", "")

    # ---- SeesawWindow.__init__(self) ---------------------------------------------------------
    #      Builds the window (the drone tuner v11's, with the seesaw boxes), locks the axis to
    #      the beam (A,1), seesaw labels, and starts on USB.
    def __init__(self):
        super().__init__()
        self.setWindowTitle("ELC275 Capstone · Seesaw Tuner v2.0  (seesaw firmware 3.0: auto-tune + fine-tune, USB)")
        self.axis_combo.setCurrentIndex(0)                  # the beam angle = the roll PID (A,1), always
        self.gax_roll.setChecked(True)
        self.gains_axis = 1
        self._apply_axis_labels()
        if self.mode_combo.currentIndex() == 0:             # start on USB, not the demo
            self.mode_combo.setCurrentIndex(1)

    # ------------------------------------------------------------ settings --
    # ---- SeesawWindow._restore_settings(self) ------------------------------------------------
    #      Uses its own saved settings (not the drone tuner's), then restores the sequence too.
    def _restore_settings(self):
        self.settings = QtCore.QSettings("ELC275", "SeesawTuner")      # its own, not the drone tuner's
        super()._restore_settings()
        v = self.settings.value("seq/angles", None)
        if v:
            self.seq_edit.setText(str(v))
        v = self.settings.value("seq/step_s", None)
        if v is not None:
            self.seq_step.setValue(float(v))

    # ---- SeesawWindow.closeEvent(self, ev) ---------------------------------------------------
    #      Saves the sequence settings, then everything the drone tuner saves.
    def closeEvent(self, ev):
        self.settings.setValue("seq/angles", self.seq_edit.text())
        self.settings.setValue("seq/step_s", self.seq_step.value())
        super().closeEvent(ev)

    # ------------------------------------------------------------------ UI --
    # ---- SeesawWindow._build_live_tab(self) --------------------------------------------------
    #      The live graph, with the legend reading Beam angle / Target / ESC 1 pulse.
    def _build_live_tab(self):
        w = super()._build_live_tab()
        legend = self.ls.angle.legend
        if legend is not None:
            legend.removeItem(self.l_angle)
            legend.addItem(self.l_angle, "Beam angle")
            legend.removeItem(self.l_sp)
            legend.addItem(self.l_sp, "Target")
        for plot in (self.ls,):
            if plot.motor.legend is not None:
                plot.motor.legend.removeItem(plot.c_motor)
                plot.motor.legend.addItem(plot.c_motor, "ESC 1 (left) pulse")
        return w

    # ---- SeesawWindow._build_runs_tab(self) --------------------------------------------------
    #      The runs graph and table, with the seesaw's legend.
    def _build_runs_tab(self):
        w = super()._build_runs_tab()
        if self.rs.motor.legend is not None:
            self.rs.motor.legend.removeItem(self.rs.c_motor)
            self.rs.motor.legend.addItem(self.rs.c_motor, "ESC 1 (left) pulse")
        return w

    # ---- SeesawWindow._build_ui(self) --------------------------------------------------------
    #      The window, with the runs tab named for step tests and sequences and a wider control
    #      panel.
    def _build_ui(self):
        super()._build_ui()
        self.tabs.setTabText(1, "Runs (step tests + sequences)")
        for sc in self.findChildren(QtWidgets.QScrollArea):     # the control panel: a little wider
            sc.setMaximumWidth(540)

    # ---- SeesawWindow._build_console_tab(self) -----------------------------------------------
    #      The console, plus buttons for the PuTTY keys c / z / n / x / h.
    def _build_console_tab(self):
        w = super()._build_console_tab()
        self.raw_edit.setPlaceholderText("Type a command for the seesaw, e.g.  K,4,1.5,0.8   or  Q,2000,0,15,-15,0   then Enter")
        keys = QtWidgets.QHBoxLayout()
        keys.addWidget(QtWidgets.QLabel("PuTTY keys:"))
        for key, text, tip in (("c", "c  recalibrate", "Motors off, 2 s calibration: hold the beam still and LEVEL"),
                               ("z", "z  zero yaw", "Zero the yaw reading (the seesaw doesn't use yaw)"),
                               ("n", "n  60 s noise test", "Motors off, keep the seesaw STILL for 60 s, then a report"),
                               ("x", "x  KILL", "Both motors off"),
                               ("h", "h  help", "The firmware's help text")):
            b = QtWidgets.QPushButton(text)
            b.setToolTip(tip)
            b.clicked.connect(lambda _=False, k=key: self.send_key(k))
            keys.addWidget(b)
        keys.addStretch(1)
        w.layout().addLayout(keys)
        return w

    # ---- SeesawWindow.send_key(self, key) ----------------------------------------------------
    #      Sends a PuTTY key; x = KILL. Live data is switched back on a moment later (a key
    #      turns it off).
    def send_key(self, key):
        """A PuTTY key (one lowercase letter). The firmware then prints PuTTY lines instead of
        the tuner's live data, so live data is switched back on a moment later."""
        if not isinstance(self.backend, (T.SerialBackend, T.BleBackend)):
            self.log("(connect to the seesaw first)")
            return
        if key == "x":
            self.kill()
            return
        self.send_cmd(key)
        if self.stream_cb.isChecked():
            QtCore.QTimer.singleShot(2500 if key in "ch" else 500, lambda: self.send_cmd("L,1")
                                     if isinstance(self.backend, T.SerialBackend) and self.stream_cb.isChecked() else None)

    # ---- SeesawWindow._build_gains_box(self) -------------------------------------------------
    #      Kp / Ki / Kd for the one PID (the drone tuner's axis controls exist but are hidden,
    #      fixed to Roll).
    def _build_gains_box(self):
        box = QtWidgets.QGroupBox("PID gains (one PID: the beam angle)")
        v = QtWidgets.QVBoxLayout(box)
        v.setSpacing(6)
        # the drone tuner's axis controls: fixed to Roll and not shown (the seesaw has one axis)
        self.axis_combo = QtWidgets.QComboBox()
        self.axis_combo.addItems(["Roll", "Pitch", "All 3", "Yaw"])
        self.axis_combo.setCurrentIndex(0)
        self.axis_combo.currentIndexChanged.connect(self.on_axis_changed)
        self.gax_roll = QtWidgets.QRadioButton("Roll")
        self.gax_pitch = QtWidgets.QRadioButton("Pitch")
        self.gax_roll.setChecked(True)
        for wdg in (self.axis_combo, self.gax_roll, self.gax_pitch):
            wdg.setVisible(False)
            v.addWidget(wdg)
        self.axis_gains = {1: [1.0, 0.0, 0.0], 2: [1.0, 0.0, 0.0]}
        self.axis_applied = {1: None, 2: None}
        self.gains_axis = 1
        self.g_kp = T.GainControl("Kp", "µs per °", 1.0, 10.0, 0.1,
                                  "Proportional: push back harder the farther the beam is from the target")
        self.g_ki = T.GainControl("Ki", "µs per °·s", 0.0, 10.0, 0.1,
                                  "Integral: slowly builds up to remove a leftover offset (a heavy side)")
        self.g_kd = T.GainControl("Kd", "µs per °/s", 0.0, 2.0, 0.01,
                                  "Derivative: brakes against the beam's rotation speed, kills overshoot")
        self.gains = [self.g_kp, self.g_ki, self.g_kd]
        for gc in self.gains:
            gc.changed.connect(self.on_gain_changed)
            v.addWidget(gc)

        row = QtWidgets.QHBoxLayout()
        self.live_update_cb = QtWidgets.QCheckBox("Send while I adjust")
        self.live_update_cb.setChecked(True)
        self.live_update_cb.setToolTip("On: every change goes to the seesaw right away.\n"
                                       "Off: change all three, then press Apply.")
        self.live_update_cb.toggled.connect(lambda _: self._update_apply_btn())
        row.addWidget(self.live_update_cb)
        row.addStretch(1)
        self.apply_btn = QtWidgets.QPushButton("Apply gains")
        self.apply_btn.clicked.connect(self.apply_gains)
        row.addWidget(self.apply_btn)
        v.addLayout(row)
        row = QtWidgets.QHBoxLayout()
        z = QtWidgets.QPushButton("Ki = Kd = 0  (tune Kp alone)")
        z.clicked.connect(self.zero_ki_kd)
        row.addWidget(z)
        v.addLayout(row)
        tip = QtWidgets.QLabel("Order: Kp alone until it's quick with a little overshoot → add Kd until the "
                               "overshoot is gone → add Ki (or a lean offset) if it stops short of the target.")
        tip.setWordWrap(True)
        tip.setStyleSheet(f"color:{T.MUTED}; font-size:11px")
        v.addWidget(tip)
        return box

    # ---- SeesawWindow._build_setpoint_box(self) ----------------------------------------------
    #      Target angle (-25..25) with quick buttons and Hold (G), the step test, ARM / KILL,
    #      and the Sequence box with presets.
    def _build_setpoint_box(self):
        holder = QtWidgets.QWidget()
        outer = QtWidgets.QVBoxLayout(holder)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(10)

        box = QtWidgets.QGroupBox("Target angle, hold && step test")
        g = QtWidgets.QGridLayout(box)
        self.sp_spin = QtWidgets.QDoubleSpinBox()
        self.sp_spin.setRange(-SP_LIMIT, SP_LIMIT)
        self.sp_spin.setDecimals(1)
        self.sp_spin.setSingleStep(1.0)
        self.sp_spin.setSuffix(" °")
        self.sp_spin.setKeyboardTracking(False)
        self.sp_spin.valueChanged.connect(self.on_setpoint_changed)
        g.addWidget(QtWidgets.QLabel("Target"), 0, 0)
        g.addWidget(self.sp_spin, 0, 1, 1, 2)
        hold = QtWidgets.QPushButton("Hold (G)")
        hold.setToolTip("PID on: the beam goes to the target and stays there (G).\n"
                        "Change the target while it holds and the beam follows (S). KILL stops it.")
        hold.clicked.connect(lambda: self.send_cmd("G"))
        g.addWidget(hold, 0, 3)
        quick = QtWidgets.QHBoxLayout()
        for val in (-20, -10, 0, 10, 20):
            b = QtWidgets.QPushButton(f"{val:+d}°" if val else "0°")
            b.setFixedWidth(52)
            b.setToolTip(f"Target {val:+d}° (sent at once; while holding, the beam goes there)")
            b.clicked.connect(lambda _=False, x=val: self.sp_spin.setValue(x))
            quick.addWidget(b)
        quick.addStretch(1)
        g.addLayout(quick, 1, 1, 1, 3)

        # (the drone tuner's roll / pitch hold boxes: not shown on the seesaw)
        self.hold_roll = QtWidgets.QDoubleSpinBox()
        self.hold_pitch = QtWidgets.QDoubleSpinBox()
        for sb in (self.hold_roll, self.hold_pitch):
            sb.setVisible(False)
            g.addWidget(sb, 9, 0)

        self.from_spin = QtWidgets.QDoubleSpinBox()
        self.from_spin.setRange(-SP_LIMIT, SP_LIMIT)
        self.from_spin.setDecimals(1)
        self.from_spin.setSuffix(" °")
        self.from_spin.setToolTip("The step test holds this angle 1 s, then jumps to the target")
        self.dur_spin = QtWidgets.QDoubleSpinBox()
        self.dur_spin.setRange(0.5, 20.0)
        self.dur_spin.setDecimals(1)
        self.dur_spin.setValue(3.0)
        self.dur_spin.setSuffix(" s")
        g.addWidget(QtWidgets.QLabel("Step from"), 2, 0)
        g.addWidget(self.from_spin, 2, 1)
        g.addWidget(QtWidgets.QLabel("record"), 2, 2, alignment=QtCore.Qt.AlignRight)
        g.addWidget(self.dur_spin, 2, 3)
        self.run_btn = QtWidgets.QPushButton("▶  Step test: from → target   (Ctrl+R)")
        self.run_btn.setObjectName("runbtn")
        self.run_btn.setMinimumHeight(36)
        self.run_btn.clicked.connect(self.start_run)
        g.addWidget(self.run_btn, 3, 0, 1, 4)
        self.arm_btn = QtWidgets.QPushButton("ARM")
        self.arm_btn.setMinimumHeight(32)
        self.arm_btn.clicked.connect(self.arm)
        g.addWidget(self.arm_btn, 4, 0, 1, 4)
        self.kill_btn = QtWidgets.QPushButton("KILL motors   (Esc)")
        self.kill_btn.setObjectName("killbtn")
        self.kill_btn.setMinimumHeight(36)
        self.kill_btn.clicked.connect(self.kill)
        g.addWidget(self.kill_btn, 5, 0, 1, 4)
        self.stream_cb = QtWidgets.QCheckBox("Stream live data (motors off)")
        self.stream_cb.setChecked(True)
        self.stream_cb.setToolTip("The seesaw sends nothing while its motors run (professor's rule);\n"
                                  "every run's full recording comes when it ends.")
        self.stream_cb.toggled.connect(self.on_stream_toggled)
        g.addWidget(self.stream_cb, 6, 0, 1, 4)
        g.setColumnStretch(1, 1)
        g.setColumnStretch(3, 1)
        outer.addWidget(box)

        seq = QtWidgets.QGroupBox("Sequence: several angles in one recorded run (Q)")
        sv = QtWidgets.QGridLayout(seq)
        self.seq_preset = QtWidgets.QComboBox()
        self.seq_preset.addItem("Presets…")
        for name, _a, _s in SEQ_PRESETS:
            self.seq_preset.addItem(name)
        self.seq_preset.currentIndexChanged.connect(self.on_seq_preset)
        sv.addWidget(self.seq_preset, 0, 0, 1, 4)
        sv.addWidget(QtWidgets.QLabel("Angles"), 1, 0)
        self.seq_edit = QtWidgets.QLineEdit("0, 15, -15, 10, 0")
        self.seq_edit.setToolTip(f"2 to {SEQ_MAX} angles, each from -{SP_LIMIT:g} to +{SP_LIMIT:g}°.\n"
                                 "It holds the first one 1 s, then goes to each next one.")
        self.seq_edit.textChanged.connect(self._update_seq_info)
        sv.addWidget(self.seq_edit, 1, 1, 1, 3)
        sv.addWidget(QtWidgets.QLabel("Each for"), 2, 0)
        self.seq_step = QtWidgets.QDoubleSpinBox()
        self.seq_step.setRange(0.5, 20.0)
        self.seq_step.setDecimals(1)
        self.seq_step.setValue(2.0)
        self.seq_step.setSuffix(" s")
        self.seq_step.valueChanged.connect(self._update_seq_info)
        sv.addWidget(self.seq_step, 2, 1)
        self.seq_info = QtWidgets.QLabel("")
        self.seq_info.setStyleSheet(f"color:{T.MUTED}; font-size:11px")
        sv.addWidget(self.seq_info, 2, 2, 1, 2)
        self.seq_btn = QtWidgets.QPushButton("▶  Run sequence")
        self.seq_btn.setMinimumHeight(34)
        self.seq_btn.clicked.connect(self.start_sequence)
        sv.addWidget(self.seq_btn, 3, 0, 1, 4)
        outer.addWidget(seq)
        self._update_seq_info()
        return holder

    # ---- SeesawWindow.on_seq_preset(self, idx) -----------------------------------------------
    #      A sequence preset was picked: fills in its angles and step time.
    def on_seq_preset(self, idx):
        if idx <= 0:
            return
        _name, angles, step = SEQ_PRESETS[idx - 1]
        self.seq_edit.setText(angles)
        self.seq_step.setValue(step)
        self.seq_preset.blockSignals(True)
        self.seq_preset.setCurrentIndex(0)
        self.seq_preset.blockSignals(False)

    # ---- SeesawWindow._seq_limit_s(self, steps) ----------------------------------------------
    #      Longest step time for a number of steps: 20 s of recording over USB, 15 s over
    #      Bluetooth.
    def _seq_limit_s(self, steps):
        most = 15.0 if isinstance(self.backend, T.BleBackend) else 20.0      # the PIC's recording limit
        return most / max(1, steps)

    # ---- SeesawWindow._update_seq_info(self, *_) ---------------------------------------------
    #      Shows how many steps and seconds the sequence records (or what is wrong with the
    #      angles).
    def _update_seq_info(self, *_):
        try:
            angles = parse_angles(self.seq_edit.text())
        except ValueError as ex:
            self.seq_info.setText(f"<span style='color:{T.WARNING}'>{ex}</span>")
            return
        steps = len(angles) - 1
        each = min(self.seq_step.value(), self._seq_limit_s(steps))
        note = f" (held to {each:.1f} s)" if each < self.seq_step.value() - 1e-9 else ""
        self.seq_info.setText(f"{steps} steps, {steps * each:.1f} s recorded{note}")

    # ---- SeesawWindow.start_sequence(self) ---------------------------------------------------
    #      Run sequence: checks the angles, sends the gains, then Q,ms,a1,a2,... (the demo
    #      simulates it).
    def start_sequence(self):
        try:
            angles = parse_angles(self.seq_edit.text())
        except ValueError as ex:
            QtWidgets.QMessageBox.warning(self, "Sequence", str(ex))
            return
        if self.backend is None or self.current_run is not None:
            return
        steps = len(angles) - 1
        ms = 1000.0 * min(self.seq_step.value(), self._seq_limit_s(steps))
        self.apply_gains()                          # always run with what the sliders show
        self.pending_meta = (self.g_kp.value(), self.g_ki.value(), self.g_kd.value(), angles[0], angles[1])
        if isinstance(self.backend, T.DemoBackend):
            self.backend.start_sequence(ms, angles)
        else:
            self.send_cmd(seq_command(ms, angles))
        self.tabs.setCurrentIndex(1)

    # ---- SeesawWindow._build_autotune_box(self) ----------------------------------------------
    #      The Auto-tune box: rule (soft / normal / firm), relay sizes d1 / d2, Run (AT), the
    #      results (Ku / Tu, lean offset, all three rules), Use soft / normal / firm (ATR), and
    #      the lean offset (F).
    def _build_autotune_box(self):
        # v2.0: the drone tuner's auto-tune box, for the beam (firmware 3.0 runs the drone's autotune.c)
        box = QtWidgets.QGroupBox("Auto-tune (the beam finds its own Kp, Ki, Kd)")
        v = QtWidgets.QVBoxLayout(box)
        g = QtWidgets.QGridLayout()
        g.addWidget(QtWidgets.QLabel("Rule"), 0, 0)
        self.at_rule = QtWidgets.QComboBox()
        self.at_rule.addItems(["1  soft", "2  normal", "3  firm"])
        self.at_rule.setCurrentIndex(1)
        self.at_rule.setToolTip("Soft: gentle, slower. Normal: the usual pick. Firm: faster, more overshoot.\n"
                                "The fine-tune afterwards takes the overshoot out either way.")
        g.addWidget(self.at_rule, 0, 1)
        g.addWidget(QtWidgets.QLabel("d1 (µs)"), 1, 0)
        self.at_d1 = QtWidgets.QDoubleSpinBox()
        self.at_d1.setRange(10, 150); self.at_d1.setDecimals(0); self.at_d1.setValue(40)
        self.at_d1.setToolTip("Stage 1 push (rate test): ± this many µs between the two arms. 40 = default.")
        g.addWidget(self.at_d1, 1, 1)
        g.addWidget(QtWidgets.QLabel("d2 (°/s)"), 1, 2)
        self.at_d2 = QtWidgets.QDoubleSpinBox()
        self.at_d2.setRange(5, 90); self.at_d2.setDecimals(0); self.at_d2.setValue(30)
        self.at_d2.setToolTip("Stage 2 (angle test): the beam is swung at ± this rate. 30 = default.")
        g.addWidget(self.at_d2, 1, 3)
        v.addLayout(g)
        self.at_btn = QtWidgets.QPushButton("▶  Run auto-tune (AT)")
        self.at_btn.setMinimumHeight(34)
        self.at_btn.clicked.connect(self.start_autotune)
        v.addWidget(self.at_btn)
        self.at_status = QtWidgets.QLabel("Connect, ARM, wait 2 s, then Run. Throttle T about 1500. The soft start "
                                          "spins both props up, the beam rocks around level ~15-25 s, then the motors "
                                          "stop and the new gains + lean offset are set (and shown on the sliders).")
        self.at_status.setWordWrap(True)
        v.addWidget(self.at_status)
        self.at_result = QtWidgets.QLabel("")
        self.at_result.setFont(self._mono(10))
        self.at_result.setWordWrap(True)
        v.addWidget(self.at_result)
        row = QtWidgets.QHBoxLayout()
        self.at_use = {}
        for r, name in ((1, "Use soft"), (2, "Use normal"), (3, "Use firm")):
            b = QtWidgets.QPushButton(name)
            b.setToolTip("Put this rule's gains from the last auto-tune on the seesaw (ATR)")
            b.clicked.connect(lambda _=False, r=r: self.at_use_rule(r))
            row.addWidget(b)
            self.at_use[r] = b
        v.addLayout(row)
        lean = QtWidgets.QGridLayout()
        lean.addWidget(QtWidgets.QLabel("Lean offset"), 0, 0)
        self.ff_roll = QtWidgets.QDoubleSpinBox()
        self.ff_roll.setRange(-200, 200)
        self.ff_roll.setDecimals(1)
        self.ff_roll.setSuffix(" µs")
        self.ff_roll.setToolTip("Added to the PID output: + helps the LEFT arm up. The auto-tune measures it.\n"
                                "By hand: if the beam always sags to the left, try +10; to the right, -10.")
        lean.addWidget(self.ff_roll, 0, 1)
        b = QtWidgets.QPushButton("Send (F)")
        b.clicked.connect(self.send_ff)
        lean.addWidget(b, 0, 2)
        self.ff_now = QtWidgets.QLabel("On the seesaw: —")
        self.ff_now.setFont(self._mono(10))
        lean.addWidget(self.ff_now, 1, 0, 1, 3)
        self.ff_pitch = QtWidgets.QDoubleSpinBox()          # the drone's pitch / yaw offsets: kept at 0, not shown
        self.ff_yaw = QtWidgets.QDoubleSpinBox()
        for sb in (self.ff_pitch, self.ff_yaw):
            sb.setRange(-200, 200)
            sb.setVisible(False)
            lean.addWidget(sb, 9, 0)
        v.addLayout(lean)
        return box

    # ---- SeesawWindow.start_autotune(self) ---------------------------------------------------
    #      Run auto-tune: sets the target to 0 first if it isn't (the beam rocks around it),
    #      then ATS,d1,d2 and AT,rule.
    def start_autotune(self):
        # the auto-tune rocks the beam around its target: on the seesaw that is level (0), well off the posts
        if isinstance(self.backend, (T.SerialBackend, T.BleBackend)) and not (self.at_running or self.ft_running) \
                and self.current_run is None and abs(self.sp_spin.value()) > 1e-9:
            self.sp_spin.setValue(0.0)                      # sends S,0.00
        super().start_autotune()

    # ---- SeesawWindow.send_ff(self) ----------------------------------------------------------
    #      Sends the lean offset: F,us,0,0 (the drone's pitch and yaw offsets stay 0).
    def send_ff(self):
        self.ff_pitch.setValue(0)
        self.ff_yaw.setValue(0)
        super().send_ff()

    # ---- SeesawWindow._show_at_result(self) --------------------------------------------------
    #      Shows the auto-tune's numbers as the drone tuner does, labelled BEAM.
    def _show_at_result(self):
        super()._show_at_result()
        self.at_result.setText(self.at_result.text().replace("ROLL: rate", "BEAM: rate"))

    # ---- SeesawWindow.on_at_event(self, kind, data) ------------------------------------------
    #      Auto-tune / FF replies as the drone tuner handles them, with seesaw wording (lean
    #      offset: + helps the left arm up).
    def on_at_event(self, kind, data):
        super().on_at_event(kind, data)
        if kind == "ff":
            self.ff_now.setText(f"On the seesaw: {data[0]:+.1f} µs  (+ helps the left arm up)")
        elif kind == "at_res":
            self.at_status.setText("Auto-tune done: the gains and the lean offset are on the seesaw and the sliders. "
                                   "Its recording is coming (Runs tab). Next: Fine-tune.")
        elif kind == "at_set":
            d1, d2, h1, h2, _r = data
            self.at_d1.setToolTip(f"Stage 1 push (rate test), µs. On the seesaw: d1 {d1:.0f}, band {h1:.1f} °/s")
            self.at_d2.setToolTip(f"Stage 2 (angle test), °/s. On the seesaw: d2 {d2:.0f}, band {h2:.2f} °")

    # ---- v2.0: the fine tuner (firmware 3.0 runs the drone's finetune.c on the beam) ----
    # ---- SeesawWindow._build_finetune_box(self) ----------------------------------------------
    #      The Fine-tune box: step (2-20 deg) and trials, Fine-tune (FT) and Stop (FTX), the
    #      trial lines, the result, target smoothing (SF) and the gravity pull (KG). The drone's
    #      yaw widgets exist but are hidden.
    def _build_finetune_box(self):
        box = QtWidgets.QGroupBox("Fine-tune (after the auto-tune: step trials until the beam sits on the target)")
        v = QtWidgets.QVBoxLayout(box)
        g = QtWidgets.QGridLayout()
        g.addWidget(QtWidgets.QLabel("Step (°)"), 0, 0)
        self.ft_amp = QtWidgets.QDoubleSpinBox()
        self.ft_amp.setRange(2, 20); self.ft_amp.setDecimals(0); self.ft_amp.setValue(10)
        self.ft_amp.setToolTip("2-20° (10 = default). Steps go target + step and target - step, so with\n"
                               "the target at 0 that is +10 / -10°. The seesaw keeps them inside ±25°.")
        g.addWidget(self.ft_amp, 0, 1)
        g.addWidget(QtWidgets.QLabel("Trials at most"), 0, 2)
        self.ft_trials = QtWidgets.QSpinBox()
        self.ft_trials.setRange(4, 40); self.ft_trials.setValue(16)
        self.ft_trials.setToolTip("16 = default (about 1-2 minutes). Plus 2 check trials at the end.")
        g.addWidget(self.ft_trials, 0, 3)
        v.addLayout(g)
        row = QtWidgets.QHBoxLayout()
        self.ft_btn = QtWidgets.QPushButton("▶  Fine-tune (FT)")
        self.ft_btn.setMinimumHeight(34)
        self.ft_btn.clicked.connect(self.start_finetune)
        row.addWidget(self.ft_btn, 2)
        b = QtWidgets.QPushButton("Stop (FTX)")
        b.setToolTip("Stops the fine-tune: motors off, the best gains so far stay on the seesaw")
        b.clicked.connect(lambda: self.send_cmd("FTX"))
        row.addWidget(b, 1)
        v.addLayout(row)
        self.ft_status = QtWidgets.QLabel("Run the auto-tune first (or set gains). ARM, wait 2 s, then Fine-tune. Each trial: "
                                          "still, then target +step, back, -step, back. One gain changes per trial and is "
                                          "kept only if two trials agree. The best gains stay even if you stop it.")
        self.ft_status.setWordWrap(True)
        v.addWidget(self.ft_status)
        self.ft_table = QtWidgets.QPlainTextEdit()
        self.ft_table.setReadOnly(True)
        self.ft_table.setFont(self._mono(9))
        self.ft_table.setMinimumHeight(140)
        self.ft_table.setLineWrapMode(QtWidgets.QPlainTextEdit.NoWrap)
        v.addWidget(self.ft_table)
        self.ft_result = QtWidgets.QLabel("")
        self.ft_result.setFont(self._mono(10))
        self.ft_result.setWordWrap(True)
        v.addWidget(self.ft_result)
        yg = QtWidgets.QGridLayout()
        yg.addWidget(QtWidgets.QLabel("Target smoothing"), 0, 0)
        self.sf_spin = QtWidgets.QDoubleSpinBox()
        self.sf_spin.setRange(0, 1); self.sf_spin.setDecimals(2); self.sf_spin.setSingleStep(0.02); self.sf_spin.setValue(0.12)
        self.sf_spin.setSuffix(" s")
        self.sf_spin.setToolTip("How long a new target takes to glide in (0.12 = default; 0 = raw steps).\n"
                                "The fine-tune tunes with this on: keep it at 0.12.")
        yg.addWidget(self.sf_spin, 0, 1)
        b = QtWidgets.QPushButton("Set (SF)")
        b.clicked.connect(lambda: self.send_cmd(f"SF,{self.sf_spin.value():.2f}"))
        yg.addWidget(b, 0, 2)
        self.kg_now = QtWidgets.QLabel("Gravity pull (KG): —")
        self.kg_now.setFont(self._mono(10))
        self.kg_now.setToolTip("The fine-tune measures how hard gravity pulls the beam back to level at an angle\n"
                               "(the center of mass is a little below the axle) and adds KG x sin(target).")
        yg.addWidget(self.kg_now, 1, 0, 1, 2)
        b = QtWidgets.QPushButton("Clear KG")
        b.clicked.connect(lambda: self.send_cmd("KG,0,0"))
        yg.addWidget(b, 1, 2)
        v.addLayout(yg)
        # the drone's yaw gains / target: not on the seesaw (kept so the drone code underneath works)
        self.ky = [QtWidgets.QDoubleSpinBox() for _ in range(3)]
        self.yaw_now = QtWidgets.QLabel()
        self.sy_spin = QtWidgets.QDoubleSpinBox()
        for wdg in self.ky + [self.yaw_now, self.sy_spin]:
            wdg.setVisible(False)
            yg.addWidget(wdg, 9, 0)
        return box

    # ---- SeesawWindow.start_finetune(self) ---------------------------------------------------
    #      Fine-tune: cuts the step so target +/- step stays inside +/-25 deg, then
    #      FT,step,trials.
    def start_finetune(self):
        room = SP_LIMIT - abs(self.sp_spin.value())         # steps stay inside +/-25 deg (the firmware cuts them too)
        if self.ft_amp.value() > room and room >= 2:
            self.ft_amp.setValue(int(room))
        super().start_finetune()

    # ---- SeesawWindow.ft_done_text(d) --------------------------------------------------------
    #      The fine-tune result as the drone tuner writes it, labelled BEAM, with bearing (not
    #      dowel) friction.
    @staticmethod
    def ft_done_text(d):
        s = T.MainWindow.ft_done_text(d)
        return s.replace("ROLL ", "BEAM ", 1).replace("dowel friction", "bearing friction")

    # ---- SeesawWindow.on_ft_event(self, kind, data) ------------------------------------------
    #      Fine-tune lines as the drone tuner handles them, with seesaw wording; KG is shown as
    #      the gravity pull.
    def on_ft_event(self, kind, data):
        super().on_ft_event(kind, data)
        if kind == "ft_done":
            self.ft_status.setText("Fine-tune done: the gains are on the seesaw and on the sliders. "
                                   "The last check trial is on its way (Runs tab)...")
        elif kind == "ft_warn":
            self.ft_result.setText(self.ft_result.text().replace("free the dowel", "free the axle (bearings)")
                                   .replace("fly the first time tethered with gains x 0.7", "check nothing rubs"))
        elif kind == "kg":
            self.kg_now.setText(f"Gravity pull (KG): {data[0]:+.1f} µs x sin(target)")

    # ---- SeesawWindow._build_motor_box(self) -------------------------------------------------
    #      Throttle T, soft start, manual left / right (M,l,r), Zero and Calibrate.
    def _build_motor_box(self):
        box = QtWidgets.QGroupBox("Motors: throttle, soft start, manual check")
        g = QtWidgets.QGridLayout(box)

        # ---- us_spin(tip) --------------------------------------------------------------------
        #      Makes a number box for a motor pulse in microseconds.
        def us_spin(tip):
            s = QtWidgets.QDoubleSpinBox()
            s.setRange(T.MOTOR_MIN, T.MOTOR_MAX)
            s.setDecimals(0)
            s.setSingleStep(10.0)
            s.setSuffix(" µs")
            s.setKeyboardTracking(False)
            s.setToolTip(tip)
            return s

        self.base_a = us_spin("Throttle T for both motors while the PID runs (B,T):\n"
                              "ESC 1 (left) = T + RC, ESC 2 (right) = T - RC")
        self.base_b = us_spin("")
        self.base_a.setValue(T.BASE_US)
        self.base_b.setValue(T.BASE_US)
        self.base_b.setVisible(False)
        b = QtWidgets.QPushButton("Send T")
        b.clicked.connect(self.send_base)
        self.ramp_spin = QtWidgets.QDoubleSpinBox()
        self.ramp_spin.setRange(25, 1000)
        self.ramp_spin.setDecimals(0)
        self.ramp_spin.setSingleStep(25)
        self.ramp_spin.setValue(100)
        self.ramp_spin.setSuffix(" µs/s")
        self.ramp_spin.setToolTip("Soft start: how fast the throttle climbs (U,rate). 100 = 1000 -> 1500 us in 5 s.")
        self.ramp_spin.valueChanged.connect(lambda v: self.send_cmd(f"U,{v:.0f}"))
        g.addWidget(QtWidgets.QLabel("Throttle T"), 0, 0)
        g.addWidget(self.base_a, 0, 1)
        g.addWidget(self.ramp_spin, 0, 2)
        g.addWidget(b, 0, 3)
        g.addWidget(self.base_b, 9, 0)

        g.addWidget(QtWidgets.QLabel("Left (ESC 1)"), 1, 1, alignment=QtCore.Qt.AlignCenter)
        g.addWidget(QtWidgets.QLabel("Right (ESC 2)"), 1, 2, alignment=QtCore.Qt.AlignCenter)
        self.man_a = us_spin("Left motor (ESC 1) in manual mode (PID off)")
        self.man_b = us_spin("Right motor (ESC 2) in manual mode (PID off)")
        self.man_a.setValue(T.MOTOR_MIN)
        self.man_b.setValue(T.MOTOR_MIN)
        b = QtWidgets.QPushButton("Run manual")
        b.setToolTip("PID off: each motor at its pulse (soft start). Sends M,left,right. KILL stops them.")
        b.clicked.connect(self.send_manual)
        g.addWidget(QtWidgets.QLabel("Manual"), 2, 0)
        g.addWidget(self.man_a, 2, 1)
        g.addWidget(self.man_b, 2, 2)
        g.addWidget(b, 2, 3)
        self.man_live_cb = QtWidgets.QCheckBox("Send manual values as I change them")
        self.man_a.valueChanged.connect(self.on_manual_changed)
        self.man_b.valueChanged.connect(self.on_manual_changed)
        g.addWidget(self.man_live_cb, 3, 0, 1, 4)

        row = QtWidgets.QHBoxLayout()
        b = QtWidgets.QPushButton("Zero angle (Z)")
        b.setToolTip("Hold the beam level, then click: that position becomes 0°.")
        b.clicked.connect(lambda: self.send_cmd("Z"))
        row.addWidget(b)
        b = QtWidgets.QPushButton("Calibrate (C)")
        b.setToolTip("Motors off, then 2 s calibration: hold the beam still and LEVEL.\n"
                     "Also clears an IMU error, so you don't have to reflash.")
        b.clicked.connect(lambda: self.send_cmd("C"))
        row.addWidget(b)
        g.addLayout(row, 4, 0, 1, 4)
        self.motor_now = QtWidgets.QLabel("Now:  left —   ·   right —")
        self.motor_now.setFont(self._mono(11))
        g.addWidget(self.motor_now, 5, 0, 1, 4)
        g.setColumnStretch(1, 1)
        g.setColumnStretch(2, 1)
        return box

    # ---- SeesawWindow._build_adjust_box(self) ------------------------------------------------
    #      Motor adjust: + / - for ESC 1 (left) and ESC 2 (right), Zero both.
    def _build_adjust_box(self):
        box = QtWidgets.QGroupBox("Motor adjust (live + / − each motor, works while running)")
        v = QtWidgets.QVBoxLayout(box)
        self.adj = [0, 0, 0, 0, 0]
        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel("Step:"))
        self.adj_step = QtWidgets.QComboBox()
        self.adj_step.addItems(["5", "10", "25"])
        self.adj_step.setCurrentText("10")
        row.addWidget(self.adj_step)
        row.addStretch(1)
        b = QtWidgets.QPushButton("Zero both")
        b.clicked.connect(self.zero_adjust)
        row.addWidget(b)
        v.addLayout(row)
        grid = QtWidgets.QVBoxLayout()                  # one row per motor
        self.adj_labels = [None] * 5
        for n in (1, 2):
            cell = QtWidgets.QHBoxLayout()
            minus = QtWidgets.QPushButton("−")
            plus = QtWidgets.QPushButton("+")
            for b in (minus, plus):
                b.setFixedWidth(36)
            minus.clicked.connect(lambda _=False, n=n: self.adjust_motor(n, -1))
            plus.clicked.connect(lambda _=False, n=n: self.adjust_motor(n, +1))
            lab = QtWidgets.QLabel()
            lab.setFont(self._mono(11))
            lab.setAlignment(QtCore.Qt.AlignCenter)
            self.adj_labels[n] = lab
            cell.addWidget(minus)
            cell.addWidget(lab, 1)
            cell.addWidget(plus)
            grid.addLayout(cell)
        for n in (3, 4):                                    # not on the seesaw
            self.adj_labels[n] = QtWidgets.QLabel()
        v.addLayout(grid)
        self.adj_now = QtWidgets.QLabel("On the seesaw: —")
        self.adj_now.setFont(self._mono(11))
        v.addWidget(self.adj_now)
        self._show_adjust()
        return box

    # ---- SeesawWindow._show_adjust(self) -----------------------------------------------------
    #      Writes each motor's +/- value.
    def _show_adjust(self):
        for n in (1, 2):
            self.adj_labels[n].setText(f"{self.ADJ_NAMES[n]}  {self.adj[n]:+d} µs")

    # ---- SeesawWindow.send_adjust(self) ------------------------------------------------------
    #      Shows and sends both motors' +/-: O,left,right.
    def send_adjust(self):
        self._show_adjust()
        if isinstance(self.backend, (T.SerialBackend, T.BleBackend)):
            self.send_cmd(f"O,{self.adj[1]},{self.adj[2]}")

    # ---- SeesawWindow.on_offsets(self, o) ----------------------------------------------------
    #      OFFS reply: shows the left / right +/- the seesaw is using.
    def on_offsets(self, o):
        self.adj = [0, self._clamp_adj(o[0]), self._clamp_adj(o[1]), 0, 0]
        self._show_adjust()
        self.adj_now.setText(f"On the seesaw: left {o[0]:+d}  right {o[1]:+d} µs")

    # ---- SeesawWindow._apply_axis_labels(self) -----------------------------------------------
    #      Graph and readout labels for the seesaw: Beam angle, ESC 1 (left).
    def _apply_axis_labels(self):
        for plot in (getattr(self, "ls", None), getattr(self, "rs", None)):
            if plot is not None:
                plot.angle.setLabel("left", "Beam angle (°)")
                plot.motor.setLabel("left", "ESC 1 left (µs)")
        self.axis_now_text = ("Beam angle", "Left ESC 1", "right")
        if hasattr(self, "read_names"):
            self.read_names["angle"].setText("Beam angle")
            self.read_names["motor"].setText("ESC 1 (left)")
        self.sp_spin.setToolTip(f"Beam angle to hold, -{SP_LIMIT:g} to +{SP_LIMIT:g}°. 0 = level, + = LEFT arm up.")

    # ---------------------------------------------------------- connection --
    # ---- SeesawWindow.connect_backend(self) --------------------------------------------------
    #      Connects like the drone tuner v11 (A,1, then asks KR, KP, KY, F, KG, SF, ATS; seesaw
    #      3.0 answers all), then updates the sequence info.
    def connect_backend(self):
        super().connect_backend()               # A,1, KR, KP, KY, F, KG, SF, ATS, B, U, O (firmware 3.0 answers all)
        self._update_seq_info()

    # ---- SeesawWindow._update_connect_ui(self) -----------------------------------------------
    #      Enables controls to match the connection, including Run sequence.
    def _update_connect_ui(self):
        super()._update_connect_ui()
        if hasattr(self, "seq_btn"):
            on = self.backend is not None
            self.seq_btn.setEnabled(on and self.current_run is None)

    # ---- SeesawWindow.send_cmd(self, text) ---------------------------------------------------
    #      Sends a command, but never A,2 / A,3 / A,4 or a pitch / yaw target (SP, SY): the
    #      seesaw has one axis.
    def send_cmd(self, text):
        # one axis: never switch the seesaw off the beam angle (A,1), and no pitch / yaw targets
        if text in ("A,2", "A,3", "A,4") or text.startswith(("SP,", "SY,")):
            return
        super().send_cmd(text)

    # ---- SeesawWindow.arm(self) --------------------------------------------------------------
    #      ARM button: confirms the base is held down, hands clear and the battery in reach (no
    #      relay), then sends ARM.
    def arm(self):
        if not isinstance(self.backend, (T.SerialBackend, T.BleBackend)):
            self.log("Connect to the seesaw before arming.")
            return
        answer = QtWidgets.QMessageBox.warning(
            self, "ARM",
            "ARM allows the motors to start. There is no relay: the battery powers the ESCs whenever it "
            "is plugged in.\n\nCheck: base weighted or tied down, hands and cables clear of both props, "
            "and the battery plug within reach.",
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No, QtWidgets.QMessageBox.No)
        if answer != QtWidgets.QMessageBox.Yes:
            return
        try:
            self.backend.arm()
            self.statusBar().showMessage("ARM sent — wait 2 seconds (ESC start-up), then Hold, step test, sequence, "
                                         "Auto-tune or Fine-tune.", 7000)
        except Exception as ex:
            self.log(f"arm send failed: {ex}")

    # ---- SeesawWindow.begin_run(self, kind, seq, step) ---------------------------------------
    #      A run started: as the drone tuner, and Run sequence waits until it ends.
    def begin_run(self, kind=0, seq=None, step=None):
        super().begin_run(kind, seq, step)
        self.seq_btn.setEnabled(False)

    # ---- SeesawWindow.finish_run(self) -------------------------------------------------------
    #      A run ended: as the drone tuner, with the seesaw's button texts back.
    def finish_run(self):
        super().finish_run()
        self.run_btn.setText("▶  Step test: from → target   (Ctrl+R)")
        self.seq_btn.setEnabled(self.backend is not None)


# ---- main() ----------------------------------------------------------------------------------
#      Program entry: starts the Qt app and opens the main window.
def main():
    T.pg.setConfigOptions(antialias=False, background=T.SURFACE, foreground=T.TEXT2)
    app = QtWidgets.QApplication(sys.argv)
    T.apply_theme(app)
    win = SeesawWindow()
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
