// =============================================================================================
//  ELC275 DRONE PROJECT  -  Ethan DiMeo
//  File    : tools/android_drone_tuner/v3.4_flight_2026-11-30_CURRENT/android_app/app/src/main/java/edu/dtcc/elc275/tuner/MainActivity.java
//  What    : Android Drone Tuner app 3.4 (the whole app is this one file), for Drone.X v3.8: everything in 3.3.2
//            plus throttle nudge buttons (T -10 / -5 / +5 / +10, each sends B at once) to hold a height in flight
//  Date    : 2026-11-30
//  Status  : APK built and signature-checked; tested on a PC against firmware 3.8's own output; not yet run
//            on a phone.
//  METHODS: onCreate(), onDestroy(), onClick(), clampAdj(), yawStep(), offsetCommand(),
//    motorCell(), showAdj(), sendAdj(), handleMessage(), armClicked(), kill(), sendGains(),
//    sendBase(), nudgeThrottle(), sendHold(), showAtRule(), atClicked(), showAtProgress(),
//    atStage(), atUse(), sendFf(), showAtResult(), atSummary(), trimNum(), powerUpGains(),
//    runTimes(), ftClicked(), showFtProgress(), ftRow(), short4(), ftSummary(), runSetpoint(),
//    restoreDone(), axisName(), showAxis(), runClicked(), connectClicked(),
//    onRequestPermissionsResult(), onScanResult(), onScanFailed(), found(), stopScan(),
//    onConnectionStateChange(), onServicesDiscovered(), onDescriptorWrite(),
//    onCharacteristicWrite(), onCharacteristicChanged(), disconnect(), send(), pump(), run(),
//    received(), handleLine(), showProgress(), finishRun(), motors4(), parseRy(), parseRd(),
//    metrics(), shareCsv(), updateButtons(), save(), addLog(), note(), clamp(), num(), dp(),
//    text(), button(), number(), labeled(), weight(), row(), card(), Plot(), addLive(),
//    setRun(), onDraw(), panel(), path(), fmt()
//  Every method below has a '// ---- name()' title line with what it does.

// =============================================================================
//  ELC275 Drone Tuner (Android)          Ethan DiMeo          app 3.4 / firmware 3.5 - 3.8
//
//  v3.3 (Nov 30), for firmware 3.5:
//    - YAW: a 4th axis button (A,4: yaw only, on the floor, throttle just under liftoff), yaw gains
//      (KY), yaw target (SY, + = nose left), yaw offset (FY). The live line shows the heading too.
//      The auto-tune works on Yaw (it uses the drone's own yaw relay sizes).
//    - "Fine-tune" card (FT): after the auto-tune, the drone polishes the gains itself with real
//      step trials (up and back, down and back). Every trial's line (FTT) appears in the card while
//      it runs; at the end the result (FTDONE), the new gains go into the boxes, and the last check
//      trial is drawn (setpoint up, back, down, back). FTWARN = the dowel is too sticky. Stop = FTX.
//    - Target smoothing (SF) and the dowel pull (KG, learned by the fine tuner, dowel only).
//    - A Both run with yaw on also sends the heading (RY lines): drawn as a third line, and the
//      four motors include YC (FL = T+PC+RC-YC, FR = T+PC-RC+YC, RL = T-PC+RC+YC, RR = T-PC-RC-YC).
//  3.3.1 (Nov 30, pm): the safety line fits firmware 3.6 too (the motor-power relay is back there).
//  3.3.2 (Nov 30, eve): the Yaw axis line says roll and pitch hold it level (firmware 3.7).
//  3.4 (Nov 30, eve): HEIGHT buttons under KILL for flying: T -10, T -5, T +5, T +10 send B with the
//      throttle box +/- that much (the box updates). The drone has no height sensor: T sets the
//      thrust, so above hover it climbs and below it sinks. Firmware 3.8 keeps the integrals running
//      through these changes (3.7 and older cleared them for a moment: a ~2 deg wobble per nudge).
//
//  v3.2 (Nov 29), for firmware 3.3:
//    - "Auto-tune" card: with the drone on the dowel the selected axis tunes itself (AT). Rule
//      soft / normal / firm, relay sizes d1 / d2 (ATS). While it runs this app only shows a timer
//      (the drone sends nothing while the motors run). Then: Ku / Tu / lean offset, the gains of
//      all three rules ("Use soft / normal / firm" = ATR), and the recording on the graph.
//      The new gains and lean offset go straight into the boxes and are saved here.
//    - Lean offsets (F): us added to RC / PC, the steady push that holds the drone level.
//    - On connect: the drone starts at its power-up defaults (Kp 1, Ki 0, Kd 0, offsets 0,
//      throttle 1500). If it reports those, this phone sends its saved values back; if it reports
//      anything else (an auto-tune from PuTTY, say), the boxes take the drone's values instead.
//    - No relay any more: KILL stops the motors, only unplugging the battery cuts their power.
//
//  v3.1 (Nov 25): "Motor adjust" card: + / - for each motor (FL, FR, RL, RR) while flying,
//  step 5 / 10 / 25 us, and turn CW / turn CCW buttons for a yaw spin (diagonal pairs, so roll
//  and pitch stay balanced). Sends O,fl,fr,rl,rr; the drone answers OFFS,... The values are
//  saved on the phone and sent again on every connect (the drone starts at 0 at power-up).
//
//  v3.0 (Nov 25): firmware 3.0 runs TWO PIDs (professor's notes): roll (left pair vs right
//  pair) and pitch (front pair vs back pair). Tune one axis at a time (A,1 roll, A,2 pitch,
//  the other correction is 0), then both together (A,3, all four motors different).
//  Roll and pitch have their own gains (KR / KP). One throttle T for all four motors (B,T),
//  soft-start speed (U), and "Hold" (SR / SP) for the demo: roll 5, pitch 10, then both.
//
//  What it does:
//    - connects to the Adafruit Bluefruit LE SPI Friend on the drone (BLE, Nordic UART)
//    - ARM / KILL, with a heartbeat "H" every 100 ms while armed
//      (the drone cuts motor power if it hears no H for 500 ms, so closing the app,
//       walking out of range or the phone dying all stop the motors)
//    - sends the PID gains (K), base pulses (B), zero (Z), calibrate (C), hold (G)
//    - starts a step test (R). The drone records every 4 ms sample into arrays, sends
//      NOTHING while the motors run (professor's rule), stops the motors at the end,
//      then sends the arrays here. This app draws them and works out the step numbers.
//
//  Nothing is invented here: every number on screen came from the drone.
//  The only math done on the phone:
//    one axis:  + side = T + u,  - side = T - u   (roll: left / right pair, pitch: front / back)
//    both:      FL = T + PC + RC   FR = T + PC - RC   RL = T - PC + RC   RR = T - PC - RC
//    (same mixer as control.c, floor 1100 us, ceiling 2000 us; the drone also applies the
//     per-motor trims after this), and the step-response numbers at the bottom.
//
//  Bluetooth facts (why the data takes a while):
//    BLE packets carry 20 bytes of text. The Bluefruit gets about 100-300 bytes/s through
//    to the phone, so one sample (~8 bytes) every 4 ms (= 2000 bytes/s) can't be sent live.
//    That is why the drone stores the run first and sends it after.
// =============================================================================
package edu.dtcc.elc275.tuner;

import android.Manifest;
import android.app.Activity;
import android.bluetooth.BluetoothAdapter;
import android.bluetooth.BluetoothDevice;
import android.bluetooth.BluetoothGatt;
import android.bluetooth.BluetoothGattCallback;
import android.bluetooth.BluetoothGattCharacteristic;
import android.bluetooth.BluetoothGattDescriptor;
import android.bluetooth.BluetoothGattService;
import android.bluetooth.BluetoothManager;
import android.bluetooth.BluetoothProfile;
import android.bluetooth.le.BluetoothLeScanner;
import android.bluetooth.le.ScanCallback;
import android.bluetooth.le.ScanRecord;
import android.bluetooth.le.ScanResult;
import android.bluetooth.le.ScanSettings;
import android.content.Context;
import android.content.Intent;
import android.content.SharedPreferences;
import android.content.pm.PackageManager;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.DashPathEffect;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.os.ParcelUuid;
import android.os.SystemClock;
import android.text.InputType;
import android.view.Gravity;
import android.view.View;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import java.nio.charset.StandardCharsets;
import java.util.ArrayDeque;
import java.util.Locale;
import java.util.UUID;

public class MainActivity extends Activity implements View.OnClickListener, Handler.Callback {

    // ---- Nordic UART service (the Bluefruit's "BLE UART") ----
    static final UUID NUS    = UUID.fromString("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
    static final UUID NUS_TX = UUID.fromString("6E400002-B5A3-F393-E0A9-E50E24DCCA9E"); // phone writes commands here
    static final UUID NUS_RX = UUID.fromString("6E400003-B5A3-F393-E0A9-E50E24DCCA9E"); // drone's text arrives here
    static final UUID CCCD   = UUID.fromString("00002902-0000-1000-8000-00805f9b34fb"); // turns notifications on

    static final int HEARTBEAT_MS = 100;    // drone times out after 500 ms with no H
    static final int PHONE_MAX_MS = 15000;  // longest step test the drone accepts from the phone (tuner.c)
    static final float PULSE_IDLE = 1100f, PULSE_MAX = 2000f;   // same limits as control.c

    // ---- colors (same as the PC tuner) ----
    static final int BG = 0xff232322, CARD = 0xff1a1a19, INPUT = 0xff2d2d2b, BORDER = 0xff3a3a37;
    static final int TEXT = 0xfff0efec, TEXT2 = 0xffc3c2b7, MUTED = 0xff8a8980;
    static final int BLUE = 0xff3987e5, ORANGE = 0xffd95926, GREEN = 0xff199e70, YELLOW = 0xfffab219;
    static final int RED = 0xffd03b3b;

    // Bluetooth events arrive on a background thread. Each one is passed to the screen's
    // thread as a message (handleMessage below), so only one thread ever touches the state.
    final Handler ui = new Handler(Looper.getMainLooper(), this);
    static final int MSG_FOUND = 1, MSG_SCAN_FAILED = 2, MSG_SCAN_TIMEOUT = 3, MSG_LOST = 4,
                     MSG_READY = 5, MSG_WRITTEN = 6, MSG_DATA = 7, MSG_PUMP = 8;

    // ---- Bluetooth state ----
    BluetoothLeScanner scanner;
    BluetoothGatt gatt;
    BluetoothGattCharacteristic txChar;
    boolean scanning, connected, armed, writing;
    long writeStarted;
    final ArrayDeque<byte[]> writes = new ArrayDeque<>();      // BLE allows one write at a time: queue the rest
    final StringBuilder rx = new StringBuilder();

    // ---- step-test data from the drone ----
    float[] runAngle, runU;                 // one axis: angle and its correction (RC or PC)
    float[] runRoll, runPitch, runRc, runPc;    // BOTH: all four per sample
    int runAxis = 2;                        // 1 roll, 2 pitch, 3 both (RUN_BEGIN field 10)
    int axis = 2;                           // what the drone says is selected (AXIS reply)
    int runTotal, runPre, runGot;
    float runFrom, runTo, runBf, runBb;
    String runGains = "";
    boolean receiving;
    long recvStart;
    int recvBytes;

    // ---- views ----
    TextView yawText, gainsYawInUse, ftProgress, ftTable, ftResult, smoothInUse, kgInUse, thrNow;
    EditText kypIn, kyiIn, kydIn, ffYawIn, holdYawIn, ftAmpIn, ftTrialsIn, smoothIn;
    Button ftBtn, ftStopBtn;
    boolean ftRunning, ftAdopting, runHasYaw;
    int ftAxis = 1, ftTrials;
    long ftStart;
    final ArrayDeque<String> ftRows = new ArrayDeque<>();
    String ftDone = "";
    float[] runYaw, runYc;                  // BOTH with yaw: heading and YC per point (RY lines)
    float kgRoll = 0, kgPitch = 0;          // dowel pull the drone reported (saved, sent back on connect)
    TextView linkText, stateText, pitchText, rollText, gainsInUse, gainsRollInUse, baseInUse, spInUse,
             axisText, progressText, metricsText, logText;
    Button connectBtn, armBtn, killBtn, runBtn, shareBtn;
    final Button[] axisBtn = new Button[5];
    EditText kpIn, kiIn, kdIn, krpIn, kriIn, krdIn, fromIn, toIn, msIn, thrIn, rampIn, holdRollIn, holdPitchIn;
    String thrUse = "--", rampUse = "--";
    // live +/- per motor (us), [1]=FL [2]=FR [3]=RL [4]=RR; same limit as the firmware
    static final int ADJ_MAX = 200;
    final int[] adj = new int[5];
    int adjStep = 10;
    final TextView[] adjText = new TextView[5];
    final Button[] stepBtn = new Button[3];
    static final int[] STEPS = {5, 10, 25};
    TextView adjInUse;
    // ---- auto-tune and lean offsets (v3.2, firmware 3.3) ----
    EditText atD1In, atD2In, ffRollIn, ffPitchIn;
    final Button[] atRuleBtn = new Button[4], atUseBtn = new Button[4];
    Button atBtn;
    TextView atProgress, atResult, atSet, ffInUse;
    int atRule = 2, atApplied = 0;
    boolean atRunning, adoptGains;
    long atStart;
    final String[][] atGains = new String[4][];     // ATG lines: [rule] = {kp, ki, kd}
    String atRes = "";
    int restoreLeft;                                // just connected: replies still to compare with the saved values
    int runDec = 1, runKind = 0;                    // RUN_BEGIN fields 14, 15: samples per point, 0 step / 1 auto-tune
    float throttleUse = 1500, rampUseVal = 100;
    Plot plot;
    final ArrayDeque<String> log = new ArrayDeque<>();

    // =========================================================================
    //  Screen
    // =========================================================================
    // ---- onCreate() -------------------------------------------------------------------------
    //      Builds the screen (motor adjust, live angles and heading, axis buttons incl. Yaw,
    //      Auto-tune and Fine-tune cards, step test, roll / pitch / yaw gains, lean offsets,
    //      dowel pull, throttle, hold angles incl. yaw and smoothing, graph, log) and restores
    //      the saved settings.
    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);   // kill switch stays visible
        getWindow().setStatusBarColor(BG);
        SharedPreferences p = getPreferences(MODE_PRIVATE);

        LinearLayout col = new LinearLayout(this);
        col.setOrientation(LinearLayout.VERTICAL);
        col.setPadding(dp(14), dp(12), dp(14), dp(24));
        col.setBackgroundColor(BG);

        // title + connection
        TextView title = text("ELC275 Drone Tuner 3.4", 22, TEXT);
        title.setTypeface(Typeface.DEFAULT_BOLD);
        connectBtn = button("Connect", INPUT, "connect");
        col.addView(row(weight(title, 1), connectBtn));
        linkText = text("Not connected", 14, MUTED);
        col.addView(linkText);

        // ARM + KILL
        armBtn = button("ARM", GREEN, "arm");
        killBtn = button("KILL", RED, "kill");
        killBtn.setTextSize(26);
        armBtn.setTextSize(20);
        LinearLayout big = row(weight(armBtn, 1), weight(killBtn, 2));
        big.getLayoutParams().height = dp(84);
        killBtn.getLayoutParams().height = dp(84);
        armBtn.getLayoutParams().height = dp(84);
        col.addView(big);
        col.addView(text("KILL stops the motors. Firmware 3.6: the relay opens too (motor power cut). "
                + "Firmware 3.3 - 3.5 (no relay): only unplugging the battery cuts their power.",
                13, ORANGE));
        // 3.4: height = throttle nudges while flying (no height sensor: T sets thrust, not height)
        col.addView(row(weight(button("T −10", INPUT, "tn-10"), 1), weight(button("T −5", INPUT, "tn-5"), 1),
                        weight(button("T +5", INPUT, "tn5"), 1), weight(button("T +10", INPUT, "tn10"), 1)));
        thrNow = text("throttle T: --  (above hover it climbs, below it sinks: nudge to hold a height)", 13, MUTED);
        col.addView(thrNow);

        // live state
        stateText = text("DISARMED", 16, TEXT2);
        stateText.setTypeface(Typeface.DEFAULT_BOLD);
        pitchText = text("pitch  --", 26, TEXT);
        rollText = text("roll  --", 16, TEXT2);
        col.addView(stateText);
        yawText = text("heading  --", 16, TEXT2);
        col.addView(row(weight(pitchText, 1), rollText));
        col.addView(yawText);

        // live +/- per motor (v3.1), near KILL because it is used while the drone runs
        LinearLayout ma = card(col, "Motor adjust  (live, + / - each motor; works while flying)");
        for (int n = 1; n <= 4; n++) adj[n] = clampAdj(p.getInt("adj" + n, 0));
        adjStep = p.getInt("adjstep", 10);
        for (int i = 0; i < 3; i++) stepBtn[i] = button(STEPS[i] + " us", INPUT, "step:" + STEPS[i]);
        TextView stepLabel = text("step", 14, TEXT2);
        ma.addView(row(stepLabel, weight(stepBtn[0], 1), weight(stepBtn[1], 1), weight(stepBtn[2], 1)));
        ma.addView(row(weight(motorCell(1, "FL  ESC1"), 1), weight(motorCell(2, "FR  ESC2"), 1)));   // laid out like the drone,
        ma.addView(row(weight(motorCell(3, "RL  ESC3"), 1), weight(motorCell(4, "RR  ESC4"), 1)));   // front at the top
        ma.addView(row(weight(button("↺ turn CCW", INPUT, "yaw:ccw"), 1),
                       weight(button("↻ turn CW", INPUT, "yaw:cw"), 1),
                       weight(button("Zero all", INPUT, "adj0"), 1)));
        ma.addView(text("Spinning counterclockwise (seen from above)? Press ↻ turn CW: FL and RR up, FR and RL down "
                + "(they spin the other way). Roll and pitch stay balanced. Worse? Use ↺.", 13, MUTED));
        adjInUse = text("on the drone: --", 14, TEXT2);
        ma.addView(adjInUse);
        showAdj();

        // graph
        plot = new Plot(this);
        col.addView(plot, new LinearLayout.LayoutParams(-1, dp(300)));

        // axis (professor: one axis at a time, the other correction 0, then both)
        LinearLayout ax = card(col, "Axis being tuned  (change it with the motors off)");
        axisBtn[1] = button("Roll", INPUT, ">A,1");
        axisBtn[2] = button("Pitch", INPUT, ">A,2");
        axisBtn[3] = button("All 3", INPUT, ">A,3");
        axisBtn[4] = button("Yaw", INPUT, ">A,4");
        ax.addView(row(weight(axisBtn[1], 1), weight(axisBtn[2], 1), weight(axisBtn[4], 1), weight(axisBtn[3], 1)));
        axisText = text("selected on the drone: --", 14, TEXT2);
        ax.addView(axisText);

        // auto-tune (firmware 3.3): the selected axis tunes itself on the dowel
        LinearLayout at = card(col, "Auto-tune  (Roll / Pitch on the dowel, Yaw on the floor: the selected axis tunes itself)");
        atRule = Math.max(1, Math.min(3, p.getInt("atrule", 2)));
        for (int i = 1; i <= 3; i++) atRuleBtn[i] = button(i == 1 ? "Soft" : i == 2 ? "Normal" : "Firm", INPUT, "atrule:" + i);
        at.addView(row(weight(atRuleBtn[1], 1), weight(atRuleBtn[2], 1), weight(atRuleBtn[3], 1)));
        atD1In = number("d1 us", p.getString("atd1", "40"));
        atD2In = number("d2 deg/s", p.getString("atd2", "30"));
        at.addView(row(labeled("rate push d1 (us)", atD1In), labeled("angle rate d2 (deg/s)", atD2In)));
        atSet = text("on the drone: --", 13, MUTED);
        at.addView(atSet);
        atBtn = button("Run auto-tune (AT)", BLUE, "at");
        at.addView(atBtn);
        atProgress = text("", 14, YELLOW);
        at.addView(atProgress);
        atResult = text("", 14, TEXT);
        atResult.setTypeface(Typeface.MONOSPACE);
        at.addView(atResult);
        for (int i = 1; i <= 3; i++) atUseBtn[i] = button("Use " + (i == 1 ? "soft" : i == 2 ? "normal" : "firm"), INPUT, "atuse:" + i);
        at.addView(row(weight(atUseBtn[1], 1), weight(atUseBtn[2], 1), weight(atUseBtn[3], 1)));
        at.addView(text("Needs Roll, Pitch or Yaw selected, ARM, and throttle T just under liftoff. At the end the motors stop and "
                + "the new gains + lean offset are already on the drone (and in the boxes below). Then fine-tune it (FT). "
                + "Yaw uses the drone's own relay sizes (d1 150 us), not the two boxes.", 13, MUTED));

        // fine tuner (firmware 3.5): polishes the selected axis' gains with real step trials
        LinearLayout ft = card(col, "Fine-tune  (after the auto-tune: step trials up and back until it sits on the target)");
        ftAmpIn = number("deg", p.getString("ftamp", "10"));
        ftTrialsIn = number("trials", p.getString("fttrials", "16"));
        ft.addView(row(labeled("step (deg; yaw: 45)", ftAmpIn), labeled("trials at most", ftTrialsIn)));
        ftBtn = button("Fine-tune (FT)", BLUE, "ft");
        ftStopBtn = button("Stop (FTX)", INPUT, "ftx");
        ft.addView(row(weight(ftBtn, 2), weight(ftStopBtn, 1)));
        ftProgress = text("", 14, YELLOW);
        ft.addView(ftProgress);
        ftTable = text("", 12, TEXT2);
        ftTable.setTypeface(Typeface.MONOSPACE);
        ft.addView(ftTable);
        ftResult = text("", 14, TEXT);
        ftResult.setTypeface(Typeface.MONOSPACE);
        ft.addView(ftResult);
        ft.addView(text("Each trial: wait until still, then target +step, back, -step, back (2 s each; yaw 3 s). One gain "
                + "changes per trial and is kept only if two trials agree it's better. Ends when overshoot <= 2 %, "
                + "inside +/-2 % by 1.5 s and steady error <= 1 % twice in a row, or at the trial limit. The best gains "
                + "stay on the drone even if you stop it. 16 trials take about 3 minutes (yaw 4).", 13, MUTED));
        showAtRule();

        // step test
        LinearLayout step = card(col, "Step test  (the selected axis holds 'from' 0.2 s, then steps to 'to'; Both: roll and pitch)");
        fromIn = number("from deg", p.getString("from", "0"));
        toIn = number("to deg", p.getString("to", "10"));
        msIn = number("record ms", p.getString("ms", "3000"));
        step.addView(row(labeled("from (deg)", fromIn), labeled("to (deg)", toIn), labeled("record (ms)", msIn)));
        runBtn = button("Run step test", BLUE, "run");
        shareBtn = button("Share CSV", INPUT, "share");
        shareBtn.setEnabled(false);
        step.addView(row(weight(runBtn, 2), weight(shareBtn, 1)));
        progressText = text("", 14, YELLOW);
        metricsText = text("", 14, TEXT);
        metricsText.setTypeface(Typeface.MONOSPACE);
        step.addView(progressText);
        step.addView(metricsText);

        // gains
        LinearLayout gains = card(col, "PID gains  (u = Kp e + Ki ∫e dt + Kd de/dt,  u in us)");
        krpIn = number("Kp", p.getString("kp_r", "1.0"));
        kriIn = number("Ki", p.getString("ki_r", "0.0"));
        krdIn = number("Kd", p.getString("kd_r", "0.0"));
        gains.addView(text("Roll  (RC: left pair +, right pair -)", 14, TEXT2));
        gains.addView(row(labeled("Kp", krpIn), labeled("Ki", kriIn), labeled("Kd", krdIn)));
        kpIn = number("Kp", p.getString("kp", "1.0"));
        kiIn = number("Ki", p.getString("ki", "0.0"));
        kdIn = number("Kd", p.getString("kd", "0.0"));
        gains.addView(text("Pitch  (PC: front pair +, back pair -)", 14, TEXT2));
        gains.addView(row(labeled("Kp", kpIn), labeled("Ki", kiIn), labeled("Kd", kdIn)));
        kypIn = number("Kp", p.getString("kp_y", "0.0"));
        kyiIn = number("Ki", p.getString("ki_y", "0.0"));
        kydIn = number("Kd", p.getString("kd_y", "0.0"));
        gains.addView(text("Yaw  (YC: FR + RL (CW props) +, FL + RR (CCW) -; 0 = yaw off)", 14, TEXT2));
        gains.addView(row(labeled("Kp", kypIn), labeled("Ki", kyiIn), labeled("Kd", kydIn)));
        gains.addView(button("Send all gain sets (KR, KP, KY)", INPUT, "gains"));
        gainsRollInUse = text("roll in use on the drone: --", 14, TEXT2);
        gainsInUse = text("pitch in use on the drone: --", 14, TEXT2);
        gainsYawInUse = text("yaw in use on the drone: --", 14, TEXT2);
        gains.addView(gainsRollInUse);
        gains.addView(gainsInUse);
        gains.addView(gainsYawInUse);
        ffRollIn = number("roll us", p.getString("ff_r", "0"));
        ffPitchIn = number("pitch us", p.getString("ff_p", "0"));
        ffYawIn = number("yaw us", p.getString("ff_y", "0"));
        gains.addView(text("Lean offset  (us added to RC / PC / YC: the push that holds it level; the tuners measure it)", 14, TEXT2));
        gains.addView(row(labeled("roll (us)", ffRollIn), labeled("pitch (us)", ffPitchIn), labeled("yaw (us)", ffYawIn)));
        gains.addView(button("Send lean offsets (F)", INPUT, "ff"));
        ffInUse = text("lean offsets on the drone: --", 14, TEXT2);
        gains.addView(ffInUse);
        kgRoll = p.getFloat("kg_r", 0f); kgPitch = p.getFloat("kg_p", 0f);
        kgInUse = text("dowel pull on the drone: --", 14, TEXT2);
        gains.addView(kgInUse);
        gains.addView(row(weight(text("Dowel pull (KG): learned by the fine tuner, used only with Roll or Pitch selected (on the dowel).",
                13, MUTED), 2), weight(button("Clear (KG,0,0)", INPUT, "kg0"), 1)));

        // motors
        LinearLayout mot = card(col, "Motors  (FL ESC1, FR ESC2, RL ESC3, RR ESC4; one throttle T)");
        thrIn = number("T us", p.getString("thr", "1500"));
        rampIn = number("us/s", p.getString("ramp", "100"));
        mot.addView(row(labeled("throttle T (us, just above liftoff)", thrIn), labeled("soft start (us/s)", rampIn)));
        mot.addView(button("Set throttle + soft start (B, U)", INPUT, "base"));
        baseInUse = text("in use on the drone: --", 14, TEXT2);
        mot.addView(baseInUse);
        mot.addView(row(
                weight(button("Zero (Z)", INPUT, ">Z"), 1),
                weight(button("Calibrate (C)", INPUT, ">C"), 1)));
        mot.addView(row(
                weight(button("PID hold (G)", INPUT, ">G"), 1),
                weight(button("Status", INPUT, ">STATUS"), 1)));

        // hold an angle (professor's demo: roll 5, pitch 10, then both)
        LinearLayout hold = card(col, "Hold angle  (demo: Roll 5, Pitch 10, then Both)");
        holdRollIn = number("roll deg", p.getString("hr", "0"));
        holdPitchIn = number("pitch deg", p.getString("hp", "0"));
        holdYawIn = number("yaw deg", p.getString("hy", "0"));
        hold.addView(row(labeled("roll (deg)", holdRollIn), labeled("pitch (deg)", holdPitchIn), labeled("yaw (deg, + = nose left)", holdYawIn)));
        hold.addView(button("Set targets (SR, SP, SY)", INPUT, "hold"));
        spInUse = text("targets on the drone: --", 14, TEXT2);
        hold.addView(spInUse);
        hold.addView(text("Then PID hold (G). Only the selected axis is controlled (All 3: roll, pitch and yaw). "
                + "Yaw 0 = the heading the motors started at.", 13, MUTED));
        smoothIn = number("s", p.getString("smooth", "0.12"));
        hold.addView(row(labeled("target smoothing (s, 0 = raw steps)", smoothIn), button("Set (SF)", INPUT, "smooth")));
        smoothInUse = text("smoothing on the drone: --", 14, TEXT2);
        hold.addView(smoothInUse);

        // messages from the drone
        LinearLayout msgs = card(col, "Messages from the drone");
        logText = text("", 13, TEXT2);
        logText.setTypeface(Typeface.MONOSPACE);
        msgs.addView(logText);

        ScrollView sv = new ScrollView(this);
        sv.setBackgroundColor(BG);
        sv.addView(col);
        setContentView(sv);
        updateButtons();
        ui.postDelayed(heartbeat, HEARTBEAT_MS);
    }

    // ---- onDestroy() ------------------------------------------------------------------------
    //      App closing: KILL if armed, stop scanning and close the Bluetooth link.
    @Override
    protected void onDestroy() {
        if (armed) kill();                  // and the drone times out anyway once H stops
        ui.removeCallbacksAndMessages(null);
        stopScan();
        if (gatt != null) { gatt.disconnect(); gatt.close(); }
        super.onDestroy();
    }

    // =========================================================================
    //  Buttons (each button's tag says what it does; ">X" = just send X)
    // =========================================================================
    // ---- onClick() --------------------------------------------------------------------------
    //      Runs a button: connect, ARM, KILL, run, share, gains, throttle, hold, auto-tune,
    //      rule, use rule, lean offsets, fine-tune, stop fine-tune, clear dowel pull,
    //      smoothing, motor - / +, turn CW / CCW, zero all, step size, or a raw command.
    @Override
    public void onClick(View v) {
        String a = (String) v.getTag();
        if (a.startsWith(">")) send(a.substring(1));
        else if (a.equals("connect")) connectClicked();
        else if (a.equals("arm")) armClicked();
        else if (a.equals("kill")) kill();
        else if (a.equals("run")) runClicked();
        else if (a.equals("share")) shareCsv();
        else if (a.equals("gains")) sendGains();
        else if (a.equals("base")) sendBase();
        else if (a.startsWith("tn")) nudgeThrottle(Integer.parseInt(a.substring(2)));
        else if (a.equals("hold")) sendHold();
        else if (a.equals("at")) atClicked();
        else if (a.startsWith("atrule:")) { atRule = a.charAt(7) - '0'; showAtRule(); save(); }
        else if (a.startsWith("atuse:")) atUse(a.charAt(6) - '0');
        else if (a.equals("ff")) sendFf();
        else if (a.equals("ft")) ftClicked();
        else if (a.equals("ftx")) send("FTX");
        else if (a.equals("kg0")) send("KG,0,0");
        else if (a.equals("smooth")) {
            float t = num(smoothIn);
            if (Float.isNaN(t)) note("Smoothing must be a number"); else { send(String.format(Locale.US, "SF,%.2f", t)); save(); }
        }
        else if (a.startsWith("adj:")) {            // adj:n:+ or adj:n:-
            int n = a.charAt(4) - '0';
            adj[n] = clampAdj(adj[n] + (a.endsWith("+") ? adjStep : -adjStep));
            sendAdj();
        }
        else if (a.startsWith("yaw:")) {            // diagonal pairs: FL + RR against FR + RL
            yawStep(adj, a.equals("yaw:cw") ? adjStep : -adjStep);
            sendAdj();
        }
        else if (a.equals("adj0")) { for (int n = 1; n <= 4; n++) adj[n] = 0; sendAdj(); }
        else if (a.startsWith("step:")) { adjStep = Integer.parseInt(a.substring(5)); showAdj(); save(); }
    }

    // ---- live +/- per motor ----
    // ---- clampAdj() -------------------------------------------------------------------------
    //      Holds a motor +/- inside +/-200 us (the firmware's limit).
    static int clampAdj(int v) { return Math.max(-ADJ_MAX, Math.min(ADJ_MAX, v)); }

    // Turn CW (d > 0) or CCW (d < 0): FL and RR (props spinning CCW) up, FR and RL (CW) down.
    // Left pair (FL+RL) and front pair (FL+FR) keep the same sum, so roll and pitch don't change.
    // ---- yawStep() --------------------------------------------------------------------------
    //      Turn CW (d > 0) or CCW (d < 0): FL and RR up, FR and RL down; the left pair and
    //      front pair sums stay the same.
    static void yawStep(int[] a, int d) {
        a[1] = clampAdj(a[1] + d); a[4] = clampAdj(a[4] + d);
        a[2] = clampAdj(a[2] - d); a[3] = clampAdj(a[3] - d);
    }

    // ---- offsetCommand() --------------------------------------------------------------------
    //      Builds O,fl,fr,rl,rr from the four values (always the whole set).
    static String offsetCommand(int[] a) {
        return String.format(Locale.US, "O,%d,%d,%d,%d", a[1], a[2], a[3], a[4]);
    }

    // One motor's box: its name and value, with - and + under it
    // ---- motorCell() ------------------------------------------------------------------------
    //      One motor's box in the motor adjust card: its name and value, with - and + under it.
    LinearLayout motorCell(int n, String name) {
        LinearLayout c = new LinearLayout(this);
        c.setOrientation(LinearLayout.VERTICAL);
        adjText[n] = text(name, 15, TEXT);
        adjText[n].setGravity(Gravity.CENTER);
        c.addView(adjText[n]);
        c.addView(row(weight(button("-", INPUT, "adj:" + n + ":-"), 1), weight(button("+", INPUT, "adj:" + n + ":+"), 1)));
        return c;
    }

    // ---- showAdj() --------------------------------------------------------------------------
    //      Writes each motor's +/- value and highlights the chosen step.
    void showAdj() {
        String[] names = {"", "FL  ESC1", "FR  ESC2", "RL  ESC3", "RR  ESC4"};
        for (int n = 1; n <= 4; n++) adjText[n].setText(String.format(Locale.US, "%s   %+d us", names[n], adj[n]));
        for (int i = 0; i < 3; i++) {
            GradientDrawable d = new GradientDrawable();
            d.setColor(STEPS[i] == adjStep ? BLUE : INPUT);
            d.setCornerRadius(dp(8));
            if (STEPS[i] != adjStep) d.setStroke(dp(1), BORDER);
            stepBtn[i].setBackground(d);
        }
    }

    // Always the whole set (absolute values), so a lost or repeated tap can't add up wrong
    // ---- sendAdj() --------------------------------------------------------------------------
    //      Shows, saves and sends the whole motor adjust set (O,fl,fr,rl,rr).
    void sendAdj() {
        showAdj();
        save();
        send(offsetCommand(adj));
    }

    // Messages from the Bluetooth thread, handled here on the screen's thread
    // ---- handleMessage() --------------------------------------------------------------------
    //      Runs Bluetooth events on the UI thread; when the link is ready, ASKS for the axis,
    //      gains (KR, KP, KY), offsets, dowel pull, smoothing, throttle, soft start and
    //      auto-tune settings, and sends this phone's motor adjust.
    @Override
    public boolean handleMessage(android.os.Message m) {
        switch (m.what) {
            case MSG_FOUND:
                Object[] o = (Object[]) m.obj;
                found((BluetoothDevice) o[0], (String) o[1]);
                break;
            case MSG_SCAN_FAILED:
                scanning = false;
                linkText.setText("Scan failed (" + m.arg1 + ")");
                updateButtons();
                break;
            case MSG_SCAN_TIMEOUT:
                if (scanning) {
                    stopScan();
                    linkText.setText("No Bluefruit found. Is the drone powered?");
                    updateButtons();
                }
                break;
            case MSG_LOST:
                disconnect((String) m.obj);
                break;
            case MSG_READY:
                connected = true;
                linkText.setText("Connected to the drone");
                linkText.setTextColor(GREEN);
                updateButtons();
                send("STATUS");
                send("A");                  // alone = report: axis, gains, throttle, soft start, offsets
                restoreLeft = 7;            // AR, AP, AY, FF, KG, BASE, RAMP: each is compared with the saved value
                send("KR");
                send("KP");
                send("KY");
                send("KG");
                send("SF");
                send("F");
                send("B");
                send("U");
                send("ATS");
                sendAdj();                  // the drone starts at 0: give it this phone's motor adjust
                break;
            case MSG_WRITTEN:
                writing = false;
                pump();
                break;
            case MSG_DATA:
                received((byte[]) m.obj);
                break;
            case MSG_PUMP:
                pump();
                break;
        }
        return true;
    }

    // ---- armClicked() -----------------------------------------------------------------------
    //      ARM button: sends ARM and starts the heartbeat (the drone answers ARMED or ARM
    //      refused).
    void armClicked() {
        if (!connected) { note("Connect first"); return; }
        send("ARM");
        armed = true;               // start the heartbeat now; the drone answers ARMED or DISARMED,ARM refused
        updateButtons();
    }

    // ---- kill() -----------------------------------------------------------------------------
    //      KILL: drops queued writes, sends X twice, stops the heartbeat and the auto-tune /
    //      fine-tune timers.
    void kill() {
        writes.clear();             // drop anything waiting: X goes out next
        if (atRunning) { atRunning = false; atProgress.setText("KILL sent - auto-tune stopped"); }
        if (ftRunning) { ftRunning = false; ftProgress.setText("KILL sent - fine-tune stopped (the best gains so far stay)"); }
        armed = false;              // stop the heartbeat too (the drone also cuts power after 500 ms without H)
        send("X");
        send("X");
        stateText.setText("KILL sent");
        stateText.setTextColor(RED);
        updateButtons();
    }

    // ---- sendGains() ------------------------------------------------------------------------
    //      Sends all three gain sets: KR, KP and (if they are numbers) KY.
    void sendGains() {
        float rp = num(krpIn), ri = num(kriIn), rd = num(krdIn);
        float kp = num(kpIn), ki = num(kiIn), kd = num(kdIn);
        if (Float.isNaN(kp) || Float.isNaN(ki) || Float.isNaN(kd)
                || Float.isNaN(rp) || Float.isNaN(ri) || Float.isNaN(rd)) { note("Gains must be numbers"); return; }
        send(String.format(Locale.US, "KR,%.4f,%.4f,%.4f", rp, ri, rd));
        send(String.format(Locale.US, "KP,%.4f,%.4f,%.4f", kp, ki, kd));
        float yp = num(kypIn), yi = num(kyiIn), yd = num(kydIn);
        if (!Float.isNaN(yp) && !Float.isNaN(yi) && !Float.isNaN(yd))
            send(String.format(Locale.US, "KY,%.4f,%.4f,%.4f", yp, yi, yd));
        save();
    }

    // ---- sendBase() -------------------------------------------------------------------------
    //      Sends the throttle and the soft-start rate: B,T and U,rate.
    void sendBase() {
        float t = num(thrIn), r = num(rampIn);
        if (Float.isNaN(t) || Float.isNaN(r)) { note("Throttle and soft start must be numbers"); return; }
        send(String.format(Locale.US, "B,%d", Math.round(t)));
        send(String.format(Locale.US, "U,%d", Math.round(r)));
        save();
    }

    // 3.4: T -10 / -5 / +5 / +10 while flying. Uses the throttle box (so you see the number), sends B only.
    // ---- nudgeThrottle() --------------------------------------------------------------------
    //      T -10 / -5 / +5 / +10 buttons (app 3.4): changes the throttle box by d us (kept in
    //      1000..2000), sends B at once and saves it, so a height can be held in flight.
    void nudgeThrottle(int d) {
        if (!connected) { note("Connect first"); return; }
        float t = num(thrIn);
        if (Float.isNaN(t)) { note("Throttle must be a number"); return; }
        t = Math.max(1000, Math.min(2000, t + d));
        thrIn.setText(String.valueOf(Math.round(t)));
        send(String.format(Locale.US, "B,%d", Math.round(t)));
        save();
    }

    // ---- sendHold() -------------------------------------------------------------------------
    //      Sends the hold targets: SR, SP and SY.
    void sendHold() {
        float r = num(holdRollIn), pch = num(holdPitchIn);
        if (Float.isNaN(r) || Float.isNaN(pch)) { note("Targets must be numbers"); return; }
        send(String.format(Locale.US, "SR,%.1f", r));
        send(String.format(Locale.US, "SP,%.1f", pch));
        float y = num(holdYawIn);
        if (!Float.isNaN(y)) send(String.format(Locale.US, "SY,%.1f", y));
        save();
    }

    // ---- auto-tune (firmware 3.3) ----
    // ---- showAtRule() -----------------------------------------------------------------------
    //      Highlights the chosen auto-tune rule (soft / normal / firm).
    void showAtRule() {
        for (int i = 1; i <= 3; i++) {
            GradientDrawable d = new GradientDrawable();
            d.setColor(i == atRule ? BLUE : INPUT);
            d.setCornerRadius(dp(8));
            if (i != atRule) d.setStroke(dp(1), BORDER);
            atRuleBtn[i].setBackground(d);
        }
    }

    // ---- atClicked() ------------------------------------------------------------------------
    //      Run auto-tune: needs Roll, Pitch or Yaw; sends ATS (not for yaw: the drone keeps its
    //      own relay sizes) and AT,rule, starts the timer.
    void atClicked() {
        if (!connected || !armed) { note("Connect and ARM first"); return; }
        if (axis != 1 && axis != 2 && axis != 4) { note("Auto-tune needs Roll or Pitch (on the dowel) or Yaw (on the floor)"); return; }
        if (receiving || atRunning || ftRunning) { note("Busy: wait for the last run"); return; }
        float d1 = num(atD1In), d2 = num(atD2In);
        if (Float.isNaN(d1) || Float.isNaN(d2)) { note("d1 and d2 must be numbers"); return; }
        if (axis != 4) send(String.format(Locale.US, "ATS,%d,%d", Math.round(d1), Math.round(d2)));   // yaw: the drone's own sizes
        send("AT," + atRule);
        atRunning = true;
        atStart = SystemClock.uptimeMillis();
        atRes = "";
        atApplied = 0;
        for (int i = 1; i <= 3; i++) atGains[i] = null;
        atResult.setText("");
        atResult.setTextColor(TEXT);
        showAtProgress();
        save();
        updateButtons();
    }

    // every 100 ms while it runs (the drone sends nothing then): time and roughly which stage
    // ---- showAtProgress() -------------------------------------------------------------------
    //      Shows how long the auto-tune has run and which stage it should be in.
    void showAtProgress() {
        float s = (SystemClock.uptimeMillis() - atStart) / 1000f;
        atProgress.setText(String.format(Locale.US, "Auto-tune running %.0f s - %s. KILL any time; no data until it ends.",
                s, atStage(s, throttleUse, rampUseVal)));
    }

    // what the drone should be doing s seconds after AT (same timing as autotune.c)
    // ---- atStage() --------------------------------------------------------------------------
    //      What the drone should be doing s seconds after AT (soft start, noise check, stage 1,
    //      stage 2), same timing as autotune.c.
    static String atStage(float s, float throttle, float ramp) {
        float soft = Math.max(0, (throttle - 1000) / Math.max(ramp, 1));
        if (s < soft) return String.format(Locale.US, "soft start to %.0f us (%.0f s)", throttle, soft);
        if (s < soft + 1.5f) return "at the throttle: measuring the gyro noise";
        if (s < soft + 4.5f) return "stage 1: fast buzz (rate test, about +/-1 deg)";
        return "stage 2: slow rocking (angle test, about +/-3 deg)";
    }

    // ---- atUse() ----------------------------------------------------------------------------
    //      Use soft / normal / firm: sends ATR,rule (the AR / AP / AY and FF replies go into
    //      the boxes).
    void atUse(int r) {
        if (!connected) { note("Connect first"); return; }
        if (atGains[r] == null) { note("Run an auto-tune first"); return; }
        adoptGains = true;          // the AR / AP and FF replies go into the boxes
        send("ATR," + r);
    }

    // ---- sendFf() ---------------------------------------------------------------------------
    //      Sends the lean offsets: F,roll,pitch,yaw.
    void sendFf() {
        float r = num(ffRollIn), pch = num(ffPitchIn), y = num(ffYawIn);
        if (Float.isNaN(r) || Float.isNaN(pch)) { note("Offsets must be numbers"); return; }
        if (Float.isNaN(y)) y = 0;
        send(String.format(Locale.US, "F,%.1f,%.1f,%.1f", r, pch, y));
        save();
    }

    // ---- showAtResult() ---------------------------------------------------------------------
    //      Writes the auto-tune summary and the gains of the three rules (marking the one in
    //      use).
    void showAtResult() {
        StringBuilder b = new StringBuilder(atRes);
        String[] names = {"", "soft  ", "normal", "firm  "};
        for (int r = 1; r <= 3; r++) {
            if (atGains[r] == null) continue;
            if (b.length() > 0) b.append('\n');
            b.append(String.format(Locale.US, "%s  Kp %s  Ki %s  Kd %s%s", names[r], trimNum(atGains[r][0]),
                    trimNum(atGains[r][1]), trimNum(atGains[r][2]), r == atApplied ? "  <- in use" : ""));
        }
        atResult.setText(b.toString());
    }

    // ATRES,axis,rule,Ku1,Tu1,a1,Ku2,Tu2,a2,bias,chatter  ->  the lines shown in the card
    // ---- atSummary() ------------------------------------------------------------------------
    //      Turns an ATRES line into the card's text: axis (ROLL, PITCH or YAW), rule, Ku1 / Tu1
    //      / swing, Ku2 / Tu2 / swing, lean offset.
    static String atSummary(String[] f) {
        int ax = Integer.parseInt(f[1]);
        return String.format(Locale.US, "%s, rule %s\nrate:  Ku1 %s us per deg/s  Tu1 %s s  swing %s deg/s\n"
                        + "angle: Ku2 %s 1/s  Tu2 %s s  swing %s deg\nlean offset %s us",
                ax == 1 ? "ROLL" : ax == 4 ? "YAW" : "PITCH", f[2], trimNum(f[3]), trimNum(f[4]), trimNum(f[5]),
                trimNum(f[6]), trimNum(f[7]), trimNum(f[8]), trimNum(f[9]));
    }

    // "+4.0480" -> "4.048"   (numbers from the drone, for the boxes)
    // ---- trimNum() --------------------------------------------------------------------------
    //      Number text for the boxes: '+4.0480' -> '4.048'.
    static String trimNum(String s) {
        try { return new java.math.BigDecimal(s.trim()).stripTrailingZeros().toPlainString(); }
        catch (NumberFormatException e) { return s.trim(); }
    }

    // the drone's power-up values: gains 1 / 0 / 0, offsets 0, throttle 1500, soft start 100
    // ---- powerUpGains() ---------------------------------------------------------------------
    //      1 if the gains are the power-up defaults (1, 0, 0): only then does the phone send
    //      its saved ones on connect.
    static boolean powerUpGains(String kp, String ki, String kd) {
        return Math.abs(Float.parseFloat(kp) - 1f) < 1e-4 && Math.abs(Float.parseFloat(ki)) < 1e-4 && Math.abs(Float.parseFloat(kd)) < 1e-4;
    }

    // seconds of every recorded point (t = 0 at the step; an auto-tune has no pre-step part)
    // ---- runTimes() -------------------------------------------------------------------------
    //      Time of every recorded point: (k - pre) x 4 ms x dec (an auto-tune sends every 4th
    //      sample, a fine-tune check every 3rd).
    static float[] runTimes(int total, int pre, int dec) {
        float[] t = new float[total];
        for (int k = 0; k < total; k++) t[k] = (k - pre) * 0.004f * dec;
        return t;
    }

    // ---- fine tuner (firmware 3.5) ----
    // ---- ftClicked() ------------------------------------------------------------------------
    //      Fine-tune: needs Roll, Pitch or Yaw ARMed; keeps the step in range (yaw 45), sends
    //      FT,step,trials, clears the card and starts the timer.
    void ftClicked() {
        if (!connected || !armed) { note("Connect and ARM first"); return; }
        if (axis != 1 && axis != 2 && axis != 4) { note("Fine-tune needs Roll or Pitch (on the dowel) or Yaw (on the floor)"); return; }
        if (receiving || atRunning || ftRunning) { note("Busy: wait for the last run"); return; }
        float amp = num(ftAmpIn), n = num(ftTrialsIn);
        if (Float.isNaN(amp) || Float.isNaN(n)) { note("Step and trials must be numbers"); return; }
        if (axis == 4 && amp < 10) { amp = 45; ftAmpIn.setText("45"); }        // yaw steps are bigger
        if (axis != 4 && amp > 20) { amp = 10; ftAmpIn.setText("10"); }
        send(String.format(Locale.US, "FT,%.0f,%d", amp, Math.round(n)));
        ftRunning = true;
        ftAxis = axis;
        ftStart = SystemClock.uptimeMillis();
        ftTrials = 0;
        ftRows.clear();
        ftDone = "";
        ftTable.setText("");
        ftResult.setText("");
        ftResult.setTextColor(TEXT);
        showFtProgress();
        save();
        updateButtons();
    }

    // ---- showFtProgress() -------------------------------------------------------------------
    //      Every 100 ms while it runs: seconds and trials done.
    void showFtProgress() {
        float s = (SystemClock.uptimeMillis() - ftStart) / 1000f;
        ftProgress.setText(String.format(Locale.US, "Fine-tune running %.0f s, %d trial%s done. KILL or Stop any time; "
                + "the graph comes at the end.", s, ftTrials, ftTrials == 1 ? "" : "s"));
    }

    // FTT,trial,kind,kp,ki,kd,os%,settle_s,err%,hold%,cost,what  ->  one row of the card's table
    // ---- ftRow() ----------------------------------------------------------------------------
    //      One FTT line as a table row: trial, kind, gains, overshoot, settle, steady error,
    //      what it did.
    static String ftRow(String[] f) {
        String what = f.length > 11 ? f[11] : "";
        for (int i = 12; i < f.length; i++) what += "," + f[i];
        return String.format(Locale.US, "%2s %s Kp %-6s Ki %-6s Kd %-6s os %4s%% ts %4s err %4s%%  %s",
                f[1], f[2], short4(f[3]), short4(f[4]), short4(f[5]), trimNum(f[6]), trimNum(f[7]), trimNum(f[8]), what);
    }

    // "+12.4152" -> "12.42"  (4 significant-ish digits for the table)
    // ---- short4() ---------------------------------------------------------------------------
    //      A gain shortened for the table (about 4 digits).
    static String short4(String s) {
        try {
            float v = Float.parseFloat(s);
            float a = Math.abs(v);
            return a >= 100 ? String.format(Locale.US, "%.0f", v) : a >= 10 ? String.format(Locale.US, "%.1f", v)
                    : a >= 1 ? String.format(Locale.US, "%.2f", v) : String.format(Locale.US, "%.3f", v);
        } catch (NumberFormatException e) { return s; }
    }

    // FTDONE,axis,pass,kp,ki,kd,os%,ts,err%,hold%,os_spread%,ts_spread,lean,trials,kept[,friction]  ->  the card's result
    // ---- ftSummary() ------------------------------------------------------------------------
    //      The FTDONE result in words: axis, passed or best found, gains, the check trials'
    //      numbers and spread, steady error, hold band, lean, trials, kept, and the dowel
    //      friction.
    static String ftSummary(String[] f) {
        int ax = Integer.parseInt(f[1]);
        String s = String.format(Locale.US, "%s %s: Kp %s  Ki %s  Kd %s\n"
                        + "check trials: overshoot %s %% (spread %s), inside +/-2 %% after %s s (spread %s)\n"
                        + "steady error %s %%, hold band +/-%s %%, lean %s us, %s trials, %s kept",
                ax == 1 ? "ROLL" : ax == 4 ? "YAW" : "PITCH", f[2].equals("1") ? "PASSED" : "done (best it found)",
                trimNum(f[3]), trimNum(f[4]), trimNum(f[5]), trimNum(f[6]), trimNum(f[10]), trimNum(f[7]), trimNum(f[11]),
                trimNum(f[8]), trimNum(f[9]), trimNum(f[12]), f[13], f[14]);
        if (f.length >= 16 && ax != 4) s += "\ndowel friction about " + trimNum(f[15]) + " us" + (Float.parseFloat(f[15]) > 3f ? " (HIGH)" : " (low: fine)");
        return s;
    }

    // The setpoint of a fine-tune check trial: from for 'pre' points, then +step, back, -step, back
    // (4 equal parts). Any other recording: from, then to.
    // ---- runSetpoint() ----------------------------------------------------------------------
    //      The target of every recorded point: from, then to; a fine-tune check: +step, back,
    //      -step, back in 4 equal parts.
    static float[] runSetpoint(int total, int pre, float from, float to, int kind) {
        float[] sp = new float[total];
        int w = Math.max(1, (total - pre) / 4);
        for (int k = 0; k < total; k++) {
            if (k < pre) sp[k] = from;
            else if (kind != 2) sp[k] = to;
            else {
                int part = Math.min(3, (k - pre) / w);
                sp[k] = part == 0 ? to : part == 2 ? from - (to - from) : from;
            }
        }
        return sp;
    }

    // ---- restoreDone() ----------------------------------------------------------------------
    //      One of the connect-time replies has been compared with the saved values.
    void restoreDone() { if (restoreLeft > 0) restoreLeft--; }

    // ---- axisName() -------------------------------------------------------------------------
    //      roll, pitch, both or yaw for axis 1-4.
    static String axisName(int n) { return n == 1 ? "roll" : n == 3 ? "both" : n == 4 ? "yaw" : "pitch"; }

    // ---- showAxis() -------------------------------------------------------------------------
    //      Highlights the axis the drone reports (Roll, Pitch, Yaw or All 3), says what it
    //      means, and keeps the fine-tune step in range for it.
    void showAxis(int n) {
        axis = n;
        for (int i = 1; i <= 4; i++) {
            GradientDrawable d = new GradientDrawable();
            d.setColor(i == n ? BLUE : INPUT);
            d.setCornerRadius(dp(8));
            if (i != n) d.setStroke(dp(1), BORDER);
            axisBtn[i].setBackground(d);
        }
        axisText.setText("selected on the drone: " + (n == 1 ? "ROLL only (pitch correction 0)"
                : n == 2 ? "PITCH only (roll correction 0)" : n == 4 ? "YAW only (on the floor; firmware 3.7: roll and pitch hold it level)"
                : "ALL 3: roll + pitch + yaw (yaw only if its gains aren't 0)"));
        if (n == 4 && !Float.isNaN(num(ftAmpIn)) && num(ftAmpIn) < 10) ftAmpIn.setText("45");
        if (n != 4 && !Float.isNaN(num(ftAmpIn)) && num(ftAmpIn) > 20) ftAmpIn.setText("10");
        pitchText.setTextSize(n == 1 ? 16 : 26);
        rollText.setTextSize(n == 1 ? 26 : 16);
    }

    // ---- runClicked() -----------------------------------------------------------------------
    //      RUN button: sends all gain sets (KR, KP, KY), then R,from,to,ms for the selected
    //      axis (15 s at most); the drone waits until it is calm, records the run and sends it
    //      after.
    void runClicked() {
        float from = num(fromIn), to = num(toIn), ms = num(msIn);
        if (Float.isNaN(from) || Float.isNaN(to) || Float.isNaN(ms)) { note("Step test needs numbers"); return; }
        if (ms > PHONE_MAX_MS) { ms = PHONE_MAX_MS; msIn.setText(String.valueOf(PHONE_MAX_MS)); }
        if (receiving) { note("Still receiving the last run"); return; }
        sendGains();                // run with the gains on screen
        send(String.format(Locale.US, "R,%.1f,%.1f,%d", from, to, Math.round(ms)));
        progressText.setText("Motors running - the drone sends nothing until the run ends");
        metricsText.setText("");
        save();
    }

    // =========================================================================
    //  Bluetooth: find, connect, send, receive
    // =========================================================================
    // ---- connectClicked() -------------------------------------------------------------------
    //      Connect button: asks for Bluetooth permission if needed, then scans for the
    //      Bluefruit.
    void connectClicked() {
        if (connected || gatt != null || scanning) { disconnect("Disconnected"); return; }
        String[] perms = Build.VERSION.SDK_INT >= 31
                ? new String[]{Manifest.permission.BLUETOOTH_SCAN, Manifest.permission.BLUETOOTH_CONNECT}
                : new String[]{Manifest.permission.ACCESS_FINE_LOCATION};
        for (String s : perms) {
            if (checkSelfPermission(s) != PackageManager.PERMISSION_GRANTED) {
                requestPermissions(perms, 1);   // tap Connect again after allowing
                return;
            }
        }
        BluetoothManager bm = (BluetoothManager) getSystemService(Context.BLUETOOTH_SERVICE);
        BluetoothAdapter ad = bm == null ? null : bm.getAdapter();
        if (ad == null || !ad.isEnabled()) { linkText.setText("Turn Bluetooth on, then tap Connect"); return; }
        scanner = ad.getBluetoothLeScanner();
        if (scanner == null) { linkText.setText("Bluetooth is starting, try again"); return; }
        ScanSettings set = new ScanSettings.Builder().setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY).build();
        scanner.startScan(null, set, scanCb);
        scanning = true;
        linkText.setText("Searching for the Bluefruit... (location must be on for Android 11 and older)");
        ui.sendEmptyMessageDelayed(MSG_SCAN_TIMEOUT, 10000);
        updateButtons();
    }

    // ---- onRequestPermissionsResult() -------------------------------------------------------
    //      Bluetooth permission answered: scan if it was granted.
    @Override   // the user answered the permission prompt: carry on connecting if allowed
    public void onRequestPermissionsResult(int code, String[] perms, int[] results) {
        for (int r : results) {
            if (r != PackageManager.PERMISSION_GRANTED) {
                linkText.setText("Bluetooth permission is needed to find the drone");
                return;
            }
        }
        if (results.length > 0) connectClicked();
    }

    final ScanCallback scanCb = new ScanCallback() {
        // ---- onScanResult() -----------------------------------------------------------------
        //      A BLE device was seen: pick it if it advertises the Nordic UART service or is
        //      named Bluefruit.
        @Override
        public void onScanResult(int type, ScanResult r) {
            ScanRecord rec = r.getScanRecord();
            String name = rec == null ? null : rec.getDeviceName();
            boolean uart = rec != null && rec.getServiceUuids() != null
                    && rec.getServiceUuids().contains(new ParcelUuid(NUS));
            boolean named = name != null && name.toLowerCase(Locale.US).contains("bluefruit");
            if (uart || named) {
                BluetoothDevice dev = r.getDevice();
                String shown = name == null ? dev.getAddress() : name;
                ui.obtainMessage(MSG_FOUND, new Object[]{dev, shown}).sendToTarget();
            }
        }
        // ---- onScanFailed() -----------------------------------------------------------------
        //      The BLE scan failed: report it.
        @Override
        public void onScanFailed(int code) { ui.obtainMessage(MSG_SCAN_FAILED, code, 0).sendToTarget(); }
    };

    // ---- found() ----------------------------------------------------------------------------
    //      Bluefruit found: stop scanning and connect to it.
    void found(BluetoothDevice dev, String name) {
        if (!scanning) return;
        stopScan();
        ui.removeMessages(MSG_SCAN_TIMEOUT);
        linkText.setText("Connecting to " + name + "...");
        gatt = dev.connectGatt(this, false, gattCb, BluetoothDevice.TRANSPORT_LE);
    }

    // ---- stopScan() -------------------------------------------------------------------------
    //      Stops the BLE scan.
    void stopScan() {
        if (scanning && scanner != null) {
            try { scanner.stopScan(scanCb); } catch (Exception ignored) { }
        }
        scanning = false;
    }

    final BluetoothGattCallback gattCb = new BluetoothGattCallback() {
        // ---- onConnectionStateChange() ------------------------------------------------------
        //      Connected: discover services. Disconnected: report it.
        @Override
        public void onConnectionStateChange(BluetoothGatt g, int status, int state) {
            if (state == BluetoothProfile.STATE_CONNECTED) g.discoverServices();
            else if (state == BluetoothProfile.STATE_DISCONNECTED) ui.obtainMessage(MSG_LOST, "Link lost - the drone turns its motors off by itself").sendToTarget();
        }
        // ---- onServicesDiscovered() ---------------------------------------------------------
        //      Finds the Nordic UART service and turns on notifications for its TX
        //      characteristic.
        @Override
        public void onServicesDiscovered(BluetoothGatt g, int status) {
            BluetoothGattService s = g.getService(NUS);
            if (s == null) { ui.obtainMessage(MSG_LOST, "That device has no BLE UART").sendToTarget(); return; }
            BluetoothGattCharacteristic in = s.getCharacteristic(NUS_RX);
            txChar = s.getCharacteristic(NUS_TX);
            g.setCharacteristicNotification(in, true);              // drone -> phone text
            BluetoothGattDescriptor d = in.getDescriptor(CCCD);
            d.setValue(BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE);
            g.writeDescriptor(d);
        }
        // ---- onDescriptorWrite() ------------------------------------------------------------
        //      Notifications are on: the link is ready.
        @Override
        public void onDescriptorWrite(BluetoothGatt g, BluetoothGattDescriptor d, int status) {
            ui.sendEmptyMessage(MSG_READY);
        }
        // ---- onCharacteristicWrite() --------------------------------------------------------
        //      One 20-byte write finished: send the next piece.
        @Override
        public void onCharacteristicWrite(BluetoothGatt g, BluetoothGattCharacteristic c, int status) {
            ui.sendEmptyMessage(MSG_WRITTEN);
        }
        // ---- onCharacteristicChanged() ------------------------------------------------------
        //      Bytes arrived from the drone: pass them to received().
        @Override   // Android 12 and older
        public void onCharacteristicChanged(BluetoothGatt g, BluetoothGattCharacteristic c) {
            ui.obtainMessage(MSG_DATA, c.getValue().clone()).sendToTarget();
        }
        // ---- onCharacteristicChanged() ------------------------------------------------------
        //      Bytes arrived from the drone: pass them to received().
        @Override   // Android 13 and newer
        public void onCharacteristicChanged(BluetoothGatt g, BluetoothGattCharacteristic c, byte[] value) {
            ui.obtainMessage(MSG_DATA, value.clone()).sendToTarget();
        }
    };

    // ---- disconnect() -----------------------------------------------------------------------
    //      Closes the BLE link and shows why (a run or an auto-tune in progress is dropped).
    void disconnect(String why) {
        stopScan();
        if (gatt != null) { gatt.disconnect(); gatt.close(); gatt = null; }
        connected = false;
        armed = false;
        writing = false;
        writes.clear();
        if (receiving) { receiving = false; progressText.setText("Link lost - the drone drops the run data"); }
        if (atRunning) { atRunning = false; atProgress.setText("Link lost - the drone stopped the auto-tune"); }
        linkText.setText(why);
        linkText.setTextColor(MUTED);
        stateText.setText("DISARMED");
        stateText.setTextColor(TEXT2);
        updateButtons();
    }

    // one command = one line. BLE writes carry at most 20 bytes, so long lines go in pieces.
    // ---- send() -----------------------------------------------------------------------------
    //      Queues a command line for the drone (sent in 20-byte pieces).
    void send(String cmd) {
        if (!connected) return;
        byte[] all = (cmd + "\n").getBytes(StandardCharsets.US_ASCII);
        for (int i = 0; i < all.length; i += 20) {
            byte[] part = new byte[Math.min(20, all.length - i)];
            System.arraycopy(all, i, part, 0, part.length);
            writes.add(part);
        }
        if (!cmd.equals("H")) addLog("> " + cmd);
        pump();
    }

    // ---- pump() -----------------------------------------------------------------------------
    //      Sends the next queued 20-byte piece if no write is in progress.
    void pump() {
        if (!connected || writing || writes.isEmpty() || txChar == null) return;
        byte[] b = writes.peek();
        txChar.setWriteType(BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT);
        txChar.setValue(b);
        if (gatt.writeCharacteristic(txChar)) {
            writes.poll();
            writing = true;
            writeStarted = SystemClock.uptimeMillis();
        } else {
            ui.sendEmptyMessageDelayed(MSG_PUMP, 20);   // Bluetooth stack busy: try again in 20 ms
        }
    }

    // H every 100 ms while armed. The drone counts H only from the link that armed it.
    final Runnable heartbeat = new Runnable() {
        // ---- run() --------------------------------------------------------------------------
        //      Heartbeat timer: sends H every 100 ms while armed.
        @Override
        public void run() {
            if (writing && SystemClock.uptimeMillis() - writeStarted > 1000) { writing = false; pump(); }  // lost callback
            if (connected && armed && writes.size() < 3) send("H");
            if (atRunning) showAtProgress();
            if (ftRunning) showFtProgress();
            ui.postDelayed(this, HEARTBEAT_MS);
        }
    };

    // ---- received() -------------------------------------------------------------------------
    //      Joins received bytes into text lines.
    void received(byte[] v) {
        if (receiving) recvBytes += v.length;
        for (byte c : v) {
            if (c == '\n') {
                String line = rx.toString().trim();
                rx.setLength(0);
                if (line.length() > 0) handleLine(line);
            } else if (c != '\r' && rx.length() < 200) {
                rx.append((char) c);
            }
        }
    }

    // =========================================================================
    //  Lines from the drone (see tuner.c and main.c)
    // =========================================================================
    // ---- handleLine() -----------------------------------------------------------------------
    //      Runs one line from the drone: live angles and heading, AXIS, AR / AP / AY gains, FF
    //      (3) and KG (with the connect-time check), SMOOTH, the fine-tune (FTT, FTDONE,
    //      FTWARN, FTFAIL) and auto-tune replies, BASE, RAMP, OFFS, SETPOINT, run arrays, RY
    //      lines, status.
    void handleLine(String s) {
        String[] f = s.split(",");
        try {
            switch (f[0]) {
                case "P":           // P,pitch x10,roll x10,armed   (only while the motors are off)
                    float pa = Integer.parseInt(f[1]) / 10f, ra = Integer.parseInt(f[2]) / 10f;
                    pitchText.setText(String.format(Locale.US, "pitch %+.1f°", pa));
                    rollText.setText(String.format(Locale.US, "roll %+.1f°", ra));
                    float ya = f.length >= 5 ? Integer.parseInt(f[4]) / 10f : Float.NaN;    // firmware 3.5: heading
                    if (!Float.isNaN(ya)) yawText.setText(String.format(Locale.US, "heading %+.1f°  (+ = nose left)", ya));
                    if (!receiving) {
                        if (axis == 4 && !Float.isNaN(ya)) plot.addLive(ya, "heading");
                        else plot.addLive(axis == 1 ? ra : pa, axis == 1 ? "roll" : "pitch");
                    }
                    return;
                case "AXIS":        // AXIS,n,NAME
                    showAxis(Integer.parseInt(f[1]));
                    return;
                case "AR":          // AR,kp,ki,kd  roll gains
                case "AP":          // AP,kp,ki,kd  pitch gains
                case "AY":          // AY,kp,ki,kd  yaw gains (firmware 3.5)
                case "A":           // A,kp,ki,kd   the selected axis (BOTH -> pitch)
                    boolean roll = f[0].equals("AR") || (f[0].equals("A") && axis == 1);
                    boolean yw = f[0].equals("AY") || (f[0].equals("A") && axis == 4);
                    String who = yw ? "yaw" : roll ? "roll" : "pitch";
                    (yw ? gainsYawInUse : roll ? gainsRollInUse : gainsInUse).setText(who
                            + " in use on the drone:  Kp " + f[1] + "   Ki " + f[2] + "   Kd " + f[3]);
                    if (!f[0].equals("A") && f.length >= 4) {
                        EditText[] e = yw ? new EditText[]{kypIn, kyiIn, kydIn}
                                : roll ? new EditText[]{krpIn, kriIn, krdIn} : new EditText[]{kpIn, kiIn, kdIn};
                        boolean yawPowerUp = yw && Math.abs(Float.parseFloat(f[1])) < 1e-4 && Math.abs(Float.parseFloat(f[2])) < 1e-4
                                && Math.abs(Float.parseFloat(f[3])) < 1e-4;      // yaw powers up at 0, 0, 0 (off)
                        if (restoreLeft > 0 && yw) {
                            if (yawPowerUp) {
                                if (!Float.isNaN(num(e[0])) && !Float.isNaN(num(e[1])) && !Float.isNaN(num(e[2])) && num(e[0]) > 0)
                                    send(String.format(Locale.US, "KY,%.4f,%.4f,%.4f", num(e[0]), num(e[1]), num(e[2])));
                            } else {
                                e[0].setText(trimNum(f[1])); e[1].setText(trimNum(f[2])); e[2].setText(trimNum(f[3]));
                                save();
                            }
                        } else if (yw && adoptGains) {
                            e[0].setText(trimNum(f[1])); e[1].setText(trimNum(f[2])); e[2].setText(trimNum(f[3]));
                            save();
                        } else if (yw) {
                            // a KY reply: nothing to do
                        } else if (restoreLeft > 0 && powerUpGains(f[1], f[2], f[3])) {
                            // just powered up: give it this phone's saved gains (unless they are the defaults too)
                            String kp = e[0].getText().toString(), ki = e[1].getText().toString(), kd = e[2].getText().toString();
                            if (!Float.isNaN(num(e[0])) && !Float.isNaN(num(e[1])) && !Float.isNaN(num(e[2]))
                                    && !powerUpGains(kp, ki, kd))
                                send(String.format(Locale.US, "%s,%.4f,%.4f,%.4f", roll ? "KR" : "KP", num(e[0]), num(e[1]), num(e[2])));
                        } else if (restoreLeft > 0 || adoptGains) {
                            // the drone has its own gains (an auto-tune): the boxes take them
                            e[0].setText(trimNum(f[1])); e[1].setText(trimNum(f[2])); e[2].setText(trimNum(f[3]));
                            save();
                        }
                        restoreDone();
                    }
                    return;
                case "FF":          // FF,roll,pitch[,yaw]  lean offsets in use (us)
                    if (f.length < 3) break;
                    boolean hasYaw = f.length >= 4;
                    ffInUse.setText("lean offsets on the drone:  roll " + f[1] + " us   pitch " + f[2] + " us"
                            + (hasYaw ? "   yaw " + f[3] + " us" : ""));
                    if (restoreLeft > 0 && Float.parseFloat(f[1]) == 0f && Float.parseFloat(f[2]) == 0f
                            && (!hasYaw || Float.parseFloat(f[3]) == 0f)) {
                        if (num(ffRollIn) != 0f || num(ffPitchIn) != 0f || (num(ffYawIn) != 0f && !Float.isNaN(num(ffYawIn)))) sendFf();
                    } else if (restoreLeft > 0 || adoptGains) {
                        ffRollIn.setText(trimNum(f[1])); ffPitchIn.setText(trimNum(f[2]));
                        if (hasYaw) ffYawIn.setText(trimNum(f[3]));
                        save();
                    }
                    if (ftAdopting && ftAxis == 4) { ftAdopting = false; adoptGains = false; }   // yaw: no KG line follows
                    restoreDone();
                    return;
                case "KG":          // KG,roll,pitch  dowel pull (us x sin(target), dowel only)
                    if (f.length < 3) break;
                    float gr = Float.parseFloat(f[1]), gp = Float.parseFloat(f[2]);
                    kgInUse.setText("dowel pull on the drone:  roll " + f[1] + " us   pitch " + f[2] + " us  (x sin(target))");
                    if (restoreLeft > 0 && gr == 0f && gp == 0f && (kgRoll != 0f || kgPitch != 0f) && !ftAdopting)
                        send(String.format(Locale.US, "KG,%.1f,%.1f", kgRoll, kgPitch));    // power-up 0: give back the learned one
                    else { kgRoll = gr; kgPitch = gp; save(); }
                    if (ftAdopting) { ftAdopting = false; adoptGains = false; }
                    restoreDone();
                    return;
                case "SMOOTH":      // SMOOTH,tau  target smoothing (s)
                    smoothInUse.setText("smoothing on the drone: " + trimNum(f[1]) + " s");
                    return;
                case "FTT":         // FTT,trial,kind,kp,ki,kd,os%,settle_s,err%,hold%,cost,what  (one per trial)
                    if (f.length < 12) break;
                    ftTrials = Integer.parseInt(f[1]);
                    ftRows.addLast(ftRow(f));
                    while (ftRows.size() > 24) ftRows.removeFirst();
                    StringBuilder tb = new StringBuilder();
                    for (String x : ftRows) tb.append(x).append('\n');
                    ftTable.setText(tb.toString().trim());
                    if (ftRunning) showFtProgress();
                    return;
                case "FTDONE":      // FTDONE,axis,pass,kp,ki,kd,os,ts,err,hold,os_spread,ts_spread,lean,trials,kept[,friction]
                    if (f.length < 15) break;
                    ftRunning = false;
                    adoptGains = true;              // the AR / AP / AY, FF (and KG) that follow go into the boxes
                    ftAdopting = true;
                    ftAxis = Integer.parseInt(f[1]);
                    ftDone = ftSummary(f);
                    ftResult.setText(ftDone);
                    if (ftResult.getCurrentTextColor() != RED) ftResult.setTextColor(f[2].equals("1") ? GREEN : TEXT);
                    ftProgress.setText("Fine-tune done: the gains are on the drone and in the boxes. The last check trial is on its way...");
                    updateButtons();
                    addLog(s);
                    return;
                case "FTWARN":      // FTWARN,text   the dowel is sticky
                    String[] fw = s.split(",", 2);
                    ftResult.setText(ftDone + "\n\n" + (fw.length > 1 ? fw[1] : s).toUpperCase(Locale.US).charAt(0)
                            + (fw.length > 1 ? fw[1] : s).substring(1));
                    ftResult.setTextColor(ORANGE);
                    addLog(s);
                    return;
                case "FTFAIL":      // FTFAIL,code,text   (FTDONE still follows for codes 1-3)
                    String[] ff4 = s.split(",", 3);
                    if (ftRunning || ftAdopting) ftProgress.setText("");
                    ftRunning = false;
                    ftResult.setTextColor(RED);
                    ftResult.setText("Fine-tune stopped: " + (ff4.length > 2 ? ff4[2] : s));
                    updateButtons();
                    addLog(s);
                    return;
                case "ATSET":       // ATSET,d1,d2,h1,h2,rule
                    if (f.length < 6) break;
                    atSet.setText("on the drone: d1 " + trimNum(f[1]) + " us, d2 " + trimNum(f[2]) + " deg/s, bands "
                            + trimNum(f[3]) + " deg/s / " + trimNum(f[4]) + " deg");
                    return;
                case "ATRES":       // ATRES,axis,rule,Ku1,Tu1,a1,Ku2,Tu2,a2,bias,chatter
                    if (f.length < 11) break;
                    atRunning = false;
                    adoptGains = true;              // the AR / AP and FF that follow go into the boxes
                    atRes = atSummary(f);
                    atResult.setTextColor(TEXT);
                    atProgress.setText("Auto-tune done: gains + lean offset set on the drone. The recording is on its way...");
                    showAtResult();
                    updateButtons();
                    addLog(s);
                    return;
                case "ATG":         // ATG,rule,kp,ki,kd  (all three rules)
                    if (f.length < 5) break;
                    int rr = Integer.parseInt(f[1]);
                    if (rr >= 1 && rr <= 3) atGains[rr] = new String[]{f[2], f[3], f[4]};
                    showAtResult();
                    return;
                case "ATRULE":      // ATRULE,n,name  (last line of an auto-tune result or an ATR)
                    atApplied = Integer.parseInt(f[1]);
                    adoptGains = false;
                    showAtResult();
                    addLog(s);
                    return;
                case "ATFAIL":      // ATFAIL,code,text
                    atRunning = false;
                    adoptGains = false;
                    String[] ff3 = s.split(",", 3);
                    atProgress.setText("");
                    atResult.setTextColor(RED);
                    atResult.setText("Auto-tune stopped: " + (ff3.length > 2 ? ff3[2] : s));
                    updateButtons();
                    addLog(s);
                    return;
                case "BASE":        // BASE,T,T
                    thrUse = f[1] + " us";
                    runBf = Float.parseFloat(f[1]);
                    runBb = Float.parseFloat(f[2]);
                    throttleUse = runBf;
                    baseInUse.setText("in use on the drone:  throttle T " + thrUse + "   soft start " + rampUse);
                    thrNow.setText("throttle T on the drone: " + thrUse + "  (above hover it climbs, below it sinks)");
                    if (restoreLeft > 0 && Math.round(runBf) == 1500 && !Float.isNaN(num(thrIn)) && Math.round(num(thrIn)) != 1500)
                        send(String.format(Locale.US, "B,%d", Math.round(num(thrIn))));   // power-up default: use the saved one
                    restoreDone();
                    return;
                case "RAMP":        // RAMP,100 us/s
                    rampUse = f[1];
                    try { rampUseVal = Float.parseFloat(f[1].split(" ")[0]); } catch (NumberFormatException ignored) { }
                    baseInUse.setText("in use on the drone:  throttle T " + thrUse + "   soft start " + rampUse);
                    if (restoreLeft > 0 && Math.round(rampUseVal) == 100 && !Float.isNaN(num(rampIn)) && Math.round(num(rampIn)) != 100)
                        send(String.format(Locale.US, "U,%d", Math.round(num(rampIn))));
                    restoreDone();
                    return;
                case "OFFS":        // OFFS,fl,fr,rl,rr  live +/- per motor that the drone is using
                    if (f.length < 5) break;
                    for (int n = 1; n <= 4; n++) adj[n] = clampAdj(Integer.parseInt(f[n]));
                    showAdj();
                    adjInUse.setText(String.format(Locale.US, "on the drone:  FL %+d   FR %+d   RL %+d   RR %+d us",
                            adj[1], adj[2], adj[3], adj[4]));
                    save();
                    return;
                case "SETPOINT":    // SETPOINT,roll,pitch
                    spInUse.setText("targets on the drone:  roll " + f[1] + "°   pitch " + f[2] + "°"
                            + (f.length >= 4 ? "   yaw " + f[3] + "°" : ""));
                    return;
                case "RUN_BEGIN":   // RUN_BEGIN,samples,pre,from,to,T,T,kp,ki,kd[,axis,kp_r,ki_r,kd_r]
                    if (f.length < 10) break;
                    runAxis = f.length >= 11 ? Integer.parseInt(f[10]) : 2;     // firmware 2.0: pitch
                    runTotal = Integer.parseInt(f[1]);
                    runPre = Integer.parseInt(f[2]);
                    runFrom = Float.parseFloat(f[3]);
                    runTo = Float.parseFloat(f[4]);
                    runBf = Float.parseFloat(f[5]);
                    runBb = Float.parseFloat(f[6]);
                    runDec = f.length >= 15 ? Math.max(1, Integer.parseInt(f[14])) : 1;     // firmware 3.3
                    runKind = f.length >= 16 ? Integer.parseInt(f[15]) : 0;
                    runHasYaw = runAxis == 3 && f.length >= 17 && f[16].equals("1");     // firmware 3.5: RY lines follow
                    if (ftAdopting) { ftAdopting = false; adoptGains = false; }
                    runGains = (runAxis == 3 ? "pitch " : axisName(runAxis) + " ") + "Kp " + f[7] + "  Ki " + f[8] + "  Kd " + f[9];
                    if (runAxis == 3 && f.length >= 14) runGains += "  |  roll Kp " + f[11] + "  Ki " + f[12] + "  Kd " + f[13];
                    runAngle = new float[runTotal];
                    runU = new float[runTotal];
                    runRoll = new float[runTotal];
                    runPitch = new float[runTotal];
                    runRc = new float[runTotal];
                    runPc = new float[runTotal];
                    runYaw = new float[runTotal];
                    runYc = new float[runTotal];
                    runGot = 0;
                    receiving = true;
                    recvStart = SystemClock.uptimeMillis();
                    recvBytes = s.length() + 1;
                    shareBtn.setEnabled(false);
                    showProgress();
                    return;
                case "RD":          // one axis: RD,k,a,u,...   both: RD,k,roll,pitch,RC,PC,...  (angles x 10, us)
                    if (!receiving) return;
                    runGot += parseRd(f, runAxis, runTotal, runAngle, runU, runRoll, runPitch, runRc, runPc);
                    showProgress();
                    return;
                case "RY":          // BOTH with yaw: RY,k,heading x 10,YC,...  (8 points a line, after the RD lines)
                    if (!receiving || !runHasYaw) return;
                    parseRy(f, runTotal, runYaw, runYc);
                    return;
                case "RUN_END":
                    if (receiving) finishRun();
                    else progressText.setText("Run stopped - no data");
                    return;
            }
        } catch (RuntimeException e) {
            addLog("? " + s);       // garbled line: show it, don't guess
            return;
        }
        if (s.startsWith("Start blocked") && atRunning) {
            atRunning = false;
            atProgress.setText("Start blocked: ARM, wait 2 s, then run it again");
        }
        if (s.startsWith("Start blocked") && ftRunning) {
            ftRunning = false;
            ftProgress.setText("Start blocked: ARM, wait 2 s, then run it again");
        }
        if (s.startsWith("ARMED")) {
            armed = true;
            stateText.setText("ARMED - wait 2 s for the ESCs, then start");
            stateText.setTextColor(YELLOW);
        } else if (s.startsWith("DISARMED")) {
            armed = false;          // the drone turned the motors off: stop the heartbeat
            stateText.setText(s.replace(",", "  "));
            stateText.setTextColor(TEXT2);
        } else if (s.startsWith("STATUS,armed")) {
            stateText.setText("ARMED");
            stateText.setTextColor(YELLOW);
        }
        addLog(s);
        updateButtons();
    }

    // ---- showProgress() ---------------------------------------------------------------------
    //      Shows how much of the recorded run has arrived.
    void showProgress() {
        float secs = (SystemClock.uptimeMillis() - recvStart) / 1000f;
        float rate = secs > 0.5f ? recvBytes / secs : 0;
        String left = rate > 0 && runGot > 0 ? String.format(Locale.US, ", about %.0f s left",
                secs * (runTotal - runGot) / runGot) : "";
        progressText.setText(String.format(Locale.US, "Receiving %d / %d samples  -  %.0f bytes/s measured%s",
                runGot, runTotal, rate, left));
    }

    // ---- finishRun() ------------------------------------------------------------------------
    //      Whole run received: rebuilds the motor pulses with the firmware's mixer (with YC
    //      when the heading came too), draws the right target (a fine-tune check: up, back,
    //      down, back) and works out the numbers.
    void finishRun() {
        receiving = false;
        float secs = (SystemClock.uptimeMillis() - recvStart) / 1000f;
        progressText.setText(String.format(Locale.US, "Got %d of %d samples (%d bytes in %.1f s = %.0f bytes/s)",
                runGot, runTotal, recvBytes, secs, recvBytes / Math.max(secs, 0.001f)));
        float[] t = runTimes(runTotal, runPre, runDec);    // 4 ms per sample (x dec), t = 0 at the step
        float[] sp = runSetpoint(runTotal, runPre, runFrom, runTo, runKind), fr = new float[runTotal], bk = new float[runTotal];
        for (int k = 0; k < runTotal; k++) {
            fr[k] = clamp(runBf + runU[k], PULSE_IDLE, PULSE_MAX);   // same mixer as control.c
            bk[k] = clamp(runBb - runU[k], PULSE_IDLE, PULSE_MAX);
        }
        if (runAxis == 3) {
            float[][] m = motors4();
            float[] hi = new float[runTotal], lo = new float[runTotal];      // any motor at a limit
            for (int k = 0; k < runTotal; k++) {
                hi[k] = Math.max(Math.max(m[0][k], m[1][k]), Math.max(m[2][k], m[3][k]));
                lo[k] = Math.min(Math.min(m[0][k], m[1][k]), Math.min(m[2][k], m[3][k]));
            }
            if (runHasYaw) {
                plot.setRun(t, new float[][]{runRoll, runPitch, runYaw}, new int[]{YELLOW, BLUE, GREEN},
                        "roll (yellow)  pitch (blue)  heading (green)  deg   - - setpoint", sp,
                        m, new int[]{ORANGE, RED, GREEN, TEXT2}, "FL orange  FR red  RL green  RR grey (us)");
                float yMin = 1e9f, yMax = -1e9f;
                for (int k = runPre; k < runTotal; k++) { yMin = Math.min(yMin, runYaw[k]); yMax = Math.max(yMax, runYaw[k]); }
                metricsText.setText(runGains + "\nROLL\n" + metrics(t, runRoll, hi, lo)
                        + "\nPITCH\n" + metrics(t, runPitch, hi, lo)
                        + String.format(Locale.US, "\nHEADING  %+.1f to %+.1f deg after the step", yMin, yMax));
            } else {
            plot.setRun(t, new float[][]{runRoll, runPitch}, new int[]{YELLOW, BLUE},
                    "roll (yellow)  pitch (blue)  deg   - - setpoint", sp,
                    m, new int[]{ORANGE, RED, GREEN, TEXT2}, "FL orange  FR red  RL green  RR grey (us)");
            metricsText.setText(runGains + "\nROLL\n" + metrics(t, runRoll, hi, lo)
                    + "\nPITCH\n" + metrics(t, runPitch, hi, lo));
            }
        } else {
            String side = runAxis == 1 ? "left pair (orange)  right pair (green)"
                    : runAxis == 4 ? "FR + RL, CW props (orange)  FL + RR, CCW (green)" : "front pair (orange)  back pair (green)";
            if (runKind == 1) {                             // an auto-tune recording: no step, show what it measured
                plot.setRun(t, new float[][]{runAngle}, new int[]{BLUE}, axisName(runAxis) + " (deg) during the auto-tune  - - target", sp,
                        new float[][]{fr, bk}, new int[]{ORANGE, GREEN}, side + " us (relay pushes)");
                metricsText.setText("Auto-tune recording (every " + runDec + "th sample): fast buzz = stage 1, slow rocking = stage 2.\n"
                        + "New gains: " + runGains + "\nCheck them with a step test.");
            } else if (runKind == 2) {                      // a fine-tune check trial: up, back, down, back
                plot.setRun(t, new float[][]{runAngle}, new int[]{BLUE}, (runAxis == 4 ? "heading" : axisName(runAxis))
                                + " (deg), fine-tune check trial  - - target", sp,
                        new float[][]{fr, bk}, new int[]{ORANGE, GREEN}, side + " us");
                metricsText.setText("Fine-tune check trial (every " + runDec + "rd sample): target +step, back, -step, back.\n"
                        + "Gains: " + runGains + (ftDone.length() > 0 ? "\n" + ftDone : ""));
            } else {
                plot.setRun(t, new float[][]{runAngle}, new int[]{BLUE}, (runAxis == 4 ? "heading" : axisName(runAxis)) + " (deg)  - - setpoint", sp,
                        new float[][]{fr, bk}, new int[]{ORANGE, GREEN}, side + " us");
                metricsText.setText(runGains + "\n" + metrics(t, runAngle, fr, bk));
            }
        }
        shareBtn.setEnabled(runGot == runTotal);
    }

    // ---- motors4() --------------------------------------------------------------------------
    //      All 3 run: the four ESC commands exactly like control.c's mixer, with or without YC
    //      (before the trims).
    float[][] motors4() { return runHasYaw ? motors4(runBf, runRc, runPc, runYc, runTotal) : motors4(runBf, runRc, runPc, runTotal); }

    // One RY line (BOTH with yaw, firmware 3.5): RY,k,heading x 10,YC,...  Returns how many points it held.
    // ---- parseRy() --------------------------------------------------------------------------
    //      One RY line (All 3 with yaw): heading x 10 and YC for up to 8 points. Returns how
    //      many.
    static int parseRy(String[] f, int total, float[] yaw, float[] yc) {
        int k = Integer.parseInt(f[1]), got = 0;
        for (int i = 2; i + 1 < f.length && k < total; i += 2, k++) {
            yaw[k] = Integer.parseInt(f[i]) / 10f;
            yc[k] = Integer.parseInt(f[i + 1]);
            got++;
        }
        return got;
    }

    // ALL 3 with yaw: the firmware 3.5 mixer
    //   FL = T + PC + RC - YC   FR = T + PC - RC + YC   RL = T - PC + RC + YC   RR = T - PC - RC - YC
    // ---- motors4() --------------------------------------------------------------------------
    //      All 3 run: the four ESC commands exactly like control.c's mixer, with or without YC
    //      (before the trims).
    static float[][] motors4(float T, float[] rcA, float[] pcA, float[] ycA, int total) {
        float[][] m = new float[4][total];
        for (int k = 0; k < total; k++) {
            float pc = pcA[k], rc = rcA[k], yc = ycA[k];
            m[0][k] = clamp(T + pc + rc - yc, PULSE_IDLE, PULSE_MAX);   // FL  ESC1 (CCW prop)
            m[1][k] = clamp(T + pc - rc + yc, PULSE_IDLE, PULSE_MAX);   // FR  ESC2 (CW)
            m[2][k] = clamp(T - pc + rc + yc, PULSE_IDLE, PULSE_MAX);   // RL  ESC3 (CW)
            m[3][k] = clamp(T - pc - rc - yc, PULSE_IDLE, PULSE_MAX);   // RR  ESC4 (CCW)
        }
        return m;
    }

    // One RD line into the arrays. Returns how many samples it held.
    //   one axis: RD,k,a,u,a,u,...            a = angle x 10, u = that axis's correction (us)
    //   both:     RD,k,roll,pitch,RC,PC,...   (4 samples a line)
    // ---- parseRd() --------------------------------------------------------------------------
    //      Puts one RD line into the run arrays: angle/correction pairs, or roll, pitch, RC, PC
    //      in Both. Returns how many samples it held.
    static int parseRd(String[] f, int axis, int total, float[] angle, float[] u,
                       float[] roll, float[] pitch, float[] rc, float[] pc) {
        int k = Integer.parseInt(f[1]), got = 0;
        if (axis == 3) {
            for (int i = 2; i + 3 < f.length && k < total; i += 4, k++) {
                roll[k] = Integer.parseInt(f[i]) / 10f;
                pitch[k] = Integer.parseInt(f[i + 1]) / 10f;
                rc[k] = Integer.parseInt(f[i + 2]);
                pc[k] = Integer.parseInt(f[i + 3]);
                angle[k] = pitch[k];
                u[k] = pc[k];
                got++;
            }
        } else {
            for (int i = 2; i + 1 < f.length && k < total; i += 2, k++) {
                angle[k] = Integer.parseInt(f[i]) / 10f;
                u[k] = Integer.parseInt(f[i + 1]);
                got++;
            }
        }
        return got;
    }

    // BOTH: rebuild the four ESC commands exactly like control.c's mixer (before the trims)
    // ---- motors4() --------------------------------------------------------------------------
    //      All 3 run: the four ESC commands exactly like control.c's mixer, with or without YC
    //      (before the trims).
    static float[][] motors4(float T, float[] rcA, float[] pcA, int total) {
        float[][] m = new float[4][total];
        for (int k = 0; k < total; k++) {
            float pc = pcA[k], rc = rcA[k];
            m[0][k] = clamp(T + pc + rc, PULSE_IDLE, PULSE_MAX);    // FL  ESC1
            m[1][k] = clamp(T + pc - rc, PULSE_IDLE, PULSE_MAX);    // FR  ESC2
            m[2][k] = clamp(T - pc + rc, PULSE_IDLE, PULSE_MAX);    // RL  ESC3
            m[3][k] = clamp(T - pc - rc, PULSE_IDLE, PULSE_MAX);    // RR  ESC4
        }
        return m;
    }

    // Same definitions as the PC tuner's step_metrics()
    // ---- metrics() --------------------------------------------------------------------------
    //      Works out the step-response numbers (rise, overshoot, settling, error, saturation)
    //      as text.
    String metrics(float[] t, float[] a, float[] fr, float[] bk) {
        int n0 = runPre, n = runTotal - n0;
        if (n < 10) return "";
        float[] y = new float[n];
        for (int i = 0; i < n; i++) {           // 7-sample (28 ms) average so noise can't fake the numbers
            float sum = 0; int c = 0;
            for (int j = i - 3; j <= i + 3; j++) if (j >= 0 && j < n) { sum += a[n0 + j]; c++; }
            y[i] = sum / c;
        }
        int sat = 0, tail = 0; float tailSum = 0;
        for (int i = 0; i < n; i++) {
            if (fr[n0 + i] >= PULSE_MAX - 0.5f || bk[n0 + i] >= PULSE_MAX - 0.5f
                    || fr[n0 + i] <= PULSE_IDLE + 0.5f || bk[n0 + i] <= PULSE_IDLE + 0.5f) sat++;
            if (t[n0 + i] >= t[runTotal - 1] - 0.5f) { tailSum += y[i]; tail++; }
        }
        float fin = tailSum / tail;
        StringBuilder m = new StringBuilder();
        m.append(String.format(Locale.US, "steady-state error %+.2f deg   at limits %d%%\n", runTo - fin, 100 * sat / n));
        float step = runTo - runFrom;
        if (Math.abs(step) < 0.5f) return m.append("(no step: holding only)").toString();
        float t10 = -1, t90 = -1, peak = -1e9f;
        for (int i = 0; i < n; i++) {
            float x = (y[i] - runFrom) / step;          // 0 = start, 1 = setpoint
            if (t10 < 0 && x >= 0.1f) t10 = t[n0 + i];
            if (t90 < 0 && x >= 0.9f) t90 = t[n0 + i];
            peak = Math.max(peak, x);
        }
        if (t90 >= 0) m.append(String.format(Locale.US, "rise 10-90%% %.3f s   overshoot %.0f%%\n", t90 - t10, Math.max(0, (peak - 1) * 100)));
        else m.append(String.format(Locale.US, "never reached 90%% (got to %.0f%%)\n", peak * 100));
        float band = Math.max(0.02f * Math.abs(fin - runFrom), 0.5f);
        int last = -1;
        for (int i = 0; i < n; i++) if (Math.abs(y[i] - fin) > band) last = i;
        if (last == n - 1) m.append("settling: not settled");
        else m.append(String.format(Locale.US, "settling (within %.1f deg) %.3f s", band, last < 0 ? 0f : t[n0 + last + 1]));
        return m.toString();
    }

    // ---- shareCsv() -------------------------------------------------------------------------
    //      Shares the run as CSV (heading and YC columns when they came; a fine-tune check has
    //      its real target).
    void shareCsv() {
        StringBuilder c = new StringBuilder();
        c.append(runKind == 1 ? "# ELC275 drone AUTO-TUNE recording, new gains " : runKind == 2 ? "# ELC275 drone FINE-TUNE check trial, "
                : "# ELC275 drone step test, ").append(runGains)
         .append(String.format(Locale.US, ", axis %s, throttle T %.0f us, from %.1f to %.1f deg\n", axisName(runAxis), runBf, runFrom, runTo));
        if (runAxis == 3) {
            float[][] m = motors4();
            c.append("t_s,roll_deg,pitch_deg,setpoint_deg,rc_us,pc_us,fl_us,fr_us,rl_us,rr_us" + (runHasYaw ? ",heading_deg,yc_us\n" : "\n"));
            for (int k = 0; k < runTotal; k++)
                c.append(String.format(Locale.US, "%.3f,%.1f,%.1f,%.1f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f",
                        (k - runPre) * 0.004f * runDec, runRoll[k], runPitch[k], k < runPre ? runFrom : runTo,
                        runRc[k], runPc[k], m[0][k], m[1][k], m[2][k], m[3][k]))
                 .append(runHasYaw ? String.format(Locale.US, ",%.1f,%.0f\n", runYaw[k], runYc[k]) : "\n");
        } else {
        c.append(runAxis == 1 ? "t_s,roll_deg,setpoint_deg,u_us,left_us,right_us\n"
                : runAxis == 4 ? "t_s,heading_deg,setpoint_deg,yc_us,cw_pair_us,ccw_pair_us\n"
                              : "t_s,pitch_deg,setpoint_deg,u_us,front_us,back_us\n");
        float[] spc = runSetpoint(runTotal, runPre, runFrom, runTo, runKind);
        for (int k = 0; k < runTotal; k++) {
            c.append(String.format(Locale.US, "%.3f,%.1f,%.1f,%.0f,%.0f,%.0f\n", (k - runPre) * 0.004f * runDec, runAngle[k],
                    spc[k], runU[k],
                    clamp(runBf + runU[k], PULSE_IDLE, PULSE_MAX), clamp(runBb - runU[k], PULSE_IDLE, PULSE_MAX)));
        }
        }
        Intent i = new Intent(Intent.ACTION_SEND);
        i.setType("text/plain");
        i.putExtra(Intent.EXTRA_SUBJECT, "Drone step test " + runGains);
        i.putExtra(Intent.EXTRA_TEXT, c.toString());
        startActivity(Intent.createChooser(i, "Send the CSV to..."));
    }

    // =========================================================================
    //  Small helpers
    // =========================================================================
    // ---- updateButtons() --------------------------------------------------------------------
    //      Enables / disables buttons to match the link, arming, a run being received and an
    //      auto-tune or fine-tune running.
    void updateButtons() {
        connectBtn.setText(connected || gatt != null || scanning ? "Disconnect" : "Connect");
        armBtn.setEnabled(connected && !armed);
        armBtn.setAlpha(armBtn.isEnabled() ? 1f : 0.4f);
        runBtn.setEnabled(connected && armed && !atRunning);
        runBtn.setAlpha(runBtn.isEnabled() ? 1f : 0.4f);
        atBtn.setEnabled(connected && armed && !atRunning && !ftRunning && !receiving && (axis == 1 || axis == 2 || axis == 4));
        atBtn.setAlpha(atBtn.isEnabled() ? 1f : 0.4f);
        ftBtn.setEnabled(connected && armed && !atRunning && !ftRunning && !receiving && (axis == 1 || axis == 2 || axis == 4));
        ftBtn.setAlpha(ftBtn.isEnabled() ? 1f : 0.4f);
        ftStopBtn.setEnabled(connected && ftRunning);
        ftStopBtn.setAlpha(ftStopBtn.isEnabled() ? 1f : 0.4f);
        runBtn.setEnabled(runBtn.isEnabled() && !ftRunning);
        runBtn.setAlpha(runBtn.isEnabled() ? 1f : 0.4f);
        if (!connected) { pitchText.setText("pitch  --"); rollText.setText("roll  --"); yawText.setText("heading  --"); }
    }

    // ---- save() -----------------------------------------------------------------------------
    //      Saves all three gain sets, lean offsets, dowel pull, throttle, soft start, hold
    //      targets, smoothing, motor adjust, auto-tune and fine-tune settings and the step-test
    //      settings.
    void save() {
        getPreferences(MODE_PRIVATE).edit()
                .putString("kp", kpIn.getText().toString()).putString("ki", kiIn.getText().toString())
                .putString("kd", kdIn.getText().toString()).putString("from", fromIn.getText().toString())
                .putString("to", toIn.getText().toString()).putString("ms", msIn.getText().toString())
                .putString("kp_r", krpIn.getText().toString()).putString("ki_r", kriIn.getText().toString())
                .putString("kd_r", krdIn.getText().toString())
                .putString("thr", thrIn.getText().toString()).putString("ramp", rampIn.getText().toString())
                .putString("hr", holdRollIn.getText().toString()).putString("hp", holdPitchIn.getText().toString())
                .putInt("adj1", adj[1]).putInt("adj2", adj[2]).putInt("adj3", adj[3]).putInt("adj4", adj[4])
                .putInt("adjstep", adjStep)
                .putInt("atrule", atRule).putString("atd1", atD1In.getText().toString())
                .putString("atd2", atD2In.getText().toString())
                .putString("ff_r", ffRollIn.getText().toString()).putString("ff_p", ffPitchIn.getText().toString())
                .putString("ff_y", ffYawIn.getText().toString()).putString("kp_y", kypIn.getText().toString())
                .putString("ki_y", kyiIn.getText().toString()).putString("kd_y", kydIn.getText().toString())
                .putString("hy", holdYawIn.getText().toString()).putString("smooth", smoothIn.getText().toString())
                .putString("ftamp", ftAmpIn.getText().toString()).putString("fttrials", ftTrialsIn.getText().toString())
                .putFloat("kg_r", kgRoll).putFloat("kg_p", kgPitch).apply();
    }

    // ---- addLog() ---------------------------------------------------------------------------
    //      Adds a line to the on-screen log.
    void addLog(String s) {
        log.addLast(s);
        while (log.size() > 12) log.removeFirst();
        StringBuilder b = new StringBuilder();
        for (String x : log) b.append(x).append('\n');
        logText.setText(b.toString().trim());
    }

    // ---- note() -----------------------------------------------------------------------------
    //      Adds a highlighted note to the log.
    void note(String s) { addLog("! " + s); }

    // ---- clamp() ----------------------------------------------------------------------------
    //      Limits x to lo..hi.
    static float clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

    // ---- num() ------------------------------------------------------------------------------
    //      Reads a number from a text box (NaN if empty or invalid).
    static float num(EditText e) {
        try { return Float.parseFloat(e.getText().toString().trim()); } catch (NumberFormatException x) { return Float.NaN; }
    }

    // ---- dp() -------------------------------------------------------------------------------
    //      Converts dp units to screen pixels.
    int dp(int v) { return Math.round(v * getResources().getDisplayMetrics().density); }

    // ---- text() -----------------------------------------------------------------------------
    //      Makes a text label (size in sp, colour).
    TextView text(String s, int sp, int color) {
        TextView t = new TextView(this);
        t.setText(s);
        t.setTextSize(sp);
        t.setTextColor(color);
        t.setPadding(0, dp(4), 0, dp(4));
        return t;
    }

    // ---- button() ---------------------------------------------------------------------------
    //      Makes a styled button that runs 'action' when pressed.
    Button button(String s, int bg, String action) {
        Button b = new Button(this);
        b.setText(s);
        b.setAllCaps(false);
        b.setTextColor(Color.WHITE);
        b.setTextSize(16);
        GradientDrawable d = new GradientDrawable();
        d.setColor(bg);
        d.setCornerRadius(dp(8));
        if (bg == INPUT) d.setStroke(dp(1), BORDER);
        b.setBackground(d);
        b.setMinHeight(dp(48));
        b.setTag(action);
        b.setOnClickListener(this);
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-2, -2);
        lp.setMargins(dp(4), dp(4), dp(4), dp(4));
        b.setLayoutParams(lp);
        return b;
    }

    // ---- number() ---------------------------------------------------------------------------
    //      Makes a number entry box with a hint and a starting value.
    EditText number(String hint, String value) {
        EditText e = new EditText(this);
        e.setHint(hint);
        e.setText(value);
        e.setTextColor(TEXT);
        e.setHintTextColor(MUTED);
        e.setTextSize(18);
        e.setSingleLine(true);
        e.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL | InputType.TYPE_NUMBER_FLAG_SIGNED);
        GradientDrawable d = new GradientDrawable();
        d.setColor(INPUT);
        d.setCornerRadius(dp(6));
        d.setStroke(dp(1), BORDER);
        e.setBackground(d);
        e.setPadding(dp(10), dp(8), dp(10), dp(8));
        return e;
    }

    // ---- labeled() --------------------------------------------------------------------------
    //      Puts a small label above an entry box.
    View labeled(String label, EditText e) {
        LinearLayout c = new LinearLayout(this);
        c.setOrientation(LinearLayout.VERTICAL);
        c.addView(text(label, 13, MUTED));
        c.addView(e);
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, -2, 1);
        lp.setMargins(dp(4), 0, dp(4), 0);
        c.setLayoutParams(lp);
        return c;
    }

    // ---- weight() ---------------------------------------------------------------------------
    //      Gives a view a share (w) of its row's width.
    View weight(View v, float w) {
        LinearLayout.LayoutParams old = (LinearLayout.LayoutParams) v.getLayoutParams();
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, -2, w);
        if (old != null) lp.setMargins(old.leftMargin, old.topMargin, old.rightMargin, old.bottomMargin);
        v.setLayoutParams(lp);
        return v;
    }

    // ---- row() ------------------------------------------------------------------------------
    //      Puts views side by side in one row.
    LinearLayout row(View... vs) {
        LinearLayout r = new LinearLayout(this);
        r.setOrientation(LinearLayout.HORIZONTAL);
        r.setGravity(Gravity.CENTER_VERTICAL);
        r.setLayoutParams(new LinearLayout.LayoutParams(-1, -2));
        for (View v : vs) r.addView(v);
        return r;
    }

    // ---- card() -----------------------------------------------------------------------------
    //      Makes a titled card section on the screen.
    LinearLayout card(LinearLayout parent, String title) {
        LinearLayout c = new LinearLayout(this);
        c.setOrientation(LinearLayout.VERTICAL);
        c.setPadding(dp(10), dp(8), dp(10), dp(10));
        GradientDrawable d = new GradientDrawable();
        d.setColor(CARD);
        d.setCornerRadius(dp(10));
        d.setStroke(dp(1), BORDER);
        c.setBackground(d);
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(-1, -2);
        lp.setMargins(0, dp(12), 0, 0);
        parent.addView(c, lp);
        TextView t = text(title, 14, TEXT2);
        t.setTypeface(Typeface.DEFAULT_BOLD);
        c.addView(t);
        return c;
    }

    // =========================================================================
    //  Graph: top = pitch and setpoint (deg), bottom = front and back pulses (us)
    // =========================================================================
    // ---- Plot() -----------------------------------------------------------------------------
    //      The graph view: the live angle of the selected axis, or a recorded run (angles with
    //      the setpoint, and the motor pulses).
    static class Plot extends View {
        final Paint line = new Paint(Paint.ANTI_ALIAS_FLAG), dash = new Paint(Paint.ANTI_ALIAS_FLAG);
        final Paint grid = new Paint(), label = new Paint(Paint.ANTI_ALIAS_FLAG);
        float[] t, sp;                          // a recorded run
        float[][] angles, motors;
        int[] angleColors, motorColors;
        String angleTitle = "", motorTitle = "", liveName = "pitch";
        final float[] live = new float[240];    // live angle while the motors are off
        int liveN;
        final float den;

        Plot(Context c) {
            super(c);
            den = c.getResources().getDisplayMetrics().density;
            line.setStyle(Paint.Style.STROKE);
            line.setStrokeWidth(2 * den);
            dash.setStyle(Paint.Style.STROKE);
            dash.setStrokeWidth(1.5f * den);
            dash.setColor(TEXT2);
            dash.setPathEffect(new DashPathEffect(new float[]{8 * den, 6 * den}, 0));
            grid.setColor(BORDER);
            grid.setStrokeWidth(den);
            label.setColor(MUTED);
            label.setTextSize(11 * den);
        }

        // ---- addLive() ----------------------------------------------------------------------
        //      Adds one live angle sample (starts a new trace when the axis changes).
        void addLive(float angle, String name) {
            if (!name.equals(liveName)) { liveN = 0; liveName = name; }     // axis changed: new trace
            if (liveN == live.length) { System.arraycopy(live, 1, live, 0, live.length - 1); liveN--; }
            live[liveN++] = angle;
            if (t == null) invalidate();
        }

        // ---- setRun() -----------------------------------------------------------------------
        //      Shows a recorded run: angle curves with the dashed setpoint on top, motor pulses
        //      below.
        void setRun(float[] t, float[][] angles, int[] angleColors, String angleTitle, float[] sp,
                    float[][] motors, int[] motorColors, String motorTitle) {
            this.t = t; this.angles = angles; this.angleColors = angleColors; this.angleTitle = angleTitle;
            this.sp = sp; this.motors = motors; this.motorColors = motorColors; this.motorTitle = motorTitle;
            invalidate();
        }

        // ---- onDraw() -----------------------------------------------------------------------
        //      Draws the graph.
        @Override
        protected void onDraw(Canvas c) {
            float w = getWidth(), h = getHeight(), pad = 6 * den, left = 44 * den;
            GradientDrawable bg = new GradientDrawable();
            bg.setColor(CARD);
            bg.setCornerRadius(10 * den);
            bg.setStroke((int) den, BORDER);
            bg.setBounds(0, 0, (int) w, (int) h);
            bg.draw(c);
            if (t == null) {                            // live view
                float[] y = new float[liveN];
                float[] x = new float[liveN];
                for (int i = 0; i < liveN; i++) { x[i] = i; y[i] = live[i]; }
                panel(c, "live " + liveName + " (deg), 4 per second, motors off", x, new float[][]{y}, new int[]{BLUE}, null,
                        left, pad, w - pad, h - pad, false);
                return;
            }
            float split = h * 0.58f;
            panel(c, angleTitle, t, angles, angleColors, sp, left, pad, w - pad, split - pad, true);
            panel(c, motorTitle, t, motors, motorColors, null, left, split + pad, w - pad, h - pad, true);
        }

        // ---- panel() ------------------------------------------------------------------------
        //      Draws one graph panel with its title, curves and axis numbers.
        void panel(Canvas c, String title, float[] x, float[][] ys, int[] colors, float[] dashed,
                   float x0, float y0, float x1, float y1, boolean timeAxis) {
            c.drawText(title, x0, y0 + 12 * den, label);
            float top = y0 + 18 * den, bottom = y1 - (timeAxis ? 14 * den : 2 * den);
            if (x.length < 2) { c.drawText("waiting for data", x0, (top + bottom) / 2, label); return; }
            float lo = Float.MAX_VALUE, hi = -Float.MAX_VALUE;
            for (float[] y : ys) for (float v : y) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
            if (dashed != null) for (float v : dashed) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
            if (hi - lo < 1) { hi += 0.5f; lo -= 0.5f; }
            float m = (hi - lo) * 0.08f;
            lo -= m; hi += m;
            float xa = x[0], xb = x[x.length - 1];
            c.drawLine(x0, top, x0, bottom, grid);
            c.drawLine(x0, bottom, x1, bottom, grid);
            c.drawText(fmt(hi), 4 * den, top + 10 * den, label);
            c.drawText(fmt(lo), 4 * den, bottom, label);
            if (timeAxis) {
                float zx = x0 + (0 - xa) / (xb - xa) * (x1 - x0);       // the step, t = 0
                if (zx > x0 && zx < x1) c.drawLine(zx, top, zx, bottom, grid);
                c.drawText(String.format(Locale.US, "%.1f s", xa), x0, y1, label);
                c.drawText(String.format(Locale.US, "%.1f s", xb), x1 - 34 * den, y1, label);
            }
            if (dashed != null) c.drawPath(path(x, dashed, xa, xb, lo, hi, x0, top, x1, bottom), dash);
            for (int i = 0; i < ys.length; i++) {
                line.setColor(colors[i]);
                c.drawPath(path(x, ys[i], xa, xb, lo, hi, x0, top, x1, bottom), line);
            }
        }

        // ---- path() -------------------------------------------------------------------------
        //      Turns arrays of numbers into a line path scaled to the panel.
        static Path path(float[] x, float[] y, float xa, float xb, float lo, float hi,
                         float x0, float top, float x1, float bottom) {
            Path p = new Path();
            for (int i = 0; i < x.length; i++) {
                float px = x0 + (x[i] - xa) / (xb - xa) * (x1 - x0);
                float py = bottom - (y[i] - lo) / (hi - lo) * (bottom - top);
                if (i == 0) p.moveTo(px, py); else p.lineTo(px, py);
            }
            return p;
        }

        // ---- fmt() --------------------------------------------------------------------------
        //      Formats an axis number (no decimals above 100).
        static String fmt(float v) { return Math.abs(v) >= 100 ? String.format(Locale.US, "%.0f", v) : String.format(Locale.US, "%.1f", v); }
    }
}
