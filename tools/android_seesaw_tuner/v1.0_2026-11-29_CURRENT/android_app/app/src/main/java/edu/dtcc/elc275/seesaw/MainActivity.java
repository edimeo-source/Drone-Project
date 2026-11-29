// =============================================================================================
//  ELC275 DRONE PROJECT  -  Ethan DiMeo
//  File    : tools/android_seesaw_tuner/v1.0_2026-11-29_CURRENT/android_app/app/src/main/java/edu/dtcc/elc275/seesaw/MainActivity.java
//  What    : Android Seesaw Tuner app 1.0 (the whole app is this one file), for Seesaw.X v2.0 (one PID on two ESCs,
//            target angles, step tests, sequences)
//  Date    : 2026-11-29
//  Status  : APK built and signature-checked; parser, time axis, staircase target and mixer tested on a PC
//            against the firmware's own output; not yet run on a phone with the seesaw.
//  METHODS: onCreate(), onDestroy(), onClick(), clampAdj(), offsetCommand(), motorCell(),
//    showAdj(), sendAdj(), handleMessage(), armClicked(), kill(), sendGains(), sendFf(),
//    sendBase(), sendManual(), sendTarget(), runClicked(), parseAngles(), seqCommand(),
//    seqStepMs(), showSeqInfo(), seqClicked(), seqTarget(), runTimes(), runTargets(),
//    powerUpGains(), trimNum(), restoreDone(), connectClicked(), onRequestPermissionsResult(),
//    onScanResult(), onScanFailed(), found(), stopScan(), onConnectionStateChange(),
//    onServicesDiscovered(), onDescriptorWrite(), onCharacteristicWrite(),
//    onCharacteristicChanged(), disconnect(), send(), pump(), run(), received(), handleLine(),
//    parseRd(), motors2(), showProgress(), finishRun(), angleList(), metrics(), shareCsv(),
//    updateButtons(), save(), addLog(), note(), clamp(), num(), dp(), text(), button(),
//    styleInput(), number(), labeled(), weight(), row(), card(), Plot(), addLive(), setRun(),
//    onDraw(), panel(), path(), fmt()
//  Every method below has a '// ---- name()' title line with what it does.

// =============================================================================
//  ELC275 Seesaw Tuner (Android)        Ethan DiMeo        app 1.0 / seesaw firmware 2.0
//
//  The phone app for the SEESAW (the backup rig): one beam on an axle, a motor at each end,
//  ONE PID on the beam angle (roll, + = LEFT arm up):
//      ESC 1 (left arm)  = T + RC        ESC 2 (right arm) = T - RC
//  Built from the Drone Tuner 3.2 (same Bluetooth code, same look). It installs next to it
//  (its own package, edu.dtcc.elc275.seesaw), so both apps can stay on the phone.
//
//  What it does:
//    - connects to the Adafruit Bluefruit LE SPI Friend on the seesaw (BLE, Nordic UART)
//    - ARM / KILL, with a heartbeat "H" every 100 ms while armed (the seesaw turns its motors
//      off if it hears no H for 500 ms: closing the app or walking away stops them)
//    - TARGET ANGLE: any angle from -25 to +25 deg (the stop posts are at 30). Hold it (G);
//      tap another angle while it holds and the beam goes there (S).
//    - STEP TEST (R) and SEQUENCE (Q: up to 5 angles, each held a few seconds, one recording).
//      The seesaw records every 4 ms sample, sends NOTHING while the motors run (professor's
//      rule), stops the motors at the end, then sends the recording here. Long runs come as
//      every 2nd or 4th sample so the slow link takes ~15 s instead of a minute.
//    - gains (K), lean offset (F), throttle + soft start (B, U), per-motor +/- (O),
//      manual motor check (M,left,right), zero (Z), calibrate (C)
//
//  Nothing is invented here: every number on screen came from the seesaw. The only math done
//  on the phone: ESC 1 = T + RC, ESC 2 = T - RC (same mixer as control.c, 1100..2000 us),
//  the staircase target of a sequence (same timing as tuner.c), and the step-response numbers.
// =============================================================================
package edu.dtcc.elc275.seesaw;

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
    static final UUID NUS_RX = UUID.fromString("6E400003-B5A3-F393-E0A9-E50E24DCCA9E"); // seesaw's text arrives here
    static final UUID CCCD   = UUID.fromString("00002902-0000-1000-8000-00805f9b34fb"); // turns notifications on

    static final int HEARTBEAT_MS = 100;    // the seesaw times out after 500 ms with no H
    static final int PHONE_MAX_MS = 15000;  // longest recording the seesaw accepts from the phone (tuner.c)
    static final float PULSE_IDLE = 1100f, PULSE_MAX = 2000f;   // same limits as control.c
    static final float SP_LIMIT = 25f;      // biggest target angle (the posts stop the beam at 30)
    static final int SEQ_MAX = 5;           // angles in one sequence (tuner.c)
    static final int ADJ_MAX = 200;         // per-motor +/- limit (motors.h)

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

    // ---- recorded run from the seesaw ----
    float[] runAngle, runU;                 // beam angle and RC of every point
    int runTotal, runPre, runGot, runDec = 1, runKind = 0;     // kind 0 = step test, 2 = sequence
    float runFrom, runTo, runT;
    int seqMs;                              // sequence: ms per step and its angles
    float[] seqAngles;
    String runGains = "";
    boolean receiving;
    long recvStart;
    int recvBytes;

    // ---- views ----
    TextView linkText, stateText, beamText, pitchText, gainsInUse, ffInUse, baseInUse, spInUse,
             progressText, metricsText, logText, adjInUse, seqInfo;
    Button connectBtn, armBtn, killBtn, runBtn, seqBtn, shareBtn;
    EditText targetIn, kpIn, kiIn, kdIn, ffIn, fromIn, toIn, msIn, seqIn, seqSecIn, thrIn, rampIn, manLIn, manRIn;
    String thrUse = "--", rampUse = "--";
    final int[] adj = new int[3];           // [1] = ESC 1 left, [2] = ESC 2 right (us)
    int adjStep = 10;
    final TextView[] adjText = new TextView[3];
    final Button[] stepBtn = new Button[3];
    static final int[] STEPS = {5, 10, 25};
    int restoreLeft;                        // just connected: replies still to compare with the saved values
    Plot plot;
    final ArrayDeque<String> log = new ArrayDeque<>();

    // =========================================================================
    //  Screen
    // =========================================================================
    // ---- onCreate() -------------------------------------------------------------------------
    //      Builds the screen (ARM / KILL, beam angle, target angle with quick buttons and Hold,
    //      graph, sequence, step test, gains and lean offset, motors, motor adjust, log) and
    //      restores the saved settings.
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
        TextView title = text("ELC275 Seesaw Tuner 1.0", 22, TEXT);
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
        col.addView(text("No relay: KILL stops the motors, but only unplugging the battery cuts their power.", 13, ORANGE));

        // live state
        stateText = text("DISARMED", 16, TEXT2);
        stateText.setTypeface(Typeface.DEFAULT_BOLD);
        beamText = text("beam  --", 28, TEXT);
        pitchText = text("", 13, MUTED);
        col.addView(stateText);
        col.addView(row(weight(beamText, 1), pitchText));

        // target angle: hold it, move it
        LinearLayout tg = card(col, "Target angle  (-25 to +25°, + = LEFT arm up)");
        targetIn = number("deg", p.getString("target", "0"));
        Button setBtn = button("Set (S)", INPUT, "target");
        tg.addView(row(labeled("target (deg)", targetIn), weight(setBtn, 1), weight(button("Hold (G)", BLUE, ">G"), 1)));
        tg.addView(row(weight(button("-20°", INPUT, "go:-20"), 1), weight(button("-10°", INPUT, "go:-10"), 1),
                       weight(button("0°", INPUT, "go:0"), 1), weight(button("+10°", INPUT, "go:10"), 1),
                       weight(button("+20°", INPUT, "go:20"), 1)));
        spInUse = text("target on the seesaw: --", 14, TEXT2);
        tg.addView(spInUse);
        tg.addView(text("ARM, wait 2 s, Hold: the beam goes to the target and stays. Tap another angle while it holds "
                + "and it moves there. Nothing is sent back while the motors run - use a step test or a sequence for data.", 13, MUTED));

        // graph
        plot = new Plot(this);
        col.addView(plot, new LinearLayout.LayoutParams(-1, dp(300)));

        // sequence: several angles in one recorded run
        LinearLayout sq = card(col, "Sequence  (up to 5 angles, each held for the same time, one recording)");
        seqIn = new EditText(this);
        styleInput(seqIn, "0, 15, -15, 10, 0", p.getString("seq", "0, 15, -15, 10, 0"));
        seqIn.setInputType(InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_FLAG_NO_SUGGESTIONS);
        seqSecIn = number("s", p.getString("seqsec", "2"));
        LinearLayout angles = new LinearLayout(this);
        angles.setOrientation(LinearLayout.VERTICAL);
        angles.addView(text("angles (deg)", 13, MUTED));
        angles.addView(seqIn);
        sq.addView(row(weight(angles, 2), labeled("each (s)", seqSecIn)));
        sq.addView(row(weight(button("Demo 0 15 -15 10 0", INPUT, "pre:0, 15, -15, 10, 0:2"), 1),
                       weight(button("Small 0 5 -5 0", INPUT, "pre:0, 5, -5, 0:2"), 1)));
        sq.addView(row(weight(button("Big 0 25 -25 0", INPUT, "pre:0, 25, -25, 0:3"), 1),
                       weight(button("Stairs 0 10 20 10 0", INPUT, "pre:0, 10, 20, 10, 0:2"), 1)));
        seqBtn = button("Run sequence (Q)", BLUE, "seq");
        sq.addView(seqBtn);
        seqInfo = text("", 13, MUTED);
        sq.addView(seqInfo);

        // step test
        LinearLayout step = card(col, "Step test  (holds 'from' 1 s, then steps to 'to'; recorded)");
        fromIn = number("from deg", p.getString("from", "0"));
        toIn = number("to deg", p.getString("to", "10"));
        msIn = number("record ms", p.getString("ms", "3000"));
        step.addView(row(labeled("from (deg)", fromIn), labeled("to (deg)", toIn), labeled("record (ms)", msIn)));
        runBtn = button("Run step test (R)", BLUE, "run");
        shareBtn = button("Share CSV", INPUT, "share");
        shareBtn.setEnabled(false);
        step.addView(row(weight(runBtn, 2), weight(shareBtn, 1)));
        progressText = text("", 14, YELLOW);
        metricsText = text("", 14, TEXT);
        metricsText.setTypeface(Typeface.MONOSPACE);
        step.addView(progressText);
        step.addView(metricsText);

        // gains + lean offset
        LinearLayout gains = card(col, "PID gains  (RC = Kp e + Ki ∫e dt + Kd de/dt, in us)");
        kpIn = number("Kp", p.getString("kp", "1.0"));
        kiIn = number("Ki", p.getString("ki", "0.0"));
        kdIn = number("Kd", p.getString("kd", "0.0"));
        gains.addView(row(labeled("Kp (us/deg)", kpIn), labeled("Ki (us/deg·s)", kiIn), labeled("Kd (us per deg/s)", kdIn)));
        gains.addView(button("Send gains (K)", INPUT, "gains"));
        gainsInUse = text("in use on the seesaw: --", 14, TEXT2);
        gains.addView(gainsInUse);
        ffIn = number("us", p.getString("ff", "0"));
        gains.addView(row(labeled("lean offset (us, + helps the left arm up)", ffIn), weight(button("Send (F)", INPUT, "ff"), 1)));
        ffInUse = text("lean offset on the seesaw: --", 14, TEXT2);
        gains.addView(ffInUse);
        gains.addView(text("Order: Kp alone until it's quick with a little overshoot, add Kd until the overshoot is gone, "
                + "then Ki (or a lean offset) if it stops short of the target.", 13, MUTED));

        // motors
        LinearLayout mot = card(col, "Motors  (ESC 1 = left arm, pin 11; ESC 2 = right arm, pin 12)");
        thrIn = number("T us", p.getString("thr", "1500"));
        rampIn = number("us/s", p.getString("ramp", "100"));
        mot.addView(row(labeled("throttle T (us)", thrIn), labeled("soft start (us/s)", rampIn)));
        mot.addView(button("Set throttle + soft start (B, U)", INPUT, "base"));
        baseInUse = text("in use on the seesaw: --", 14, TEXT2);
        mot.addView(baseInUse);
        manLIn = number("us", p.getString("manl", "1000"));
        manRIn = number("us", p.getString("manr", "1000"));
        mot.addView(row(labeled("manual left (us)", manLIn), labeled("manual right (us)", manRIn),
                        weight(button("Run manual (M)", INPUT, "manual"), 1)));
        mot.addView(row(weight(button("Zero (Z)", INPUT, ">Z"), 1), weight(button("Calibrate (C)", INPUT, ">C"), 1),
                        weight(button("Status", INPUT, ">STATUS"), 1)));
        mot.addView(text("Calibrate and Zero: hold the beam LEVEL and still. Manual = PID off, for checking each motor.", 13, MUTED));

        // live +/- per motor
        LinearLayout ma = card(col, "Motor adjust  (live + / - each motor, works while running)");
        adj[1] = clampAdj(p.getInt("adj1", 0));
        adj[2] = clampAdj(p.getInt("adj2", 0));
        adjStep = p.getInt("adjstep", 10);
        for (int i = 0; i < 3; i++) stepBtn[i] = button(STEPS[i] + " us", INPUT, "step:" + STEPS[i]);
        ma.addView(row(text("step", 14, TEXT2), weight(stepBtn[0], 1), weight(stepBtn[1], 1), weight(stepBtn[2], 1)));
        ma.addView(row(weight(motorCell(1, "LEFT  ESC 1"), 1), weight(motorCell(2, "RIGHT  ESC 2"), 1)));
        ma.addView(button("Zero both", INPUT, "adj0"));
        adjInUse = text("on the seesaw: --", 14, TEXT2);
        ma.addView(adjInUse);
        showAdj();

        // messages
        LinearLayout msgs = card(col, "Messages from the seesaw");
        logText = text("", 13, TEXT2);
        logText.setTypeface(Typeface.MONOSPACE);
        msgs.addView(logText);

        ScrollView sv = new ScrollView(this);
        sv.setBackgroundColor(BG);
        sv.addView(col);
        setContentView(sv);
        updateButtons();
        showSeqInfo();
        ui.postDelayed(heartbeat, HEARTBEAT_MS);
    }

    // ---- onDestroy() ------------------------------------------------------------------------
    //      App closing: KILL if armed, stop scanning and close the Bluetooth link.
    @Override
    protected void onDestroy() {
        if (armed) kill();                  // and the seesaw times out anyway once H stops
        ui.removeCallbacksAndMessages(null);
        stopScan();
        if (gatt != null) { gatt.disconnect(); gatt.close(); }
        super.onDestroy();
    }

    // =========================================================================
    //  Buttons (each button's tag says what it does; ">X" = just send X)
    // =========================================================================
    // ---- onClick() --------------------------------------------------------------------------
    //      Runs a button: connect, ARM, KILL, step test, sequence, share, gains, lean offset,
    //      throttle, manual, target / quick angle, preset, motor - / +, zero both, step size,
    //      or a raw command.
    @Override
    public void onClick(View v) {
        String a = (String) v.getTag();
        if (a.startsWith(">")) send(a.substring(1));
        else if (a.equals("connect")) connectClicked();
        else if (a.equals("arm")) armClicked();
        else if (a.equals("kill")) kill();
        else if (a.equals("run")) runClicked();
        else if (a.equals("seq")) seqClicked();
        else if (a.equals("share")) shareCsv();
        else if (a.equals("gains")) sendGains();
        else if (a.equals("ff")) sendFf();
        else if (a.equals("base")) sendBase();
        else if (a.equals("manual")) sendManual();
        else if (a.equals("target")) sendTarget(num(targetIn));
        else if (a.startsWith("go:")) { targetIn.setText(a.substring(3)); sendTarget(Float.parseFloat(a.substring(3))); }
        else if (a.startsWith("pre:")) {            // pre:angles:seconds
            String[] f = a.split(":");
            seqIn.setText(f[1]);
            seqSecIn.setText(f[2]);
            showSeqInfo();
            save();
        }
        else if (a.startsWith("adj:")) {            // adj:n:+ or adj:n:-
            int n = a.charAt(4) - '0';
            adj[n] = clampAdj(adj[n] + (a.endsWith("+") ? adjStep : -adjStep));
            sendAdj();
        }
        else if (a.equals("adj0")) { adj[1] = 0; adj[2] = 0; sendAdj(); }
        else if (a.startsWith("step:")) { adjStep = Integer.parseInt(a.substring(5)); showAdj(); save(); }
    }

    // ---- live +/- per motor ----
    // ---- clampAdj() -------------------------------------------------------------------------
    //      Holds a motor +/- inside +/-200 us (the firmware's limit).
    static int clampAdj(int v) { return Math.max(-ADJ_MAX, Math.min(ADJ_MAX, v)); }

    // ---- offsetCommand() --------------------------------------------------------------------
    //      Builds O,left,right from the two values (always both).
    static String offsetCommand(int[] a) { return String.format(Locale.US, "O,%d,%d", a[1], a[2]); }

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
        String[] names = {"", "LEFT  ESC 1", "RIGHT  ESC 2"};
        for (int n = 1; n <= 2; n++) adjText[n].setText(String.format(Locale.US, "%s   %+d us", names[n], adj[n]));
        for (int i = 0; i < 3; i++) {
            GradientDrawable d = new GradientDrawable();
            d.setColor(STEPS[i] == adjStep ? BLUE : INPUT);
            d.setCornerRadius(dp(8));
            if (STEPS[i] != adjStep) d.setStroke(dp(1), BORDER);
            stepBtn[i].setBackground(d);
        }
    }

    // Always both values (absolute), so a lost or repeated tap can't add up wrong
    // ---- sendAdj() --------------------------------------------------------------------------
    //      Shows, saves and sends both motors' +/- (O,left,right).
    void sendAdj() {
        showAdj();
        save();
        send(offsetCommand(adj));
    }

    // Messages from the Bluetooth thread, handled here on the screen's thread
    // ---- handleMessage() --------------------------------------------------------------------
    //      Runs Bluetooth events on the UI thread; when the link is ready, asks for the gains,
    //      lean offset, throttle, soft start and target, and sends this phone's motor adjust.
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
                    linkText.setText("No Bluefruit found. Is the seesaw's PIC powered (USB)?");
                    updateButtons();
                }
                break;
            case MSG_LOST:
                disconnect((String) m.obj);
                break;
            case MSG_READY:
                connected = true;
                linkText.setText("Connected to the seesaw");
                linkText.setTextColor(GREEN);
                updateButtons();
                send("STATUS");
                restoreLeft = 4;            // AR, FF, BASE, RAMP: each is compared with the saved value
                send("KR");
                send("F");
                send("B");
                send("U");
                send("S");                  // target in use
                sendAdj();                  // the seesaw starts at 0: give it this phone's motor adjust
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
    //      ARM button: sends ARM and starts the heartbeat (the seesaw answers ARMED or ARM
    //      refused).
    void armClicked() {
        if (!connected) { note("Connect first"); return; }
        send("ARM");
        armed = true;               // start the heartbeat now; the seesaw answers ARMED or DISARMED,ARM refused
        updateButtons();
    }

    // ---- kill() -----------------------------------------------------------------------------
    //      KILL: drops queued writes, sends X twice and stops the heartbeat (the seesaw also
    //      stops after 500 ms without H).
    void kill() {
        writes.clear();             // drop anything waiting: X goes out next
        armed = false;              // stop the heartbeat too (the seesaw also stops after 500 ms without H)
        send("X");
        send("X");
        stateText.setText("KILL sent");
        stateText.setTextColor(RED);
        updateButtons();
    }

    // ---- sendGains() ------------------------------------------------------------------------
    //      Sends the gains in the boxes: K,kp,ki,kd.
    void sendGains() {
        float kp = num(kpIn), ki = num(kiIn), kd = num(kdIn);
        if (Float.isNaN(kp) || Float.isNaN(ki) || Float.isNaN(kd)) { note("Gains must be numbers"); return; }
        send(String.format(Locale.US, "K,%.4f,%.4f,%.4f", kp, ki, kd));
        save();
    }

    // ---- sendFf() ---------------------------------------------------------------------------
    //      Sends the lean offset: F,us.
    void sendFf() {
        float f = num(ffIn);
        if (Float.isNaN(f)) { note("The lean offset must be a number"); return; }
        send(String.format(Locale.US, "F,%.1f", f));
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

    // ---- sendManual() -----------------------------------------------------------------------
    //      Sends the manual pulses: M,left,right (PID off).
    void sendManual() {
        float l = num(manLIn), r = num(manRIn);
        if (Float.isNaN(l) || Float.isNaN(r)) { note("Manual pulses must be numbers"); return; }
        send(String.format(Locale.US, "M,%d,%d", Math.round(l), Math.round(r)));
        save();
    }

    // ---- sendTarget() -----------------------------------------------------------------------
    //      Sends a target angle, held inside +/-25: S,deg (while holding, the beam goes there).
    void sendTarget(float deg) {
        if (Float.isNaN(deg)) { note("The target must be a number"); return; }
        deg = clamp(deg, -SP_LIMIT, SP_LIMIT);
        send(String.format(Locale.US, "S,%.1f", deg));
        save();
    }

    // ---- runClicked() -----------------------------------------------------------------------
    //      Step test: checks the angles (+/-25), sends the gains, then R,from,to,ms (15 s at
    //      most).
    void runClicked() {
        float from = num(fromIn), to = num(toIn), ms = num(msIn);
        if (Float.isNaN(from) || Float.isNaN(to) || Float.isNaN(ms)) { note("Step test needs numbers"); return; }
        if (Math.abs(from) > SP_LIMIT || Math.abs(to) > SP_LIMIT) { note("Angles go from -25 to +25"); return; }
        if (ms > PHONE_MAX_MS) { ms = PHONE_MAX_MS; msIn.setText(String.valueOf(PHONE_MAX_MS)); }
        if (receiving) { note("Still receiving the last run"); return; }
        sendGains();                // run with the gains on screen
        send(String.format(Locale.US, "R,%s,%s,%d", trimNum(String.valueOf(from)), trimNum(String.valueOf(to)), Math.round(ms)));
        progressText.setText("Motors running - the seesaw sends nothing until the run ends");
        metricsText.setText("");
        save();
    }

    // ---- sequence ----
    // "0, 15, -15" -> {0, 15, -15}; null (and a note) if it isn't 2..5 numbers inside +/-25
    // ---- parseAngles() ----------------------------------------------------------------------
    //      Reads '0, 15, -15' into 2 to 5 angles inside +/-25 (null and the reason otherwise).
    static float[] parseAngles(String text, StringBuilder why) {
        String[] parts = text.replace(';', ',').replace(' ', ',').split(",");
        float[] a = new float[SEQ_MAX];
        int n = 0;
        for (String s : parts) {
            if (s.trim().isEmpty()) continue;
            if (n == SEQ_MAX) { why.append("at most 5 angles"); return null; }
            try { a[n] = Float.parseFloat(s.trim()); } catch (NumberFormatException e) { why.append("'").append(s.trim()).append("' is not a number"); return null; }
            if (Math.abs(a[n]) > SP_LIMIT) { why.append("angles go from -25 to +25"); return null; }
            n++;
        }
        if (n < 2) { why.append("give at least 2 angles"); return null; }
        float[] out = new float[n];
        System.arraycopy(a, 0, out, 0, n);
        return out;
    }

    // Q,ms,a1,a2,...  (short numbers: the seesaw reads lines up to 47 characters)
    // ---- seqCommand() -----------------------------------------------------------------------
    //      Builds Q,ms,a1,a2,... with short numbers.
    static String seqCommand(int ms, float[] a) {
        StringBuilder s = new StringBuilder("Q," + ms);
        for (float x : a) s.append(',').append(trimNum(String.valueOf(x)));
        return s.toString();
    }

    // ms per step the seesaw will use from the phone: 500 .. 15000 / steps (tuner.c)
    // ---- seqStepMs() ------------------------------------------------------------------------
    //      The step time the seesaw will use from the phone: 500 ms up to 15 s / steps.
    static int seqStepMs(float seconds, int angles) {
        int most = PHONE_MAX_MS / Math.max(1, angles - 1);
        return Math.max(500, Math.min(most, Math.round(seconds * 1000)));
    }

    // ---- showSeqInfo() ----------------------------------------------------------------------
    //      Shows the sequence's steps and recorded time, or what is wrong with it.
    void showSeqInfo() {
        StringBuilder why = new StringBuilder();
        float[] a = parseAngles(seqIn.getText().toString(), why);
        float sec = num(seqSecIn);
        if (a == null) { seqInfo.setText(why.toString()); seqInfo.setTextColor(ORANGE); return; }
        if (Float.isNaN(sec)) { seqInfo.setText("each (s) must be a number"); seqInfo.setTextColor(ORANGE); return; }
        int ms = seqStepMs(sec, a.length);
        seqInfo.setTextColor(MUTED);
        seqInfo.setText(String.format(Locale.US, "%d steps x %.1f s = %.1f s recorded%s", a.length - 1, ms / 1000f,
                (a.length - 1) * ms / 1000f, ms != Math.round(sec * 1000) ? "  (the phone limit is 15 s)" : ""));
    }

    // ---- seqClicked() -----------------------------------------------------------------------
    //      Run sequence: checks the angles, sends the gains, then Q,ms,a1,a2,...
    void seqClicked() {
        StringBuilder why = new StringBuilder();
        float[] a = parseAngles(seqIn.getText().toString(), why);
        float sec = num(seqSecIn);
        if (a == null) { note("Sequence: " + why); showSeqInfo(); return; }
        if (Float.isNaN(sec)) { note("Sequence: each (s) must be a number"); return; }
        if (receiving) { note("Still receiving the last run"); return; }
        showSeqInfo();
        sendGains();
        send(seqCommand(seqStepMs(sec, a.length), a));
        progressText.setText("Motors running - the seesaw sends nothing until the sequence ends");
        metricsText.setText("");
        save();
    }

    // Target of a sequence at a point: angles[0] before the first step, then angles[1], [2] ...
    // each for ms (same as tuner.c: the step comes every ms / 4 samples)
    // ---- seqTarget() ------------------------------------------------------------------------
    //      Target of a sequence a number of samples after its first step (the same steps as
    //      tuner.c).
    static float seqTarget(int ms, float[] angles, int samplesFromStep) {
        if (samplesFromStep < 0) return angles[0];
        int j = 1 + samplesFromStep / Math.max(1, ms / 4);
        return angles[Math.min(j, angles.length - 1)];
    }

    // seconds of every recorded point (t = 0 at the first step; dec = samples per point)
    // ---- runTimes() -------------------------------------------------------------------------
    //      Time of every recorded point: (k - pre) x 4 ms x dec, t = 0 at the first step.
    static float[] runTimes(int total, int pre, int dec) {
        float[] t = new float[total];
        for (int k = 0; k < total; k++) t[k] = (k - pre) * 0.004f * dec;
        return t;
    }

    // the target of every point of the run
    // ---- runTargets() -----------------------------------------------------------------------
    //      The target of every recorded point: from / to for a step test, the staircase for a
    //      sequence.
    static float[] runTargets(int total, int pre, int dec, int kind, float from, float to, int ms, float[] angles) {
        float[] sp = new float[total];
        for (int k = 0; k < total; k++)
            sp[k] = (kind == 2 && angles != null) ? seqTarget(ms, angles, (k - pre) * dec) : (k < pre ? from : to);
        return sp;
    }

    // the seesaw's power-up gains: 1 / 0 / 0
    // ---- powerUpGains() ---------------------------------------------------------------------
    //      1 if the gains are the power-up defaults (1, 0, 0): only then does the phone send
    //      its saved ones on connect.
    static boolean powerUpGains(String kp, String ki, String kd) {
        return Math.abs(Float.parseFloat(kp) - 1f) < 1e-4 && Math.abs(Float.parseFloat(ki)) < 1e-4 && Math.abs(Float.parseFloat(kd)) < 1e-4;
    }

    // "+4.0480" -> "4.048"   (numbers from the seesaw, for the boxes)
    // ---- trimNum() --------------------------------------------------------------------------
    //      Number text for the boxes: '+4.0480' -> '4.048'.
    static String trimNum(String s) {
        try { return new java.math.BigDecimal(s.trim()).stripTrailingZeros().toPlainString(); }
        catch (NumberFormatException e) { return s.trim(); }
    }

    // ---- restoreDone() ----------------------------------------------------------------------
    //      One of the connect-time replies has been compared with the saved values.
    void restoreDone() { if (restoreLeft > 0) restoreLeft--; }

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
                linkText.setText("Bluetooth permission is needed to find the seesaw");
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
            else if (state == BluetoothProfile.STATE_DISCONNECTED) ui.obtainMessage(MSG_LOST, "Link lost - the seesaw turns its motors off by itself").sendToTarget();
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
            g.setCharacteristicNotification(in, true);              // seesaw -> phone text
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
    //      Closes the BLE link and shows why (a run being received is dropped).
    void disconnect(String why) {
        stopScan();
        if (gatt != null) { gatt.disconnect(); gatt.close(); gatt = null; }
        connected = false;
        armed = false;
        writing = false;
        writes.clear();
        if (receiving) { receiving = false; progressText.setText("Link lost - the seesaw drops the run data"); }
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

    // H every 100 ms while armed. The seesaw counts H only from the link that armed it.
    final Runnable heartbeat = new Runnable() {
        // ---- run() --------------------------------------------------------------------------
        //      Heartbeat timer: sends H every 100 ms while armed.
        @Override
        public void run() {
            if (writing && SystemClock.uptimeMillis() - writeStarted > 1000) { writing = false; pump(); }  // lost callback
            if (connected && armed && writes.size() < 3) send("H");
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
            } else if (c != '\r' && rx.length() < 240) {
                rx.append((char) c);
            }
        }
    }

    // =========================================================================
    //  Lines from the seesaw (see tuner.c and main.c)
    // =========================================================================
    // ---- handleLine() -----------------------------------------------------------------------
    //      Runs one line from the seesaw: live beam angle, AR gains and FF (with the
    //      connect-time check), BASE, RAMP, OFFS, SETPOINT, run arrays (with a sequence's
    //      angles), status.
    void handleLine(String s) {
        String[] f = s.split(",");
        try {
            switch (f[0]) {
                case "P":           // P,pitch x10,roll x10,armed   (only while the motors are off)
                    float pa = Integer.parseInt(f[1]) / 10f, ra = Integer.parseInt(f[2]) / 10f;
                    beamText.setText(String.format(Locale.US, "beam %+.1f°", ra));
                    pitchText.setText(String.format(Locale.US, "pitch %+.1f°", pa));
                    if (!receiving) plot.addLive(ra, "beam angle");
                    return;
                case "AXIS":        // AXIS,1,ROLL: the seesaw has one axis
                    return;
                case "A":           // A,kp,ki,kd / AR,kp,ki,kd: the gains in use (one PID)
                case "AR":
                    if (f.length < 4) break;
                    gainsInUse.setText("in use on the seesaw:  Kp " + f[1] + "   Ki " + f[2] + "   Kd " + f[3]);
                    if (f[0].equals("AR")) {
                        EditText[] e = {kpIn, kiIn, kdIn};
                        if (restoreLeft > 0 && powerUpGains(f[1], f[2], f[3])) {
                            // just powered up: give it this phone's saved gains (unless they are the defaults too)
                            if (!Float.isNaN(num(kpIn)) && !Float.isNaN(num(kiIn)) && !Float.isNaN(num(kdIn))
                                    && !powerUpGains(kpIn.getText().toString(), kiIn.getText().toString(), kdIn.getText().toString()))
                                sendGains();
                        } else if (restoreLeft > 0) {
                            // the seesaw has its own gains (set from the PC, say): the boxes take them
                            e[0].setText(trimNum(f[1])); e[1].setText(trimNum(f[2])); e[2].setText(trimNum(f[3]));
                            save();
                        }
                        restoreDone();
                    }
                    return;
                case "FF":          // FF,roll,0  lean offset in use (us)
                    if (f.length < 2) break;
                    ffInUse.setText("lean offset on the seesaw:  " + f[1] + " us");
                    if (restoreLeft > 0 && Float.parseFloat(f[1]) == 0f) {
                        if (!Float.isNaN(num(ffIn)) && num(ffIn) != 0f) sendFf();
                    } else if (restoreLeft > 0) {
                        ffIn.setText(trimNum(f[1]));
                        save();
                    }
                    restoreDone();
                    return;
                case "BASE":        // BASE,T,T
                    thrUse = f[1] + " us";
                    runT = Float.parseFloat(f[1]);
                    baseInUse.setText("in use on the seesaw:  throttle T " + thrUse + "   soft start " + rampUse);
                    if (restoreLeft > 0 && Math.round(runT) == 1500 && !Float.isNaN(num(thrIn)) && Math.round(num(thrIn)) != 1500)
                        send(String.format(Locale.US, "B,%d", Math.round(num(thrIn))));   // power-up default: use the saved one
                    restoreDone();
                    return;
                case "RAMP":        // RAMP,100 us/s
                    rampUse = f[1];
                    float rv = 100;
                    try { rv = Float.parseFloat(f[1].split(" ")[0]); } catch (NumberFormatException ignored) { }
                    baseInUse.setText("in use on the seesaw:  throttle T " + thrUse + "   soft start " + rampUse);
                    if (restoreLeft > 0 && Math.round(rv) == 100 && !Float.isNaN(num(rampIn)) && Math.round(num(rampIn)) != 100)
                        send(String.format(Locale.US, "U,%d", Math.round(num(rampIn))));
                    restoreDone();
                    return;
                case "OFFS":        // OFFS,left,right,0,0  live +/- per motor that the seesaw is using
                    if (f.length < 3) break;
                    adj[1] = clampAdj(Integer.parseInt(f[1]));
                    adj[2] = clampAdj(Integer.parseInt(f[2]));
                    showAdj();
                    adjInUse.setText(String.format(Locale.US, "on the seesaw:  left %+d   right %+d us", adj[1], adj[2]));
                    save();
                    return;
                case "SETPOINT":    // SETPOINT,roll,0
                    spInUse.setText("target on the seesaw:  " + f[1] + "°");
                    return;
                case "RUN_BEGIN":   // RUN_BEGIN,points,pre,from,to,T,T,kp,ki,kd,1,kp,ki,kd,dec,kind[,ms,n,a1..an]
                    if (f.length < 10) break;
                    runTotal = Integer.parseInt(f[1]);
                    runPre = Integer.parseInt(f[2]);
                    runFrom = Float.parseFloat(f[3]);
                    runTo = Float.parseFloat(f[4]);
                    runT = Float.parseFloat(f[5]);
                    runDec = f.length >= 15 ? Math.max(1, Integer.parseInt(f[14])) : 1;
                    runKind = f.length >= 16 ? Integer.parseInt(f[15]) : 0;
                    seqAngles = null;
                    if (runKind == 2 && f.length >= 18) {
                        seqMs = Integer.parseInt(f[16]);
                        int n = Integer.parseInt(f[17]);
                        seqAngles = new float[n];
                        for (int i = 0; i < n; i++) seqAngles[i] = Float.parseFloat(f[18 + i]);
                    }
                    runGains = "Kp " + trimNum(f[7]) + "  Ki " + trimNum(f[8]) + "  Kd " + trimNum(f[9]);
                    runAngle = new float[runTotal];
                    runU = new float[runTotal];
                    runGot = 0;
                    receiving = true;
                    recvStart = SystemClock.uptimeMillis();
                    recvBytes = s.length() + 1;
                    shareBtn.setEnabled(false);
                    showProgress();
                    updateButtons();
                    return;
                case "RD":          // RD,j,a,u,a,u,...   a = angle x 10, u = RC (us), 8 points a line
                    if (!receiving) return;
                    runGot += parseRd(f, runTotal, runAngle, runU);
                    showProgress();
                    return;
                case "RUN_END":
                    if (receiving) finishRun();
                    else progressText.setText("Run stopped - no data");
                    updateButtons();
                    return;
            }
        } catch (RuntimeException e) {
            addLog("? " + s);       // garbled line: show it, don't guess
            return;
        }
        if (s.startsWith("ARMED")) {
            armed = true;
            stateText.setText("ARMED - wait 2 s for the ESCs, then start");
            stateText.setTextColor(YELLOW);
        } else if (s.startsWith("DISARMED")) {
            armed = false;          // the seesaw turned the motors off: stop the heartbeat
            stateText.setText(s.replace(",", "  "));
            stateText.setTextColor(TEXT2);
        } else if (s.startsWith("STATUS,armed")) {
            stateText.setText("ARMED");
            stateText.setTextColor(YELLOW);
        }
        addLog(s);
        updateButtons();
    }

    // One RD line into the arrays. Returns how many points it held.
    // ---- parseRd() --------------------------------------------------------------------------
    //      Puts one RD line into the run arrays: beam angle / RC pairs. Returns how many points
    //      it held.
    static int parseRd(String[] f, int total, float[] angle, float[] u) {
        int k = Integer.parseInt(f[1]), got = 0;
        for (int i = 2; i + 1 < f.length && k < total; i += 2, k++) {
            angle[k] = Integer.parseInt(f[i]) / 10f;
            u[k] = Integer.parseInt(f[i + 1]);
            got++;
        }
        return got;
    }

    // ESC 1 (left) = T + RC, ESC 2 (right) = T - RC, exactly like control.c (before the trims)
    // ---- motors2() --------------------------------------------------------------------------
    //      Rebuilds ESC 1 = T + RC and ESC 2 = T - RC exactly like control.c (1100-2000 us,
    //      before the trims).
    static float[][] motors2(float T, float[] rc, int total) {
        float[][] m = new float[2][total];
        for (int k = 0; k < total; k++) {
            m[0][k] = clamp(T + rc[k], PULSE_IDLE, PULSE_MAX);
            m[1][k] = clamp(T - rc[k], PULSE_IDLE, PULSE_MAX);
        }
        return m;
    }

    // ---- showProgress() ---------------------------------------------------------------------
    //      Shows how much of the recorded run has arrived.
    void showProgress() {
        float secs = (SystemClock.uptimeMillis() - recvStart) / 1000f;
        float rate = secs > 0.5f ? recvBytes / secs : 0;
        String left = rate > 0 && runGot > 0 ? String.format(Locale.US, ", about %.0f s left",
                secs * (runTotal - runGot) / runGot) : "";
        progressText.setText(String.format(Locale.US, "Receiving %d / %d points  -  %.0f bytes/s measured%s",
                runGot, runTotal, rate, left));
    }

    // ---- finishRun() ------------------------------------------------------------------------
    //      Whole run received: rebuilds ESC 1 / ESC 2 with the firmware's mixer and the target
    //      (a sequence's staircase), draws it and works out the numbers (a sequence: its first
    //      step).
    void finishRun() {
        receiving = false;
        float secs = (SystemClock.uptimeMillis() - recvStart) / 1000f;
        progressText.setText(String.format(Locale.US, "Got %d of %d points (%d bytes in %.1f s = %.0f bytes/s)",
                runGot, runTotal, recvBytes, secs, recvBytes / Math.max(secs, 0.001f)));
        float[] t = runTimes(runTotal, runPre, runDec);
        float[] sp = runTargets(runTotal, runPre, runDec, runKind, runFrom, runTo, seqMs, seqAngles);
        float[][] m = motors2(runT, runU, runTotal);
        String title = runKind == 2 ? "beam (deg)  - - targets " + angleList(seqAngles) : "beam (deg)  - - target";
        plot.setRun(t, new float[][]{runAngle}, new int[]{BLUE}, title, sp,
                m, new int[]{ORANGE, GREEN}, "ESC 1 left (orange)  ESC 2 right (green)  us");
        int end = runTotal;                             // a sequence is measured on its first step
        if (runKind == 2 && seqAngles != null) {
            end = runPre;
            while (end < runTotal && t[end] < seqMs / 1000f - 1e-6f) end++;
        }
        String every = runDec > 1 ? "  (every " + runDec + (runDec == 2 ? "nd" : "th") + " sample)" : "";
        metricsText.setText((runKind == 2 ? "Sequence " + angleList(seqAngles) + ", " + seqMs + " ms each" + every + "\n" + runGains
                        + "\nFIRST STEP " + trimNum(String.valueOf(runFrom)) + " -> " + trimNum(String.valueOf(runTo)) + "\n"
                        : runGains + every + "\n")
                + metrics(t, runAngle, m[0], m[1], runPre, end, runFrom, runTo));
        shareBtn.setEnabled(runGot == runTotal);
    }

    // ---- angleList() ------------------------------------------------------------------------
    //      Angles as text: '0 / 15 / -15 / 10 / 0'.
    static String angleList(float[] a) {
        if (a == null) return "";
        StringBuilder s = new StringBuilder();
        for (int i = 0; i < a.length; i++) s.append(i > 0 ? " / " : "").append(trimNum(String.valueOf(a[i])));
        return s.toString();
    }

    // Step numbers on points n0 .. end-1 (same definitions as the PC tuner's step_metrics())
    // ---- metrics() --------------------------------------------------------------------------
    //      Works out the step numbers (rise, overshoot, settling, error, saturation) on points
    //      n0..end-1 as text.
    static String metrics(float[] t, float[] a, float[] m1, float[] m2, int n0, int end, float from, float to) {
        int n = end - n0;
        if (n < 10) return "";
        float[] y = new float[n];
        for (int i = 0; i < n; i++) {           // 7-point average so noise can't fake the numbers
            float sum = 0; int c = 0;
            for (int j = i - 3; j <= i + 3; j++) if (j >= 0 && j < n) { sum += a[n0 + j]; c++; }
            y[i] = sum / c;
        }
        int sat = 0, tail = 0; float tailSum = 0;
        for (int i = 0; i < n; i++) {
            if (m1[n0 + i] >= PULSE_MAX - 0.5f || m2[n0 + i] >= PULSE_MAX - 0.5f
                    || m1[n0 + i] <= PULSE_IDLE + 0.5f || m2[n0 + i] <= PULSE_IDLE + 0.5f) sat++;
            if (t[n0 + i] >= t[end - 1] - 0.5f) { tailSum += y[i]; tail++; }
        }
        float fin = tailSum / tail;
        StringBuilder m = new StringBuilder();
        m.append(String.format(Locale.US, "steady-state error %+.2f deg   at limits %d%%\n", to - fin, 100 * sat / n));
        float step = to - from;
        if (Math.abs(step) < 0.5f) return m.append("(no step: holding only)").toString();
        float t10 = -1, t90 = -1, peak = -1e9f;
        for (int i = 0; i < n; i++) {
            float x = (y[i] - from) / step;             // 0 = start, 1 = target
            if (t10 < 0 && x >= 0.1f) t10 = t[n0 + i];
            if (t90 < 0 && x >= 0.9f) t90 = t[n0 + i];
            peak = Math.max(peak, x);
        }
        if (t90 >= 0) m.append(String.format(Locale.US, "rise 10-90%% %.3f s   overshoot %.0f%%\n", t90 - t10, Math.max(0, (peak - 1) * 100)));
        else m.append(String.format(Locale.US, "never reached 90%% (got to %.0f%%)\n", peak * 100));
        float band = Math.max(0.02f * Math.abs(fin - from), 0.5f);
        int last = -1;
        for (int i = 0; i < n; i++) if (Math.abs(y[i] - fin) > band) last = i;
        if (last == n - 1) m.append("settling: not settled");
        else m.append(String.format(Locale.US, "settling (within %.1f deg) %.3f s", band, last < 0 ? 0f : t[n0 + last + 1]));
        return m.toString();
    }

    // ---- shareCsv() -------------------------------------------------------------------------
    //      Shares the last run as CSV: time, beam angle, target, RC, ESC 1, ESC 2.
    void shareCsv() {
        float[] t = runTimes(runTotal, runPre, runDec);
        float[] sp = runTargets(runTotal, runPre, runDec, runKind, runFrom, runTo, seqMs, seqAngles);
        float[][] m = motors2(runT, runU, runTotal);
        StringBuilder c = new StringBuilder();
        c.append(runKind == 2 ? "# ELC275 seesaw sequence " + angleList(seqAngles) + " deg, " + seqMs + " ms each, "
                              : "# ELC275 seesaw step test, ").append(runGains)
         .append(String.format(Locale.US, ", throttle T %.0f us, every %d sample(s)\n", runT, runDec));
        c.append("t_s,beam_deg,target_deg,rc_us,esc1_left_us,esc2_right_us\n");
        for (int k = 0; k < runTotal; k++)
            c.append(String.format(Locale.US, "%.3f,%.1f,%.1f,%.0f,%.0f,%.0f\n", t[k], runAngle[k], sp[k], runU[k], m[0][k], m[1][k]));
        Intent i = new Intent(Intent.ACTION_SEND);
        i.setType("text/plain");
        i.putExtra(Intent.EXTRA_SUBJECT, "Seesaw run " + runGains);
        i.putExtra(Intent.EXTRA_TEXT, c.toString());
        startActivity(Intent.createChooser(i, "Send the CSV to..."));
    }

    // =========================================================================
    //  Small helpers
    // =========================================================================
    // ---- updateButtons() --------------------------------------------------------------------
    //      Enables / disables buttons to match the link, arming and a run being received.
    void updateButtons() {
        connectBtn.setText(connected || gatt != null || scanning ? "Disconnect" : "Connect");
        armBtn.setEnabled(connected && !armed);
        armBtn.setAlpha(armBtn.isEnabled() ? 1f : 0.4f);
        runBtn.setEnabled(connected && armed && !receiving);
        runBtn.setAlpha(runBtn.isEnabled() ? 1f : 0.4f);
        seqBtn.setEnabled(connected && armed && !receiving);
        seqBtn.setAlpha(seqBtn.isEnabled() ? 1f : 0.4f);
        if (!connected) { beamText.setText("beam  --"); pitchText.setText(""); }
    }

    // ---- save() -----------------------------------------------------------------------------
    //      Saves the gains, lean offset, target, step test, sequence, throttle, soft start,
    //      manual pulses and motor adjust.
    void save() {
        getPreferences(MODE_PRIVATE).edit()
                .putString("kp", kpIn.getText().toString()).putString("ki", kiIn.getText().toString())
                .putString("kd", kdIn.getText().toString()).putString("ff", ffIn.getText().toString())
                .putString("from", fromIn.getText().toString()).putString("to", toIn.getText().toString())
                .putString("ms", msIn.getText().toString()).putString("target", targetIn.getText().toString())
                .putString("seq", seqIn.getText().toString()).putString("seqsec", seqSecIn.getText().toString())
                .putString("thr", thrIn.getText().toString()).putString("ramp", rampIn.getText().toString())
                .putString("manl", manLIn.getText().toString()).putString("manr", manRIn.getText().toString())
                .putInt("adj1", adj[1]).putInt("adj2", adj[2]).putInt("adjstep", adjStep).apply();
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

    // ---- styleInput() -----------------------------------------------------------------------
    //      Gives an entry box the app's look (colours, border, padding).
    void styleInput(EditText e, String hint, String value) {
        e.setHint(hint);
        e.setText(value);
        e.setTextColor(TEXT);
        e.setHintTextColor(MUTED);
        e.setTextSize(18);
        e.setSingleLine(true);
        GradientDrawable d = new GradientDrawable();
        d.setColor(INPUT);
        d.setCornerRadius(dp(6));
        d.setStroke(dp(1), BORDER);
        e.setBackground(d);
        e.setPadding(dp(10), dp(8), dp(10), dp(8));
    }

    // ---- number() ---------------------------------------------------------------------------
    //      Makes a number entry box with a hint and a starting value.
    EditText number(String hint, String value) {
        EditText e = new EditText(this);
        styleInput(e, hint, value);
        e.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL | InputType.TYPE_NUMBER_FLAG_SIGNED);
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
    //  Graph: top = beam angle and target (deg), bottom = ESC 1 and ESC 2 pulses (us)
    // =========================================================================
    // ---- Plot() -----------------------------------------------------------------------------
    //      The graph view: the live beam angle, or a recorded run (beam angle with the dashed
    //      target, and ESC 1 / ESC 2).
    static class Plot extends View {
        final Paint line = new Paint(Paint.ANTI_ALIAS_FLAG), dash = new Paint(Paint.ANTI_ALIAS_FLAG);
        final Paint grid = new Paint(), label = new Paint(Paint.ANTI_ALIAS_FLAG);
        float[] t, sp;                          // a recorded run
        float[][] angles, motors;
        int[] angleColors, motorColors;
        String angleTitle = "", motorTitle = "", liveName = "beam angle";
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
        //      Adds one live beam-angle sample.
        void addLive(float angle, String name) {
            if (!name.equals(liveName)) { liveN = 0; liveName = name; }
            if (liveN == live.length) { System.arraycopy(live, 1, live, 0, live.length - 1); liveN--; }
            live[liveN++] = angle;
            if (t == null) invalidate();
        }

        // ---- setRun() -----------------------------------------------------------------------
        //      Shows a recorded run: the beam angle with the dashed target on top, the two ESC
        //      pulses below.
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
                float zx = x0 + (0 - xa) / (xb - xa) * (x1 - x0);       // the first step, t = 0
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
