// =============================================================================================
//  ELC275 DRONE PROJECT  -  Ethan DiMeo
//  File    : tools/android_drone_tuner/v3.3_finetune_yaw_2026-11-30_CURRENT/test/AppTest.java
//  What    : PC (JVM) test of the 3.3 app: run parser, mixers (with and without yaw), motor adjust, auto-tune and
//            fine-tune replies, the 4-part check-trial target and RY lines, on REAL firmware 3.5 output
//  Date    : 2026-11-30
//  Run     : sh run_test.sh (after the v3.5 host_tests/run_tests.sh)
//  METHODS: check(), main()
//  Every method below has a '// ---- name()' title line with what it does.

// JVM test of the phone app's run parsing, 4-motor mixer, motor-adjust buttons, (3.2) auto-tune replies and (3.3) fine-tune,
// yaw and RY lines against REAL firmware output
// (files written by host_tests/run_tests.sh into tuner_tests/fw_out). No phone needed.
package edu.dtcc.elc275.tuner;   // same package: tests the app's own (package-private) methods
import java.nio.file.*;
import java.util.*;

public class AppTest {
    static int fails = 0;
    // ---- check() ----------------------------------------------------------------------------
    //      Prints PASS or FAIL for one check.
    static void check(boolean c, String m) { System.out.println((c ? "PASS  " : "FAIL  ") + m); if (!c) fails++; }

    // ---- main() -----------------------------------------------------------------------------
    //      Runs the checks on firmware 3.5's own output: everything 3.2 checked, then a yaw
    //      fine-tune from the phone (rows, FTDONE, AY, the 4-part target against the real
    //      heading), RY lines, and the yaw mixer vs the 4 ESC pulses.
    public static void main(String[] a) throws Exception {
        Path dir = Paths.get(a[0]);
        // 1. BOTH-mode Bluetooth run: RUN_BEGIN field 10 = 3, RD quads
        List<String> lines = Files.readAllLines(dir.resolve("phone_both.txt"));
        int total = 0, axis = 0, got = 0;
        float[] ang = null, u = null, r = null, p = null, rc = null, pc = null;
        for (String s : lines) {
            String[] f = s.split(",");
            if (f[0].equals("RUN_BEGIN")) {
                total = Integer.parseInt(f[1]);
                axis = f.length >= 11 ? Integer.parseInt(f[10]) : 2;
                ang = new float[total]; u = new float[total]; r = new float[total];
                p = new float[total]; rc = new float[total]; pc = new float[total];
            } else if (f[0].equals("RD")) {
                got += MainActivity.parseRd(f, axis, total, ang, u, r, p, rc, pc);
            }
        }
        check(axis == 3 && total == 58 && got == 58, "BOTH run: axis 3 read from RUN_BEGIN, all 58 samples");
        // expected: the numbers in the RD text in order (sim_ble already proves they equal the firmware arrays)
        List<Integer> nums = new ArrayList<>();
        for (String s : lines) if (s.startsWith("RD,")) {
            String[] f = s.split(",");
            for (int i = 2; i < f.length; i++) nums.add(Integer.parseInt(f[i]));
        }
        boolean ok = nums.size() == 4 * 58;
        for (int k = 0; ok && k < 58; k++)
            ok = r[k] == nums.get(4 * k) / 10f && p[k] == nums.get(4 * k + 1) / 10f
                    && rc[k] == nums.get(4 * k + 2) && pc[k] == nums.get(4 * k + 3) && ang[k] == p[k] && u[k] == pc[k];
        boolean shape = r[5] > 3.0f && Math.abs(p[0] + 2.1f) < 0.051f && rc[0] == 12 && pc[57] == 31;   // the sim's test signals
        check(ok && shape, "BOTH run: roll, pitch, RC, PC of every sample in the right place (graph = pitch, u = PC)");

        // 2. the phone's mixer vs the firmware's motor outputs (PC dump, BOTH mode: m1..m4, RC, PC)
        int n = 0, bad = 0;
        for (String s : Files.readAllLines(dir.resolve("pc_both.txt"))) {
            String[] f = s.split(",");
            if (!f[0].equals("D") || f.length < 19) continue;
            float m1 = Float.parseFloat(f[13]), m2 = Float.parseFloat(f[14]), m3 = Float.parseFloat(f[15]), m4 = Float.parseFloat(f[16]);
            float RC = Float.parseFloat(f[17]), PC = Float.parseFloat(f[18]);
            if (Math.min(Math.min(m1, m2), Math.min(m3, m4)) <= 1100.5f || Math.max(Math.max(m1, m2), Math.max(m3, m4)) >= 1999.5f) continue;
            float T = (m1 + m2 + m3 + m4) / 4;
            float[][] m = MainActivity.motors4(T, new float[]{RC}, new float[]{PC}, 1);
            if (Math.abs(m[0][0] - m1) > 1.01f || Math.abs(m[1][0] - m2) > 1.01f || Math.abs(m[2][0] - m3) > 1.01f || Math.abs(m[3][0] - m4) > 1.01f) bad++;
            n++;
        }
        check(n > 20 && bad == 0, "phone mixer FL/FR/RL/RR = firmware's 4 ESC pulses on " + n + " real samples (within 1 us rounding)");

        // 3. one-axis line (pairs) still parses
        float[] A = new float[8], U = new float[8];
        int g = MainActivity.parseRd("RD,0,10,40,20,35,30,30,40,25".split(","), 1, 8, A, U, null, null, null, null);
        check(g == 4 && A[1] == 2.0f && U[1] == 35f, "one-axis RD line: angle / correction pairs");
        // 4. app 3.1 motor adjust: the turn-CW button and the command it sends
        int[] o = new int[5];
        MainActivity.yawStep(o, 10);
        check(MainActivity.offsetCommand(o).equals("O,10,-10,-10,10"),
              "turn CW (step 10) sends O,10,-10,-10,10 (the command the firmware test flies with)");
        check(o[1] + o[3] == 0 && o[1] + o[2] == 0, "turn CW keeps the left pair and the front pair sums: roll and pitch unchanged");
        for (int i = 0; i < 30; i++) MainActivity.yawStep(o, -25);
        check(o[1] == -200 && o[2] == 200 && o[3] == 200 && o[4] == -200, "turn CCW many times stops at the firmware's +/-200 us");
        // 5. app 3.2 / firmware 3.3: an auto-tune started from the phone (real firmware output, phone_at.txt)
        List<String> at = Files.readAllLines(dir.resolve("phone_at.txt"));
        String[] res = null, rb = null;
        String[][] atg = new String[4][];
        String ar = null, ffl = null, rule = null;
        int at_total = 0, at_got = 0;
        float[] atA = null, atU = null;
        for (String s : at) {
            String[] f = s.split(",");
            if (f[0].equals("ATRES")) res = f;
            else if (f[0].equals("ATG")) atg[Integer.parseInt(f[1])] = new String[]{f[2], f[3], f[4]};
            else if (f[0].equals("AR")) ar = s;
            else if (f[0].equals("FF")) ffl = s;
            else if (f[0].equals("ATRULE")) rule = s;
            else if (f[0].equals("RUN_BEGIN")) { rb = f; at_total = Integer.parseInt(f[1]); atA = new float[at_total]; atU = new float[at_total]; }
            else if (f[0].equals("RD") && rb != null) at_got += MainActivity.parseRd(f, 1, at_total, atA, atU, null, null, null, null);
        }
        check(res != null && res.length == 11 && atg[1] != null && atg[2] != null && atg[3] != null && ar != null && ffl != null
              && rule != null && rule.startsWith("ATRULE,2"), "auto-tune reply: ATRES (11 fields), ATG for rules 1-3, AR, FF, ATRULE,2");
        String sum = MainActivity.atSummary(res);
        check(sum.startsWith("ROLL, rule 2") && sum.contains("Ku1 " + MainActivity.trimNum(res[3])) && sum.contains("lean offset " + MainActivity.trimNum(res[9])),
              "auto-tune card text: axis, rule, Ku1 / Tu1 / Ku2 / Tu2, lean offset from the ATRES line");
        check(ar.equals("AR," + atg[2][0] + "," + atg[2][1] + "," + atg[2][2]), "the gains in use (AR) are rule 2's ATG line");
        check(rb != null && rb.length >= 16 && rb[14].equals("4") && rb[15].equals("1") && rb[2].equals("0") && at_got == at_total && at_total > 100,
              "auto-tune recording: RUN_BEGIN dec 4, kind 1, no pre-step part, all " + at_total + " points received");
        float[] tt = MainActivity.runTimes(at_total, 0, 4);
        check(Math.abs(tt[1] - 0.016f) < 1e-6 && Math.abs(tt[at_total - 1] - (at_total - 1) * 0.016f) < 1e-4,
              "auto-tune time axis: every 4th sample = 16 ms per point (step tests stay at 4 ms)");
        check(MainActivity.powerUpGains("+1.0000", "+0.0000", "+0.0000") && !MainActivity.powerUpGains(atg[2][0], atg[2][1], atg[2][2]),
              "power-up gains (1, 0, 0) are recognised; tuned gains are not (so a fresh auto-tune is never overwritten on connect)");
        check(MainActivity.trimNum("+4.0480").equals("4.048") && MainActivity.trimNum("-20.6").equals("-20.6"), "numbers for the boxes: +4.0480 -> 4.048");
        check(MainActivity.atStage(2f, 1560, 100).startsWith("soft start") && MainActivity.atStage(6.5f, 1560, 100).contains("noise")
              && MainActivity.atStage(8f, 1560, 100).startsWith("stage 1") && MainActivity.atStage(12f, 1560, 100).startsWith("stage 2"),
              "progress text follows the firmware's timing (soft start 5.6 s at 1560 us / 100 us/s, then noise, stage 1, stage 2)");
        // 6. app 3.3 / firmware 3.5: a YAW fine-tune started from the phone (real firmware output, phone_ft_yaw.txt)
        List<String> ft = Files.readAllLines(dir.resolve("phone_ft_yaw.txt"));
        int ftt = 0, rowsOk = 0, ft_total = 0, ft_pre = 0, ft_got = 0, ft_kind = -1, ft_dec = -1, ft_axis = -1;
        String[] done = null; String ay = null, ff3 = null;
        float ft_from = 0, ft_to = 0; float[] fA = null, fU = null;
        for (String s : ft) {
            String[] f = s.split(",");
            if (f[0].equals("FTT")) { ftt++; String row = MainActivity.ftRow(f); if (row.contains("Kp " + MainActivity.short4(f[3])) && row.startsWith(String.format("%2s", f[1]))) rowsOk++; }
            else if (f[0].equals("FTDONE")) done = f;
            else if (f[0].equals("AY")) ay = s;
            else if (f[0].equals("FF")) ff3 = s;
            else if (f[0].equals("RUN_BEGIN")) {
                ft_total = Integer.parseInt(f[1]); ft_pre = Integer.parseInt(f[2]); ft_from = Float.parseFloat(f[3]); ft_to = Float.parseFloat(f[4]);
                ft_axis = Integer.parseInt(f[10]); ft_dec = Integer.parseInt(f[14]); ft_kind = Integer.parseInt(f[15]);
                fA = new float[ft_total]; fU = new float[ft_total];
            } else if (f[0].equals("RD") && fA != null) ft_got += MainActivity.parseRd(f, ft_axis, ft_total, fA, fU, null, null, null, null);
        }
        check(ftt >= 6 && rowsOk == ftt, "fine-tune: every FTT line (" + ftt + ") becomes a table row with its trial number and gains");
        check(done != null && done.length == 16 && ay != null && ay.equals("AY," + done[3] + "," + done[4] + "," + done[5]),
              "FTDONE (16 fields) then AY with the same gains: the yaw boxes get exactly what the drone uses");
        check(ff3 != null && ff3.split(",").length == 4, "FF reply has 3 offsets (roll, pitch, yaw)");
        String fs = MainActivity.ftSummary(done);
        check(fs.startsWith("YAW ") && fs.contains("Kp " + MainActivity.trimNum(done[3])) && !fs.contains("dowel friction"),
              "fine-tune card text: YAW, the gains, no dowel friction line for yaw");
        check(ft_axis == 4 && ft_dec == 3 && ft_kind == 2 && ft_got == ft_total && ft_total > 500,
              "fine-tune recording: axis 4 (heading), every 3rd sample, kind 2, all " + ft_total + " points");
        float[] sp = MainActivity.runSetpoint(ft_total, ft_pre, ft_from, ft_to, 2);
        int w = (ft_total - ft_pre) / 4;
        check(sp[ft_pre] == ft_to && sp[ft_pre + w] == ft_from && sp[ft_pre + 2 * w] == 2 * ft_from - ft_to && sp[ft_pre + 3 * w] == ft_from
              && sp[ft_pre - 1] == ft_from, "check-trial target drawn as: hold, +step, back, -step, back (4 equal parts)");
        boolean follows = true;
        for (int part = 0; part < 4; part++) {
            int k = ft_pre + (part + 1) * w - 5;                // the end of each part: the heading sits on that part's target
            follows = follows && Math.abs(fA[k] - sp[k]) < 2.0f;
        }
        check(follows, "the real heading recording sits on that target at the end of each part (so the 4 parts line up)");
        // 7. ALL 3 with yaw: RY lines and the 3.5 mixer
        List<String> by = Files.readAllLines(dir.resolve("phone_both_yaw.txt"));
        int bt = 0, bg = 0, ry = 0; boolean hasYaw = false;
        float[] bA = null, bU = null, bR = null, bP = null, bRc = null, bPc = null, bY = null, bYc = null;
        for (String s : by) {
            String[] f = s.split(",");
            if (f[0].equals("RUN_BEGIN")) {
                bt = Integer.parseInt(f[1]); hasYaw = f.length >= 17 && f[16].equals("1");
                bA = new float[bt]; bU = new float[bt]; bR = new float[bt]; bP = new float[bt]; bRc = new float[bt]; bPc = new float[bt];
                bY = new float[bt]; bYc = new float[bt];
            } else if (f[0].equals("RD")) bg += MainActivity.parseRd(f, 3, bt, bA, bU, bR, bP, bRc, bPc);
            else if (f[0].equals("RY")) ry += MainActivity.parseRy(f, bt, bY, bYc);
        }
        check(hasYaw && bt > 100 && bg == bt && ry == bt, "ALL 3 run with yaw: RUN_BEGIN ends ,1; every point has roll, pitch, RC, PC and (RY) heading, YC");
        int n2 = 0, bad2 = 0;
        for (String s : Files.readAllLines(dir.resolve("pc_both_yaw.txt"))) {
            String[] f = s.split(",");
            if (!f[0].equals("D") || f.length < 22) continue;
            float m1 = Float.parseFloat(f[13]), m2 = Float.parseFloat(f[14]), m3 = Float.parseFloat(f[15]), m4 = Float.parseFloat(f[16]);
            float RC = Float.parseFloat(f[17]), PC = Float.parseFloat(f[18]), YC = Float.parseFloat(f[21]);
            if (Math.min(Math.min(m1, m2), Math.min(m3, m4)) <= 1100.5f || Math.max(Math.max(m1, m2), Math.max(m3, m4)) >= 1999.5f) continue;
            float T = (m1 + m2 + m3 + m4) / 4;
            float[][] m = MainActivity.motors4(T, new float[]{RC}, new float[]{PC}, new float[]{YC}, 1);
            if (Math.abs(m[0][0] - m1) > 1.01f || Math.abs(m[1][0] - m2) > 1.01f || Math.abs(m[2][0] - m3) > 1.01f || Math.abs(m[3][0] - m4) > 1.01f) bad2++;
            n2++;
        }
        check(n2 > 100 && bad2 == 0, "phone mixer with yaw (FL = T+PC+RC-YC ...) = firmware's 4 ESC pulses on " + n2 + " real samples");
        check(MainActivity.axisName(4).equals("yaw") && MainActivity.short4("+36.2862").equals("36.3") && MainActivity.short4("+0.5821").equals("0.582"),
              "names and short numbers for the fine-tune table");
        System.out.println(fails == 0 ? "\nall passed" : "\n" + fails + " failure(s)");
        System.exit(fails == 0 ? 0 : 1);
    }
}
